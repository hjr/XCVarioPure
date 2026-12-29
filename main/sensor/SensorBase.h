/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#pragma once

#include "SensorTypes.h"
#include "setup/SetupNG.h"
#include "Filters.h"
#include "math/vector_3d_fwd.h"
#include "driver/time/Clock.h"
// #include "logdef.h"

#include <type_traits>
#include <cstdint>
#include <cstring>  // for memcpy

//
// Memory-optimized fixed-size history buffer for sensors.
// 
// Uses a fixed-capacity circular buffer storing only values.
// 
// Only the timestamp of the latest reading is stored explicitly.
// Previous timestamps are reconstructed backwards using the fixed interval.
// 
// - Timestamps in uint32_t milliseconds since boot (>1000h before roll-over).
// - Capacity is computed to cover N seconds at the sensor's update rate.
// 

constexpr int MAX_SENSOR_HISTORY_DURATION_MS = 50000;  // milliseconds

template <typename T>
class FixedSensorHistory {
public:
    FixedSensorHistory() = delete;
    explicit FixedSensorHistory(T* buf, size_t cap) :
        _capacity(cap), _head(0), _full(false), _heap_alloced(false), _buffer(buf) {
        if ( buf == nullptr ) {
            _buffer = new T[cap]();
            _heap_alloced = true;
        }
        *_buffer = T{};
    }
    FixedSensorHistory(const FixedSensorHistory&) = delete;
    FixedSensorHistory& operator=(const FixedSensorHistory&) = delete;
    ~FixedSensorHistory() {
        if ( _heap_alloced ) delete[] _buffer;
    }
    void push(const T& value) {
        int nxt = (_head + 1) % _capacity;
        _buffer[nxt] = value;
        _head = nxt;
        if (_head == 0) { _full = true; }
    }
    int getCapacity() const {
        return _capacity;
    }
    int level() const {
        return _full ? _capacity : _head;
    }
    inline const T& getHead() const {
        return _buffer[_head];
    }
    inline T& getHead() {
        return _buffer[_head];
    }
    T* getHeadPtr() const {
        return &_buffer[_head];
    }
    int getHeadIdx() const {
        return _head;
    }
    void reset() {
        _head = 0;
        _full = false;
    }
    const T& operator[] (int index) const { // Always count from head backwards
        return _buffer[wrap_back(index)];
    }
    
private:
    inline int wrap_back(int offset) const {
        assert(offset >= 0 && offset < _capacity);
        return (_head + _capacity - offset) % _capacity;
        // return (_head + _capacity - (offset % _capacity)) % _capacity;
    }
    int    _capacity;       ///< Maximum number of entries in the buffer
    int    _head;           ///< Index of the next write position (also count when full)
    uint8_t _full :1;       ///< Whether the buffer has wrapped around
    uint8_t _heap_alloced :1; ///< Whether the buffer was heap allocated

    alignas(T) T* _buffer;
};


//
// Sensor template and base class using fixed-size history
//
class SensorBase {
public:
    SensorBase(int ums, int process_multiple = 1);
    virtual ~SensorBase();

    virtual const char* name() const = 0;
    virtual bool probe() = 0;
    virtual bool setup() = 0;
    virtual bool update(uint32_t now_ms) = 0;
    virtual void postProcess() {};
    virtual bool isResting() const { return false; } // whether the sensor is in a calm state
    constexpr uint16_t getNominalDutyCycleMS() const { return _duty_cycle_ms; } // read loop schedule
    uint16_t getDutyCycleMS() const { return (uint16_t)_lpf_interval.get(); } // measured update interval
    float getDutyCycleS() const { return _lpf_interval.get() / 1000.0f; }
    uint16_t getProcessInterval() const { return _process_interval_ms; }
    inline int getLastUpdateTimeMs() const { return _last_update_time_ms; }
    int getLastObservationTime() const { return _last_update_time_ms - _latency_ms; }
    inline uint16_t getLatency() const { return _latency_ms; }
    void setLatency(uint16_t ms) { _latency_ms = ms; }
    inline int getValidDuration() const { return _valid_time_ms; }
    inline SensorId getId() const { return _id; }

protected:
    LowPassFilterT<float> _lpf_interval; ///< Measured update interval
    uint16_t _duty_cycle_ms;        ///< Nominal update interval, schedules the read loop
    uint16_t _process_interval_ms;  ///< a multiple of the update interval for post processing, or "0" if not used
    uint16_t _latency_ms;           ///< Sensor conversion/acquisition latency
    uint32_t _last_update_time_ms;  ///< Time the update got registered
    uint32_t _valid_time_ms;        ///< Time interval the reading is considered valid and might be used
    SensorId _id;                   ///< SensorId
};

template <typename T>
class SensorTP : public SensorBase {
public:
    SensorTP() = delete;
    SensorTP(void *buf, size_t cap, uint32_t ums, int pmult) :
        SensorBase(ums, pmult),
        _history((T*)buf, cap)
    {
        _invalid = T{};
    }
    virtual ~SensorTP() {
        if ( _nvsvar ) {
            _nvsvar->setInvalid();
        }
    }
    void setNVSVar( SetupNG<T> *nvsvar ) {
        _nvsvar = nvsvar;
    }
    void setFilter( FilterItf<T>* filter ) {
        _filter = filter;
    }
    // read current value from sensor hardware
    virtual bool doRead(T &val) { return false; };
    // optional: diagnostic info
    // virtual bool healthy() const { return true; }

    // Call this periodically from main loop or task.
    // returns true if new data was read.
    bool update(uint32_t now_ms) override {
        // if ((now_ms - _last_update_time_ms) < getDutyCycleMS()) {
        //     return false;
        // }

        // Read sensor && store in history
        T value;
        if (doRead(value)) {
            // Publish on black board NVS variable if linked
            pushAndPublish(value, now_ms);
        } else {
            // ESP_LOGE(FNAME, "Sensor %s read failed", name());
            timeoutValidity();
        }

        return true;
    }

    // The sensor bypass to fill the history directly (e.g. from group read)
    void pushToHistory(const T& value, uint32_t now_ms) {
        // track the interval between updates, skip the first one and gaps of stale data
        uint32_t dt = now_ms - _last_update_time_ms;
        if (_last_update_time_ms != 0 && dt > 0 && dt <= _valid_time_ms) {
            _lpf_interval.filter(dt);
        }
        _last_update_time_ms = now_ms;
        _history.push(value);
        if (_running_avg_count >= 0) {
            _running_avg_sum += value;
            if (_running_avg_count < _running_avg_span) {
                _running_avg_count++; // building up the running average count
            } else {
                _running_avg_sum -= _history[_running_avg_span];
            }
        }
    }
    // Publish on black board NVS variable
    void publishNVS() {
        if constexpr (std::is_same_v<T, float>) { // for float types
            float fval = _history.getHead();
            if ( _filter && std::isfinite(fval) ) {
                fval = _filter->filter(fval);
            }
            if (_nvsvar) _nvsvar->set(fval);
            _processed = fval;
        }
        else if constexpr (std::is_same_v<T, vector_f>) { // for vector_f type
            vector_f val = _history.getHead();
            if ( _filter ) {
                val = _filter->filter(val);
            }
            if (_nvsvar) _nvsvar->set(val);
            _processed = val;
        }
    }
    inline void pushAndPublish(const T& value, uint32_t now_ms) {
        pushToHistory(value, now_ms);
        publishNVS();
    }
    void timeoutValidity() {
        if constexpr (std::is_same_v<T, float>) { // only for float types
            if (_nvsvar && _last_update_time_ms + _valid_time_ms < Clock::getMillis()) {
                _nvsvar->setInvalid();
            }
        }
        _processed = _invalid;
    }

    // get the integral over the las X milli seconds
    T getIntegral(int interval_ms) const {
        int count = getCount(interval_ms);
        T sum = T{};

        // Start from latest and go backwards
        for (int i = 0; i < count; ++i) {
            sum += _history[i];
        }
        return sum * getDutyCycleS();
    }
    
    // get average of the last X milli seconds
    T getAVG(int interval_ms) {
        int count = getCount(interval_ms);
        T sum = T{};

        // Start from latest and go backwards
        for (int i = 0; i < count; ++i) {
            sum += _history[i];
        }
        // ESP_LOGI(FNAME, "getAVG: count=%d samples=%d", count, samples);
        if (count == 0) {
            return T{};
        }
        sum /= (float)count;
        return sum;
    }

    // get population variance of the last X milli seconds (Welford)
    T getVariance(int interval_ms) {
        int count = getCount(interval_ms);
        if (count < 2) return T{};

        T mean = T{};
        T M2 = T{};
        float n = 0.f;

        // Welford online algorithm for numerical stability
        for (int i = 0; i < count; ++i) {
            const T &val = _history[i];

            n += 1.f;
            T delta = val - mean;
            mean += delta / n;
            T delta2 = val - mean;
            M2 += delta * delta2;
        }

        return M2 / (float)count;  // population variance
    }

    // start/change a running average
    bool startRunningAvg(int interval_ms) {
        if (interval_ms <= 0 || interval_ms > getCapacityMS()) {
            return false; // invalid interval
        }
        _running_avg_span = (interval_ms + getDutyCycleMS()/2) / getDutyCycleMS();
        _running_avg_sum = T{};
        _running_avg_count = 0;
        return true;
    }
    T getRunningAvg() const {
        if (_running_avg_count <= 0) {
            return T{};
        }
        return _running_avg_sum / (float)_running_avg_count;
    }
    void stopRunningAvg() {
        _running_avg_count = -1;
        _running_avg_sum = T{};
    }
    void restartRunningAvg() {
        _running_avg_count = 0;
        _running_avg_sum = T{};
    }

    // a bit of debugging feature to dump the history, e.g. for calibration
    void dump(int interval_ms) const;

    /**
     * @brief Retrieve full history (caller provides buffer).
     * @param out_buffer Buffer to fill (must be at least HistoryCapacity long).
     * @param out_size Filled with actual number of samples.
     */
    // void getHistory(typename FixedSensorHistory<T, HistoryCapacity>::Reading* out_buffer,
    //                 size_t& out_size) const {
    //     _history.getHistory(out_buffer, out_size);
    // }

    // /**
    //  * @brief Reconstruct full history with timestamps (oldest first).
    //  */
    // void getHistory(Reading* out_history, size_t& out_size) const {
    //     size_t count = size();
    //     if (count == 0) {
    //         out_size = 0;
    //         return;
    //     }

    //     out_size = count;

    //     // Start from latest and go backwards
    //     uint32_t ts = last_timestamp_ms_;
    //     size_t idx = (head_ == 0) ? (Capacity - 1) : (head_ - 1);

    //     for (size_t i = 0; i < count; ++i) {
    //         out_history[i] = {ts, buffer_[idx]};
    //         if (ts >= interval_ms_) {
    //             ts -= interval_ms_;
    //         } else {
    //             ts = 0;  // Underflow protection (rare)
    //         }

    //         if (idx == 0) {
    //             idx = Capacity - 1;
    //         } else {
    //             --idx;
    //         }
    //     }

    //     // Reverse to have oldest first
    //     for (size_t i = 0; i < count / 2; ++i) {
    //         size_t j = count - 1 - i;
    //         Reading temp = out_history[i];
    //         out_history[i] = out_history[j];
    //         out_history[j] = temp;
    //     }
    // }

    // Get latest processed value (after filtering and NVS publish)
    T get() const {
        return _processed;
    }
    const T& getRef() const {
        return _processed;
    }

    // Get latest reading directly.
    const T& getHead() const {
        return _history.getHead();
    }
    T& getHead() {
        return _history.getHead();
    }
    const T& getIdx(int i) const {
        return _history[i];
    }
    const T& get(int ms_back) const {
        int count = getCount(ms_back);
        return _history[count];
    }
    T getDiffOver(int ms_back) const {
        int count = getCount(ms_back);
        return *_history.getHeadPtr() - _history[count];
    }
    T getDiffAt(int ms_back) const {
        int count = getCount(ms_back);
        return _history[count] - _history[count + 1];
    }

    // Check attributes on contents
    bool getHeadValid() const {
        return _history.level() > 0 && (_last_update_time_ms + _valid_time_ms > Clock::getMillis());
    }
    bool isValid(T val) const {
        if ( val != _invalid ) {
            return true;
        }
        return false;
    }
    int getFirstUpdateTimeMs() const { 
        int count = _history.level();
        return _last_update_time_ms - (count - 1) * getDutyCycleMS();
    }
    int getLevel() const {
        return _history.level();
    }

    // simple predictor to implement an innovation gate
    T predict() const {
        return _history.getHead() + (_history.getHead() - _history[1]);
    }
    bool accept(T x_meas, T max_jump) const {
        if constexpr (std::is_same_v<T, float>) { // only for float types
            if (!getHeadValid()) {
                return true;
            }

            float x_pred = _history.getHead() + (_history.getHead() - _history[1]);
            float resid  = x_meas - x_pred;
            if (fabsf(resid) > max_jump) {
                return false; // outlier
            }
        }
        return true;
    }

protected:
    // time window to sample count
    int getCount(uint32_t interval_ms) const {
        // assume history might not be updated regularly, calculate count based on time rather than index
        // uint32_t cutoff_time = Clock::getMillis() - interval_ms;
        // return std::min((_last_update_time_ms - cutoff_time) / _update_interval_ms, (uint32_t)_history.level());
        // assume regular updates, simply calculate count based on index
        return std::min((interval_ms / getDutyCycleMS()), (uint32_t)_history.level());
    }
    int getCapacityMS() const {
        return (_history.getCapacity() - 1) * getDutyCycleMS();
    }


    FixedSensorHistory<T> _history;
    SetupNG<T>*     _nvsvar = nullptr; ///< Optional link to NVS variable for sync etc.
    FilterItf<T>*   _filter = nullptr; ///< Optional filter plugin, ownership not handled here
    T               _invalid = T{};    ///< Invalid value representation
    T               _processed = T{};  ///< Last valid value as published on the black board
    // a running (fast) average
    int16_t         _running_avg_count = -1;
    int16_t         _running_avg_span = 0;
    T               _running_avg_sum = T{};
};

