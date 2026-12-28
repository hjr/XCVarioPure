/***********************************************************************
 **
 **   Copyright (c):  2002       by André Somers,
 **	                  2002-2006  Eckhard Völlm
 **                   2006-      by Axel Pauli
 **                   2021-      Eckhard Völlm
 **
 **
 ***********************************************************************/

/**
 * \class CircleWind
 *
 * \author André Somers, Eckhard Völlm, Axel Pauli
 *
 * \brief wind analyzer
 *
 * The wind analyzer processes the list of flight samples looking
 * for wind speed and direction.
 *
 * \date 2002-2021
 */

#pragma once

#include "WindAPI.h"
#include "sensor/Filters.h"
#include "driver/time/Clock.h"
#include "math/Units.h"

#include <list>

// A ground or wind speed in a direction (0 north, pi/2 east), kept as angle and speed or as north and east
// components, whichever was set last; the other one is derived when asked for.
class Vector
{
public:
    Vector() = default;
    Vector(rad_t angle, mps_t speed);

    degree_t getAngleDeg();
    rad_t getAngleRad();
    void setAngleRad(rad_t angle);
    mps_t getSpeed();
    void setSpeed(mps_t mps);
    void setSpeedKmh(kmh_t kmh);
    float normBy(float x); // the speed divided by x
    Vector operator+(Vector& v);
    void add(Vector& v);

private:
    void recalcXY();
    void recalcDR();
    bool _dirtyXY = false; // the components need to be derived from angle and speed
    bool _dirtyDR = true;  // angle and speed need to be derived from the components
    rad_t _angle = 0.f;
    mps_t _speed = 0.f;
    mps_t _x = 0.f; // north
    mps_t _y = 0.f; // east
};

enum class circling_t : uint8_t {
  undefined,
  straight,
  circlingL,
  circlingR
};


class CircleWind final : public WindAPI {
public:
  CircleWind();
  ~CircleWind();

  // WindAPI
  void release() override { delete this; }
  void gnssVelocity(mps_t gnd_speed, rad_t gnd_course, uint32_t fix_ms = FIX_UNKNOWN) override;
  void backgroundSample() override;
  void gnssConstellation(int numSat) override { newConstellation(numSat); }
  void gnssTimeout() override;
  bool circlingSetup() const override { return true; }
  void tick();

  // Called if the flight mode changes
  void newFlightMode(circling_t newMode);
  circling_t getFlightMode() const { return flightMode; };

  // Calculate flightmode from heading diff if circling is left or right
  void calcFlightMode(rad_t diff, mps_t speed);

  // Called if a new sample is available in the sample list.
  void setNewSample(Vector flarm_vector) { flarmVec = flarm_vector; };
  void newSample();

  void restartCycle(bool clean);

  // Called if a new satellite constellation has been detected.
  void newConstellation(int numSat);

  // Called, if the GPS status has changed.
  void setGpsStatus(bool newStatus);

  void newWind(rad_t angle, mps_t speed);

  float getNumCircles() const { return circleCount + (circleArc / 360.0); }
  int getSatCnt() const { return satCnt; }
  bool getGpsStatus() const { return gpsStatus; }
  degree_t getAngleDeg() { return result.getAngleDeg(); }
  mps_t getSpeed() { return result.getSpeed(); }
  bool isValid() const { return Clock::getMillis() - _last_update_time < 10 * 60 * 1000; } // valid for 10 minutes after last update
  int getAge() const { return (Clock::getMillis() - _last_update_time) / 1000; }
  const char *getStatus() const override { return status; }
  bool statusLine(int idx, char *buf, int len) override;
  const char *getFlightModeStr() const;

private:
  void calcWind();
  int circleCount = 0; // we are counting the number of circles, the first onces are
                   // probably not very round
  bool circleLeft = false; // true=left, false=right
  rad_t circleArc = 0.; // Arc of current flown circle
  rad_t lastHeading = 0.;   // Last processed heading
  int satCnt = 0;
  static constexpr int minSatCnt = 5;
  circling_t circlingMode = circling_t::undefined;
  int gpsStatus = false;
  Vector minVector;
  Vector maxVector;
  Vector result;
  mps_t minVecTas, maxVecTas;
  circling_t flightMode = circling_t::undefined;
  uint32_t _last_update_time = 0;
  const char *status;
  LowPassFilterT<float> _lp_headdiff; // we filter the heading a bit to get a more stable circle detection
  std::list<Vector> windVectors;
  uint8_t turn_left;
  uint8_t turn_right;
  uint8_t fly_straight;
  rad_t lastWindDir;
  mps_t lastWindSpeed;
  Vector flarmVec;
};
