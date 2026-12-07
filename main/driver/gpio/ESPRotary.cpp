/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "driver/gpio/ESPRotary.h"

#include "setup/SetupNG.h"
#include "screen/DrawDisplay.h"
#include "screen/UiEvents.h"
#include "driver/time/Clock.h"
#include "comm/Mutex.h"
#include "math/Integers.h"
#include "logdefnone.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <driver/gpio.h>

#include <vector>
#include <mutex>

// the global access to the rotary knob
ESPRotary *Rotary = nullptr;

static std::vector<RotaryReceiver *> receiverstack;
static SemaphoreMutex stack_mutex;

// Shared between the 10msec button poll (task) and the PCNT ISR
static volatile bool s_button_down = false;       // debounced button state
static volatile bool s_rot_while_pressed = false; // ISR saw a rotation while the button was down

// clock tick timer (task context)
bool ESPRotary::tick()
{
	// called every 10msec
	int gotEvent;
	bool buttonRead = gpio_get_level(_sw) == 0; // button pressed (active LOW)
	debounceCount = (buttonRead == lastButtonRead) ? (debounceCount+1) : 0;
	lastButtonRead = buttonRead;
	if ( holdCount > 0 && s_rot_while_pressed ) {
		holdCount = -1; // press & turn gesture: no short/long press anymore, only a "release"
	}
	if ( holdCount > 0 ) {
		holdCount++; // hold timer
		if ( holdCount > lp_duration ) {
			gotEvent = ButtonEvent(ButtonEvent::LONG_PRESS).raw;
			holdCount = -1; // go for a "release"
			xQueueSend(uiEventQueue, &gotEvent, 0);
		}
	}
	if ( debounceCount < 2 || (buttonRead == state) ) {
		return false;
	}

	// A valid edge detected
	state = buttonRead;
	if (state) {
		s_rot_while_pressed = false;
		holdCount = 1; // start counting
	}
	else { // Button released
		if( holdCount < 0 ) {
			gotEvent = ButtonEvent(ButtonEvent::BUTTON_RELEASED).raw;
		}
		else {
			gotEvent = ButtonEvent(ButtonEvent::SHORT_PRESS).raw;
		}
		xQueueSend(uiEventQueue, &gotEvent, 0);
		holdCount = 0; // stop counting
	}
	s_button_down = state;

	return false;
}

// The rotary portion ISR, PCNT event callback function
static int IRAM_ATTR get_step(uint32_t delta_t_us)
{
    if (delta_t_us > 50000) return 1;
    if (delta_t_us > 25000)  return 2;
    return 3;
}
#if defined(ESP_LOGI)
static uint32_t pulse_time;
#endif
static bool IRAM_ATTR pcnt_event_handler(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *edata, void *user_ctx)
{
	static uint64_t lastPulseTime = 0;
	static int wp_value = 1;
	uint64_t currentTime = esp_timer_get_time();

	uint32_t my_time = uint32_t(currentTime-lastPulseTime);
    if (my_time < 2000) { // supress everything < 2 ms
        return false;
    }
	int step = get_step(my_time);
	if ( step == 1 ) {
		wp_value = sign(edata->watch_point_value);
	}
#if defined(ESP_LOGI)
    pulse_time = my_time;
#endif
	//else suppress all of a sudden changes in rotational direction
	bool pressed = s_button_down;
	if ( pressed ) {
		s_rot_while_pressed = true;
	}
	int evt = RotaryEvent(step * wp_value, pressed).raw;
	BaseType_t high_task_wakeup = pdFALSE;
	xQueueSendFromISR((QueueHandle_t)user_ctx, &evt, &high_task_wakeup);
	lastPulseTime = currentTime;
	return high_task_wakeup;
}

// Receiver registration
void RotaryReceiver::attach() {
    ESP_LOGI(FNAME, "Attach obs: %p", this);
    std::lock_guard<SemaphoreMutex> lock(stack_mutex);
    receiverstack.push_back(this);
}
void RotaryReceiver::detach() {
    ESP_LOGI(FNAME, "Detach obs: %p", this);
    std::lock_guard<SemaphoreMutex> lock(stack_mutex);
    if (receiverstack.back() != this) {
        ESP_LOGW(FNAME, "Hoppla observer stack changed");
        for (int i = receiverstack.size() - 1; i >= 0; --i) {
            if (receiverstack[i] == this) {
                receiverstack.erase(receiverstack.begin() + i);
                ESP_LOGI(FNAME, "Obs removed from pos %d", i);
                break;
            }
        }
        return;
    }
    receiverstack.pop_back();
}

// The rotary knob
ESPRotary::ESPRotary(gpio_num_t aclk, gpio_num_t adt, gpio_num_t asw) :
	Clock_I(1),
	clk(aclk),
	dt(adt),
	_sw(asw)
{
	// Init. the button early
	gpio_set_direction(_sw, GPIO_MODE_INPUT);
	gpio_pullup_en(_sw); // Button
}

ESPRotary::~ESPRotary()
{
	Clock::stop(this);
}

void ESPRotary::begin()
{
	// Init pulse counter unit
	int increment = rotary_inc.get();
	if( increment == 0 )
		increment = 1;
	ESP_LOGI(FNAME, "new inc %d", increment);
	pcnt_unit_config_t unit_config = {
		.low_limit = -increment, // enforce an event trigger on every tick and an auto reset of the pulse counter
		.high_limit = increment,
		.intr_priority = 0,
		.flags = {}
	};
	ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));

	pcnt_chan_config_t chan_config = {
		.edge_gpio_num = clk, // pulse
		.level_gpio_num = dt, // direction
		.flags = {
			.invert_edge_input = 0,
			.invert_level_input = 0,
			.virt_edge_io_level = 0,
			.virt_level_io_level = 0,
			.io_loop_back = 0,
		},
	};
    // pcnt_new_channel trys to configure puu-ups on the two input pins automatically
    // and provoces two idf error messages. The here used gpio pins do not have the internal pull-up option.
	ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_config, &pcnt_chan));

	// Decide on pulse counter hardware revision 
	ESP_ERROR_CHECK(updateRotDir());

	// Init direction sense channel
	ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP));

	pcnt_glitch_filter_config_t filter_config = {
		.max_glitch_ns = 3000 // Ignore pulses shorter than this
	};
	ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_config));

	// Enable event watching on high/low limits
	ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, increment));
	ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, -increment));

	// Register event callback
	pcnt_event_callbacks_t cbs = {
		.on_reach = pcnt_event_handler
	};
	ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(pcnt_unit, &cbs, uiEventQueue));

	// Enable & start PCNT
	pcnt_unit_enable(pcnt_unit);
	pcnt_unit_clear_count(pcnt_unit);
	pcnt_unit_start(pcnt_unit);

	// start tick polling
	Clock::start(this);
}

void ESPRotary::stop()
{
	if ( pcnt_unit ) {
		pcnt_unit_stop(pcnt_unit);
		pcnt_unit_disable(pcnt_unit);
		pcnt_del_channel(pcnt_chan);
		pcnt_chan = nullptr;
		pcnt_del_unit(pcnt_unit);
		pcnt_unit = nullptr;
	}
}

esp_err_t ESPRotary::updateRotDir()
{
	return pcnt_channel_set_edge_action(pcnt_chan, PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
}

// Increment setup is stored with values 0,1,2 and here used with values 1,2,3
void ESPRotary::updateIncrement(int inc)
{
	ESP_LOGI(FNAME, "Update rot inc %d->%d", increment, inc);
	increment = inc;
	if(increment == 0)
		increment = 1;
	stop();
	vTaskDelay(pdMS_TO_TICKS(10));
	begin();
}

void ESPRotary::sendRot( int diff, bool pressed ) const
{
	sendSteps(rotStep(diff), pressed);
}

int ESPRotary::rotStep( int diff ) const
{
	if (receiverstack.empty()) {
		return 0;
	}
	float step = pow(receiverstack.back()->getRotDynamic(), abs(diff)-1) * sign(diff);
	ESP_LOGI(FNAME, "Rotation step %.2f, time %u us", step, (unsigned)pulse_time);
	return int(step);
}

void ESPRotary::sendSteps( int steps, bool pressed ) const
{
	if (receiverstack.empty() || steps == 0) {
		return;
	}
	auto obs = receiverstack.back();
	if ( pressed ) {
		obs->pressedRot( steps );
	} else {
		obs->rot( steps );
	}
}

void ESPRotary::sendPress() const
{
	// ESP_LOGI(FNAME,"Pressed action");
	if (!receiverstack.empty()) {
		receiverstack.back()->press();
	}
}

void ESPRotary::sendRelease() const
{
	// ESP_LOGI(FNAME,"Release action");
	if (!receiverstack.empty()) {
		receiverstack.back()->release();
	}
}

void ESPRotary::sendLongPress() const
{
	// ESP_LOGI(FNAME,"Long pressed action");
	if (!receiverstack.empty()) {
		receiverstack.back()->longPress();
	}
}

void ESPRotary::sendEscape() const
{
	// ESP_LOGI(FNAME,"Escape action");
	if (!receiverstack.empty()) {
		receiverstack.back()->escape();
	}
}

// In case an event triggered routine is asking itself for button status (events)
// Recursing wait on a queue must be called a hack. Use it only for exceptional, not regular use-cases.
// delay > in msec, default 2 msec
bool ESPRotary::readSwitch(int delay) const {
    // return true for any button event in the queue, except a release
    // default: wait for just a very short time and shovel all not interresting events off the queue
    int to_time = Clock::getMillis() + delay;
    UiEvent event;
    while (xQueueReceive(uiEventQueue, &event, pdMS_TO_TICKS(delay)) == pdTRUE) {
        uint8_t detail = event.getUDetail();
        ESP_LOGI(FNAME, "readSwitch got event %x - %x", (int)event.code, detail);
        if (event.isButtonEvent() && (detail == ButtonEvent::SHORT_PRESS || detail == ButtonEvent::LONG_PRESS)) {
            return true;
        }
        if (Clock::getMillis() >= to_time) {
            break;
        }
        delay = std::max(to_time - Clock::getMillis(), 2);
    }
    return false;
}
