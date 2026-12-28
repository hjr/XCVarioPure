/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "DrawDisplay.h"

#include "IpsDisplay.h"
#include "UiEvents.h"
#include "ScreenRoot.h"
#include "MessageBox.h"
#include "BootUpScreen.h"
#include "FlarmScreen.h"
#include "HorizonPage.h"

#include "setup/specific/SensorTest.h"
#include "setup/primitive/SetupMenuValFloat.h"
#include "setup/primitive/SetupMenu.h"
#include "setup/SubMenuGlider.h"
#include "setup/CruiseMode.h"
#include "driver/gpio/ESPRotary.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/imu/FlightAHRS.h"
#include "Flarm.h"
#include "sensor.h"
#include "driver/time/WatchDog.h"
#include "logdefnone.h"

#include <esp_timer.h>

#include <algorithm>


// The context to serialize all display access.
QueueHandle_t uiEventQueue = nullptr;
bool ui_update_done = false;


// the vario and the g-meter screen are drawn by the compositor of IpsDisplay
static bool compositedScreen()
{
    if (MenuRoot->inSetup()) {
        return false;
    }
    const int screen = MenuRoot->getActiveScreen();
    return screen == SCREEN_VARIO || screen == SCREEN_GMETER;
}

void UiEventLoop(void *arg)
{
    ESPRotary &knob = *static_cast<ESPRotary *>(arg);

    xQueueReset(uiEventQueue);
#ifdef DEBUG_AND_TEST
    int rot_calls = 0, rot_merged = 0;
    int64_t rot_max_us = 0;
#endif

    while (1)
    {
        // handle button events in this context
        ui_update_done = true; // accept an UI screen event again (flood protection)
        int eparam;
        // wake up in time for a pending setup menu help
        TickType_t wait = pdMS_TO_TICKS(100);
        if ( SetupMenu::helpPending() ) {
            wait = pdMS_TO_TICKS(130);
        }
        if (xQueueReceive(uiEventQueue, &eparam, wait) == pdTRUE)
        {
            UiEvent event(eparam);
            uint8_t detail = event.getUDetail();
            ESP_LOGI(FNAME, "Event (%d) param %x", uxQueueMessagesWaiting(uiEventQueue), eparam);
            if (event.isButtonEvent())
            {
                // ESP_LOGI(FNAME, "Button event %x", detail);
                if (detail == ButtonEvent::SHORT_PRESS) {
                    knob.sendPress();
                }
                else if (detail == ButtonEvent::LONG_PRESS) {
                    knob.sendLongPress();
                }
                else if (detail == ButtonEvent::BUTTON_RELEASED) {
                    knob.sendRelease();
                }
                else if (detail == ButtonEvent::ESCAPE) {
                    knob.sendEscape();
                }
                if (uiMonitor) {
                    uiMonitor->pet(); // knob ui interaction happened
                }
            }
            else if (event.isRotaryEvent()) {
                // ESP_LOGI(FNAME, "Rotation step %d", event.getSDetail());
                // merge the rotations already waiting, to draw only once
                const bool pressed = event.isPressedRotary();
                int steps = knob.rotStep(event.getSDetail());
                int next;
                while (xQueuePeek(uiEventQueue, &next, 0) == pdTRUE) {
                    UiEvent nevt(next);
                    if (!nevt.isRotaryEvent() || nevt.isPressedRotary() != pressed) {
                        break;
                    }
                    xQueueReceive(uiEventQueue, &next, 0);
                    steps += knob.rotStep(nevt.getSDetail());
#ifdef DEBUG_AND_TEST
                    rot_merged++;
#endif
                }
#ifdef DEBUG_AND_TEST
                int64_t t0 = esp_timer_get_time();
#endif
                knob.sendSteps(steps, pressed);
#ifdef DEBUG_AND_TEST
                int64_t dt = esp_timer_get_time() - t0;
                rot_calls++;
                rot_max_us = std::max(rot_max_us, dt);
#endif
                if (uiMonitor) {
                    uiMonitor->pet(); // knob ui interaction happened
                }
            }
            else if (event.isScreenEvent()) {
                // ESP_LOGI(FNAME, "Screen event %d", detail);
                if (detail == ScreenEvent::MAIN_SCREEN) {
                    if (!MenuRoot->inSetup()) {
                        switch (MenuRoot->getActiveScreen()) {
                            case SCREEN_VARIO:
                                Display->drawDisplay();
                                break;
                            case SCREEN_GMETER:
                                assert(accSensor);
                                Display->drawLoadDisplay();
                                break;
                            case SCREEN_HORIZON:
                                assert(ahrsSensor);
                                HorizonPage::HORIZON()->draw( ahrsSensor->getNav2Body() );
                                break;
                        }
                    }
                } else if (detail == ScreenEvent::MSG_BOX) {
                    MenuEntry::helpScreenDirty(); // the box may cover the help area
                    MBOX->draw(); // time triggered mbox update
                } else if ( detail == ScreenEvent::FLARM_ALARM ) {
                    if ( ! FLARMSCREEN ) {
                        if ( ! Flarm::isConfirmed() ) { // the event may have been queued before a button press confirmed it
                            ESP_LOGI(FNAME,"Flarm::alarmLevel: %d, flarm_warning.get() %d", Flarm::alarmLevel(), flarm_warning.get() );
                            MenuRoot->pushTop(FlarmScreen::create());
                        }
                    } else {
                        FLARMSCREEN->display(1);
                    }
                    if (uiMonitor) {
                        // classify flarm as ui interaction, because flarm screen could have been pushed on top of the UI stack
                        uiMonitor->pet();
                    }
                } else if ( detail == ScreenEvent::FLARM_ALARM_TIMEOUT ) {
                    if ( FLARMSCREEN ) {
                        FLARMSCREEN->remove();
                    }
                } else if (detail == ScreenEvent::BOOT_SCREEN) {
                    BootUpScreen::draw(); // time triggered boot screen update
                } else if (detail == ScreenEvent::QNH_ADJUST) {
                    MenuRoot->begin(SetupMenu::createQNHMenu());
                } else if (detail == ScreenEvent::BALLAST_CONFIRM) {
                    MenuRoot->begin(SetupMenu::createBallastMenu());
                } else if (detail == ScreenEvent::POLAR_CONFIG) {
                    MenuRoot->begin(createGliderSelectMenu());
                } else if (detail == ScreenEvent::FACTORY_CONFIG) {
                    MenuRoot->begin(SetupMenu::createFactorySetup());
                } else if (detail == ScreenEvent::SENSOR_TEST) {
                    SensorTest::update();
                }
            }
            else if (event.isModeEvent()) {
                if (detail == ModeEvent::MODE_TOGGLE) {
                    CRMOD.setCMode(!CRMOD.getCMode());
                }
                else if (detail == ModeEvent::MODE_VARIO || detail == ModeEvent::MODE_S2F) {
                    CRMOD.setCMode(detail == ModeEvent::MODE_S2F);
                }
            }
            else {
                // ESP_LOGI(FNAME, "Unknown event %x", event);
            }
            if (!compositedScreen()) {
                Display->releaseScreen();
            }
        }

        // the rotary rests: draw the pending help of the setup menu
#ifdef DEBUG_AND_TEST
        int64_t th = esp_timer_get_time();
#endif
        if ( SetupMenu::helpIdle() ) { // draw the pending help of the setup menu
#ifdef DEBUG_AND_TEST
            ESP_LOGI(FNAME, "UI: %d rot calls (+%d merged), rot max %d us, help %d us",
                rot_calls, rot_merged, (int)rot_max_us, (int)(esp_timer_get_time() - th));
            rot_calls = rot_merged = 0;
            rot_max_us = 0;
#endif
        }

        if (uxTaskGetStackHighWaterMark(NULL) < 512) {
            ESP_LOGW(FNAME, "Warning UiEventLoop stack low: %d bytes", uxTaskGetStackHighWaterMark(NULL));
        }
    }
}
