/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "setup/primitive/SetupMenu.h"
#include "setup/primitive/SetupMenuSelect.h"
#include "setup/primitive/SetupMenuValFloat.h"
#include "setup/primitive/SetupMenuDisplay.h"
#include "SetupNG.h"
#include "AcroEnvelope.h"
#include "sensor/imu/Accelerometer.h"
#include "sensor/imu/Gyroscope.h"
#include "sensor/imu/FlightAHRS.h"
#include "sensor/imu/MountAPI.h"
#include "sensor/gps/GpsVSensor.h"
#include "driver/audio/ESPAudio.h"
#include "math/Trigonometry.h"
#include "math/Floats.h"
#include "driver/display/Colors.h"
#include "driver/display/Lcd.h"
#include "sensor.h"
#include <ft_log.h>
#include "logdefnone.h"

#include <cstdint>


std::string imu_menu_help;
static std::string mount_help;

static int gload_reset(SetupMenuSelect *p) {
	if ( p->getSelect() == 1 ) {
		gload_pos_max.set(1);
		gload_neg_max.set(0);
		airspeed_max.set(0);
		p->setSelect(0);
		set_parent_dirty(p);
	}
	return 0;
}

static int set_ahrs_defaults(SetupMenuSelect *p) {
	if (p->getSelect() == 1) {
		imu_leverarm.set(imu_leverarm.getDefault());
	}
	p->setSelect(0);
	return 0;
}

// the in flight mounting estimate forgotten
static int mount_action(SetupMenuSelect *p) {
    if ( mountEstimator && p->getValue() == 1 ) {
        mountEstimator->reset();
    }
    p->setSelect(0);
    return 0;
}

// 1: left wing down, -1: right wing down, 0: leveled
static void drawGliderPic(int16_t lev) {
    int X = DISPLAY_W / 2;
    int Y = DISPLAY_H / 2;
    Lcd.setColor(COLOR_BLACK);
    Lcd.fillRect(X-70, Y-20, 140, 40);
    Lcd.setColor(COLOR_WHITE);
    Lcd.fillDisc(X, Y+4, 6);
    Lcd.drawLine(X-50, Y+7*lev, X+50, Y-7*lev); // wing
    Lcd.drawLine(X, Y, X-1*lev, Y-10);
    Lcd.drawLine(X-9-1*lev, Y-10+1*lev, X+9+1*lev, Y-10-1*lev); // tail wing
    if ( lev != 0 ) {
        // some dots depicting the motion
        Lcd.setColor(COLOR_RED);
        Lcd.fillDisc(X+61*lev, Y-15, 2);
        Lcd.fillDisc(X+64*lev, Y-7, 2);
        Lcd.fillDisc(X+63*lev, Y+1, 2);
        Lcd.fillPolygon({Point(X+62*lev, Y+12), Point(X+62*lev+5, Y+7), Point(X+62*lev-5, Y+7)});
    }
}

static void doImuCalibration(SetupMenuSelect* p) {
    Lcd.setFont(Font::Sans20);
    p->clear();
    p->menuPrintLn("IMU Glider Reference", 2, 18);
    constexpr int16_t next_step = 4;
    int16_t nlidx = next_step;
    p->menuPrintLn("Checking Gyro Bias", nlidx++);
    nlidx += 3;
    p->menuPrintLn("Wait for the Chimes, ", nlidx++);
    p->menuPrintLn("abort with button.", nlidx);

    imuSensor->resetCalibProgress();
    // load the default reference to the IMU
    Quaternion backup = imuSensor->getRefRot();
    imuSensor->applyImuReference(0, MpuImu::getDefaultImuReference());
    // reset lever arm
    imuSensor->setLeverArm(0.f);

    // double check that the gyro bias is set ok, otherwise the result would be useless
    vector_f gyro;
    float gnorm;
    bool abort = false;
    do {
        abort = Rotary->readSwitch(500);
        gyro = gyroSensor->getAVG(1000) - gyroSensor->getBias();
        gnorm = gyro.get_norm();
        ESP_LOGI(FNAME, "gyro norm: %f, gcalm %d acalm %d", gnorm, gyroSensor->isResting(), accSensor->isResting());
    } while ((gnorm > Gyroscope::GYRO_THRESHOLD || !gyroSensor->isResting()) && !abort);

    ESP_LOGI(FNAME, "gyro reading: (%f/%f/%f): %f < %f", gyro.x, gyro.y, gyro.z, gnorm, GyroMPU6050::GYRO_THRESHOLD);

    p->clear();
    p->menuPrintLn("IMU Glider Reference", 2, 18);
    nlidx = next_step;

    float angle;
    float ground_angle;
    int ret = 0;
    bool once = true;
    while (once && !abort)
    {
        uint32_t start_time;
        uint32_t stop_time;
        vector_f gyro_integral;
        bool button = false;
        once = false;

        AUDIO->startSound(AUDIO_TADDA_SHORT | PRIO_SND_MASK, false, 100);

        for (int i=0; i<3; i++) {

            if (i == 0) {
                // first wing down
                p->menuPrintLn("Move first wing down    ", next_step);
                // draw a picture of the expected movement to support the user
                drawGliderPic(1);
            }
            else if (i == 1) {
                // second wing down
                p->menuClearLn(next_step);
                Lcd.setColor(COLOR_RED);
                p->menuPrintLn("Move other wing down    ", next_step);
                drawGliderPic(-1);
            }
            else if (i == 2) {
                // wings level
                p->menuClearLn(next_step);
                Lcd.setColor(COLOR_RED);
                p->menuPrintLn("Hold wings level      ", next_step);
                drawGliderPic(0);
            }
            Lcd.setColor(COLOR_WHITE);
            nlidx = next_step + 3;
            p->menuClearLn(nlidx);
            p->menuPrintLn("Start with button press.", nlidx);
            p->menuClearLn(nlidx+1);
            while (!Rotary->readSwitch(700)) ;
            p->menuClearLn(nlidx);
            p->menuPrintLn("Wait for the Chimes,", nlidx++);
            p->menuPrintLn("after movement finished.", nlidx++);

            // wait for the first wing movement
            start_time = Clock::getMillis(); // save the time when the movement starts, to calculate the gyro integral later
            gyroSensor->resetRest();
            accSensor->resetRest();
            
            // wait until movement stops, save the gyro average and integral
            button = false;
            while ( (!gyroSensor->isResting() || !accSensor->isResting()) && !button) {
                // make a noise if the movement is detected, to support the user in the procedure
                if (i < 2) AUDIO->startSound(AUDIO_KNOCK | PRIO_SND_MASK, false, 100);
                ESP_LOGI(FNAME, "Wait for standstill, gcalm %d acalm %d", gyroSensor->isResting(), accSensor->isResting());
                button = Rotary->readSwitch(700);
            }
            // wing movement stopped, save the gyro integral
            stop_time = Clock::getMillis();
            gyro_integral = gyroSensor->getIntegral(stop_time - start_time);
            // compensate bias to get actual movement integral
            gyro_integral -= gyroSensor->getBias() * (float)((stop_time - start_time) / 100.f); // 10 Hz
            // sample the accel for the bob vector
            ret = imuSensor->getAccelSamplesAndCalib(gyro_integral, angle, ground_angle);
            if (i<2 || ret == 4) AUDIO->startSound(AUDIO_TADDA_SHORT | PRIO_SND_MASK, false, 100);
        }
    }

    // set lever arm again
    imuSensor->setLeverArm(imu_leverarm.get());

    if (ret < 4 || abort) {
        p->clear();
        p->menuPrintLn("... aborted ...", 2);
        nlidx = 4;
        if ( gnorm > Gyroscope::GYRO_THRESHOLD ) {
            p->menuPrintLn("IMU bias too high,", nlidx++);
            p->menuPrintLn("try a restart.", nlidx++);
        } else {
            p->menuPrintLn("The movement covered", nlidx++);
            p->menuPrintLn("too small an angle.", nlidx++);
        }
        imuSensor->setRefRot(backup);
        p->menuPrintLn("press button to return", 8, 1);
        while (!Rotary->readSwitch(100))
            ;
        return;
    }

    p->clear();
    p->menuPrintLn("Success !", 2, 20);
    Lcd.printText(1, 150, "Wing Angle: %.1f°", rad2deg(angle));
    Lcd.printText(1, 175, "Ground Angle: %.1f°", rad2deg(ground_angle));
    p->menuPrintLn("press button to return", 10, 1);
    while (!Rotary->readSwitch(100))
        ;
}


static void factoryAccCalibration(SetupMenuSelect* p, bool check_only=false) {
    Lcd.setFont(Font::Sans20);
    p->clear();
    p->menuPrintLn("Factory Acc. Calibration", 1, 18);
    constexpr int16_t next_step = 3;
    int16_t nlidx = next_step;
    p->menuPrintLn("Choose 6 unique orientations.", nlidx++);
    nlidx++;
    p->menuPrintLn("Wait for MPU warmup", nlidx);
    bool abort = false;
    int n_stable = 0;
    while( n_stable < 25 ){  // 5 seconds locked MPU temp
    	if( imuSensor->getTempStatus() == temp_status_t::MPU_T_LOCKED ){
    		ESP_LOGI(FNAME, "Locked");
    		n_stable++;
    	}
        if( Rotary->readSwitch(200) ) {
        	abort = true;
        	break;  // exit by press
        }
    }
    if( ! abort ){
    	p->menuClearLn(nlidx);
    	p->menuPrintLn("MPU Temperature locked", nlidx++);
    	p->menuPrintLn("Start with button.", nlidx);
    	while (!Rotary->readSwitch(200)) ;
    	p->menuClearLn(nlidx);
    	p->menuPrintLn("Wait for the Chimes, ", nlidx++);
    	p->menuPrintLn("to go on.", nlidx++);
    	p->menuPrintLn("Abort with button.", nlidx++);
    	nlidx++;
    }
    // the whole calibration is done in the device frame reference, alias default glider frame
    // reset lever arm
    imuSensor->setLeverArm(0.f);
    // ensure no reference rotation set, no GAA
    imuSensor->applyImuReference(0, MpuImu::getDefaultImuReference(false));
    // need to reset the acc bias, because this is the only way we can really measure it
    if ( ! check_only ) { accSensor->resetBias(); }

    int pos = 0;

    vector_f samples[6];
    while (pos < 6 && !abort)
    {
        // wait until calm
        do {
            abort = Rotary->readSwitch(500);
            ESP_LOGI(FNAME, "Rest gcalm %d acalm %d", gyroSensor->isResting(), accSensor->isResting());
        } while ((!accSensor->isResting() || !gyroSensor->isResting()) && !abort);

        char buf[64];
        snprintf(buf, sizeof(buf), "Position %d/6", pos+1);
        p->menuPrintLn(buf, nlidx);

        // rest condition ensures 2 seconds calm history
        if ( ! abort ) {
            // read the acc average
            samples[pos] = accSensor->getAVG(2000);
            if (pos < 5) { AUDIO->startSound(AUDIO_TADDA_SHORT | PRIO_SND_MASK, false, 100); }
            pos++;
        }
        gyroSensor->resetRest();
        accSensor->resetRest();
    }

    // rough quality check on samples
    // the sum should be close to zero, otherwise the device was not really moved around all axes
    vector_f sum;
    for ( int i=0; i < 6; i++ ) {
        sum += samples[i];
        ESP_LOGI(FNAME, "Sample %d: %f,%f,%f", i, samples[i].x, samples[i].y, samples[i].z);
    }
    ESP_LOGI(FNAME, "Sample sum: %f,%f,%f, norm: %f", sum.x, sum.y, sum.z, sum.get_norm());

    if (pos < 6 || sum.get_norm() > 0.8f || abort) {
        p->clear();
        p->menuPrintLn("... aborted ...", 2);
        nlidx = 4;
        if ( ! abort && pos == 6 ) {
            p->menuPrintLn("Too simillar samples", nlidx++);
        }
        imuSensor->restoreAccelOffset();
    }
    else {
        // calculate bias from samples and push to sensor
        float res0, res;
        vector_f bias = imuSensor->extractAccBias(samples, 6, &res0, &res);
        if ( check_only ) {
            ESP_LOGI(FNAME, "Acc bias check: %f/%f/%f", bias.x, bias.y, bias.z);
        }
        else {
            accSensor->pushBias(bias); // map back to sensor frame and set, also saves to nvs
            // calculate the factory reference calibration from the samples, and save to nvs
            // to be used as default reference on reset
            for (int i = 0; i < 6; i++) {
               samples[i] = samples[i] - bias; // correct samples with the extracted bias
            }
            imuSensor->calculateFactoryReference(samples, 6);
            // and apply the new factory reference, so that the user can directly see the effect of the calibration
            imuSensor->applyImuReference(0, MpuImu::getDefaultImuReference());
            // quality of the result, same figures as in the factory test log
            // RMS of the |g| mismatch over the 6 positions, before and after bias correction
            const float rms0 = Units::g_to_ms2(std::sqrt(res0 / 6.f));
            const float rms = Units::g_to_ms2(std::sqrt(res / 6.f));
            const float ref_deg = rad2deg(2.f * std::acos(std::min(1.f, std::fabs(imu_facref.get()._w)))); // shortest rotation
            const float bias_ms2 = Units::g_to_ms2(bias.get_norm());
            char buf[128];
            snprintf(buf, sizeof(buf), "RMS Before: %.3f m/s²\nBias: %.3f m/s²\nRMS After: %.3f m/s²\nChipRef.: %.2f°",
                     rms0, bias_ms2, rms, ref_deg);
            imu_menu_help = buf;
            SetupMenu *menu = p->getParent();
            menu->setHelp(imu_menu_help.c_str());
            // factory test log (only active in factory mode)
            ft::check(ft::ACC_RES, fast_iroundf(rms * 1000.f));
            ft::check(ft::ACC_BIAS, fast_iroundf(bias_ms2 * 1000.f));
            ft::check(ft::ACC_REF, fast_iroundf(ref_deg * 100.f));
            ft::commit();
        }
        AUDIO->startSound(AUDIO_TADDA_LONG | PRIO_SND_MASK, false, 100);
        p->clear();
        p->menuPrintLn("Success !", 2, 20);
    }

    // restore IMU setup
    imuSensor->setLeverArm(imu_leverarm.get());

    p->menuPrintLn("press button to return", 8, 1);
    while (!Rotary->readSwitch(100)) ;
}

int imu_calib(SetupMenuSelect* p) {
    ESP_LOGI(FNAME, "Collect AHRS data (%d)", p->getValue());
    int sel = p->getValue();
    switch (sel) {
        case 0:
            break;  // cancel
        case 1:
            // do the calibration procedure
            doImuCalibration(p);
            break;
        case 2:
            // reset to default
            imuSensor->resetImuReference();
            break;
        case 3:
            // factory acc calib
            factoryAccCalibration(p);
            break;
        case 6:
            factoryAccCalibration(p, true);
            break;
        case 4:
            // set Gyro bias to zero
            imuSensor->zeroGyroBias();
            break;
        case 5:
            // set Acc bias to zero
            imuSensor->zeroAccBias();
            break;
        default:
            break;
    }
    p->setSelect(0);
    return 0;
}

static int imu_status_action(SetupMenuDisplay *p, int mode) {
    ESP_LOGI(FNAME, "display() %d", go_on);
    p->clear();
    // we show the status if Accelerator, Gyro, Heating
    char buf[64];
    while (true) {
        int idx = 0;
        p->menuPrintLn("Accelerometer:", idx++);
        if (Rotary->readSwitch(200)) { // fixme this supresses eg a Flarm alarm
            // exit by press;
            break;
        }
        if (imuSensor->hasHeatCtlr()) {
            const char* tstat;
            switch (accSensor->getTempStatus()) {
            case temp_status_t::MPU_T_LOCKED:
                tstat = "Locked";
                break;
            case temp_status_t::MPU_T_LOW:
                tstat = "Low";
                break;
            case temp_status_t::MPU_T_HIGH:
                tstat = "High";
                break;
            case temp_status_t::MPU_T_UNKNOWN:
            default:
                tstat = "Unknown";
                break;
            }
            snprintf(buf, sizeof(buf), "  Heating %.1f° %s    ", imuSensor->getTemperature(), tstat);
        } else {
            snprintf(buf, sizeof(buf), "No Heating");
        }
        p->menuPrintLn(buf, idx++);
        const char* rest = accSensor->isResting() ? "Rest" : "Move";
        const vector_f* tmp = &accSensor->getRef();
        snprintf(buf, sizeof(buf), "  %s (%.2f/%.2f/%.2f)  ", rest, tmp->x, tmp->y, tmp->z);
        p->menuPrintLn(buf, idx++);
        tmp = &gyroSensor->getBias();
        snprintf(buf, sizeof(buf), "Gyro: b(%.2f/%.2f/%.2f)  ", rad2deg(tmp->x), rad2deg(tmp->y), rad2deg(tmp->z));
        p->menuPrintLn(buf, idx++);
        rest = gyroSensor->isResting() ? "Rest" : "Move";
        tmp = &gyroSensor->getRef();
        snprintf(buf, sizeof(buf), "  %s (%.2f/%.2f/%.2f)  ", rest, rad2deg(tmp->x), rad2deg(tmp->y), rad2deg(tmp->z));
        p->menuPrintLn(buf, idx++);
        p->menuPrintLn("AHRS:", idx++);
        snprintf(buf, sizeof(buf), "  Pitch %.1f° Roll: %.1f°   ", ahrsSensor->getPitchDeg(), ahrsSensor->getRollDeg());
        p->menuPrintLn(buf, idx++);
        vector_f down = ahrsSensor->getBody2Nav().rotateInv({0,0,1});
        snprintf(buf, sizeof(buf), "  Down: (%.2f/%.2f/%.2f)  ", down.x, down.y, down.z);
        p->menuPrintLn(buf, idx++);
        float ang = 0.f;
        if ( gpsSensor ) {
            ang = rad2deg(gpsSensor->getOmega());
        }
        snprintf(buf, sizeof(buf), "  Omega %.2f/%.2f  ", ahrsSensor->getCircleOmegaENUDeg(), ang);
        p->menuPrintLn(buf, idx++);
    }
    p->exit();
    return 0;
}

void screens_menu_create_extreme_records(SetupMenu *top) {
	SetupMenuValFloat *gmpos = new SetupMenuValFloat("Peak Positive G", "", nullptr, &gload_pos_max, RST_NONE, false);
    gmpos->setPrecision(1);
	gmpos->lock();
	top->addEntry(gmpos);

	SetupMenuValFloat *gmneg = new SetupMenuValFloat("Peak Negative G", "", nullptr, &gload_neg_max, RST_NONE, false);
    gmneg->setPrecision(1);
	gmneg->lock();
	top->addEntry(gmneg);

	SetupMenuValFloat *maxias = new SetupMenuValFloat("Peak Airspeed", "", nullptr, &airspeed_max, RST_NONE, false);
	maxias->setPrecision(1);
    maxias->lock();
	top->addEntry(maxias);

	SetupMenuSelect *gloadres = new SetupMenuSelect("Reset Peak-Hold", RST_NONE, gload_reset);
	gloadres->addEntry("Cancel");
	gloadres->addEntry("Reset");
	top->addEntry(gloadres);
}

void screens_menu_create_gload(SetupMenu *top) {
    const bool acro = AcroEnvelope::locked();
    if ( ! acro ) {
        SetupMenuSelect *glmod = new SetupMenuSelect("Screen Mode", RST_NONE, set_parent_parent_dirty, &screen_gmeter);
        glmod->setHelp("Switch off G-Force screen, switch it 'On', or choose it as 'Primary' screen");
        glmod->addEntry(ENABLE_MODE[0].data());
        glmod->addEntry(ENABLE_MODE[1].data());
        glmod->addEntry(ENABLE_MODE[3].data(), 3);
        top->addEntry(glmod);
    }
    else {
        SetupMenuValFloat *va = new SetupMenuValFloat("Maneuvering Speed", "", nullptr, &v_a, RST_NONE, false);
        va->setHelp("The aerobatic envelope's VA, set with its token by a restore file");
        va->lock();
        top->addEntry(va);
    }

	SetupMenuValFloat *glpos = new SetupMenuValFloat("Red positive Limit", "", nullptr, &gload_pos_limit, RST_NONE, false);
	top->addEntry(glpos);
	glpos->setPrecision(1);
	if ( acro ) {
		glpos->lock();
	}
	glpos->setHelp(
			"Positive g load factor limit the aircraft is able to handle below maneuvering speed, see manual");

	SetupMenuValFloat *glposl = new SetupMenuValFloat("Yellow pos. Limit", "", nullptr, &gload_pos_limit_low, RST_NONE, false);
	top->addEntry(glposl);
	glposl->setPrecision(1);
	if ( acro ) {
		glposl->lock();
	}
	glposl->setHelp(
			"Positive g load factor limit the aircraft is able to handle above maneuvering speed, see manual");

	SetupMenuValFloat *glneg = new SetupMenuValFloat("Red negative Limit", "", nullptr, &gload_neg_limit, RST_NONE, false);
	top->addEntry(glneg);
	glneg->setPrecision(1);
	if ( acro ) {
		glneg->lock();
	}
	glneg->setHelp(
			"Negative g load factor limit the aircraft is able to handle below maneuvering speed, see manual");

	SetupMenuValFloat *glnegl = new SetupMenuValFloat("Yellow neg. Limit", "", nullptr, &gload_neg_limit_low, RST_NONE, false);
	top->addEntry(glnegl);
	glnegl->setPrecision(1);
	if ( acro ) {
		glnegl->lock();
	}
	glnegl->setHelp(
			"Negative g load factor limit the aircraft is able to handle above maneuvering speed, see manual");

	SetupMenu *extreme = new SetupMenu("Extreme Recordings", screens_menu_create_extreme_records);
	top->addEntry(extreme);
}

void system_menu_create_hardware_ahrs_parameter(SetupMenu *top) {
    SetupMenuValFloat* lever_arm = new SetupMenuValFloat("CG Lever Arm", "m", nullptr, &imu_leverarm, RST_NONE, false);
    lever_arm->setHelp(
        "Distance from XCVario back to the CG of the glider. Used to compensate accelerometer readings.");
    top->addEntry(lever_arm);

    SetupMenuSelect *ahrsdef = new SetupMenuSelect("Reset to Defaults", RST_NONE, set_ahrs_defaults);
	top->addEntry(ahrsdef);
	ahrsdef->setHelp(
			"Set optimum default values for all AHRS Parameters as determined to the best practice");
	ahrsdef->addEntry("Cancel");
	ahrsdef->addEntry("Set Defaults");
}

void system_menu_create_hardware_imu(SetupMenu *top) {

#ifdef DEBUG_AND_TEST
    SetupMenuSelect* imu_calib_collect = new SetupMenuSelect("IMU Reference", RST_NONE, imu_calib);
    imu_calib_collect->setHelp("Calibrate IMU to glider reference. Run the procedure by selecting Start.");
    imu_calib_collect->addEntry("Cancel", 0);
    if (!airborne.get()) {
        imu_calib_collect->addEntry("Start Calib.", 1);
    }
    imu_calib_collect->addEntry("Reset", 2);
    top->addEntry(imu_calib_collect);
#endif

    if ( ! airborne.get() ) {
        // an installation value: on the ground only, in flight the mounting estimate takes over
        SetupMenuValFloat* gaa = new SetupMenuValFloat("Ground Angle", "°", nullptr, &glider_ground_aa, RST_NONE, false);
        gaa->setHelp("Angle of attack of the glider resting on the ground, the angle from its ground attitude "
            "to the flight attitude. Sets the pitch of the horizon.");
        top->addEntry(gaa);
    }

    if ( mountEstimator ) {
        const MountAPI::Estimate e = mountEstimator->estimate();
        char buf[160];
        snprintf(buf, sizeof(buf), "Learned in flight, applied at landing:\n"
            "Roll %+.1f° +/-%.1f° %s\nPitch %+.1f° +/-%.1f° %s",
            rad2deg(e.roll), rad2deg(e.roll_sigma), e.roll_ready ? "ok" : "",
            rad2deg(e.pitch), rad2deg(e.pitch_sigma), e.pitch_ready ? "ok" : "");
        mount_help = buf;
        SetupMenuSelect* mount = new SetupMenuSelect("Auto Mount", RST_NONE, mount_action);
        mount->setHelp(mount_help.c_str());
        mount->addEntry("Cancel", 0);
        mount->addEntry("Reset", 1);
        top->addEntry(mount);
    }

    SetupMenuSelect* gyro_reset = new SetupMenuSelect("Gyro Zero", RST_NONE, imu_calib);
    gyro_reset->setHelp("Reset gyro bias to zero");
    gyro_reset->addEntry("Cancel", 0);
    gyro_reset->addEntry("Gyro Reset", 4);
    top->addEntry(gyro_reset);

    SetupMenuDisplay* imus = new SetupMenuDisplay("Imu Status", imu_status_action);
    top->addEntry(imus);

    if ( imuSensor->hasHeatCtlr() ) {
        SetupMenuValFloat* tcontrol = new SetupMenuValFloat("Temp Control", "°C", nullptr, &mpu_temperature, RST_NONE, false);
        tcontrol->setPrecision(0);
        tcontrol->setHelp("Target temperature of AHRS sensor temp-controler");
        top->addEntry(tcontrol);
   }

    // the optional AHRS NMEA sentences moved to the Navi device menu (SubMenuDevices.cpp)

#ifdef DEBUG_AND_TEST
    SetupMenu *ahrspa = new SetupMenu("Parameters", system_menu_create_hardware_ahrs_parameter);
    ahrspa->setHelp("AHRS constants such as gyro trust and filtering");
    top->addEntry(ahrspa);
#endif
}


void free_imu_menu()
{
    imu_menu_help.clear();
    imu_menu_help.shrink_to_fit();
    mount_help.clear();
    mount_help.shrink_to_fit();
}
