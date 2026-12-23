
#include "SubMenuCompassWind.h"

#include "setup/primitive/SetupMenu.h"
#include "setup/primitive/SetupMenuSelect.h"
#include "setup/primitive/SetupMenuValFloat.h"
#include "setup/primitive/SetupMenuDisplay.h"
#include "Capability.h"
#include "SetupNG.h"
#include "wind/WindCalcTask.h"
#include "wind/WindAPI.h"
#include "wind/CircleWind.h"
#include "driver/gpio/ESPRotary.h"
#include "AdaptUGC.h"
#include "Lcd.h"
#include "logdefnone.h"

#include <cstdlib>


// static float tesla=0;
// static bool showSensorRawData(SetupMenuSelect *p)
// {
// 	const vector_f &raw = *magSensor->getHeadPtr();
// 	ESP_LOGI( FNAME, "showSensorRawData() %.2f %.2f %.2f", raw.x, raw.y, raw.z );
// 	char buf[100];
// 	Lcd.setColor(COLOR_WHITE);
// 	sprintf(buf, "X = %.2f  ", raw.x);
// 	p->menuPrintLn(buf, 3);
// 	sprintf(buf, "Y = %.2f  ", raw.y);
// 	p->menuPrintLn(buf, 4);
// 	sprintf(buf, "Z = %.2f  ", raw.z);
// 	p->menuPrintLn(buf, 5);
// 	float t = raw.get_norm()/150.0;
// 	if( abs(t-tesla) > 5 )
// 		tesla += (t-tesla)*0.2;
// 	else if ( abs(t-tesla) > 1 )
// 		tesla += (t-tesla)*0.07;
// 	else
// 		tesla += (t-tesla)*0.01;
// 	sprintf(buf, "Mag. field H = %.1f uT  ", tesla );
// 	p->menuPrintLn(buf, 6);
// 	return true;
// }

static inline int16_t absmax_sign(int16_t a, int16_t b)
{
    int16_t m = (abs(a) > abs(b)) ? abs(a) : abs(b);
    return (a < 0) ? -m : m;
}


/** Method for receiving intermediate calibration results. */
// static void calibrationReport(const CompassCalibrationData &data, bool print)
// {
// 	// X
// 	if( data.bits.xmax_green && data.bits.xmin_green ) {
// 		Lcd.setColor(COLOR_GREEN);
// 	} else {
// 		Lcd.setColor(COLOR_WHITE);
// 	}
// 	Lcd.printText(1, 60, "X-Scale=%3.1f  ", data.scale.x * 100);
// 	Lcd.printText(160, 60, "(%.1f)  ", data.sample.x * 100.f/32768.f);
// 	Lcd.printText(1, 135, "X-Bias=%3.1f  ", data.bias.x * 100.f/32768.f);

// 	// Y
// 	if( data.bits.ymax_green && data.bits.ymin_green ) {
// 		Lcd.setColor(COLOR_GREEN);
// 	} else {
// 		Lcd.setColor(COLOR_WHITE);
// 	}
// 	Lcd.printText(1, 85, "Y-Scale=%3.1f  ", data.scale.y * 100);
// 	Lcd.printText(160, 85, "(%.1f)  ", data.sample.y * 100.f/32768.f);
// 	Lcd.printText(1, 160, "Y-Bias=%3.1f  ", data.bias.y * 100.f/32768.f);

// 	// Z
// 	if( data.bits.zmax_green && data.bits.zmin_green ) {
// 		Lcd.setColor(COLOR_GREEN);
// 	} else {
// 		Lcd.setColor(COLOR_WHITE);
// 	}
// 	Lcd.printText(1, 110, "Z-Scale=%3.1f  ", data.scale.z * 100);
// 	Lcd.printText(160, 110, "(%.1f)  ", data.sample.z * 100.f/32768.f);
// 	Lcd.printText(1, 185, "Z-Bias=%3.1f  ", data.bias.z * 100.f/32768.f);

// 	if( !print ){
// 		const int16_t X = 180;
// 		const int16_t Y = 155;
// 		vector_i16 peak;

// 		peak.x = int16_t(data.sample.x*114.f/32768);
// 		peak.y = int16_t(data.sample.y*160.f/32768);
// 		peak.z = int16_t(data.sample.z*160.f/32768);

// 		// remove old circles
// 		static vector_i16 old = { 0,0,0 };
// 		Lcd.setColor(COLOR_BLACK);
// 		Lcd.drawCircle(X+old.x, Y-old.x, 2);
// 		Lcd.drawCircle(X+old.y, Y, 2);
// 		Lcd.drawCircle(X, Y+old.z, 2);

// 		// draw lines 3 pixel longer than max(old, new) to overdraw old circles
// 		vector_i16 axes;
// 		axes.x = absmax_sign(peak.x, old.x);
// 		axes.y = absmax_sign(peak.y, old.y);
// 		axes.z = absmax_sign(peak.z, old.z);

// 		// draw mag X alias the glider nose
// 		Lcd.setColor(COLOR_RED);
// 		if ( peak.x > 0 && data.bits.xmax_green) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		else if ( peak.x < 0 && data.bits.xmin_green) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		Lcd.drawLine( X, Y, X+axes.x+3, Y-axes.x-3);    // 45 degree

// 		// draw mag Y alias right wing
// 		Lcd.setColor(COLOR_RED);
// 		if ( peak.y > 0 && data.bits.ymax_green ) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		else if ( peak.y < 0 && data.bits.ymin_green ) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		Lcd.drawLine( X, Y, X+axes.y+3, Y );

// 		// draw mag Z alias down
// 		Lcd.setColor(COLOR_RED);
// 		if( peak.z > 0 && data.bits.zmax_green ) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		else if ( peak.z < 0 && data.bits.zmin_green ) {
// 			Lcd.setColor(COLOR_GREEN);
// 		}
// 		Lcd.drawLine( X, Y, X, Y+axes.z+3);

// 		Lcd.setColor(COLOR_WHITE);
// 		Lcd.drawCircle(X+peak.x, Y-peak.x, 2);
// 		Lcd.drawCircle(X+peak.y, Y, 2);
// 		Lcd.drawCircle(X, Y+peak.z, 2);
// 		old = peak;
// 	}
// }

// static int compassSensorCalibrateAction(SetupMenuSelect *p) {
// 	ESP_LOGI(FNAME,"compassSensorCalibrateAction()");
// 	if( p->getSelect() == 0 ) {
// 		// Cancel is requested
// 		return 0;
// 	}

// 	p->clear();
// 	switch(p->getSelect()) {
// 	case 1: // Start
// 		Lcd.setFont(Font::Sans20);
// 		Lcd.drawText(1, 30, "Calibration started");
// 		Lcd.drawText(1, 220, "Now rotate sensor until");
// 		Lcd.drawText(1, 245, "all numbers are green");
// 		Lcd.drawText(1, 270, "Press button to abort");
// 		magSensor->calibrate( calibrationReport, false);
// 		Lcd.drawText(1, 30, "Calibration finished !");
// 		vTaskDelay(pdMS_TO_TICKS(3000));
// 		p->clear();
// 		magSensor->calibrate( calibrationReport, true );
// 		Lcd.setColor(COLOR_WHITE);
// 		Lcd.drawText(1, 270, "Press button to finish");
// 		while( ! Rotary->readSwitch(100) ) ;
// 		break;
// 	case 2: // Show
// 		magSensor->calibrate( calibrationReport, true );
// 		Lcd.setColor(COLOR_WHITE);
// 		Lcd.drawText(1, 270, "Press button to continue");
// 		while( ! Rotary->readSwitch(100) ) ;
// 		break;
// 	case 3: // Show Raw Data
// 		while( ! Rotary->readSwitch(100) ) {
// 			showSensorRawData(p);
// 		}
// 		break;
// 	default:
// 		ESP_LOGI(FNAME,"Unknown compass sensor calibration action: %d", p->getSelect());
// 	}
// 	p->setSelect(0);
// 	return 0;
// }

int windResourcesAction(SetupMenuSelect *p) {
    ESP_LOGI(FNAME, "Enable/Disable Wind");
    WindCalcTask::createWindResources();
    return 0;
}

// static void options_menu_create_compasswind_compass_dev(SetupMenu *top) {
// 	const char *skydirs[8] = { "0°", "45°", "90°", "135°", "180°", "225°",
// 			"270°", "315°" };
// 	for (int i = 0; i < 8; i++) {
// 		SetupMenuSelect *sms = new SetupMenuSelect("Direction", RST_NONE, compassDeviationAction);
// 		sms->setHelp("Push button to start deviation action");
// 		sms->addEntry(skydirs[i]);
// 		top->addEntry(sms);
// 	}
// }

void create_menu_compass_dev(SetupMenu *top) {
	// SetupMenuSelect *compSensorCal = new SetupMenuSelect("MagSens Calib.", RST_NONE, compassSensorCalibrateAction);
	// compSensorCal->addEntry("Cancel");
	// compSensorCal->addEntry("Start");
	// compSensorCal->addEntry("Show");
	// compSensorCal->addEntry("Show Raw Data");
	// compSensorCal->setHelp("Calibrate Magnetic Sensor, mandatory for proper operation");
	// top->addEntry(compSensorCal);

	// Fixme replace by WMM
	SetupMenuValFloat *cd = new SetupMenuValFloat("Setup Declination", "°", nullptr, &compass_declination);
	cd->setHelp("Set compass declination in degrees");
	top->addEntry(cd);

	// SetupMenuSelect *devMenuA = new SetupMenuSelect("AutoDeviation", RST_NONE, nullptr, &compass_dev_auto);
	// devMenuA->setHelp("Automatic adaptive deviation and precise airspeed evaluation method using data from circling wind");
	// devMenuA->addEntry("Disable");
	// devMenuA->addEntry("Enable");
	// top->addEntry(devMenuA);

	// SetupMenu *devMenu = new SetupMenu("Setup Deviations", options_menu_create_compasswind_compass_dev);
	// devMenu->setHelp("Compass Deviations");
	// top->addEntry(devMenu);

	// Show comapss deviations
	// SetupMenuDisplay *smd = new SetupMenuDisplay("Show Deviations", display_deviations_action);
	// top->addEntry(smd);

	// SetupMenuSelect *sms = new SetupMenuSelect("Reset Deviations ", RST_NONE, compassResetDeviationAction);
	// sms->setHelp("Reset all deviation data to zero");
	// sms->addEntry("Cancel");
	// sms->addEntry("Reset");
	// top->addEntry(sms);

	SetupMenuSelect *nmeaHdm = new SetupMenuSelect("Magnetic Heading", RST_NONE, nullptr, &compass_nmea_hdm);
	nmeaHdm->mkEnable();
	nmeaHdm->setHelp("Enable/disable NMEA '$HCHDM' sentence generation for magnetic heading");
	top->addEntry(nmeaHdm);

	SetupMenuSelect *nmeaHdt = new SetupMenuSelect("True Heading", RST_NONE, nullptr, &compass_nmea_hdt);
	nmeaHdt->mkEnable();
	nmeaHdt->setHelp("Enable/disable NMEA '$HCHDT' sentence generation for true heading");
	top->addEntry(nmeaHdt);

	// Show compass settings
	// SetupMenuDisplay *scs = new SetupMenuDisplay("Show Settings", show_compass_setting);
	// top->addEntry(scs);
}

void options_menu_create_compasswind_circlingwind(SetupMenu *top) {
	SetupMenuValFloat *cirwd = new SetupMenuValFloat("Max Delta", "°", nullptr, &max_circle_wind_diff);
	top->addEntry(cirwd);
	cirwd->setHelp(
			"Maximum accepted value for heading error in circling wind calculation");

	SetupMenuValFloat *cirlp = new SetupMenuValFloat("Averager", "", nullptr, &circle_wind_lowpass);
	cirlp->setPrecision(0);
	top->addEntry(cirlp);
	cirlp->setHelp(
			"Number of circles used for circling wind averager. A value of 1 means no average");

	SetupMenuValFloat *cirwsd = new SetupMenuValFloat("Max Speed Delta", "km/h", nullptr, &max_circle_wind_delta_speed);
	top->addEntry(cirwsd);
	cirwsd->setPrecision(1);
	cirwsd->setHelp(
			"Maximum wind speed delta from last measurement accepted for circling wind calculation");

	SetupMenuValFloat *cirwdd = new SetupMenuValFloat("Max Dir Delta", "°", nullptr, &max_circle_wind_delta_deg);
	top->addEntry(cirwdd);
	cirwdd->setPrecision(1);
	cirwdd->setHelp(
			"Maximum wind direction delta from last measurement accepted for circling wind calculation");
}

#ifdef DEBUG_AND_TEST
// The internal wind estimation's own status lines, refreshed until a button press
static int wind_status_action(SetupMenuDisplay *p, int mode)
{
	p->clear();
	p->printTitle();
	char buf[32];
	const int last = MenuEntry::maxLines() - 1;
	do {
		int ln = 1;
		if ( windFilter ) {
			for ( int i = 0; ln < last && windFilter->statusLine(i, buf, sizeof(buf)); i++ ) {
				p->menuClearLn(ln);
				p->menuPrintLn(buf, ln++);
			}
		}
		else {
			p->menuClearLn(ln);
			p->menuPrintLn("Wind estimation off", ln++);
		}
		while ( ln < last ) {
			p->menuClearLn(ln++);
		}
	} while ( ! Rotary->readSwitch(1000) );
	p->exit();
	return 0;
}
#endif

void options_menu_create_wind(SetupMenu *top) {
	// Wind speed observation window
	SetupMenuSelect *windcal = new SetupMenuSelect("Source", RST_NONE, windResourcesAction, &wind_enable);
	windcal->addEntry("XCVario", WA_XCV);
    if ( XcvCaps::haveCap(XcvCaps::EXTWIND_CAP) ) {
        windcal->addEntry("External", WA_EXTERNAL);
    }
	windcal->setHelp("Chose the source for the wind calculation");
	top->addEntry(windcal);

    SetupMenuSelect *wref = new SetupMenuSelect("Reference", RST_NONE, nullptr, &wind_reference);
    wref->setHelp("Display wind relative to glider is default, choose north-up, if prefered");
    wref->addEntry("Heading-Up");
    wref->addEntry("North-Up");
    top->addEntry(wref);

#ifdef DEBUG_AND_TEST
	SetupMenuDisplay *wstat = new SetupMenuDisplay("Status", wind_status_action);
	wstat->setHelp("Live state of the wind estimation, a/b: the value and its uncertainty. Press to exit");
	top->addEntry(wstat);

	if ( circleWind ) {
		SetupMenu *cirWindM = new SetupMenu("Circling Wind", options_menu_create_compasswind_circlingwind);
		top->addEntry(cirWindM);
	}
#endif
}
