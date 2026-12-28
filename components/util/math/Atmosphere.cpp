#include "Atmosphere.h"

#include <cmath>


// With density of water from: http://www.csgnetwork.com/waterinformation.html
// @ 22.8 degree: 0.997585
// earth gravity: 9.0807 m/s^2
// and standard ICAO air density with 1.225 kg/m3 there is:
// V(m/s) = sqrt(2*( <mmH2O> * 0.997585 * 9.807 ) / 1.225)


float Atmosphere::tasPerIas(pascal_t sp, kelvin_t temp) {
    return std::sqrt((Units::rho0 * Units::R_air * temp) / sp);
}

// True Airspeed from dynamic pressure (incompressible, low Mach)
// q = 0.5 * rho * v²
mps_t Atmosphere::TasFromDp(pascal_t q, kelvin_t temp)
{
    float rho = Units::P0 / (Units::R_air * temp);
    return std::sqrt(2.0f * q / rho);
}


// TAS=IAS/sqrt( 288.15/(T+273.15) * (P/1013.25) )
// float Atmosphere::TAS2(float ias, float altitude, float temp) {
//     return (ias / std::sqrt(288.15f / (temp + 273.15f) * (calcPressureISA(altitude) / 1013.25f)));
// }
