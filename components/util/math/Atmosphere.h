#pragma once

#include "Units.h"

/*
 * Methods for Athmosphere Model used in Aviation
 *
 *
 */

namespace Atmosphere {

// TAS / IAS at the static pressure and the temperature
float tasPerIas(pascal_t sp, kelvin_t temp);
mps_t TasFromDp(pascal_t q, kelvin_t temp);

}; // namespace Atmosphere
