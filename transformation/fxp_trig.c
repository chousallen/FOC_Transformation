#include "fxp_trig.h"

#include <math.h>
#include <stdint.h>

/**
 * @brief Convert float to Q16.16 fixed-point
 */
fxp16_16_t float_to_fxp(double f) {
  return (fxp16_16_t)(f * 65536.0);
}

/**
 * @brief Convert Q16.16 fixed-point to double
 */
double fxp_to_float(fxp16_16_t fxp) {
  return (double)fxp / 65536.0;
}

/**
 * @brief Multiply two Q16.16 fixed-point numbers
 * 
 * Q16.16 * Q16.16 = Q32.32, so shift right by 16 to get Q16.16
 * 
 * @param a First Q16.16 number
 * @param b Second Q16.16 number
 * @return Product in Q16.16 format
 */
// fxp16_16_t fxp_mul(fxp16_16_t a, fxp16_16_t b) {
//   int64_t result = ((int64_t)a * (int64_t)b) >> 16;
//   return (fxp16_16_t)result;
// }
 
