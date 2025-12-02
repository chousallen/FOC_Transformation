#include "fxp_trig.h"

#include <math.h>
#include <stdint.h>

#define LUT_SIZE_FXP 65536
#define LUT_STEP_FXP (3.14159265358979323846 / 2.0) / (double)LUT_SIZE_FXP

// Fixed point Q16.16 constants
static const fxp16_16_t two_pi_fxp =
    (fxp16_16_t)(65536.0 * 2.0 * 3.14159265358979323846);  // Q16.16
static const fxp16_16_t pi_fxp =
    (fxp16_16_t)(65536.0 * 3.14159265358979323846);  // Q16.16
static const fxp16_16_t half_pi_fxp =
    (fxp16_16_t)(65536.0 * 1.57079632679489661923);  // Q16.16

// Fixed point Q16.16 lookup table for sin(x) x in [0, PI/2)
static fxp16_16_t g_sin_lut_fxp[LUT_SIZE_FXP];

/**
 * @brief Initialize fixed-point sin lookup table
 * 
 * Must be called once before using FastSin_FXP().
 * User is responsible for calling this only once.
 */
void InitTrigLUT_FXP(void) {
  for (int i = 0; i < LUT_SIZE_FXP; i++) {
    double angle = (double)i * LUT_STEP_FXP;
    double sin_val = sin(angle);
    g_sin_lut_fxp[i] = (fxp16_16_t)(sin_val * 65536.0);  // Q16.16 format
  }
}

/**
 * @brief Fast fixed-point sin lookup using 16-bit quantization
 * 
 * @param angle Angle in radians within [0, 2PI) in Q16.16 format
 * @return sin(angle) in Q16.16 format
 */
fxp16_16_t FastSin_FXP(fxp16_16_t angle) {
  // Use symmetry: sin(x + PI) = -sin(x)
  int negate = 0;
  if (angle > pi_fxp) {
    angle = angle - pi_fxp;
    negate = 1;
  }

  // Use symmetry: sin(PI - x) = sin(x) to reduce to [0, PI/2)
  if (angle > half_pi_fxp) {
    angle = pi_fxp - angle;
  }

  // Use 64-bit arithmetic to prevent overflow
  int index = (int)(((int64_t)angle * LUT_SIZE_FXP) / half_pi_fxp);

  // Clamp to valid range
  if (index >= LUT_SIZE_FXP) {
    index = LUT_SIZE_FXP - 1;
  }

  fxp16_16_t result = g_sin_lut_fxp[index];
  return negate ? -result : result;
}

/**
 * @brief Fast fixed-point cos lookup using 16-bit quantization
 * 
 * Uses the identity: cos(x) = sin(x + PI/2)
 * 
 * @param angle Angle in radians within [0, 2PI) in Q16.16 format
 * @return cos(angle) in Q16.16 format
 */
fxp16_16_t FastCos_FXP(fxp16_16_t angle) {
  // cos(x) = sin(x + PI/2)
  fxp16_16_t shifted_angle = angle + half_pi_fxp;
  
  // Keep angle within [0, 2PI)
  if (shifted_angle >= two_pi_fxp) {
    shifted_angle -= two_pi_fxp;
  }
  
  return FastSin_FXP(shifted_angle);
}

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
 
