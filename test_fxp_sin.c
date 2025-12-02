/**
 * @file test_fxp_sin.c
 * @brief Test accuracy of Q16.16 fixed-point sin implementation
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef int32_t fxp16_16_t;
#define LUT_SIZE_FXP 65536
#define LUT_STEP_FXP (3.14159265358979323846 / 2.0) / (double)LUT_SIZE_FXP

// Fixed point Q16.16 lookup table for sin(x) x in [0, PI/2)
static fxp16_16_t g_sin_lut_fxp[LUT_SIZE_FXP];

/**
 * @brief Initialize fixed-point sin lookup table
 * 
 * Must be called once before using FastSin_FXP().
 * User is responsible for calling this only once.
 */
static void InitTrigLUT_FXP(void) {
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
static fxp16_16_t FastSin_FXP(fxp16_16_t angle) {
  static const fxp16_16_t pi_fxp =
      (fxp16_16_t)(65536.0 * 3.14159265358979323846);  // Q16.16
  static const fxp16_16_t half_pi_fxp =
      (fxp16_16_t)(65536.0 * 1.57079632679489661923);  // Q16.16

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
 * @brief Convert float to Q16.16 fixed-point
 */
static fxp16_16_t float_to_fxp(double f) {
  return (fxp16_16_t)(f * 65536.0);
}

/**
 * @brief Convert Q16.16 fixed-point to double
 */
static double fxp_to_float(fxp16_16_t fxp) {
  return (double)fxp / 65536.0;
}

int main(void) {
  // Initialize lookup table
  InitTrigLUT_FXP();

  printf("=== Q16.16 Fixed-Point Sin Accuracy Test ===\n\n");

  // Full range sweep with 1000000 points
  int num_points = 1000000;
  printf("Testing %d points in range [0, 2*PI)\n\n", num_points);

  double max_abs_error = 0.0;
  double total_abs_error = 0.0;

  for (int i = 0; i < num_points; i++) {
    double angle = (2.0 * M_PI * i) / num_points;
    double expected = sin(angle);

    fxp16_16_t angle_fxp = float_to_fxp(angle);
    fxp16_16_t result_fxp = FastSin_FXP(angle_fxp);
    double result = fxp_to_float(result_fxp);

    double error = fabs(expected - result);
    if (error > max_abs_error) {
      max_abs_error = error;
    }
    total_abs_error += error;
  }

  printf("Max absolute error: %.2e\n", max_abs_error);
  printf("Avg absolute error: %.2e\n", total_abs_error / num_points);

  return 0;
}
