/**
 * @file test_fxp_trig.c
 * @brief Test accuracy of Q16.16 fixed-point trigonometric functions
 */

#include "fxp_trig.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void) {
  // Initialize lookup table
  InitTrigLUT_FXP();

  printf("=== Q16.16 Fixed-Point Trig Accuracy Test ===\n\n");

  // Full range sweep with 100000 points
  int num_points = 100000;
  printf("Testing %d points in range [0, 2*PI)\n\n", num_points);

  double max_abs_error_sin = 0.0;
  double total_abs_error_sin = 0.0;
  double max_abs_error_cos = 0.0;
  double total_abs_error_cos = 0.0;

  for (int i = 0; i < num_points; i++) {
    double angle = (2.0 * M_PI * i) / num_points;
    fxp16_16_t angle_fxp = float_to_fxp(angle);

    // Test sin
    double expected_sin = sin(angle);
    fxp16_16_t result_sin_fxp = FastSin_FXP(angle_fxp);
    double result_sin = fxp_to_float(result_sin_fxp);
    double error_sin = fabs(expected_sin - result_sin);
    
    if (error_sin > max_abs_error_sin) {
      max_abs_error_sin = error_sin;
    }
    total_abs_error_sin += error_sin;

    // Test cos
    double expected_cos = cos(angle);
    fxp16_16_t result_cos_fxp = FastCos_FXP(angle_fxp);
    double result_cos = fxp_to_float(result_cos_fxp);
    double error_cos = fabs(expected_cos - result_cos);
    
    if (error_cos > max_abs_error_cos) {
      max_abs_error_cos = error_cos;
    }
    total_abs_error_cos += error_cos;
  }

  printf("Sin:\n");
  printf("  Max absolute error: %.2e\n", max_abs_error_sin);
  printf("  Avg absolute error: %.2e\n\n", total_abs_error_sin / num_points);

  printf("Cos:\n");
  printf("  Max absolute error: %.2e\n", max_abs_error_cos);
  printf("  Avg absolute error: %.2e\n", total_abs_error_cos / num_points);

  return 0;
}
