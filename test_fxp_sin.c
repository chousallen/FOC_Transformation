/**
 * @file test_fxp_sin.c
 * @brief Test accuracy of Q16.16 fixed-point sin implementation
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
