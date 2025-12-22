#ifndef FXP_TRIG_H
#define FXP_TRIG_H

#include <stdint.h>
#include <stdio.h>

// Fixed-point Q16.16 format typedef
typedef int32_t fxp16_16_t;

// Fixed point Q16.16 constants
extern const fxp16_16_t two_pi_fxp;  // Q16.16
extern const fxp16_16_t pi_fxp;  // Q16.16
extern const fxp16_16_t half_pi_fxp;  // Q16.16

/**
 * @brief Initialize fixed-point sin lookup table
 * 
 * Must be called once before using FastSin_FXP().
 * User is responsible for calling this only once.
 */
void InitTrigLUT_FXP(void);

/**
 * @brief Fast fixed-point sin lookup using 16-bit quantization
 * 
 * @param angle Angle in radians within [0, 2PI) in Q16.16 format
 * @return sin(angle) in Q16.16 format
 */
fxp16_16_t FastSin_FXP(fxp16_16_t angle);

/**
 * @brief Fast fixed-point cos lookup using 16-bit quantization
 * 
 * @param angle Angle in radians within [0, 2PI) in Q16.16 format
 * @return cos(angle) in Q16.16 format
 */
fxp16_16_t FastCos_FXP(fxp16_16_t angle);

/**
 * @brief Convert float to Q16.16 fixed-point
 */
fxp16_16_t float_to_fxp(double f);

/**
 * @brief Convert Q16.16 fixed-point to double
 */
double fxp_to_float(fxp16_16_t fxp);

/**
 * @brief Multiply two Q16.16 fixed-point numbers
 * 
 * Uses 64-bit intermediate to avoid overflow.
 * Static inline for zero function call overhead.
 * 
 * @param a First Q16.16 number
 * @param b Second Q16.16 number
 * @return Product in Q16.16 format
 */
static inline fxp16_16_t fxp_mul(fxp16_16_t a, fxp16_16_t b){
  // Cast to int64_t BEFORE multiply to avoid 32-bit overflow
  return (fxp16_16_t)(((int64_t)a * (int64_t)b) >> 16);
}

#endif  // FXP_TRIG_H
