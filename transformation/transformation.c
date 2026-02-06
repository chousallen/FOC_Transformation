#include "transformation.h"
#include "fxp_trig.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "arm_math.h"

// Precomputed constant: sqrt(3) = 1.7320508075688772f
// This avoids repeated sqrtf(3.0f) calls throughout the code
static const float k_sqrt3_f = 1.7320508075688772f;

// Lookup table size: 16-bit = 65536 entries
// Range: [0, 2*PI) mapped to [0, 65536)
#define LUT_SIZE 65536
#define LUT_STEP (2.0f * 3.14159265358979323846f / (float)LUT_SIZE)
// Offset for cos: cos(x) = sin(x + PI/2), which is LUT_SIZE/4 entries
#define LUT_COS_OFFSET (LUT_SIZE / 4)

// Single lookup table for sin (cos is accessed via offset: cos(x) = sin(x +
// PI/2)) This reduces memory usage by 50% (256KB instead of 512KB)
static float g_sin_lut[LUT_SIZE];
static bool g_lut_initialized = false;

/**
 * @brief Initialize sin lookup table
 *
 * Builds a single lookup table for sin. Cos values are obtained by offsetting
 * the index: cos(x) = sin(x + PI/2).
 * Table is initialized once on first use and reused for all subsequent calls.
 */
static void InitTrigLUT(void) {
  if (g_lut_initialized) {
    return;
  }

  for (int i = 0; i < LUT_SIZE; i++) {
    float angle = (float)i * LUT_STEP;
    g_sin_lut[i] = sinf(angle);
  }

  g_lut_initialized = true;
}

/**
 * @brief Fast sin lookup using 16-bit quantization with linear interpolation
 *
 * Maps angle to 16-bit index and looks up sin value with linear interpolation
 * for better accuracy. For angles outside [0, 2*PI), wraps to valid range.
 *
 * @param angle Angle in radians
 * @return sin(angle) from lookup table with interpolation
 */
static float FastSin(float angle) {
  const float two_pi = 2.0f * 3.14159265358979323846f;
  const float inv_two_pi = 1.0f / two_pi;

  // Normalize angle to [0, 2*PI) using fast method
  // For 16-bit quantization, angles should already be in reasonable range
  // but handle edge cases
  if (angle < 0.0f) {
    // Fast normalization: subtract integer multiples of 2*PI
    int n = (int)(-angle * inv_two_pi) + 1;
    angle += (float)n * two_pi;
  } else if (angle >= two_pi) {
    // Fast normalization: subtract integer multiples of 2*PI
    int n = (int)(angle * inv_two_pi);
    angle -= (float)n * two_pi;
  }

  // Convert to floating point index for interpolation
  float index_f = angle * (float)LUT_SIZE * inv_two_pi;
  int index = (int)index_f;
  float fraction = index_f - (float)index;

  // Handle wrap-around
  if (index >= LUT_SIZE - 1) {
    index = LUT_SIZE - 1;
    fraction = 0.0f;
  }

  // Linear interpolation
  int next_index = (index + 1) % LUT_SIZE;
  return g_sin_lut[index] * (1.0f - fraction) +
         g_sin_lut[next_index] * fraction;
}

/**
 * @brief Fast cos lookup using 16-bit quantization with linear interpolation
 *
 * Uses the same sin lookup table with offset: cos(x) = sin(x + PI/2).
 * This reduces memory usage by 50% compared to maintaining separate tables.
 *
 * @param angle Angle in radians
 * @return cos(angle) from lookup table with interpolation
 */
static float FastCos(float angle) {
  const float two_pi = 2.0f * 3.14159265358979323846f;
  const float inv_two_pi = 1.0f / two_pi;

  // cos(x) = sin(x + PI/2), so add PI/2 to the angle
  angle += 1.57079632679489661923f;  // PI/2

  // Normalize angle to [0, 2*PI) using fast method
  if (angle < 0.0f) {
    // Fast normalization: subtract integer multiples of 2*PI
    int n = (int)(-angle * inv_two_pi) + 1;
    angle += (float)n * two_pi;
  } else if (angle >= two_pi) {
    // Fast normalization: subtract integer multiples of 2*PI
    int n = (int)(angle * inv_two_pi);
    angle -= (float)n * two_pi;
  }

  // Convert to floating point index for interpolation
  float index_f = angle * (float)LUT_SIZE * inv_two_pi;
  int index = (int)index_f;
  float fraction = index_f - (float)index;

  // Handle wrap-around
  if (index >= LUT_SIZE - 1) {
    index = LUT_SIZE - 1;
    fraction = 0.0f;
  }

  // Linear interpolation using the same sin table
  int next_index = (index + 1) % LUT_SIZE;
  return g_sin_lut[index] * (1.0f - fraction) +
         g_sin_lut[next_index] * fraction;
}

/**
 * @brief Matrix multiplication for 5x5 matrix and 5x1 vector
 *
 * @param mat 5x5 matrix
 * @param vec 5x1 vector
 * @return Vec5F result of matrix-vector multiplication
 */
Vec5F MatVecMul5F(Mat5F mat, Vec5F vec) {
  Vec5F result;
  for (int i = 0; i < 5; i++) {
    result.data[i] = 0.0f;
    for (int j = 0; j < 5; j++) {
      result.data[i] += mat.data[i][j] * vec.data[j];
    }
  }
  return result;
}

/**
 * @brief Transform vector from stator to rotor coordinates
 *
 * @param vec coefficient of spherical harmonics in stator coordinates, 5x1
 * vector
 * @param alpha define as rotation around z axis(gg axis), in radian
 * @param beta define as rotation around x axis(gs axis), in radian
 * @return Vec5F transformed vector in rotor coordinates
 */
Vec5F StatorToRotor(Vec5F vec, float alpha, float beta) {
  Vec5F result;

  // Precompute trigonometric values
  float sa = sinf(alpha);
  float ca = cosf(alpha);
  float s2a = sinf(2.0f * alpha);
  float c2a = cosf(2.0f * alpha);
  float sb = sinf(beta);
  float cb = cosf(beta);
  float s2b = sinf(2.0f * beta);
  float c2b = cosf(2.0f * beta);

  // sin^2(beta/2)*cos^2(beta/2) = sin^2(beta)/4
  float s2b_quarter = sb * sb / 4.0f;

  // Compute common expressions
  float c2b_plus_3 = c2b + 3.0f;
  float c2b_plus_1_times_3 = 3.0f * c2b + 1.0f;

  // Create DzxzOptimized matrix elements (5x5)
  // Row 1
  float d00 = (1.0f / 4.0f) * c2a * (c2b_plus_3);
  float d01 = (-1.0f / 2.0f) * sa * s2b;
  float d02 = -2.0f * k_sqrt3_f * s2b_quarter;
  float d03 = (-1.0f / 2.0f) * ca * s2b;
  float d04 = (-1.0f / 4.0f) * s2a * (c2b_plus_3);

  // Row 2
  float d10 = -1.0f * s2a * sb;
  float d11 = 1.0f * ca * cb;
  float d12 = 0.0f;
  float d13 = -1.0f * sa * cb;
  float d14 = -1.0f * c2a * sb;

  // Row 3
  float d20 = (-1.0f / 2.0f * k_sqrt3_f) * c2a * sb * sb;
  float d21 = (-1.0f / 2.0f * k_sqrt3_f) * sa * s2b;
  float d22 = (1.0f / 4.0f) * (c2b_plus_1_times_3);
  float d23 = (-1.0f / 2.0f * k_sqrt3_f) * ca * s2b;
  float d24 = (1.0f / 2.0f * k_sqrt3_f) * s2a * sb * sb;

  // Row 4
  float d30 = (1.0f / 2.0f) * c2a * s2b;
  float d31 = 1.0f * sa * c2b;
  float d32 = (1.0f / 2.0f * k_sqrt3_f) * s2b;
  float d33 = 1.0f * ca * c2b;
  float d34 = (-1.0f / 2.0f) * s2a * s2b;

  // Row 5
  float d40 = 1.0f * s2a * cb;
  float d41 = 1.0f * ca * sb;
  float d42 = 0.0f;
  float d43 = -1.0f * sa * sb;
  float d44 = 1.0f * c2a * cb;

  // Multiply matrix by vector
  result.data[0] = d00 * vec.data[0] + d01 * vec.data[1] + d02 * vec.data[2] +
                   d03 * vec.data[3] + d04 * vec.data[4];

  result.data[1] = d10 * vec.data[0] + d11 * vec.data[1] + d12 * vec.data[2] +
                   d13 * vec.data[3] + d14 * vec.data[4];

  result.data[2] = d20 * vec.data[0] + d21 * vec.data[1] + d22 * vec.data[2] +
                   d23 * vec.data[3] + d24 * vec.data[4];

  result.data[3] = d30 * vec.data[0] + d31 * vec.data[1] + d32 * vec.data[2] +
                   d33 * vec.data[3] + d34 * vec.data[4];

  result.data[4] = d40 * vec.data[0] + d41 * vec.data[1] + d42 * vec.data[2] +
                   d43 * vec.data[3] + d44 * vec.data[4];

  return result;
}

/**
 * @brief Transform vector from rotor to stator coordinates
 *
 * @param vec coefficient of spherical harmonics in rotor coordinates, 5x1
 * vector
 * @param alpha define as rotation around z axis(gg axis), in radian
 * @param beta define as rotation around x axis(gs axis), in radian
 * @return Vec5F transformed vector in stator coordinates
 */
Vec5F RotorToStator(Vec5F vec, float alpha, float beta) {
  Vec5F result;

  // Precompute trigonometric values
  float sa = sinf(alpha);
  float ca = cosf(alpha);
  float s2a = sinf(2.0f * alpha);
  float c2a = cosf(2.0f * alpha);
  float sb = sinf(beta);
  float cb = cosf(beta);
  float s2b = sinf(2.0f * beta);
  float c2b = cosf(2.0f * beta);
  float s2b_quarter = sb * sb / 4.0f;

  // Compute common expressions
  float c2b_plus_3 = c2b + 3.0f;
  float c2b_plus_1_times_3 = 3.0f * c2b + 1.0f;

  // Create DzxzOptimized matrix elements (5x5)
  // Row 1
  float d00 = (1.0f / 4.0f) * c2a * (c2b_plus_3);
  float d01 = (-1.0f / 2.0f) * sa * s2b;
  float d02 = -2.0f * k_sqrt3_f * s2b_quarter;
  float d03 = (-1.0f / 2.0f) * ca * s2b;
  float d04 = (-1.0f / 4.0f) * s2a * (c2b_plus_3);

  // Row 2
  float d10 = -1.0f * s2a * sb;
  float d11 = 1.0f * ca * cb;
  float d12 = 0.0f;
  float d13 = -1.0f * sa * cb;
  float d14 = -1.0f * c2a * sb;

  // Row 3
  float d20 = (-1.0f / 2.0f * k_sqrt3_f) * c2a * sb * sb;
  float d21 = (-1.0f / 2.0f * k_sqrt3_f) * sa * s2b;
  float d22 = (1.0f / 4.0f) * (c2b_plus_1_times_3);
  float d23 = (-1.0f / 2.0f * k_sqrt3_f) * ca * s2b;
  float d24 = (1.0f / 2.0f * k_sqrt3_f) * s2a * sb * sb;

  // Row 4
  float d30 = (1.0f / 2.0f) * c2a * s2b;
  float d31 = 1.0f * sa * c2b;
  float d32 = (1.0f / 2.0f * k_sqrt3_f) * s2b;
  float d33 = 1.0f * ca * c2b;
  float d34 = (-1.0f / 2.0f) * s2a * s2b;

  // Row 5
  float d40 = 1.0f * s2a * cb;
  float d41 = 1.0f * ca * sb;
  float d42 = 0.0f;
  float d43 = -1.0f * sa * sb;
  float d44 = 1.0f * c2a * cb;

  // RotorToStator uses D_inv = D^H (conjugate transpose)
  // Since all elements are real, we just need to transpose

  // Compute dot products for each row of D^T with input vector
  result.data[0] = d00 * vec.data[0] + d10 * vec.data[1] + d20 * vec.data[2] +
                   d30 * vec.data[3] + d40 * vec.data[4];

  result.data[1] = d01 * vec.data[0] + d11 * vec.data[1] + d21 * vec.data[2] +
                   d31 * vec.data[3] + d41 * vec.data[4];

  result.data[2] = d02 * vec.data[0] + d12 * vec.data[1] + d22 * vec.data[2] +
                   d32 * vec.data[3] + d42 * vec.data[4];

  result.data[3] = d03 * vec.data[0] + d13 * vec.data[1] + d23 * vec.data[2] +
                   d33 * vec.data[3] + d43 * vec.data[4];

  result.data[4] = d04 * vec.data[0] + d14 * vec.data[1] + d24 * vec.data[2] +
                   d34 * vec.data[3] + d44 * vec.data[4];

  return result;
}

/**
 * @brief input torque vector to rotor frame
 *
 * @param tau_s rotor torque
 * @param tau_g gimbal torque
 * @param beta define as rotation around x axis(gs axis), in radian
 * @return Vec3F transformed 3-axis torque vector in rotor coordinates
 */
Vec3F TorqueToRotorTorque(float tau_s, float tau_g, float beta) {
  Vec3F result;

  // Precompute trigonometric values
  float sb = sinf(beta);
  float cb = cosf(beta);

  result.data[0] = tau_s;        // tau_x
  result.data[1] = -sb * tau_g;  // tau_y
  result.data[2] = cb * tau_g;   // tau_z

  return result;
}

Vec5F RotorTorqueToRotorDipole(Vec3F torque) {
  Vec5F result;

  const float R_f = 0.047f;
  const float R_I1 = torque.data[0] / R_f;
  const float R_I2 = torque.data[1] / R_f;
  const float R_I3 = torque.data[2] / R_f;

  result.data[0] = 0.5 * R_I1;
  result.data[1] = R_I3;
  result.data[2] = 1.732 * 0.5 * R_I1;
  result.data[3] = 0.0f;
  result.data[4] = R_I2;

  return result;
}

Vec5F StatorCurrentToDipole(Vec5F current, float alpha, float beta) {
  const float MT_daigN[][5] = {
      {8.79e-3, -1.81e-4, 4.60e-6, -1.11e-7, 2.78e-9},
      {-1.11e-4, 8.80e-3, 4.59e-5, -5.61e-7, -1.35e-7},
      {-7.96e-6, 3.93e-5, 9.01e-3, -4.68e-7, 2.79e-7},
      {4.12e-7, -3.37e-7, -6.06e-7, 8.86e-3, 1.02e-4},
      {-1.58e-7, -6.97e-8, 1.52e-7, -7.72e-5, 8.83e-3}};

  Vec5F result;
  Vec5F temp_stator_dipole;

  for (int i = 0; i < 5; i++) {
    temp_stator_dipole.data[i] = 0.0f;
    for (int j = 0; j < 5; j++) {
      temp_stator_dipole.data[i] += MT_daigN[i][j] * current.data[j];
    }
  }

  result = StatorToRotor(temp_stator_dipole, alpha, beta);

  return result;
}

// Fixed-point Q16.16 constant: sqrt(3)
static const fxp16_16_t k_sqrt3_fxp = (fxp16_16_t)(1.7320508075688772 * 65536.0);

/**
 * @brief Transform vector from stator to rotor coordinates (Q16.16 fixed-point, simple version)
 *
 * @param vec Coefficient of spherical harmonics in stator coordinates (Q16.16)
 * @param alpha_fxp Rotation around z axis (gg axis), in radian (Q16.16 format)
 * @param beta_fxp Rotation around x axis (gs axis), in radian (Q16.16 format)
 * @return Vec5FXP Transformed vector in rotor coordinates (Q16.16)
 */
Vec5FXP StatorToRotorFXP(Vec5FXP vec, q15_t alpha_q15, q15_t beta_q15) {
  // if(alpha_q15 < 0)
  //   alpha_q15 += 32768;
  // if(beta_q15 < 0)
  //   beta_q15 += 32768;
  // Process a, b together by simd
  q15_t sin_q15[2];
  q15_t cos_q15[2];
  // Double angle 
  q15_t sin2_q15[2];
  q15_t cos2_q15[2];
  
  // Compute trigonometric values
  sin_q15[0] = arm_sin_q15(alpha_q15);
  cos_q15[0] = arm_cos_q15(alpha_q15);
  sin_q15[1] = arm_sin_q15(beta_q15);
  cos_q15[1] = arm_cos_q15(beta_q15);
    fxp16_16_t sa = sin_q15[0] << 1;
    fxp16_16_t ca = cos_q15[0] << 1;
    fxp16_16_t sb = sin_q15[1] << 1;
    fxp16_16_t cb = cos_q15[1] << 1;
  
  // Double angle formulas: sin(2x) = 2*sin(x)*cos(x), cos(2x) = cos^2(x) - sin^2(x)
  fxp16_16_t s2a = fxp_mul(sa, ca) << 1;
  fxp16_16_t c2a = fxp_mul(ca, ca) - fxp_mul(sa, sa);
  fxp16_16_t s2b = fxp_mul(sb, cb) << 1;
  fxp16_16_t c2b = fxp_mul(cb, cb) - fxp_mul(sb, sb);
  // // SIMD double angle, seems not faster
  // arm_mult_q15(sin_q15, cos_q15, sin2_q15, 2);
  // arm_shift_q15(sin2_q15, 1, sin2_q15, 2); // sin(2x) = 2*sin(x)*cos(x)
  // q15_t cos_sq_q15[2];
  // q15_t sin_sq_q15[2];
  // arm_mult_q15(cos_q15, cos_q15, cos_sq_q15, 2);
  // arm_mult_q15(sin_q15, sin_q15, sin_sq_q15, 2);
  // arm_sub_q15(cos_sq_q15, sin_sq_q15, cos2_q15, 2); // cos(2x) = cos^2(x) - sin^2(x)
  // fxp16_16_t s2a = sin2_q15[0] << 1;
  // fxp16_16_t c2a = cos2_q15[0] << 1;
  // fxp16_16_t s2b = sin2_q15[1] << 1;
  // fxp16_16_t c2b = cos2_q15[1] << 1;
  fxp16_16_t sb_sq = fxp_mul(sb, sb);
  fxp16_16_t s2b_quarter = sb_sq >> 2;
  fxp16_16_t c2b_plus_3_div_4 = (c2b>>2) + (3 << 14);
  fxp16_16_t c2b_times_3_plus_1_div_4 = (c2b >> 1) + (c2b >> 2) + (1 << 14);


  Vec5FXP result;
  
  // Row 1
  fxp16_16_t d00 = fxp_mul(c2a, c2b_plus_3_div_4);
  fxp16_16_t d01 = -(fxp_mul(sa, s2b) >> 1);
  fxp16_16_t d02 = -fxp_mul(k_sqrt3_fxp, s2b_quarter) << 1;
  fxp16_16_t d03 = -(fxp_mul(ca, s2b) >> 1);
  fxp16_16_t d04 = -fxp_mul(s2a, c2b_plus_3_div_4);

  result.data[0] = fxp_mul(d00, vec.data[0]) + fxp_mul(d01, vec.data[1]) +
                   fxp_mul(d02, vec.data[2]) + fxp_mul(d03, vec.data[3]) +
                   fxp_mul(d04, vec.data[4]);

  // Row 2
  fxp16_16_t d10 = -fxp_mul(s2a, sb);
  fxp16_16_t d11 = fxp_mul(ca, cb);
  fxp16_16_t d13 = -fxp_mul(sa, cb);
  fxp16_16_t d14 = -fxp_mul(c2a, sb);

  result.data[1] = fxp_mul(d10, vec.data[0]) + fxp_mul(d11, vec.data[1]) +
                   fxp_mul(d13, vec.data[3]) + fxp_mul(d14, vec.data[4]);

  // Row 3
  fxp16_16_t d20 = -(fxp_mul(fxp_mul(k_sqrt3_fxp, c2a), sb_sq) >> 1);
  fxp16_16_t d21 = -fxp_mul(fxp_mul(k_sqrt3_fxp, sa), (s2b >> 1));
  fxp16_16_t d22 = c2b_times_3_plus_1_div_4;
  fxp16_16_t d23 = -fxp_mul(fxp_mul(k_sqrt3_fxp, ca), (s2b >> 1));
  fxp16_16_t d24 = (fxp_mul(fxp_mul(k_sqrt3_fxp, s2a), sb_sq) >> 1);

  result.data[2] = fxp_mul(d20, vec.data[0]) + fxp_mul(d21, vec.data[1]) +
                   fxp_mul(d22, vec.data[2]) + fxp_mul(d23, vec.data[3]) +
                   fxp_mul(d24, vec.data[4]);

  // Row 4
  fxp16_16_t d30 = (fxp_mul(c2a, s2b) >> 1);
  fxp16_16_t d31 = fxp_mul(sa, c2b);
  fxp16_16_t d32 = (fxp_mul(k_sqrt3_fxp, s2b) >> 1);
  fxp16_16_t d33 = fxp_mul(ca, c2b);
  fxp16_16_t d34 = -(fxp_mul(s2a, s2b) >> 1);

  result.data[3] = fxp_mul(d30, vec.data[0]) + fxp_mul(d31, vec.data[1]) +
                   fxp_mul(d32, vec.data[2]) + fxp_mul(d33, vec.data[3]) +
                   fxp_mul(d34, vec.data[4]);

  // Row 5
  fxp16_16_t d40 = fxp_mul(s2a, cb);
  fxp16_16_t d41 = fxp_mul(ca, sb);
  fxp16_16_t d43 = -fxp_mul(sa, sb);
  fxp16_16_t d44 = fxp_mul(c2a, cb);

  result.data[4] = fxp_mul(d40, vec.data[0]) + fxp_mul(d41, vec.data[1]) +
                   fxp_mul(d43, vec.data[3]) + fxp_mul(d44, vec.data[4]);

  return result;
}

/**
 * @brief Transform vector from rotor to stator coordinates (Q16.16 fixed-point, simple version)
 *
 * @param vec Coefficient of spherical harmonics in rotor coordinates (Q16.16)
 * @param alpha_fxp Rotation around z axis (gg axis), in radian (Q16.16 format)
 * @param beta_fxp Rotation around x axis (gs axis), in radian (Q16.16 format)
 * @return Vec5FXP Transformed vector in stator coordinates (Q16.16)
 */
Vec5FXP RotorToStatorFXP(Vec5FXP vec, q15_t alpha_q15, q15_t beta_q15) {
    // Compute trigonometric values
    fxp16_16_t sa = arm_sin_q15(alpha_q15) << 1;
    fxp16_16_t ca = arm_cos_q15(alpha_q15) << 1;
    fxp16_16_t sb = arm_sin_q15(beta_q15) << 1;
    fxp16_16_t cb = arm_cos_q15(beta_q15) << 1;
  
  fxp16_16_t s2a = fxp_mul(sa, ca) << 1;
  fxp16_16_t c2a = fxp_mul(ca, ca) - fxp_mul(sa, sa);
  fxp16_16_t s2b = fxp_mul(sb, cb) << 1;
  fxp16_16_t c2b = fxp_mul(cb, cb) - fxp_mul(sb, sb);
  fxp16_16_t sb_sq = fxp_mul(sb, sb);
  fxp16_16_t s2b_quarter = sb_sq >> 2;
  fxp16_16_t c2b_plus_3_div_4 = (c2b>>2) + (3 << 14);
  fxp16_16_t c2b_times_3_plus_1_div_4 = (c2b >> 1) + (c2b >> 2) + (1 << 14);

  Vec5FXP result;
  
  // Compute matrix elements
  fxp16_16_t d00 = fxp_mul(c2a, c2b_plus_3_div_4);
  fxp16_16_t d01 = -(fxp_mul(sa, s2b) >> 1);
  fxp16_16_t d02 = -fxp_mul(k_sqrt3_fxp, s2b_quarter) << 1;
  fxp16_16_t d03 = -(fxp_mul(ca, s2b) >> 1);
  fxp16_16_t d04 = -fxp_mul(s2a, c2b_plus_3_div_4);

  fxp16_16_t d10 = -fxp_mul(s2a, sb);
  fxp16_16_t d11 = fxp_mul(ca, cb);
  fxp16_16_t d13 = -fxp_mul(sa, cb);
  fxp16_16_t d14 = -fxp_mul(c2a, sb);

  fxp16_16_t d20 = -(fxp_mul(fxp_mul(k_sqrt3_fxp, c2a), sb_sq) >> 1);
  fxp16_16_t d21 = -fxp_mul(fxp_mul(k_sqrt3_fxp, sa), (s2b >> 1));
  fxp16_16_t d22 = c2b_times_3_plus_1_div_4;
  fxp16_16_t d23 = -fxp_mul(fxp_mul(k_sqrt3_fxp, ca), (s2b >> 1));
  fxp16_16_t d24 = (fxp_mul(fxp_mul(k_sqrt3_fxp, s2a), sb_sq) >> 1);

  fxp16_16_t d30 = (fxp_mul(c2a, s2b) >> 1);
  fxp16_16_t d31 = fxp_mul(sa, c2b);
  fxp16_16_t d32 = (fxp_mul(k_sqrt3_fxp, s2b) >> 1);
  fxp16_16_t d33 = fxp_mul(ca, c2b);
  fxp16_16_t d34 = -(fxp_mul(s2a, s2b) >> 1);

  fxp16_16_t d40 = fxp_mul(s2a, cb);
  fxp16_16_t d41 = fxp_mul(ca, sb);
  fxp16_16_t d43 = -fxp_mul(sa, sb);
  fxp16_16_t d44 = fxp_mul(c2a, cb);

  // RotorToStator uses transpose: result[i] = sum of d[j][i] * vec[j]
  result.data[0] = fxp_mul(d00, vec.data[0]) + fxp_mul(d10, vec.data[1]) +
                   fxp_mul(d20, vec.data[2]) + fxp_mul(d30, vec.data[3]) +
                   fxp_mul(d40, vec.data[4]);

  result.data[1] = fxp_mul(d01, vec.data[0]) + fxp_mul(d11, vec.data[1]) +
                   fxp_mul(d21, vec.data[2]) + fxp_mul(d31, vec.data[3]) +
                   fxp_mul(d41, vec.data[4]);

  result.data[2] = fxp_mul(d02, vec.data[0]) + fxp_mul(d22, vec.data[2]) +
                   fxp_mul(d32, vec.data[3]);

  result.data[3] = fxp_mul(d03, vec.data[0]) + fxp_mul(d13, vec.data[1]) +
                   fxp_mul(d23, vec.data[2]) + fxp_mul(d33, vec.data[3]) +
                   fxp_mul(d43, vec.data[4]);

  result.data[4] = fxp_mul(d04, vec.data[0]) + fxp_mul(d14, vec.data[1]) +
                   fxp_mul(d24, vec.data[2]) + fxp_mul(d34, vec.data[3]) +
                   fxp_mul(d44, vec.data[4]);

  return result;
}

/**
 * @brief Initialize rotation trigonometric cache
 *
 * Precomputes all trigonometric values needed for rotation transformations.
 * This function should be called once per control cycle when alpha and beta
 * are known, and the cache can be reused for multiple transformations.
 *
 * @param cache Pointer to RotationTrigCache structure to initialize
 * @param alpha Rotation around z axis (gg axis), in radian
 * @param beta Rotation around x axis (gs axis), in radian
 */
void RotationTrigCache_Init(RotationTrigCache* cache, float alpha, float beta) {
  // Initialize lookup tables on first use
  InitTrigLUT();

  // Precompute trigonometric values using lookup tables
  cache->sa = FastSin(alpha);
  cache->ca = FastCos(alpha);
  cache->sb = FastSin(beta);
  cache->cb = FastCos(beta);
  
  // Use double angle formulas: sin(2x) = 2*sin(x)*cos(x), cos(2x) = cos^2(x) - sin^2(x)
  cache->s2a = 2.0f * cache->sa * cache->ca;
  cache->c2a = cache->ca * cache->ca - cache->sa * cache->sa;
  cache->s2b = 2.0f * cache->sb * cache->cb;
  cache->c2b = cache->cb * cache->cb - cache->sb * cache->sb;

  // Precompute sb_sq for optimization (used in both transformation functions)
  cache->sb_sq = cache->sb * cache->sb;

  // sin^2(beta/2)*cos^2(beta/2) = sin^2(beta)/4
  cache->s2b_quarter = cache->sb_sq * 0.25f;

  // Compute common expressions
  cache->c2b_plus_3 = cache->c2b + 3.0f;
  cache->c2b_plus_1_times_3 = 3.0f * cache->c2b + 1.0f;
}

/**
 * @brief Build rotation transformation matrix from trigonometric cache
 *
 * Constructs the 5x5 D matrix used for coordinate transformations.
 * This function uses precomputed trigonometric values from the cache,
 * avoiding redundant sin/cos calculations.
 *
 * @param matrix Pointer to RotorTransformMatrix structure to fill
 * @param trig Pointer to initialized RotationTrigCache
 */
void RotorTransformMatrix_Build(RotorTransformMatrix* matrix,
                                const RotationTrigCache* trig) {
  // Row 1
  matrix->d[0][0] = (1.0f / 4.0f) * trig->c2a * (trig->c2b_plus_3);
  matrix->d[0][1] = (-1.0f / 2.0f) * trig->sa * trig->s2b;
  matrix->d[0][2] = -2.0f * k_sqrt3_f * trig->s2b_quarter;
  matrix->d[0][3] = (-1.0f / 2.0f) * trig->ca * trig->s2b;
  matrix->d[0][4] = (-1.0f / 4.0f) * trig->s2a * (trig->c2b_plus_3);

  // Row 2
  matrix->d[1][0] = -1.0f * trig->s2a * trig->sb;
  matrix->d[1][1] = 1.0f * trig->ca * trig->cb;
  matrix->d[1][2] = 0.0f;
  matrix->d[1][3] = -1.0f * trig->sa * trig->cb;
  matrix->d[1][4] = -1.0f * trig->c2a * trig->sb;

  // Row 3
  matrix->d[2][0] =
      (-1.0f / 2.0f * k_sqrt3_f) * trig->c2a * trig->sb * trig->sb;
  matrix->d[2][1] = (-1.0f / 2.0f * k_sqrt3_f) * trig->sa * trig->s2b;
  matrix->d[2][2] = (1.0f / 4.0f) * (trig->c2b_plus_1_times_3);
  matrix->d[2][3] = (-1.0f / 2.0f * k_sqrt3_f) * trig->ca * trig->s2b;
  matrix->d[2][4] = (1.0f / 2.0f * k_sqrt3_f) * trig->s2a * trig->sb * trig->sb;

  // Row 4
  matrix->d[3][0] = (1.0f / 2.0f) * trig->c2a * trig->s2b;
  matrix->d[3][1] = 1.0f * trig->sa * trig->c2b;
  matrix->d[3][2] = (1.0f / 2.0f * k_sqrt3_f) * trig->s2b;
  matrix->d[3][3] = 1.0f * trig->ca * trig->c2b;
  matrix->d[3][4] = (-1.0f / 2.0f) * trig->s2a * trig->s2b;

  // Row 5
  matrix->d[4][0] = 1.0f * trig->s2a * trig->cb;
  matrix->d[4][1] = 1.0f * trig->ca * trig->sb;
  matrix->d[4][2] = 0.0f;
  matrix->d[4][3] = -1.0f * trig->sa * trig->sb;
  matrix->d[4][4] = 1.0f * trig->c2a * trig->cb;
}

/**
 * @brief Transform vector from stator to rotor coordinates using cache
 *
 * Optimized version that uses precomputed trigonometric cache.
 * This avoids redundant sin/cos calculations when multiple transformations
 * are performed with the same alpha and beta values.
 *
 * @param vec Coefficient of spherical harmonics in stator coordinates, 5x1
 * vector
 * @param trig Pointer to initialized RotationTrigCache
 * @return Vec5F Transformed vector in rotor coordinates
 */
Vec5F StatorToRotorWithCache(Vec5F vec, const RotationTrigCache* trig) {
  RotorTransformMatrix matrix;
  RotorTransformMatrix_Build(&matrix, trig);

  // Multiply matrix by vector: result = D * vec
  Vec5F result;
  for (int i = 0; i < 5; i++) {
    result.data[i] = 0.0f;
    for (int j = 0; j < 5; j++) {
      result.data[i] += matrix.d[i][j] * vec.data[j];
    }
  }

  return result;
}

/**
 * @brief Transform vector from stator to rotor coordinates using cache
 * (optimized version without building full matrix)
 *
 * This version directly computes the matrix-vector product without storing
 * the intermediate 5x5 matrix, reducing memory access and improving cache
 * locality. Use this when you need maximum performance for a single
 * transformation.
 *
 * @param vec Coefficient of spherical harmonics in stator coordinates, 5x1
 * vector
 * @param trig Pointer to initialized RotationTrigCache
 * @return Vec5F Transformed vector in rotor coordinates
 */
Vec5F StatorToRotorWithCacheOptimized(Vec5F vec,
                                      const RotationTrigCache* trig) {
  Vec5F result;

  // Direct computation of D * vec without building full matrix
  // Row 1: d00*vec[0] + d01*vec[1] + d02*vec[2] + d03*vec[3] + d04*vec[4]
  result.data[0] = (1.0f / 4.0f) * trig->c2a * trig->c2b_plus_3 * vec.data[0] +
                   (-1.0f / 2.0f) * trig->sa * trig->s2b * vec.data[1] +
                   -2.0f * k_sqrt3_f * trig->s2b_quarter * vec.data[2] +
                   (-1.0f / 2.0f) * trig->ca * trig->s2b * vec.data[3] +
                   (-1.0f / 4.0f) * trig->s2a * trig->c2b_plus_3 * vec.data[4];

  // Row 2: d10*vec[0] + d11*vec[1] + d12*vec[2] + d13*vec[3] + d14*vec[4]
  result.data[1] = -1.0f * trig->s2a * trig->sb * vec.data[0] +
                   1.0f * trig->ca * trig->cb * vec.data[1] +
                   0.0f * vec.data[2] +
                   -1.0f * trig->sa * trig->cb * vec.data[3] +
                   -1.0f * trig->c2a * trig->sb * vec.data[4];

  // Row 3: d20*vec[0] + d21*vec[1] + d22*vec[2] + d23*vec[3] + d24*vec[4]
  result.data[2] =
      (-1.0f / 2.0f * k_sqrt3_f) * trig->c2a * trig->sb_sq * vec.data[0] +
      (-1.0f / 2.0f * k_sqrt3_f) * trig->sa * trig->s2b * vec.data[1] +
      (1.0f / 4.0f) * trig->c2b_plus_1_times_3 * vec.data[2] +
      (-1.0f / 2.0f * k_sqrt3_f) * trig->ca * trig->s2b * vec.data[3] +
      (1.0f / 2.0f * k_sqrt3_f) * trig->s2a * trig->sb_sq * vec.data[4];

  // Row 4: d30*vec[0] + d31*vec[1] + d32*vec[2] + d33*vec[3] + d34*vec[4]
  result.data[3] = (1.0f / 2.0f) * trig->c2a * trig->s2b * vec.data[0] +
                   1.0f * trig->sa * trig->c2b * vec.data[1] +
                   (1.0f / 2.0f * k_sqrt3_f) * trig->s2b * vec.data[2] +
                   1.0f * trig->ca * trig->c2b * vec.data[3] +
                   (-1.0f / 2.0f) * trig->s2a * trig->s2b * vec.data[4];

  // Row 5: d40*vec[0] + d41*vec[1] + d42*vec[2] + d43*vec[3] + d44*vec[4]
  result.data[4] = 1.0f * trig->s2a * trig->cb * vec.data[0] +
                   1.0f * trig->ca * trig->sb * vec.data[1] +
                   0.0f * vec.data[2] +
                   -1.0f * trig->sa * trig->sb * vec.data[3] +
                   1.0f * trig->c2a * trig->cb * vec.data[4];

  return result;
}

/**
 * @brief Transform vector from rotor to stator coordinates using cache
 *
 * Optimized version that uses precomputed trigonometric cache.
 * This avoids redundant sin/cos calculations when multiple transformations
 * are performed with the same alpha and beta values.
 *
 * RotorToStator uses D_inv = D^H (conjugate transpose).
 * Since all elements are real, we just need to transpose.
 *
 * @param vec Coefficient of spherical harmonics in rotor coordinates, 5x1
 * vector
 * @param trig Pointer to initialized RotationTrigCache
 * @return Vec5F Transformed vector in stator coordinates
 */
Vec5F RotorToStatorWithCache(Vec5F vec, const RotationTrigCache* trig) {
  RotorTransformMatrix matrix;
  RotorTransformMatrix_Build(&matrix, trig);

  // Multiply transpose of matrix by vector: result = D^T * vec
  Vec5F result;
  for (int i = 0; i < 5; i++) {
    result.data[i] = 0.0f;
    for (int j = 0; j < 5; j++) {
      result.data[i] += matrix.d[j][i] * vec.data[j];
    }
  }

  return result;
}

/**
 * @brief Transform vector from rotor to stator coordinates using cache
 * (optimized version without building full matrix)
 *
 * This version directly computes the transpose matrix-vector product without
 * storing the intermediate 5x5 matrix, reducing memory access and improving
 * cache locality. Use this when you need maximum performance for a single
 * transformation.
 *
 * RotorToStator uses D_inv = D^H (conjugate transpose).
 * Since all elements are real, we just need to transpose.
 *
 * @param vec Coefficient of spherical harmonics in rotor coordinates, 5x1
 * vector
 * @param trig Pointer to initialized RotationTrigCache
 * @return Vec5F Transformed vector in stator coordinates
 */
Vec5F RotorToStatorWithCacheOptimized(Vec5F vec,
                                      const RotationTrigCache* trig) {
  Vec5F result;

  // Direct computation of D^T * vec without building full matrix
  // Column 0 of D^T (row 0 of D): d00*vec[0] + d10*vec[1] + d20*vec[2] +
  // d30*vec[3] + d40*vec[4]
  result.data[0] =
      (1.0f / 4.0f) * trig->c2a * trig->c2b_plus_3 * vec.data[0] +
      -1.0f * trig->s2a * trig->sb * vec.data[1] +
      (-1.0f / 2.0f * k_sqrt3_f) * trig->c2a * trig->sb_sq * vec.data[2] +
      (1.0f / 2.0f) * trig->c2a * trig->s2b * vec.data[3] +
      1.0f * trig->s2a * trig->cb * vec.data[4];

  // Column 1 of D^T (row 1 of D): d01*vec[0] + d11*vec[1] + d21*vec[2] +
  // d31*vec[3] + d41*vec[4]
  result.data[1] =
      (-1.0f / 2.0f) * trig->sa * trig->s2b * vec.data[0] +
      1.0f * trig->ca * trig->cb * vec.data[1] +
      (-1.0f / 2.0f * k_sqrt3_f) * trig->sa * trig->s2b * vec.data[2] +
      1.0f * trig->sa * trig->c2b * vec.data[3] +
      1.0f * trig->ca * trig->sb * vec.data[4];

  // Column 2 of D^T (row 2 of D): d02*vec[0] + d12*vec[1] + d22*vec[2] +
  // d32*vec[3] + d42*vec[4]
  result.data[2] =
      -2.0f * k_sqrt3_f * trig->s2b_quarter * vec.data[0] + 0.0f * vec.data[1] +
      (1.0f / 4.0f) * trig->c2b_plus_1_times_3 * vec.data[2] +
      (1.0f / 2.0f * k_sqrt3_f) * trig->s2b * vec.data[3] + 0.0f * vec.data[4];

  // Column 3 of D^T (row 3 of D): d03*vec[0] + d13*vec[1] + d23*vec[2] +
  // d33*vec[3] + d43*vec[4]
  result.data[3] =
      (-1.0f / 2.0f) * trig->ca * trig->s2b * vec.data[0] +
      -1.0f * trig->sa * trig->cb * vec.data[1] +
      (-1.0f / 2.0f * k_sqrt3_f) * trig->ca * trig->s2b * vec.data[2] +
      1.0f * trig->ca * trig->c2b * vec.data[3] +
      -1.0f * trig->sa * trig->sb * vec.data[4];

  // Column 4 of D^T (row 4 of D): d04*vec[0] + d14*vec[1] + d24*vec[2] +
  // d34*vec[3] + d44*vec[4]
  result.data[4] =
      (-1.0f / 4.0f) * trig->s2a * trig->c2b_plus_3 * vec.data[0] +
      -1.0f * trig->c2a * trig->sb * vec.data[1] +
      (1.0f / 2.0f * k_sqrt3_f) * trig->s2a * trig->sb_sq * vec.data[2] +
      (-1.0f / 2.0f) * trig->s2a * trig->s2b * vec.data[3] +
      1.0f * trig->c2a * trig->cb * vec.data[4];

  return result;
}
