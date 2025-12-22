#ifndef TRANSFORMATION_H
#define TRANSFORMATION_H

#include <stdint.h>
#include <math.h>

#include "arm_math.h"

typedef struct {
  float data[5];
} Vec5F;

typedef struct {
  float data[3];
} Vec3F;

typedef struct {
  float data[5][5];
} Mat5F;

// Forward declaration for rotation transformation cache
typedef struct RotationTrigCache RotationTrigCache;

// Forward declaration for rotation transformation matrix
typedef struct RotorTransformMatrix RotorTransformMatrix;

// Structure to cache trigonometric values for rotation transformations
struct RotationTrigCache {
  float sa;                  // sin(alpha)
  float ca;                  // cos(alpha)
  float s2a;                 // sin(2*alpha)
  float c2a;                 // cos(2*alpha)
  float sb;                  // sin(beta)
  float cb;                  // cos(beta)
  float s2b;                 // sin(2*beta)
  float c2b;                 // cos(2*beta)
  float sb_sq;               // sin^2(beta), precomputed for optimization
  float s2b_quarter;         // sin^2(beta)/4
  float c2b_plus_3;          // cos(2*beta) + 3
  float c2b_plus_1_times_3;  // 3*cos(2*beta) + 1
};

// Structure to store the 5x5 rotation transformation matrix
struct RotorTransformMatrix {
  float d[5][5];  // Matrix elements
};

typedef union {
  struct {
    uint16_t x, y, z;
  };
  uint16_t array[3];
} Vec3U16;

typedef union {
  struct {
    int16_t x, y, z;
  };
  int16_t array[3];
} Vec3I16;

// Fixed-point Q16.16 vector types
typedef struct {
  int32_t data[5];  // Q16.16 format
} Vec5FXP;

// Fixed-point Q16.16 trigonometric cache
typedef struct {
  int32_t sa;                  // sin(alpha) Q16.16
  int32_t ca;                  // cos(alpha) Q16.16
  int32_t s2a;                 // sin(2*alpha) Q16.16
  int32_t c2a;                 // cos(2*alpha) Q16.16
  int32_t sb;                  // sin(beta) Q16.16
  int32_t cb;                  // cos(beta) Q16.16
  int32_t s2b;                 // sin(2*beta) Q16.16
  int32_t c2b;                 // cos(2*beta) Q16.16
  int32_t sb_sq;               // sin^2(beta) Q16.16
  int32_t s2b_quarter;         // sin^2(beta)/4 Q16.16
  int32_t c2b_plus_3;          // cos(2*beta) + 3 Q16.16
  int32_t c2b_plus_1_times_3;  // 3*cos(2*beta) + 1 Q16.16
} RotationTrigCacheFXP;

Vec5F MatVecMul5F(Mat5F mat, Vec5F vec);
Vec5F StatorToRotor(Vec5F vec, float alpha, float beta);
Vec5F RotorToStator(Vec5F vec, float alpha, float beta);
Vec3F TorqueToRotorTorque(float tau_s, float tau_g, float beta);
Vec5F TorqueToCurrent(float kt, int rotor_order, Vec3F torque);
Vec5F RotorTorqueToRotorDipole(Vec3F torque);
Vec5F StatorCurrentToDipole(Vec5F current, float alpha, float beta);

// Vector operations (C-compatible functions)
static inline Vec5F Vec5F_add(Vec5F a, Vec5F b)
{
  Vec5F result;
  for (int i = 0; i < 5; i++) {
    result.data[i] = a.data[i] + b.data[i];
  }
  return result;
}

static inline Vec5F Vec5F_sub(Vec5F a, Vec5F b)
{
  Vec5F result;
  for (int i = 0; i < 5; i++) {
    result.data[i] = a.data[i] - b.data[i];
  }
  return result;
}

static inline float Vec5F_2norm(Vec5F v)
{
  float sum = 0.0f;
  for (int i = 0; i < 5; i++) {
    sum += v.data[i] * v.data[i];
  }
  return sqrtf(sum);
}

// Optimized transformation functions using cache
void RotationTrigCache_Init(RotationTrigCache* cache, float alpha, float beta);
void RotorTransformMatrix_Build(RotorTransformMatrix* matrix,
                                const RotationTrigCache* trig);
Vec5F StatorToRotorWithCache(Vec5F vec, const RotationTrigCache* trig);
Vec5F RotorToStatorWithCache(Vec5F vec, const RotationTrigCache* trig);

// Further optimized versions that avoid building full matrix
// Use these for maximum performance when doing single transformations
Vec5F StatorToRotorWithCacheOptimized(Vec5F vec, const RotationTrigCache* trig);
Vec5F RotorToStatorWithCacheOptimized(Vec5F vec, const RotationTrigCache* trig);

// Fixed-point Q16.16 transformation functions (simple versions without cache)
Vec5FXP StatorToRotorFXP(Vec5FXP vec, int32_t alpha_fxp, int32_t beta_fxp, q15_t alpha_q15, q15_t beta_q15);
Vec5FXP RotorToStatorFXP(Vec5FXP vec, int32_t alpha_fxp, int32_t beta_fxp, q15_t alpha_q15, q15_t beta_q15);

#endif
