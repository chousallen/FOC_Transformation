#ifndef TRANSFORMATION_H
#define TRANSFORMATION_H

#include <stdint.h>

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

Vec5F MatVecMul5F(Mat5F mat, Vec5F vec);
Vec5F StatorToRotor(Vec5F vec, float alpha, float beta);
Vec5F RotorToStator(Vec5F vec, float alpha, float beta);
Vec3F TorqueToRotorTorque(float tau_s, float tau_g, float beta);
Vec5F TorqueToCurrent(float kt, int rotor_order, Vec3F torque);
Vec5F RotorTorqueToRotorDipole(Vec3F torque);
Vec5F StatorCurrentToDipole(Vec5F current, float alpha, float beta);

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

#endif
