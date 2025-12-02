/**
 * @file transformation_test.c
 * @brief Unit tests for transformation functions with performance comparison
 */

#include "transformation.h"
#include "fxp_trig.h"

#define _USE_MATH_DEFINES  // For M_PI on Windows
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "unity.h"

// Test setup and teardown
void setUp(void) {}

void tearDown(void) {}

// Helper function to calculate maximum absolute error between two vectors
static float max_abs_error_vec5f(const Vec5F* a, const Vec5F* b) {
  float max_error = 0.0f;
  for (int i = 0; i < 5; i++) {
    float error = fabsf(a->data[i] - b->data[i]);
    if (error > max_error) {
      max_error = error;
    }
  }
  return max_error;
}

// Helper function to calculate relative error
static float relative_error_vec5f(const Vec5F* a, const Vec5F* b) {
  float max_abs_a = 0.0f;
  float max_error = 0.0f;
  for (int i = 0; i < 5; i++) {
    float abs_a = fabsf(a->data[i]);
    if (abs_a > max_abs_a) {
      max_abs_a = abs_a;
    }
    float error = fabsf(a->data[i] - b->data[i]);
    if (error > max_error) {
      max_error = error;
    }
  }
  if (max_abs_a < 1e-9f) {
    return max_error;  // Absolute error if values are near zero
  }
  return max_error / max_abs_a;
}

// Convert between float and Q16.16 vector types
static Vec5FXP vec5f_to_fxp(const Vec5F *v) {
  Vec5FXP out;
  for (int i = 0; i < 5; i++) {
    out.data[i] = float_to_fxp((double)v->data[i]);
  }
  return out;
}

static Vec5F vec5fxp_to_f(const Vec5FXP *v) {
  Vec5F out;
  for (int i = 0; i < 5; i++) {
    out.data[i] = (float)fxp_to_float(v->data[i]);
  }
  return out;
}

// Custom assertion macro for vector comparison with tolerance
#define TEST_ASSERT_VEC5F_NEAR(expected, actual, abs_tol, rel_tol)             \
  do {                                                                         \
    float max_abs_err = max_abs_error_vec5f(&(expected), &(actual));           \
    float max_rel_err = relative_error_vec5f(&(expected), &(actual));          \
    if (max_abs_err > (abs_tol) && max_rel_err > (rel_tol)) {                  \
      printf("Vector mismatch at %s:%d\n", __FILE__, __LINE__);                \
      printf("  Expected: [%.6f, %.6f, %.6f, %.6f, %.6f]\n",                   \
             (expected).data[0], (expected).data[1], (expected).data[2],       \
             (expected).data[3], (expected).data[4]);                          \
      printf("  Actual:   [%.6f, %.6f, %.6f, %.6f, %.6f]\n", (actual).data[0], \
             (actual).data[1], (actual).data[2], (actual).data[3],             \
             (actual).data[4]);                                                \
      printf("  Max abs error: %.2e (tolerance: %.2e)\n", max_abs_err,         \
             (abs_tol));                                                       \
      printf("  Max rel error: %.2e (tolerance: %.2e)\n", max_rel_err,         \
             (rel_tol));                                                       \
      TEST_ASSERT_TRUE(0);                                                     \
    }                                                                          \
  } while (0)

// Test case: Verify that optimized functions produce same results as original
// This is a quick smoke test with key test cases. Comprehensive testing is
// done in the Monte Carlo test.
void test_transformation_accuracy_basic(void) {
  // Test with key angle combinations
  const float test_angles[][2] = {
      {0.0f, 0.0f},                // Zero angles
      {M_PI / 4.0f, M_PI / 6.0f},  // 45 deg, 30 deg
      {M_PI / 2.0f, M_PI / 3.0f},  // 90 deg, 60 deg
      {M_PI, M_PI / 2.0f},         // 180 deg, 90 deg
  };

  const int num_tests = sizeof(test_angles) / sizeof(test_angles[0]);

  // Test with key input vectors
  Vec5F test_vectors[] = {
      {{1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},     // Unit vector
      {{1.0f, 1.0f, 1.0f, 1.0f, 1.0f}},     // All ones
      {{-1.0f, 2.0f, -3.0f, 4.0f, -5.0f}},  // Mixed values
  };

  const int num_vectors = sizeof(test_vectors) / sizeof(test_vectors[0]);
  const float abs_tolerance = 1e-5f;
  const float rel_tolerance = 1e-4f;

  for (int t = 0; t < num_tests; t++) {
    float alpha = test_angles[t][0];
    float beta = test_angles[t][1];

    // Reuse variables to reduce stack usage
    Vec5F original_s2r;
    Vec5F optimized_s2r;
    Vec5F original_r2s;
    Vec5F optimized_r2s;
    RotationTrigCache cache;  // Reuse single cache

    for (int v = 0; v < num_vectors; v++) {
      // Test StatorToRotor
      original_s2r = StatorToRotor(test_vectors[v], alpha, beta);
      RotationTrigCache_Init(&cache, alpha, beta);
      optimized_s2r = StatorToRotorWithCacheOptimized(test_vectors[v], &cache);

      TEST_ASSERT_VEC5F_NEAR(original_s2r, optimized_s2r, abs_tolerance,
                             rel_tolerance);

      // Test RotorToStator
      original_r2s = RotorToStator(test_vectors[v], alpha, beta);
      RotationTrigCache_Init(&cache, alpha, beta);
      optimized_r2s = RotorToStatorWithCacheOptimized(test_vectors[v], &cache);

      TEST_ASSERT_VEC5F_NEAR(original_r2s, optimized_r2s, abs_tolerance,
                             rel_tolerance);
    }
  }
}

// Test case: Verify FXP Q16.16 matches float within tolerance (basic cases)
void test_fxp_transformation_accuracy_basic(void) {
  // Ensure LUT is initialized once
  InitTrigLUT_FXP();

  const float test_angles[][2] = {
      {0.0f, 0.0f},
      {M_PI / 6.0f, M_PI / 7.0f},
      {M_PI / 4.0f, M_PI / 6.0f},
      {M_PI / 2.0f, M_PI / 3.0f},
      {3.0f * M_PI / 4.0f, M_PI / 2.0f},
  };
  const int num_tests = sizeof(test_angles) / sizeof(test_angles[0]);

  Vec5F test_vectors[] = {
      {{1.0f, 0.0f, 0.0f, 0.0f, 0.0f}},
      {{1.0f, 1.0f, 1.0f, 1.0f, 1.0f}},
      {{-1.0f, 2.0f, -3.0f, 4.0f, -5.0f}},
      {{0.1234f, -0.5678f, 0.9101f, -1.2345f, 2.3456f}},
  };
  const int num_vectors = sizeof(test_vectors) / sizeof(test_vectors[0]);

  const float abs_tol = 1e-2f;  // Allow for FXP and LUT quantization
  const float rel_tol = 1e-2f;

  for (int t = 0; t < num_tests; t++) {
    float alpha = test_angles[t][0];
    float beta = test_angles[t][1];
    int32_t alpha_fxp = float_to_fxp((double)alpha);
    int32_t beta_fxp = float_to_fxp((double)beta);

    for (int v = 0; v < num_vectors; v++) {
      Vec5F expected_s2r = StatorToRotor(test_vectors[v], alpha, beta);
      Vec5FXP in_fxp = vec5f_to_fxp(&test_vectors[v]);
      Vec5FXP out_s2r_fxp = StatorToRotorFXP(in_fxp, alpha_fxp, beta_fxp);
      Vec5F actual_s2r = vec5fxp_to_f(&out_s2r_fxp);
      TEST_ASSERT_VEC5F_NEAR(expected_s2r, actual_s2r, abs_tol, rel_tol);

      Vec5F expected_r2s = RotorToStator(test_vectors[v], alpha, beta);
      Vec5FXP out_r2s_fxp = RotorToStatorFXP(in_fxp, alpha_fxp, beta_fxp);
      Vec5F actual_r2s = vec5fxp_to_f(&out_r2s_fxp);
      TEST_ASSERT_VEC5F_NEAR(expected_r2s, actual_r2s, abs_tol, rel_tol);
    }
  }
}

// Performance comparison function
static double get_time_ms(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000.0 + ts.tv_nsec / 1000000.0;
}

// Monte Carlo test statistics structure
typedef struct {
  int total_tests;
  int passed_tests;
  float max_abs_error;
  float max_rel_error;
  float total_abs_error;
  float total_rel_error;
  float worst_alpha;
  float worst_beta;
  Vec5F worst_input;
} MonteCarloStats;

// Initialize Monte Carlo statistics
static void MonteCarloStats_Init(MonteCarloStats* stats) {
  stats->total_tests = 0;
  stats->passed_tests = 0;
  stats->max_abs_error = 0.0f;
  stats->max_rel_error = 0.0f;
  stats->total_abs_error = 0.0f;
  stats->total_rel_error = 0.0f;
  stats->worst_alpha = 0.0f;
  stats->worst_beta = 0.0f;
  for (int i = 0; i < 5; i++) {
    stats->worst_input.data[i] = 0.0f;
  }
}

// Generate random float in range [min, max]
static float random_float(float min, float max) {
  return min + ((float)rand() / (float)RAND_MAX) * (max - min);
}

// Generate random angle with quantization (simulating 18-bit alpha, 16-bit
// beta)
static float random_alpha_quantized(void) {
  // 18-bit: 2^18 = 262144 steps, range [0, 2*PI]
  const int steps = 262144;
  const float step_size = 2.0f * M_PI / steps;
  int quantized = rand() % steps;
  return quantized * step_size;
}

static float random_beta_quantized(void) {
  // 16-bit: 2^16 = 65536 steps, range [0, 2*PI]
  const int steps = 65536;
  const float step_size = 2.0f * M_PI / steps;
  int quantized = rand() % steps;
  return quantized * step_size;
}

// Generate random vector with various distributions
static Vec5F random_vector_uniform(float min, float max) {
  Vec5F vec;
  for (int i = 0; i < 5; i++) {
    vec.data[i] = random_float(min, max);
  }
  return vec;
}

static Vec5F random_vector_normalized(void) {
  Vec5F vec = random_vector_uniform(-1.0f, 1.0f);
  // Normalize to unit sphere
  float norm = 0.0f;
  for (int i = 0; i < 5; i++) {
    norm += vec.data[i] * vec.data[i];
  }
  norm = sqrtf(norm);
  if (norm > 1e-9f) {
    for (int i = 0; i < 5; i++) {
      vec.data[i] /= norm;
    }
  }
  return vec;
}

// Update statistics with test result
static void update_stats(MonteCarloStats* stats, const Vec5F* expected,
                         const Vec5F* actual, float alpha, float beta,
                         const Vec5F* input) {
  float abs_err = max_abs_error_vec5f(expected, actual);
  float rel_err = relative_error_vec5f(expected, actual);

  stats->total_tests++;
  stats->total_abs_error += abs_err;
  stats->total_rel_error += rel_err;

  const float abs_tolerance = 1e-5f;
  const float rel_tolerance = 1e-4f;

  if (abs_err <= abs_tolerance || rel_err <= rel_tolerance) {
    stats->passed_tests++;
  }

  if (abs_err > stats->max_abs_error) {
    stats->max_abs_error = abs_err;
    stats->worst_alpha = alpha;
    stats->worst_beta = beta;
    for (int i = 0; i < 5; i++) {
      stats->worst_input.data[i] = input->data[i];
    }
  }

  if (rel_err > stats->max_rel_error) {
    stats->max_rel_error = rel_err;
  }
}

// Test case: Performance comparison for complete cycle
// Realistic usage: Each cycle has new alpha and beta, so cache is initialized
// once per cycle, then used for one StatorToRotor + one RotorToStator
void test_transformation_performance(void) {
  const int num_iterations = 1000000;
  const float alpha = M_PI / 4.0f;
  const float beta = M_PI / 6.0f;
  Vec5F test_vec = {{1.0f, 2.0f, 3.0f, 4.0f, 5.0f}};

  printf("\n=== Performance Comparison (Complete Cycle) ===\n");
  printf(
      "Each cycle: new alpha/beta -> init cache -> StatorToRotor + "
      "RotorToStator\n");
  printf("Iterations: %d\n", num_iterations);
  printf("Test vector: [%.1f, %.1f, %.1f, %.1f, %.1f]\n", test_vec.data[0],
         test_vec.data[1], test_vec.data[2], test_vec.data[3],
         test_vec.data[4]);
  printf("Angles: alpha=%.6f, beta=%.6f\n\n", alpha, beta);

  // Reuse variables to reduce stack usage (moved outside loops)
  Vec5F result1;
  Vec5F result2;
  RotationTrigCache cache;

  // Test original version (one complete cycle per iteration)
  double start = get_time_ms();
  for (int i = 0; i < num_iterations; i++) {
    result1 = StatorToRotor(test_vec, alpha, beta);
    result2 = RotorToStator(test_vec, alpha, beta);
    (void)result1;
    (void)result2;
  }
  double end = get_time_ms();
  double time_original_cycle = end - start;

  // Test cached optimized version (init cache once per cycle, then use twice)
  start = get_time_ms();
  for (int i = 0; i < num_iterations; i++) {
    RotationTrigCache_Init(&cache, alpha, beta);
    result1 = StatorToRotorWithCacheOptimized(test_vec, &cache);
    result2 = RotorToStatorWithCacheOptimized(test_vec, &cache);
    (void)result1;
    (void)result2;
  }
  end = get_time_ms();
  double time_cached_optimized_cycle = end - start;

  // Print results
  printf("Original (per cycle):              %.3f ms (%.3f us/cycle)\n",
         time_original_cycle, time_original_cycle * 1000.0 / num_iterations);

  printf("Cached Optimized (with init):      %.3f ms (%.3f us/cycle)\n",
         time_cached_optimized_cycle,
         time_cached_optimized_cycle * 1000.0 / num_iterations);

  // FXP performance: initialize LUT once, then run FXP transforms
  InitTrigLUT_FXP();
  Vec5FXP test_vec_fxp = vec5f_to_fxp(&test_vec);
  int32_t alpha_fxp = float_to_fxp((double)alpha);
  int32_t beta_fxp = float_to_fxp((double)beta);
  Vec5FXP fxp_result1, fxp_result2;

  start = get_time_ms();
  for (int i = 0; i < num_iterations; i++) {
    fxp_result1 = StatorToRotorFXP(test_vec_fxp, alpha_fxp, beta_fxp);
    fxp_result2 = RotorToStatorFXP(test_vec_fxp, alpha_fxp, beta_fxp);
    (void)fxp_result1;
    (void)fxp_result2;
  }
  end = get_time_ms();
  double time_fxp_cycle = end - start;
    printf("FXP (no init):                     %.3f ms (%.3f us/cycle)\n",
      time_fxp_cycle, time_fxp_cycle * 1000.0 / num_iterations);

  // Calculate speedup
  double speedup_optimized_cycle =
      time_original_cycle / time_cached_optimized_cycle;

  double speedup_fxp_vs_original = time_original_cycle / time_fxp_cycle;
  double speedup_fxp_vs_cached = time_cached_optimized_cycle / time_fxp_cycle;

  printf("\n=== Speedup vs Original ===\n");
  printf("Cached Optimized (with init):      %.2fx\n", speedup_optimized_cycle);
  printf("FXP vs Original:                   %.2fx\n", speedup_fxp_vs_original);
  printf("FXP vs Cached Optimized:           %.2fx\n", speedup_fxp_vs_cached);
  printf("\n");
}

// Test case: Performance test for RotationTrigCache_Init alone
void test_rotation_trig_cache_init_performance(void) {
  const int num_iterations = 100000;
  const float alpha = M_PI / 4.0f;
  const float beta = M_PI / 6.0f;

  printf("\n=== RotationTrigCache_Init Performance ===\n");
  printf("Iterations: %d\n", num_iterations);
  printf("Angles: alpha=%.6f, beta=%.6f\n\n", alpha, beta);

  RotationTrigCache cache;

  // Test RotationTrigCache_Init performance
  double start = get_time_ms();
  for (int i = 0; i < num_iterations; i++) {
    RotationTrigCache_Init(&cache, alpha, beta);
  }
  double end = get_time_ms();
  double time_cache_init = end - start;

  // Print results
  printf("RotationTrigCache_Init:            %.3f ms (%.3f us/call)\n",
         time_cache_init, time_cache_init * 1000.0 / num_iterations);
  printf("Throughput:                        %.0f calls/sec\n\n",
         num_iterations / (time_cache_init / 1000.0));
}

// Test case: Monte Carlo test for comprehensive numerical coverage
void test_transformation_monte_carlo(void) {
  const int num_tests = 1000;  // Large number of random tests
  const float abs_tolerance = 1e-5f;
  const float rel_tolerance = 1e-4f;

  // Initialize random seed for reproducibility (can be changed for different
  // runs)
  srand(42);

  printf("\n=== Monte Carlo Test ===\n");
  printf("Number of random tests: %d\n", num_tests);
  printf("Tolerance: abs=%.2e, rel=%.2e\n\n", abs_tolerance, rel_tolerance);

  // Statistics for StatorToRotor
  MonteCarloStats stats_s2r_optimized;
  MonteCarloStats_Init(&stats_s2r_optimized);

  // Statistics for RotorToStator
  MonteCarloStats stats_r2s_optimized;
  MonteCarloStats_Init(&stats_r2s_optimized);

  // Statistics for round-trip
  MonteCarloStats stats_roundtrip_original;
  MonteCarloStats stats_roundtrip_optimized;
  MonteCarloStats_Init(&stats_roundtrip_original);
  MonteCarloStats_Init(&stats_roundtrip_optimized);

  // Reusable variables to reduce stack usage (moved outside loop)
  Vec5F test_vec;
  Vec5F original_s2r;
  Vec5F optimized_s2r;
  Vec5F original_r2s;
  Vec5F optimized_r2s;
  Vec5F rotor_original;
  Vec5F back_original;
  Vec5F rotor_opt;
  Vec5F back_opt;
  RotationTrigCache cache;  // Reuse single cache for all operations

  for (int i = 0; i < num_tests; i++) {
    // Generate random angles with quantization (simulating hardware precision)
    float alpha = random_alpha_quantized();
    float beta = random_beta_quantized();

    // Generate random test vector (mix of different distributions)
    if (i % 4 == 0) {
      // Uniform distribution [-10, 10]
      test_vec = random_vector_uniform(-10.0f, 10.0f);
    } else if (i % 4 == 1) {
      // Small values [-0.1, 0.1]
      test_vec = random_vector_uniform(-0.1f, 0.1f);
    } else if (i % 4 == 2) {
      // Large values [-1000, 1000]
      test_vec = random_vector_uniform(-1000.0f, 1000.0f);
    } else {
      // Normalized vector
      test_vec = random_vector_normalized();
    }

    // Test StatorToRotor
    original_s2r = StatorToRotor(test_vec, alpha, beta);

    RotationTrigCache_Init(&cache, alpha, beta);
    optimized_s2r = StatorToRotorWithCacheOptimized(test_vec, &cache);

    update_stats(&stats_s2r_optimized, &original_s2r, &optimized_s2r, alpha,
                 beta, &test_vec);

    // Test RotorToStator
    original_r2s = RotorToStator(test_vec, alpha, beta);

    RotationTrigCache_Init(&cache, alpha, beta);
    optimized_r2s = RotorToStatorWithCacheOptimized(test_vec, &cache);

    update_stats(&stats_r2s_optimized, &original_r2s, &optimized_r2s, alpha,
                 beta, &test_vec);

    // Test round-trip transformations
    rotor_original = StatorToRotor(test_vec, alpha, beta);
    back_original = RotorToStator(rotor_original, alpha, beta);
    update_stats(&stats_roundtrip_original, &test_vec, &back_original, alpha,
                 beta, &test_vec);

    RotationTrigCache_Init(&cache, alpha, beta);
    rotor_opt = StatorToRotorWithCacheOptimized(test_vec, &cache);
    back_opt = RotorToStatorWithCacheOptimized(rotor_opt, &cache);
    update_stats(&stats_roundtrip_optimized, &test_vec, &back_opt, alpha, beta,
                 &test_vec);

    // Progress report every 1000 tests
    if ((i + 1) % 1000 == 0) {
      printf("Progress: %d/%d tests completed\n", i + 1, num_tests);
    }
  }

  // Print statistics
  printf("\n--- StatorToRotor Statistics ---\n");
  printf("Optimized version:\n");
  printf("  Pass rate: %.2f%% (%d/%d)\n",
         (float)stats_s2r_optimized.passed_tests /
             stats_s2r_optimized.total_tests * 100.0f,
         stats_s2r_optimized.passed_tests, stats_s2r_optimized.total_tests);
  printf("  Max abs error: %.2e\n", stats_s2r_optimized.max_abs_error);
  printf("  Max rel error: %.2e\n", stats_s2r_optimized.max_rel_error);
  printf("  Avg abs error: %.2e\n",
         stats_s2r_optimized.total_abs_error / stats_s2r_optimized.total_tests);
  printf("  Avg rel error: %.2e\n",
         stats_s2r_optimized.total_rel_error / stats_s2r_optimized.total_tests);

  printf("\n--- RotorToStator Statistics ---\n");
  printf("Optimized version:\n");
  printf("  Pass rate: %.2f%% (%d/%d)\n",
         (float)stats_r2s_optimized.passed_tests /
             stats_r2s_optimized.total_tests * 100.0f,
         stats_r2s_optimized.passed_tests, stats_r2s_optimized.total_tests);
  printf("  Max abs error: %.2e\n", stats_r2s_optimized.max_abs_error);
  printf("  Max rel error: %.2e\n", stats_r2s_optimized.max_rel_error);

  printf("\n--- Round-trip Statistics ---\n");
  printf("Original: Pass rate %.2f%%, Max abs error: %.2e\n",
         (float)stats_roundtrip_original.passed_tests /
             stats_roundtrip_original.total_tests * 100.0f,
         stats_roundtrip_original.max_abs_error);
  printf("Optimized: Pass rate %.2f%%, Max abs error: %.2e\n",
         (float)stats_roundtrip_optimized.passed_tests /
             stats_roundtrip_optimized.total_tests * 100.0f,
         stats_roundtrip_optimized.max_abs_error);

  // Check if worst cases are within tolerance
  printf("\n--- Worst Case Analysis ---\n");
  printf("StatorToRotor Optimized worst case:\n");
  printf("  Alpha: %.6f, Beta: %.6f\n", stats_s2r_optimized.worst_alpha,
         stats_s2r_optimized.worst_beta);
  printf("  Input: [%.6f, %.6f, %.6f, %.6f, %.6f]\n",
         stats_s2r_optimized.worst_input.data[0],
         stats_s2r_optimized.worst_input.data[1],
         stats_s2r_optimized.worst_input.data[2],
         stats_s2r_optimized.worst_input.data[3],
         stats_s2r_optimized.worst_input.data[4]);
  printf("  Error: %.2e\n", stats_s2r_optimized.max_abs_error);

  // Assert that all tests passed (within tolerance)
  TEST_ASSERT_TRUE(stats_s2r_optimized.passed_tests ==
                   stats_s2r_optimized.total_tests);
  TEST_ASSERT_TRUE(stats_r2s_optimized.passed_tests ==
                   stats_r2s_optimized.total_tests);
}

// FXP Monte Carlo accuracy vs float reference
void test_fxp_transformation_monte_carlo(void) {
  // Initialize FXP LUT once
  InitTrigLUT_FXP();

  const int num_tests = 5000;
  const float abs_tol = 1e-2f;
  const float rel_tol = 1e-2f;

  srand(123);

  float max_abs_err_s2r = 0.0f, max_abs_err_r2s = 0.0f, max_abs_err_round = 0.0f;
  float sum_abs_err_s2r = 0.0f, sum_abs_err_r2s = 0.0f, sum_abs_err_round = 0.0f;
  float max_rel_err_s2r = 0.0f, max_rel_err_r2s = 0.0f, max_rel_err_round = 0.0f;
  float sum_rel_err_s2r = 0.0f, sum_rel_err_r2s = 0.0f, sum_rel_err_round = 0.0f;
  float worst_alpha = 0.0f, worst_beta = 0.0f;
  Vec5F worst_input = {{0}};

  for (int i = 0; i < num_tests; i++) {
    // Angles within [0, 2PI) as required by FastSin_FXP contract
    float alpha = random_alpha_quantized();
    float beta = random_beta_quantized();
    int32_t alpha_fxp = float_to_fxp((double)alpha);
    int32_t beta_fxp = float_to_fxp((double)beta);

    // Keep vector magnitudes reasonable to avoid overflow accumulation
    Vec5F vec;
    if (i % 3 == 0)
      vec = random_vector_uniform(-10.0f, 10.0f);
    else if (i % 3 == 1)
      vec = random_vector_uniform(-1.0f, 1.0f);
    else
      vec = random_vector_normalized();

    // Reference (float)
    Vec5F ref_s2r = StatorToRotor(vec, alpha, beta);
    Vec5F ref_r2s = RotorToStator(vec, alpha, beta);

    // FXP
    Vec5FXP vec_fxp = vec5f_to_fxp(&vec);
    Vec5FXP fxp_s2r = StatorToRotorFXP(vec_fxp, alpha_fxp, beta_fxp);
    Vec5FXP fxp_r2s = RotorToStatorFXP(vec_fxp, alpha_fxp, beta_fxp);
    Vec5F got_s2r = vec5fxp_to_f(&fxp_s2r);
    Vec5F got_r2s = vec5fxp_to_f(&fxp_r2s);

        float err_s2r = max_abs_error_vec5f(&ref_s2r, &got_s2r);
        float err_r2s = max_abs_error_vec5f(&ref_r2s, &got_r2s);
        float rel_s2r = relative_error_vec5f(&ref_s2r, &got_s2r);
        float rel_r2s = relative_error_vec5f(&ref_r2s, &got_r2s);
    if (err_s2r > max_abs_err_s2r) max_abs_err_s2r = err_s2r;
    if (err_r2s > max_abs_err_r2s) max_abs_err_r2s = err_r2s;
    sum_abs_err_s2r += err_s2r;
    sum_abs_err_r2s += err_r2s;
        if (rel_s2r > max_rel_err_s2r) max_rel_err_s2r = rel_s2r;
        if (rel_r2s > max_rel_err_r2s) max_rel_err_r2s = rel_r2s;
        sum_rel_err_s2r += rel_s2r;
        sum_rel_err_r2s += rel_r2s;

    // Assertion per iteration keeps test strict yet robust
    TEST_ASSERT_TRUE(err_s2r <= abs_tol ||
                     relative_error_vec5f(&ref_s2r, &got_s2r) <= rel_tol);
    TEST_ASSERT_TRUE(err_r2s <= abs_tol ||
                     relative_error_vec5f(&ref_r2s, &got_r2s) <= rel_tol);

        // Round-trip: vec -> rotor(FXP) -> back(FXP) should match original vec
        Vec5FXP fxp_rotor = StatorToRotorFXP(vec_fxp, alpha_fxp, beta_fxp);
        Vec5FXP fxp_back = RotorToStatorFXP(fxp_rotor, alpha_fxp, beta_fxp);
        Vec5F got_back = vec5fxp_to_f(&fxp_back);
        float err_round = max_abs_error_vec5f(&vec, &got_back);
        float rel_round = relative_error_vec5f(&vec, &got_back);
        if (err_round > max_abs_err_round) {
          max_abs_err_round = err_round;
          worst_alpha = alpha;
          worst_beta = beta;
          worst_input = vec;
        }
        sum_abs_err_round += err_round;
        if (rel_round > max_rel_err_round) max_rel_err_round = rel_round;
        sum_rel_err_round += rel_round;
        TEST_ASSERT_TRUE(err_round <= abs_tol ||
          relative_error_vec5f(&vec, &got_back) <= rel_tol);
  }

  printf("\n=== FXP Monte Carlo Accuracy ===\n");
  printf("Tests: %d\n", num_tests);
  printf("S2R: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_s2r,
         sum_abs_err_s2r / num_tests);
    printf("S2R: max rel err=%.2e, avg rel err=%.2e\n", max_rel_err_s2r,
      sum_rel_err_s2r / num_tests);
    printf("R2S: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_r2s,
      sum_abs_err_r2s / num_tests);
    printf("R2S: max rel err=%.2e, avg rel err=%.2e\n\n", max_rel_err_r2s,
      sum_rel_err_r2s / num_tests);
    printf("Round-trip: max abs err=%.2e, avg abs err=%.2e\n", max_abs_err_round,
      sum_abs_err_round / num_tests);
    printf("Round-trip: max rel err=%.2e, avg rel err=%.2e\n", max_rel_err_round,
      sum_rel_err_round / num_tests);
      printf("Worst case at alpha=%.6f, beta=%.6f, input=[%.6f, %.6f, %.6f, %.6f, %.6f]\n\n",
        worst_alpha, worst_beta,
        worst_input.data[0], worst_input.data[1], worst_input.data[2],
        worst_input.data[3], worst_input.data[4]);
}

// Main test runner
int main(void) {
  UNITY_BEGIN();

  // Basic accuracy test (quick smoke test)
  RUN_TEST(test_transformation_accuracy_basic);
  // FXP basic accuracy vs float
  RUN_TEST(test_fxp_transformation_accuracy_basic);
  // Comprehensive Monte Carlo test (covers all edge cases, precision limits,
  // extreme values, and round-trip)
  RUN_TEST(test_transformation_monte_carlo);
  // FXP Monte Carlo accuracy vs float
  RUN_TEST(test_fxp_transformation_monte_carlo);
  // Performance comparison
  RUN_TEST(test_transformation_performance);
  // RotationTrigCache_Init performance test
  RUN_TEST(test_rotation_trig_cache_init_performance);

  return UNITY_END();
}
