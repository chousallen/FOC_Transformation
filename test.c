#include <stdio.h>

#include <stdint.h>

typedef int16_t q15_t;
typedef int32_t fxp16_16_t;

q15_t flt2q15(double x)
{
    return (q15_t)(x * 32768.0);
}

double q15toflt(q15_t x)
{
    return ((double)x) / 32768.0;
}

q15_t q15_mul(q15_t a, q15_t b)
{
    return (q15_t)(((int32_t)a * (int32_t)b) >> 15);
}

fxp16_16_t float_to_fxp16_16(double f)
{
    return (fxp16_16_t)(f * 65536.0);
}

double fxp16_16_to_float(fxp16_16_t fxp)
{
    return ((double)fxp) / 65536.0;
}

fxp16_16_t fxp16_16_mul(fxp16_16_t a, fxp16_16_t b)
{
    return (fxp16_16_t)(((int64_t)a * (int64_t)b) >> 16);
}

int main()
{
    double val1 = 0.1, val2 = 0.9;
    q15_t q15_a = flt2q15(val1);
    q15_t q15_b = flt2q15(val2);
    q15_t q15_result = q15_mul(q15_a, q15_b);
    printf("Q15 Multiplication: %f * %f = %f\n", val1, val2, q15toflt(q15_result));
    fxp16_16_t fxp_a = float_to_fxp16_16(val1);
    fxp16_16_t fxp_b = float_to_fxp16_16(val2);
    fxp16_16_t fxp_result = fxp16_16_mul(fxp_a, fxp_b);
    printf("Q16.16 Multiplication: %f * %f = %f\n", val1, val2, fxp16_16_to_float(fxp_result));
    return 0;
}