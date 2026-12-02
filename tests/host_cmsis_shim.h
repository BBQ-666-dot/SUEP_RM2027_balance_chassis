#ifndef HOST_CMSIS_SHIM_H
#define HOST_CMSIS_SHIM_H

#include <stdint.h>

/*
 * Host-only shim for the CMSIS DSP header. The integration test only uses
 * floating-point code paths; these integer helpers exist so arm_math.h can be
 * parsed by a desktop compiler.
 */

static inline int32_t __SMUAD(int32_t x, int32_t y)
{
    return x + y;
}

static inline int32_t __SMLALD(int32_t x, int32_t y, int32_t acc)
{
    return x + y + acc;
}

static inline int32_t __QADD(int32_t x, int32_t y)
{
    return x + y;
}

static inline int32_t __QSUB(int32_t x, int32_t y)
{
    return x - y;
}

#endif
