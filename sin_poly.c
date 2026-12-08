/*
 * sin_poly.c 
 *
 */
#include "sin_poly.h"
#include <math.h>

/* (a16 * b32 + 0x4000) >> 15 - one MPYLIR instruction on C64x, emulated on PC */
#ifdef _TMS320C6X
#define MPYLIR(a, b)  _mpylir((a), (b))
#else
#define MPYLIR(a, b)  ((Int32)(((long long)(Int16)(a) * (b) + 0x4000) >> 15))
#endif

/* Coefficients are exact in Q12, kept in Q15 (<<3) for lower rounding error */
#define C1  (12864L << 3)    /*  3.140625   */
#define C2  (   83L << 3)    /*  0.02026367 */
#define C3  (-21812L << 3)   /* -5.325196   */
#define C4  ( 2231L << 3)    /*  0.5446778  */
#define C5  ( 7374L << 3)    /*  1.800293   */

/* First quadrant, Horner scheme. x: Q15 0..16384 (= 0..0.5), returns sin(pi*x) in Q15 */
static Int16 poly_q1(Int32 x)
{
    Int32 y = C5;
    y = C4 + MPYLIR(x, y);
    y = C3 + MPYLIR(x, y);
    y = C2 + MPYLIR(x, y);
    y = C1 + MPYLIR(x, y);
    y = MPYLIR(x, y);
    if (y > 32767) y = 32767;               
    return (Int16)y;
}

/* Top 2 bits of phase = quadrant, next 14 bits = x */
Int16 sin_q15(Uint32 phase)
{
    Uint32 q, p = phase + (1UL << 15);      /* round to 14 bits */
    Int32  x;

    q = p >> 30;
    x = (Int32)((p >> 16) & 0x3FFF);

    if (q & 1)                 /* sin(pi - a) = sin(a) */
        x = 16384 - x;
    return (q & 2) ? (Int16)-poly_q1(x)   /* sin(a + pi) = -sin(a) */
                   :         poly_q1(x);
}

void sin_set_freq_hz(SinGen *g, Uint32 hz)
{
    g->step = hz * SIN_STEP_PER_HZ;        /* 4000 * 536871 < 2^32 */
}

void sin_init(SinGen *g, Uint32 hz, Int16 amp)
{
    g->phase = 0;
    g->amp   = amp;
    sin_set_freq_hz(g, hz);
}

Int16 sin_next(SinGen *g)
{
    Int16 s = sin_q15(g->phase);
    g->phase += g->step;
    return (Int16)(((Int32)s * g->amp) >> 15);
}

double sin_selftest(int n)
{
    int i;
    double err = 0, e;

    for (i = 0; i < n; i++) {
        Uint32 ph = (Uint32)((double)i / n * 4294967296.0);
        e = fabs(sin_q15(ph) / 32768.0 - sin(6.283185307179586 * i / n));
        if (e > err) err = e;
    }
    return err;
}
