/*
 * sin_poly.h - sine generator, 5th-degree polynomial approximation
 */
#ifndef SIN_POLY_H_
#define SIN_POLY_H_

#ifdef PC_TEST
#include <stdint.h>
typedef int16_t Int16; typedef int32_t Int32; typedef uint32_t Uint32;
#else
#include <std.h>
#endif

#define SIN_FS          8000        /* codec sample rate, must match AIC23_SetFreq() */
#define SIN_STEP_PER_HZ 536871UL    /* round(2^32 / SIN_FS) */

typedef struct {
    Uint32 phase;   /* 2^32 == 2*pi, overflow wraps for free */
    Uint32 step;    /* phase increment per sample = f/fs * 2^32 */
    Int16  amp;     /* Q15 */
} SinGen;

void  sin_init(SinGen *g, Uint32 hz, Int16 amp);
void  sin_set_freq_hz(SinGen *g, Uint32 hz);   /* hz < SIN_FS/2, phase stays continuous */
Int16 sin_next(SinGen *g);

Int16 sin_q15(Uint32 phase);                   /* phase 0..2^32 = 0..2*pi, result Q15 */

/* Max abs error vs. library sin() over n points of one period */
double sin_selftest(int n);

#endif /* SIN_POLY_H_ */
