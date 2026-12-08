/*
 *  Copyright 2010 by Texas Instruments Incorporated.
 *  All rights reserved. Property of Texas Instruments Incorporated.
 *  Restricted rights to use, duplicate or disclose this code are
 *  granted through contract.
 *
 */
/***************************************************************************/
/*                                                                         */
/*     H E L L O . C                                                       */
/*                                                                         */
/*     Sine generator - polynomial approximation                           */
/*                                                                         */
/*     left channel  ... polynomial approximation (fixed-point)            */
/*     right channel ... library sin() as reference                        */
/*     DIP 2         ... switch FREQ_A / FREQ_B (LED 2)                    */
/*     LED 3         ... blinks while running                              */
/*                                                                         */
/***************************************************************************/

#include <std.h>

#include <log.h>
#include <sts.h>
#include <clk.h>

#include <stdlib.h>
#include <math.h>
#include <stdio.h>

#include "sin_poly.h"

#ifdef SIMULATOR

/* Simulated DIP switches and LEDs */

#define DSK6416_DIP_get(k)      (dip[k] > 0)
#define DSK6416_LED_on(k)       (led[k] = 1)
#define DSK6416_LED_off(k)      (led[k] = 0)
#define DSK6416_LED_toggle(k)   (led[k] = led[k] ? 0 : 1)

void DSK6416_init(void)     {}
Int16 DSK6416_getVersion()  {return 1;}
void DSK6416_DIP_init(void) {}
void DSK6416_LED_init(void) {}

char led[4] = {0};
char dip[4] = {0};

#else

#include <dsk6416.h>
#include <dsk6416_led.h>
#include <dsk6416_dip.h>

#endif

#include "hellocfg.h"

#include "aic23.h"

static AIC23_ConfigTab CodecCfg = AIC23_DEFAULTCONFIG;

#define FREQ_A      440         /* Hz */
#define FREQ_B      1000        /* Hz */
#define AMPLITUDE   16384       /* Q15, half scale */
#define TWO_PI      6.283185307179586

SinGen genLeft;                 /* global so it can be changed from the debugger */

void tskProcess( void)
{
    static Int32 sample;
    Int32 left, right;
    Uint32 hz, curHz = FREQ_A;
    double refPhase = 0, refStep;

    sin_init(&genLeft, curHz, AMPLITUDE);

    //Cosine gen
    // genLeft.phase = 1UL << 30; // +pi/2

    refStep = TWO_PI * curHz / SIN_FS;

    while( 1)
    {
        /* read only to sync with the codec sample rate */
        AIC23_Read( &sample);

#ifdef SIMULATOR
        IRQ_set(IRQ_EVT_RINT2);
        IRQ_set(IRQ_EVT_XINT2);
#endif

        hz = !DSK6416_DIP_get(2) ? FREQ_B : FREQ_A;
        if (hz != curHz) {
            curHz = hz;
            sin_set_freq_hz(&genLeft, hz);
            refStep = TWO_PI * hz / SIN_FS;
            if (hz == FREQ_B)
                DSK6416_LED_on(2);
            else
                DSK6416_LED_off(2);
        }

        STS_set(&STS_left, CLK_gethtime());
        left = sin_next(&genLeft);
        STS_delta(&STS_left, CLK_gethtime());

        STS_set(&STS_right, CLK_gethtime());
        right = (Int16)(AMPLITUDE * sin(refPhase));
        refPhase += refStep;
        if (refPhase >= TWO_PI)
            refPhase -= TWO_PI;
        STS_delta(&STS_right, CLK_gethtime());

        sample = _extu( right, 16, 16);
        sample = sample | _extu( left, 16, 0);

        AIC23_Write( sample);
    }
}


/* print cycles per sample of both methods */
void tskStat( void)
{
    while( 1){
#ifdef SIMULATOR
        TSK_sleep(100);
#else
        TSK_sleep(10000);
#endif
        printf( "Narocnost polynom/sin() %d/%d\n",
                (int)(STS_left.acc / STS_left.num), (int)(STS_right.acc / STS_right.num));
        fflush(stdout);
    }
}


void idlLive( void){
    static int count = 0;

    if( 500000 > ++count)
        return;

    DSK6416_LED_toggle(3);
    count = 0;
}

/*
 *  ======== main ========
 */
Void main()
{
    int ver;
    double errFixed;

    LOG_printf(&trace, "hello world!");

    CSL_init();
    DSK6416_init();
    DSK6416_DIP_init();
    DSK6416_LED_init();

    ver = DSK6416_getVersion();
    if( 1 == ver){
        printf( "Spu�t�no v simul�toru.\n");
#ifndef SIMULATOR
        printf( "V simul�toru nen� audio kodek a proto verze pro kit nebude fungovat.\n");
        exit(-1);
#endif
    } else {
        printf( "Spu�t�no v kitu verze %d.\n", ver);
#ifdef SIMULATOR
        printf( "Verzi pro simul�tor nelze spou�t�t na kitu.\n");
        exit( -1);
#endif
    }

    errFixed = sin_selftest(1024);
    printf( "Aproximace sin - max chyba %.1f LSB (1 LSB = 1/32768)\n", errFixed * 32768.0);
    printf( "Levy kanal: polynom, pravy kanal: sin(). DIP2: %d / %d Hz\n", FREQ_A, FREQ_B);
    fflush(stdout);

    if( AIC23_OpenCodec( &CodecCfg) < 0)
        exit(-1);

    AIC23_SetFreq( AIC23_FREQ_8KHZ);

    /* fall into DSP/BIOS idle loop */
    return;
}
