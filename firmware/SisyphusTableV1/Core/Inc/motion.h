/*
 * motion.h
 */

#ifndef MOTION_H
#define MOTION_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ===================== CONFIG ===================== */

/* 1/8 microstep: 200*8 = 1600 steps/rev.
 * GT2 belt, 2 mm pitch. 20-tooth pulley -> 40 mm/rev -> 40 steps/mm.
 * COUNT YOUR PULLEY TEETH:  STEPS_PER_MM = 1600 / (teeth * 2)            */
#define STEPS_PER_MM      40.0f

/* Usable travel measured from the switch click point to the far hard stop.                    */
#define TRAVEL_X_MM       300.0f
#define TRAVEL_Y_MM       300.0f
#define EDGE_MARGIN_MM    5.0f    /* never go closer than this to either end */

/* Speed = time per step tick. 1000 us -> 1 kHz -> 25 mm/s at 40 steps/mm.
 * No acceleration, so start slow. If motors skip/stall, make these BIGGER. */
#define DRAW_STEP_US      1000u //microseconds
#define HOME_STEP_US      1500u //microseconds

#define HOME_BACKOFF_MM   3.0f    /* back off after the switch clicks       */
#define X_CLEAR_MM        20.0f   /* move 20 mm off the switch (code-Y = physical X) before homing */.

/* Direction calibration */
#define SWAP_XY           0
#define INVERT_X          0
#define INVERT_Y          0

/* ======================================================================= */

typedef enum {
    MOTION_OK = 0,
    MOTION_ABORTED,       /* limit switch hit unexpectedly */
    MOTION_HOME_FAIL,     /* switch never clicked, or never released       */
    MOTION_NOT_HOMED
} Motion_Status_t;

void            Motion_Init(void);
void            Motion_Enable(bool on);            /* false = motors free, loses position */
bool            Motion_IsHomed(void);
void            Motion_GetPos(float *x_mm, float *y_mm);

Motion_Status_t Motion_Home(void);                 /* Y first, then X */
Motion_Status_t Motion_MoveTo(float x_mm, float y_mm, uint32_t step_us);  /* absolute, needs homing */


typedef enum {
    PATTERN_NONE = 0, PATTERN_SPIRAL, PATTERN_ROSE, PATTERN_SPIROGRAPH, PATTERN_STAR, PATTERN_COUNT
} Pattern_Type_t;

void            Motion_CordicInit(void);
void            Motion_PolarToXY(float theta_rad, float r_norm, float max_r_mm, float *x_mm, float *y_mm);
Motion_Status_t Motion_MovePolar(float theta_rad, float r_mm, uint32_t step_us);
void            Motion_SetAutoErase(bool enable);
bool            Motion_GetAutoErase(void);
void            Motion_PatternStart(Pattern_Type_t pat);
Motion_Status_t Motion_PatternStep(uint32_t step_us, bool *finished);


#endif /* MOTION_H */
