
#ifndef __PID_H
#define __PID_H

#include "stm32f4xx.h"

/* =========================================
   BO DIEU KHIEN PI ROI RAC
   u(k) = Kp*e(k) + I(k)
   I(k) = I(k-1) + Ki*Ts*e(k)
   Dau ra bi gioi han [out_min, out_max], co chong windup.
   ========================================= */

typedef struct
{
    float Kp;
    float Ki;
    float Ts;           /* chu ky dieu khien (s) */
    float out_min;
    float out_max;
    float integral;     /* thanh phan tich phan */

} PI_Controller_t;

void  PI_Init(PI_Controller_t *pi,
              float kp, float ki, float ts,
              float out_min, float out_max);

void  PI_Reset(PI_Controller_t *pi);

/* Goi dung 1 lan moi chu ky. Tra ve dau ra da gioi han. */
float PI_Update(PI_Controller_t *pi, float ref, float meas);

#endif
