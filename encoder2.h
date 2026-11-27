#ifndef __ENCODER2_H
#define __ENCODER2_H

#include "stm32f4xx.h"

/* Dung chung ENCODER_CPR, ENCODER_SAMPLE_TIME_MS, WHEEL_CIRCUMFERENCE trong encoder.h */

extern volatile int32_t Encoder2_Delta;        /* so xung moi chu ky lay mau (co dau) */
extern volatile int32_t Encoder2_Total_Count;  /* tong xung tu luc reset */
extern volatile float   Encoder2_Speed_RPM;    /* toc do banh 2 (rpm, co dau) */

void Encoder2_Init(void);
void Encoder2_Update(void);   /* goi moi 50 ms, cung luc voi Encoder_Update() */
void Encoder2_Reset(void);

#endif
