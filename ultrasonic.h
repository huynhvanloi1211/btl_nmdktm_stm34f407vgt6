#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f4xx.h"

/* Gia tri tra ve khi khong thay vat / qua thoi gian cho */
#define ULTRASONIC_NO_ECHO   0xFFFFFFFFUL

void     Ultrasonic_Init(void);

/* Do khoang cach (mm). CHAN CHUONG TRINH toi da ~25 ms: chi dung de thu phan cung.
   Khi ghep vao vong dieu khien se thay bang ban dung ngat (khong chan). */
uint32_t Ultrasonic_Measure_mm_Blocking(void);

#endif
