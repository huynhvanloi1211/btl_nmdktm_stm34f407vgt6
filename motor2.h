#ifndef __MOTOR2_H
#define __MOTOR2_H

#include "stm32f4xx.h"

void Motor2_Init(void);
void Motor2_Forward(uint8_t duty_percent);
void Motor2_Reverse(uint8_t duty_percent);
void Motor2_Stop(void);

#endif
