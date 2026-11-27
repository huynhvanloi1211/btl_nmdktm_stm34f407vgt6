
#ifndef __HCSR04_H
#define __HCSR04_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

/* ================= MACRO C?U HÌNH PH?N C?NG (CÁCH 2: PC0 / PC1) ================= */
#define US_GPIO_PORT        GPIOC
#define US_GPIO_CLK         RCC_AHB1Periph_GPIOC
#define US_TRIG_PIN         GPIO_Pin_0
#define US_ECHO_PIN         GPIO_Pin_1

#define US_TIM              TIM2
#define US_TIM_CLK          RCC_APB1Periph_TIM2
#define US_TIM_PRESCALER    84      // APB1 Timer Clock = 84MHz -> 84MHz / 84 = 1MHz (1us/tick)

/* ================= MACRO THÔNG S? ÐO LU?NG ================= */
#define US_TIMEOUT_US       30000   // Timeout 30ms (~5m) tránh treo MCU khi m?t tín hi?u Echo
#define US_SOUND_SPEED_CM   0.0343f // V?n t?c âm thanh: 343 m/s = 0.0343 cm/us

/* ================= MACRO ÐI?U KHI?N CHÂN ================= */
#define US_TRIG_HIGH()      GPIO_SetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_TRIG_LOW()       GPIO_ResetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_ECHO_READ()      GPIO_ReadInputDataBit(US_GPIO_PORT, US_ECHO_PIN)

/* ================= NGUYÊN M?U HÀM ================= */
void Ultrasonic_Init(void);
float Ultrasonic_GetDistance_cm(void);

#ifdef __cplusplus
}
#endif

#endif /* __ULTRASONIC_H */
