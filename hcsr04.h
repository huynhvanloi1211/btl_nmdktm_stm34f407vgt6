#ifndef __HCSR04_H
#define __HCSR04_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include "pinmap.h"

/* ================= THONG SO DO LUONG ================= */
#define US_MAX_PULSE_US     30000U  /* ~5m */
#define US_SOUND_SPEED_CM   0.0343f /* 343 m/s = 0.0343 cm/us */

/* ================= MACRO DIEU KHIEN CHAN ================= */
#define US_TRIG_HIGH()      GPIO_SetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_TRIG_LOW()       GPIO_ResetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_ECHO_READ()      GPIO_ReadInputDataBit(US_GPIO_PORT, US_ECHO_PIN)

/* ================= API ================= */
void Ultrasonic_Init(void);
void Ultrasonic_Trigger(void);
uint8_t Ultrasonic_IsReady(void);
float Ultrasonic_GetLatestDistance_cm(void);

#ifdef __cplusplus
}
#endif

#endif
