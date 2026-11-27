#ifndef __PINMAP_H
#define __PINMAP_H

/* =====================================================================
   BANG CHAN STM32F407VGT6 - XE BAM DOI TUONG 3 BANH
   (dong co 1 giu nguyen cau hinh cu trong bsp.h / encoder.c)

   Chuc nang          Chan   Timer / kenh      Ghi chu
   ---------------------------------------------------------------------
   Dong co 1 IN1      PA6    TIM3_CH1 (AF2)    PWM 20 kHz  (bsp.h, giu nguyen)
   Dong co 1 IN2      PB0    TIM3_CH3 (AF2)    PWM 20 kHz  (bsp.h, giu nguyen)
   Encoder 1 A        PA0    TIM2_CH1 (AF1)    32 bit      (encoder.c, giu nguyen)
   Encoder 1 B        PA1    TIM2_CH2 (AF1)

   Dong co 2 IN1      PB8    TIM4_CH3 (AF2)    PWM 20 kHz  (motor2.c)
   Dong co 2 IN2      PB9    TIM4_CH4 (AF2)    PWM 20 kHz  (motor2.c)
   Encoder 2 A        PC6    TIM8_CH1 (AF3)    16 bit      (encoder2.c)
   Encoder 2 B        PC7    TIM8_CH2 (AF3)

   HC-SR04 Trig       PA2    GPIO ra           (hcsr04.c)
   HC-SR04 Echo       PA3    EXTI3 (2 canh)    chia ap 5 V; TIM5 (1 MHz) lam goc thoi gian
   ===================================================================== */

/* ---------- Dong co 2 (TIM4, 16 bit, APB1 84 MHz) ---------- */
#define MOTOR2_PWM_TIMER            TIM4
#define MOTOR2_PWM_TIMER_RCC        RCC_APB1Periph_TIM4
#define MOTOR2_GPIO                 GPIOB
#define MOTOR2_GPIO_RCC             RCC_AHB1Periph_GPIOB
#define MOTOR2_IN1_PIN              GPIO_Pin_8
#define MOTOR2_IN1_PIN_SOURCE       GPIO_PinSource8
#define MOTOR2_IN2_PIN              GPIO_Pin_9
#define MOTOR2_IN2_PIN_SOURCE       GPIO_PinSource9
#define MOTOR2_GPIO_AF              GPIO_AF_TIM4

/* ---------- Encoder 2 (TIM8, 16 bit, APB2) ---------- */
#define ENCODER2_TIMER              TIM8
#define ENCODER2_TIMER_RCC          RCC_APB2Periph_TIM8
#define ENCODER2_GPIO               GPIOC
#define ENCODER2_GPIO_RCC           RCC_AHB1Periph_GPIOC
#define ENCODER2_A_PIN              GPIO_Pin_6
#define ENCODER2_A_PIN_SOURCE       GPIO_PinSource6
#define ENCODER2_B_PIN              GPIO_Pin_7
#define ENCODER2_B_PIN_SOURCE       GPIO_PinSource7
#define ENCODER2_GPIO_AF            GPIO_AF_TIM8

/* ---------- HC-SR04: macro chan/timer nam trong hcsr04.h ---------- */
/* ---------- Cam bien sieu am HC-SR04 (PC0 = Trig, PC1 = Echo, TIM5 1MHz) ---------- */
#define US_GPIO_PORT                GPIOC
#define US_GPIO_CLK                 RCC_AHB1Periph_GPIOC
#define US_TRIG_PIN                 GPIO_Pin_0
#define US_ECHO_PIN                 GPIO_Pin_1

#define US_TIM                      TIM5
#define US_TIM_CLK                  RCC_APB1Periph_TIM5
#define US_TIM_PRESCALER            84U     /* APB1 Timer Clock = 84MHz -> 1 tick = 1us */
#endif
