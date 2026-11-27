#include "motor2.h"
#include "pinmap.h"
#include "bsp.h"   /* MOTOR_PWM_PRESCALER, MOTOR_PWM_PERIOD, MOTOR_PWM_MAX */

#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

static uint32_t duty_to_compare(uint8_t duty_percent)
{
    if (duty_percent > 100U)
    {
        duty_percent = 100U;
    }

    return ((uint32_t)duty_percent * MOTOR_PWM_MAX) / 100U;
}

void Motor2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_BaseInitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /* Clocks */
    RCC_AHB1PeriphClockCmd(MOTOR2_GPIO_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(MOTOR2_PWM_TIMER_RCC, ENABLE);

    /* PB8 = TIM4_CH3 (IN1), PB9 = TIM4_CH4 (IN2) */
    GPIO_PinAFConfig(MOTOR2_GPIO, MOTOR2_IN1_PIN_SOURCE, MOTOR2_GPIO_AF);
    GPIO_PinAFConfig(MOTOR2_GPIO, MOTOR2_IN2_PIN_SOURCE, MOTOR2_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin   = MOTOR2_IN1_PIN | MOTOR2_IN2_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
    GPIO_Init(MOTOR2_GPIO, &GPIO_InitStructure);

    /* Time base: giong TIM3 cua dong co 1 (20 kHz) */
    TIM_BaseInitStructure.TIM_Prescaler         = MOTOR_PWM_PRESCALER;
    TIM_BaseInitStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_BaseInitStructure.TIM_Period            = MOTOR_PWM_PERIOD;
    TIM_BaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_BaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR2_PWM_TIMER, &TIM_BaseInitStructure);

    /* PWM mode, kenh 3 va kenh 4 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC3Init(MOTOR2_PWM_TIMER, &TIM_OCInitStructure);
    TIM_OC4Init(MOTOR2_PWM_TIMER, &TIM_OCInitStructure);

    TIM_OC3PreloadConfig(MOTOR2_PWM_TIMER, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(MOTOR2_PWM_TIMER, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR2_PWM_TIMER, ENABLE);

    TIM_Cmd(MOTOR2_PWM_TIMER, ENABLE);

    Motor2_Stop();
}

/* Quay thuan: PWM tren IN1, IN2 = 0 (giong Motor_Forward cua dong co 1) */
void Motor2_Forward(uint8_t duty_percent)
{
    TIM_SetCompare4(MOTOR2_PWM_TIMER, 0);
    TIM_SetCompare3(MOTOR2_PWM_TIMER, duty_to_compare(duty_percent));
}

/* Quay nguoc: PWM tren IN2, IN1 = 0 */
void Motor2_Reverse(uint8_t duty_percent)
{
    TIM_SetCompare3(MOTOR2_PWM_TIMER, 0);
    TIM_SetCompare4(MOTOR2_PWM_TIMER, duty_to_compare(duty_percent));
}

/* Tha troi: IN1 = IN2 = 0 (giong Motor_Stop cua dong co 1) */
void Motor2_Stop(void)
{
    TIM_SetCompare3(MOTOR2_PWM_TIMER, 0);
    TIM_SetCompare4(MOTOR2_PWM_TIMER, 0);
}
