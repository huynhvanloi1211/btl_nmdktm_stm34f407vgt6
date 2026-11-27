#include "ultrasonic.h"
#include "pinmap.h"

#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

/* TIM5 (32 bit, timer clock 84 MHz) chia 84 -> dem moi 1 us */
#define US_TIMER_PRESCALER   83U
#define ECHO_TIMEOUT_US      25000UL   /* ~4.3 m, du cho tam do cua HC-SR04 */

static void wait_us(uint32_t us)
{
    uint32_t start = TIM_GetCounter(ULTRASONIC_TIMER);

    while ((TIM_GetCounter(ULTRASONIC_TIMER) - start) < us)
    {
    }
}

void Ultrasonic_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_BaseInitStructure;

    RCC_AHB1PeriphClockCmd(ULTRASONIC_GPIO_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(ULTRASONIC_TIMER_RCC, ENABLE);

    /* PA2 = Trig (ra) */
    GPIO_InitStructure.GPIO_Pin   = ULTRASONIC_TRIG_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
    GPIO_Init(ULTRASONIC_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(ULTRASONIC_GPIO, ULTRASONIC_TRIG_PIN);

    /* PA3 = Echo (vao) */
    GPIO_InitStructure.GPIO_Pin   = ULTRASONIC_ECHO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
    GPIO_Init(ULTRASONIC_GPIO, &GPIO_InitStructure);

    /* TIM5 chay tu do 1 MHz lam goc thoi gian */
    TIM_BaseInitStructure.TIM_Prescaler         = US_TIMER_PRESCALER;
    TIM_BaseInitStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_BaseInitStructure.TIM_Period            = 0xFFFFFFFFU;
    TIM_BaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_BaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(ULTRASONIC_TIMER, &TIM_BaseInitStructure);
    TIM_Cmd(ULTRASONIC_TIMER, ENABLE);
}

uint32_t Ultrasonic_Measure_mm_Blocking(void)
{
    uint32_t t0, t_rise, t_fall;

    /* Xung Trig 10 us */
    GPIO_SetBits(ULTRASONIC_GPIO, ULTRASONIC_TRIG_PIN);
    wait_us(10);
    GPIO_ResetBits(ULTRASONIC_GPIO, ULTRASONIC_TRIG_PIN);

    /* Cho Echo len muc cao */
    t0 = TIM_GetCounter(ULTRASONIC_TIMER);
    while (GPIO_ReadInputDataBit(ULTRASONIC_GPIO, ULTRASONIC_ECHO_PIN) == Bit_RESET)
    {
        if ((TIM_GetCounter(ULTRASONIC_TIMER) - t0) > ECHO_TIMEOUT_US)
        {
            return ULTRASONIC_NO_ECHO;
        }
    }
    t_rise = TIM_GetCounter(ULTRASONIC_TIMER);

    /* Cho Echo xuong muc thap */
    while (GPIO_ReadInputDataBit(ULTRASONIC_GPIO, ULTRASONIC_ECHO_PIN) == Bit_SET)
    {
        if ((TIM_GetCounter(ULTRASONIC_TIMER) - t_rise) > ECHO_TIMEOUT_US)
        {
            return ULTRASONIC_NO_ECHO;
        }
    }
    t_fall = TIM_GetCounter(ULTRASONIC_TIMER);

    /* Khoang cach (mm) = do rong xung (us) * 0.343 / 2  ~  us * 343 / 2000 */
    return ((t_fall - t_rise) * 343UL) / 2000UL;
}
