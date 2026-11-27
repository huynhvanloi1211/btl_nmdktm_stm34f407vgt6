#include "encoder2.h"
#include "encoder.h"
#include "pinmap.h"

#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

volatile int32_t Encoder2_Delta       = 0;
volatile int32_t Encoder2_Total_Count = 0;
volatile float   Encoder2_Speed_RPM   = 0.0f;

/* TIM8 chi co bo dem 16 bit nen dat diem giua o 0x7FFF */
#define ENCODER2_MIDPOINT  0x7FFFU

static uint16_t encoder2_previous_count = ENCODER2_MIDPOINT;

void Encoder2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_BaseInitStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    RCC_AHB1PeriphClockCmd(ENCODER2_GPIO_RCC, ENABLE);
    RCC_APB2PeriphClockCmd(ENCODER2_TIMER_RCC, ENABLE);

    /* PC6 = TIM8_CH1, PC7 = TIM8_CH2 */
    GPIO_PinAFConfig(ENCODER2_GPIO, ENCODER2_A_PIN_SOURCE, ENCODER2_GPIO_AF);
    GPIO_PinAFConfig(ENCODER2_GPIO, ENCODER2_B_PIN_SOURCE, ENCODER2_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin   = ENCODER2_A_PIN | ENCODER2_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(ENCODER2_GPIO, &GPIO_InitStructure);

    /* Time base 16 bit */
    TIM_BaseInitStructure.TIM_Prescaler         = 0;
    TIM_BaseInitStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_BaseInitStructure.TIM_Period            = 0xFFFFU;
    TIM_BaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_BaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(ENCODER2_TIMER, &TIM_BaseInitStructure);

    /* Input capture 2 kenh, loc 6 giong encoder 1 */
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel     = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICPolarity  = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter    = 6;
    TIM_ICInit(ENCODER2_TIMER, &TIM_ICInitStructure);

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(ENCODER2_TIMER, &TIM_ICInitStructure);

    /* Che do quadrature x4 */
    TIM_EncoderInterfaceConfig(
        ENCODER2_TIMER,
        TIM_EncoderMode_TI12,
        TIM_ICPolarity_Rising,
        TIM_ICPolarity_Rising
    );

    TIM_SetCounter(ENCODER2_TIMER, ENCODER2_MIDPOINT);
    encoder2_previous_count = ENCODER2_MIDPOINT;

    TIM_Cmd(ENCODER2_TIMER, ENABLE);

    Encoder2_Delta       = 0;
    Encoder2_Total_Count = 0;
    Encoder2_Speed_RPM   = 0.0f;
}

void Encoder2_Update(void)
{
    uint16_t current_count = (uint16_t)TIM_GetCounter(ENCODER2_TIMER);

    /* Tru so nguyen 16 bit tu xu ly tran bo dem */
    int16_t delta_count = (int16_t)(current_count - encoder2_previous_count);

    encoder2_previous_count = current_count;

    Encoder2_Delta        = (int32_t)delta_count;
    Encoder2_Total_Count += (int32_t)delta_count;

    Encoder2_Speed_RPM =
        ((float)delta_count * 60000.0f) /
        ((float)ENCODER_CPR * (float)ENCODER_SAMPLE_TIME_MS);
}

void Encoder2_Reset(void)
{
    TIM_SetCounter(ENCODER2_TIMER, ENCODER2_MIDPOINT);
    encoder2_previous_count = ENCODER2_MIDPOINT;

    Encoder2_Delta       = 0;
    Encoder2_Total_Count = 0;
    Encoder2_Speed_RPM   = 0.0f;
}
