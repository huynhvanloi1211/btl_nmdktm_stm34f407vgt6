#include "hcsr04.h"

static volatile uint32_t us_t_start = 0;
static volatile uint8_t  us_measuring = 0;
static volatile uint8_t  us_data_ready = 0;
static volatile float    us_last_distance_cm = -1.0f;

static void Delay_us_Polled(uint32_t us)
{
    uint32_t start = TIM_GetCounter(US_TIM);
    while ((TIM_GetCounter(US_TIM) - start) < us)
    {
        /* Cho kich xung Trig 10us */
    }
}

void Ultrasonic_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_BaseInitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 1. Cap xung GPIOC, TIM5 va SYSCFG */
    RCC_AHB1PeriphClockCmd(US_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(US_TIM_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    /* 2. PC0 = Trig (Output Push-Pull) */
    GPIO_InitStructure.GPIO_Pin = US_TRIG_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(US_GPIO_PORT, &GPIO_InitStructure);
    US_TRIG_LOW();

    /* 3. PC1 = Echo (Input Pull-Down) */
    GPIO_InitStructure.GPIO_Pin = US_ECHO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(US_GPIO_PORT, &GPIO_InitStructure);

    /* 4. TIM5 dem lien tuc 1 MHz (1 us/tick) */
    TIM_BaseInitStructure.TIM_Period = 0xFFFFFFFFU;
    TIM_BaseInitStructure.TIM_Prescaler = US_TIM_PRESCALER - 1U;
    TIM_BaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_BaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_BaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(US_TIM, &TIM_BaseInitStructure);
    TIM_Cmd(US_TIM, ENABLE);

    /* 5. Gan PC1 vao EXTI_Line1 va bat ngat 2 canh */
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource1);

    EXTI_InitStructure.EXTI_Line = EXTI_Line1;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* 6. Cau hinh NVIC cho EXTI1 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void Ultrasonic_Trigger(void)
{
    us_measuring = 0;
    US_TRIG_LOW();
    Delay_us_Polled(2U);
    US_TRIG_HIGH();
    Delay_us_Polled(10U);
    US_TRIG_LOW();
}

uint8_t Ultrasonic_IsReady(void)
{
    return us_data_ready;
}

float Ultrasonic_GetLatestDistance_cm(void)
{
    us_data_ready = 0;
    return us_last_distance_cm;
}

void EXTI1_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line1) != RESET)
    {
        uint32_t now = TIM_GetCounter(US_TIM);

        if (US_ECHO_READ() == Bit_SET)
        {
            /* Canh len Echo: bat dau do */
            us_t_start = now;
            us_measuring = 1;
        }
        else
        {
            /* Canh xuong Echo: ket thuc do */
            if (us_measuring != 0U)
            {
                uint32_t pulse_us = now - us_t_start;
                us_measuring = 0;

                if (pulse_us <= US_MAX_PULSE_US)
                {
                    us_last_distance_cm =
                        ((float)pulse_us * US_SOUND_SPEED_CM) / 2.0f;
                    us_data_ready = 1;
                }
                else
                {
                    us_last_distance_cm = -1.0f;
                    us_data_ready = 0;
                }
            }
        }

        EXTI_ClearITPendingBit(EXTI_Line1);
    }
}
