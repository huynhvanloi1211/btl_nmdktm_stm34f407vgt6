
#include "hcsr04.h"
#include "delay.h"

/**
 * @brief  T?o tr? micro-giây chính xác b?ng TIM2
 * @param  us: Th?i gian tr? (microseconds)
 */
static void Delay_us(uint32_t us)
{
    TIM_SetCounter(US_TIM, 0);
    while (TIM_GetCounter(US_TIM) < us);
}

/**
 * @brief  Kh?i t?o chân PC0 (Trig), PC1 (Echo) và Timer 2
 */
void Ultrasonic_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

    /* 1. C?p xung Clock cho GPIOC và TIM2 */
    RCC_AHB1PeriphClockCmd(US_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(US_TIM_CLK, ENABLE);

    /* 2. C?u hình chân TRIG (PC0) - Output Push-Pull */
    GPIO_InitStructure.GPIO_Pin = US_TRIG_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(US_GPIO_PORT, &GPIO_InitStructure);

    /* 3. C?u hình chân ECHO (PC1) - Input Pull-Down */
    GPIO_InitStructure.GPIO_Pin = US_ECHO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(US_GPIO_PORT, &GPIO_InitStructure);

    /* 4. C?u hình TIM2 d?m m?i 1us */
    TIM_TimeBaseStructure.TIM_Period = 0xFFFFFFFF;
    TIM_TimeBaseStructure.TIM_Prescaler = US_TIM_PRESCALER - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(US_TIM, &TIM_TimeBaseStructure);

    /* B?t Timer */
    TIM_Cmd(US_TIM, ENABLE);

    /* Ðua chân Trig v? m?c th?p ban d?u */
    US_TRIG_LOW();
}

/**
 * @brief  Ðo kho?ng cách t? c?m bi?n siêu âm
 * @retval Kho?ng cách tính b?ng cm (Tr? v? -1.0f n?u l?i/quá t?m do)
 */
float Ultrasonic_GetDistance_cm(void)
{
    uint32_t pulse_duration = 0;

    /* Phát xung kích 10us t?i chân Trig (PC0) */
    US_TRIG_LOW();
    Delay_us(2);
    US_TRIG_HIGH();
    Delay_us(10);
    US_TRIG_LOW();

    /* Ch? chân Echo (PC1) lên m?c CAO (có ki?m tra Timeout) */
    TIM_SetCounter(US_TIM, 0);
    while (US_ECHO_READ() == Bit_RESET)
    {
        if (TIM_GetCounter(US_TIM) > US_TIMEOUT_US)
        {
            return -1.0f;
        }
    }

    /* B?t d?u do th?i gian chân Echo (PC1) gi? m?c CAO */
    TIM_SetCounter(US_TIM, 0);
    while (US_ECHO_READ() == Bit_SET)
    {
        if (TIM_GetCounter(US_TIM) > US_TIMEOUT_US)
        {
            return -1.0f;
        }
    }

    /* L?y th?i gian xung m?c cao (us) */
    pulse_duration = TIM_GetCounter(US_TIM);

    /* Tính kho?ng cách: (Th?i gian * V?n t?c âm thanh) / 2 */
    return ((float)pulse_duration * US_SOUND_SPEED_CM) / 2.0f;
}
