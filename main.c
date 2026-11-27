#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"

#include "delay.h"
#include "data_logger.h"
#include "hcsr04.h"


/* ================= MACRO C?U HÌNH LED ================= */
#define LED_GPIO_PORT       GPIOD
#define LED_GPIO_CLK        RCC_AHB1Periph_GPIOD
#define LED_UNDER_1M_PIN    GPIO_Pin_14     // Du?i 1m nháy PD14
#define LED_OVER_1M_PIN     GPIO_Pin_15     // Trên 1m nháy PD15

#define DISTANCE_THRESHOLD  100.0f          // Ngu?ng 1m = 100cm

/* ================= MACRO ÐI?U KHI?N LED ================= */
#define LED_PD14_TOGGLE()   GPIO_ToggleBits(LED_GPIO_PORT, LED_UNDER_1M_PIN)
#define LED_PD14_OFF()      GPIO_ResetBits(LED_GPIO_PORT, LED_UNDER_1M_PIN)

#define LED_PD15_TOGGLE()   GPIO_ToggleBits(LED_GPIO_PORT, LED_OVER_1M_PIN)
#define LED_PD15_OFF()      GPIO_ResetBits(LED_GPIO_PORT, LED_OVER_1M_PIN)

/* Bi?n toàn c?c d? ti?n theo dõi trong Watch window khi debug */
volatile float distance = 0.0f;

/* Nguyên m?u hàm c?c b? */
static void LED_Init(void);
static void Delay_ms(uint32_t ms);

int main(void)
{
    /* Kh?i t?o h? th?ng LED và C?m bi?n siêu âm */
    LED_Init();
    Ultrasonic_Init();

    while (1)
    {
        distance = Ultrasonic_GetDistance_cm();

        if (distance > 0.0f)
        {
            if (distance >= DISTANCE_THRESHOLD)
            {
                /* Kho?ng cách trên ho?c b?ng 1m: Nháy PD15, t?t PD14 */
                LED_PD14_OFF();
                LED_PD15_TOGGLE();
            }
            else
            {
                /* Kho?ng cách du?i 1m: Nháy PD14, t?t PD15 */
                LED_PD15_OFF();
                LED_PD14_TOGGLE();
            }
        }
        else
        {
            /* C?m bi?n l?i ho?c không có tín hi?u ph?n h?i: t?t c? 2 LED */
            LED_PD14_OFF();
            LED_PD15_OFF();
        }

        Delay_ms(100);
    }
}

/**
 * @brief  Kh?i t?o chân PD14 và PD15 làm Output di?u khi?n LED
 */
static void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = LED_UNDER_1M_PIN | LED_OVER_1M_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);

    LED_PD14_OFF();
    LED_PD15_OFF();
}

/**
 * @brief  Hàm t?o tr? mili-giây tuong d?i ? xung h? th?ng 168MHz
 */
static void Delay_ms(uint32_t ms)
{
    volatile uint32_t count;
    while (ms--)
    {
        count = 42000;
        while (count--);
    }
}
