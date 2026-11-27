#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"

#include "delay.h"
#include "hcsr04.h"

/* ================= MACRO CAU HINH LED ================= */
#define LED_GPIO_PORT           GPIOD
#define LED_GPIO_CLK            RCC_AHB1Periph_GPIOD
#define LED_UNDER_1M_PIN        GPIO_Pin_14     /* Khoang cach < 100 cm */
#define LED_OVER_1M_PIN         GPIO_Pin_15     /* Khoang cach >= 100 cm */

#define DISTANCE_THRESHOLD_CM   100.0f          /* Nguong 1m = 100 cm */
#define US_TRIGGER_PERIOD_MS    100U            /* Chu ky kich do sieu am (ms) */
#define LED_BLINK_PERIOD_MS     200U            /* Chu ky nhay LED (ms) */

/* ================= MACRO DIEU KHIEN LED ================= */
#define LED_PD14_TOGGLE()       GPIO_ToggleBits(LED_GPIO_PORT, LED_UNDER_1M_PIN)
#define LED_PD14_OFF()          GPIO_ResetBits(LED_GPIO_PORT, LED_UNDER_1M_PIN)

#define LED_PD15_TOGGLE()       GPIO_ToggleBits(LED_GPIO_PORT, LED_OVER_1M_PIN)
#define LED_PD15_OFF()          GPIO_ResetBits(LED_GPIO_PORT, LED_OVER_1M_PIN)

/* Bien toan cuc de theo doi trong Watch Window khi debug */
volatile float distance_cm = -1.0f;
volatile uint32_t trigger_count = 0;
volatile uint32_t echo_ok_count = 0;

static void LED_Init(void);

int main(void)
{
    uint32_t last_trigger_tick;
    uint32_t last_led_tick;
    float d;

    SystemCoreClockUpdate();
    Delay_Init();
    LED_Init();
    Ultrasonic_Init();

    last_trigger_tick = Delay_GetTick();
    last_led_tick = Delay_GetTick();

    /* Kich do lan dau ngay khi khoi dong */
    Ultrasonic_Trigger();
    trigger_count++;

    while (1)
    {
        uint32_t now_tick = Delay_GetTick();

        /* 1. Phat xung Trig dinh ky moi 100 ms (khong chan CPU cho Echo) */
        if ((now_tick - last_trigger_tick) >= US_TRIGGER_PERIOD_MS)
        {
            last_trigger_tick = now_tick;
            Ultrasonic_Trigger();
            trigger_count++;
        }

        /* 2. Khi ngat EXTI1 do xong 1 xung Echo, cap nhat khoang cach */
        if (Ultrasonic_IsReady() != 0U)
        {
            d = Ultrasonic_GetLatestDistance_cm();
            distance_cm = d;
            if (d > 0.0f)
            {
                echo_ok_count++;
            }
        }

        /* 3. Cap nhat trang thai LED dinh ky moi 200 ms */
        if ((now_tick - last_led_tick) >= LED_BLINK_PERIOD_MS)
        {
            last_led_tick = now_tick;

            if (distance_cm > 0.0f)
            {
                if (distance_cm >= DISTANCE_THRESHOLD_CM)
                {
                    LED_PD14_OFF();
                    LED_PD15_TOGGLE();
                }
                else
                {
                    LED_PD15_OFF();
                    LED_PD14_TOGGLE();
                }
            }
            else
            {
                /* Mat tin hieu / ngoai tam do */
                LED_PD14_OFF();
                LED_PD15_OFF();
            }
        }
    }
}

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
