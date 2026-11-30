#include "hcsr04.h"

/* ================= BIEN NOI BO GOC (GIU NGUYEN) ================= */
static volatile uint32_t us_t_start = 0;
static volatile uint8_t  us_measuring = 0;
static volatile uint8_t  us_data_ready = 0;
static volatile float    us_last_distance_cm = -1.0f;

/* ================= BIEN PHUC VU LOG GIA TRI THO ================= */
static volatile float    us_last_raw_cm = -1.0f; /* Tho, truoc gating/loc */
static volatile uint8_t  us_raw_new = 0;         /* 1: co Echo moi chua doc */

/* ================= BIEN BO LOC 2 TANG & HIEU CHUAN ================= */
static float   us_median_buf[US_MEDIAN_SIZE];
static uint8_t us_median_idx = 0;
static uint8_t us_sample_count = 0;
static float   us_filtered_cm = 0.0f;
static uint8_t us_ema_initialized = 0;
static uint8_t us_miss_count = 0;

static void Delay_us_Polled(uint32_t us)
{
    uint32_t start = TIM_GetCounter(US_TIM);
    while ((TIM_GetCounter(US_TIM) - start) < us)
    {
        /* Cho kich xung Trig 10us */
    }
}

/* Tang 2: Loc trung vi truot (triet nhieu gai dot bien) */
static float US_ComputeMedian(const float *buf, uint8_t size)
{
    float temp[US_MEDIAN_SIZE];
    uint8_t i, j;

    for (i = 0; i < size; i++)
    {
        temp[i] = buf[i];
    }

    for (i = 0; i < size - 1; i++)
    {
        for (j = 0; j < size - i - 1; j++)
        {
            if (temp[j] > temp[j + 1])
            {
                float swap = temp[j];
                temp[j] = temp[j + 1];
                temp[j + 1] = swap;
            }
        }
    }
    return temp[size / 2];
}

/* Tang 2 + 3 + 4: Median -> EMA -> Hieu chuan tuyen tinh */
static float US_FilterAndCalibrate(float raw_cm)
{
    float median_val;
    float calibrated_cm;

    us_median_buf[us_median_idx] = raw_cm;
    us_median_idx = (uint8_t)((us_median_idx + 1U) % US_MEDIAN_SIZE);
    if (us_sample_count < US_MEDIAN_SIZE)
    {
        us_sample_count++;
    }

    median_val = US_ComputeMedian(us_median_buf, us_sample_count);

    if (us_ema_initialized == 0U)
    {
        us_filtered_cm = median_val;
        us_ema_initialized = 1U;
    }
    else
    {
        us_filtered_cm = (US_EMA_ALPHA * median_val) +
                         ((1.0f - US_EMA_ALPHA) * us_filtered_cm);
    }

    calibrated_cm = (US_CAL_GAIN * us_filtered_cm) + US_CAL_OFFSET;
    return calibrated_cm;
}

static void US_ResetFilter(void)
{
    us_ema_initialized = 0;
    us_sample_count = 0;
    us_median_idx = 0;
    us_filtered_cm = 0.0f;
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

    US_ResetFilter();
}

void Ultrasonic_Trigger(void)
{
    /* Neu lan phat truoc khong co Echo quay ve (mat song hoan toan) -> tinh 1 lan miss */
    if (us_measuring != 0U)
    {
        us_measuring = 0;
        us_miss_count++;
        if (us_miss_count >= US_MAX_MISS_COUNT)
        {
            US_ResetFilter();
            us_last_distance_cm = -1.0f;
            us_data_ready = 1; /* Bao cho main biet da mat vat can (> 3m) */
        }
    }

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

float Ultrasonic_GetLastRaw_cm(uint8_t *is_new)
{
    float raw_cm;

    if (is_new != 0)
    {
        *is_new = us_raw_new;
    }
    us_raw_new = 0;
    raw_cm = us_last_raw_cm;
    return raw_cm;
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
                float raw_cm = ((float)pulse_us * US_SOUND_SPEED_CM) / 2.0f;
                us_measuring = 0;

                /* Luu gia tri tho cho log (ke ca mau bi loai o Tang 1) */
                us_last_raw_cm = raw_cm;
                us_raw_new = 1;

                /* Tang 1: Range Gating (2cm -> 320cm tho) */
                if ((pulse_us <= US_MAX_PULSE_US) &&
                    (raw_cm >= US_MIN_CM) &&
                    (raw_cm <= US_RAW_MAX_CM))
                {
                    float cal_cm = US_FilterAndCalibrate(raw_cm);
                    us_miss_count = 0;

                    if (cal_cm <= US_MAX_VALID_CM)
                    {
                        us_last_distance_cm = cal_cm;
                    }
                    else
                    {
                        /* Sau hieu chuan vuot qua 300cm (3m) -> bao ngoai tam */
                        us_last_distance_cm = -1.0f;
                    }
                    us_data_ready = 1;
                }
                else
                {
                    us_miss_count++;
                    if (us_miss_count >= US_MAX_MISS_COUNT)
                    {
                        US_ResetFilter();
                        us_last_distance_cm = -1.0f;
                        us_data_ready = 1;
                    }
                }
            }
        }

        EXTI_ClearITPendingBit(EXTI_Line1);
    }
}