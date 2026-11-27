#include "stm32f4xx.h"

#include "delay.h"
#include "motor.h"
#include "motor2.h"
#include "encoder.h"
#include "encoder2.h"
#include "hcsr04.h"
#include "pid1.h"
#include "pid2.h"

/* ================= CAU HINH NGUONG KHOANG CACH & TOC DO ================= */
#define CONTROL_PERIOD_MS       50U         /* Chu ky dieu khien toc do (ms) */
#define US_PERIOD_MS            100U        /* Chu ky kich do sieu am (ms) */

#define STOP_DISTANCE_CM        50.0f       /* Duoi 50cm -> dung; >= 50cm -> chay */
#define RUN_SPEED_RPM           120.0f      /* Toc do dat khi xe chay (RPM) */
#define AVG_WINDOW              3U          /* So mau loc trung binh truot */

/* Bien toan cuc de theo doi nhanh trong Watch Window */
volatile float    raw_distance_cm  = -1.0f;
volatile float    filt_distance_cm = -1.0f;
volatile float    target_rpm_cmd   = 0.0f;
volatile uint8_t  car_running_flag = 0U;
volatile uint32_t us_trig_count    = 0U;
volatile uint32_t us_valid_count   = 0U;

static float    dist_buf[AVG_WINDOW];
static uint8_t  dist_idx           = 0U;
static uint8_t  dist_count         = 0U;
static float    dist_sum           = 0.0f;

static uint32_t next_ctrl_tick     = 0U;
static uint32_t next_us_tick       = 0U;

static void Stop_Motors_And_Reset_PID(void)
{
    Motor_Stop();
    Motor2_Stop();
    PID1_Reset();
    PID2_Reset();
}

static void Reset_Distance_Filter(void)
{
    uint8_t i;
    dist_idx   = 0U;
    dist_count = 0U;
    dist_sum   = 0.0f;
    for (i = 0U; i < AVG_WINDOW; i++)
    {
        dist_buf[i] = 0.0f;
    }
    filt_distance_cm = -1.0f;
}

static float Update_Distance_Filter(float d_cm)
{
    if (dist_count < AVG_WINDOW)
    {
        dist_buf[dist_idx] = d_cm;
        dist_sum += d_cm;
        dist_count++;
    }
    else
    {
        dist_sum -= dist_buf[dist_idx];
        dist_buf[dist_idx] = d_cm;
        dist_sum += d_cm;
    }

    dist_idx++;
    if (dist_idx >= AVG_WINDOW)
    {
        dist_idx = 0U;
    }

    return dist_sum / (float)dist_count;
}

int main(void)
{
    float    ts_sec = (float)CONTROL_PERIOD_MS / 1000.0f;
    uint32_t now_tick;
    float    d_meas;

    SystemCoreClockUpdate();
    Delay_Init();

    Motor_Init();
    Motor2_Init();
    Encoder_Init();
    Encoder2_Init();
    Ultrasonic_Init();

    PID1_Init(ts_sec);
    PID2_Init(ts_sec);
    Reset_Distance_Filter();

    now_tick       = Delay_GetTick();
    next_ctrl_tick = now_tick + CONTROL_PERIOD_MS;

    /* Kich do sieu am lan dau */
    Ultrasonic_Trigger();
    us_trig_count++;
    next_us_tick = now_tick + US_PERIOD_MS;

    while (1)
    {
        now_tick = Delay_GetTick();

        /* 1. Kich xung sieu am dinh ky moi 100 ms */
        if ((int32_t)(now_tick - next_us_tick) >= 0)
        {
            next_us_tick += US_PERIOD_MS;
            Ultrasonic_Trigger();
            us_trig_count++;
        }

        /* 2. Doc ket qua khi ngat EXTI1 do xong Echo */
        if (Ultrasonic_IsReady() != 0U)
        {
            d_meas = Ultrasonic_GetLatestDistance_cm();
            raw_distance_cm = d_meas;

            if (d_meas > 0.0f)
            {
                us_valid_count++;
                filt_distance_cm = Update_Distance_Filter(d_meas);
            }
            else
            {
                /* Mat tin hieu hoac ngoai tam do */
                Reset_Distance_Filter();
            }
        }

        /* 3. Vong dieu khien xe dinh ky moi 50 ms */
        if ((int32_t)(now_tick - next_ctrl_tick) >= 0)
        {
            next_ctrl_tick += CONTROL_PERIOD_MS;

            Encoder_Update();
            Encoder2_Update();

            /* Kiem tra dieu kien khoang cach: < 50 cm thi dung, >= 50 cm thi chay */
            if ((filt_distance_cm > 0.0f) && (filt_distance_cm < STOP_DISTANCE_CM))
            {
                target_rpm_cmd   = 0.0f;
                car_running_flag = 0U;
                Stop_Motors_And_Reset_PID();
            }
            else if (filt_distance_cm >= STOP_DISTANCE_CM)
            {
                target_rpm_cmd   = RUN_SPEED_RPM;
                car_running_flag = 1U;

                (void)PID1_Step(target_rpm_cmd, Encoder_Speed_RPM);
                (void)PID2_Step(target_rpm_cmd, Encoder2_Speed_RPM);

                if ((PID1_IsFault() != 0U) || (PID2_IsFault() != 0U))
                {
                    Stop_Motors_And_Reset_PID();
                    while (1)
                    {
                        __NOP();
                    }
                }
            }
            else
            {
                /* Chua co du lieu hop le -> giu dung de an toan */
                target_rpm_cmd   = 0.0f;
                car_running_flag = 0U;
                Stop_Motors_And_Reset_PID();
            }
        }
    }
}
