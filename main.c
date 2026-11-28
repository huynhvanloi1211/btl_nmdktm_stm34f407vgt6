#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32f4xx.h"
#include "delay.h"
#include "pinmap.h"
#include "bsp.h"
#include "motor.h"
#include "motor2.h"
#include "encoder.h"
#include "encoder2.h"
#include "hcsr04.h"
#include "data_logger.h"
#include "control_config.h"
#include "fuzzy_pi.h"
#include "pid1.h"
#include "pid2.h"

/* =========================================================================
 * 1. MACROS CAU HINH CHU KY & DIEU KHIEN
 * ========================================================================= */
#define FUZZY_PI_PERIOD_MS      ((uint32_t)(FUZZY_TS_S * 1000.0f))     /* 100 ms */
#define PID_LOOP_PERIOD_MS      ((uint32_t)(MOTOR_PI_TS_S * 1000.0f))  /* 50 ms  */
#define US_TRIGGER_PERIOD_MS    100U                                    /* Kich sieu am 100 ms */

#define PID1_ACCEL_RPM_S        300.0f
#define PID1_DECEL_RPM_S        300.0f
#define PID2_ACCEL_RPM_S        300.0f
#define PID2_DECEL_RPM_S        300.0f

/* =========================================================================
 * 2. BIEN TOAN CUC DE THEO DOI TRONG KEIL DEBUG WATCH WINDOW
 * ========================================================================= */
FuzzyPI           g_fuzzy_pi;

volatile uint32_t g_now_ms        = 0U;
volatile float    g_us_dist_cm    = -1.0f;
volatile float    g_distance_m    = D_REF_M;
volatile bool     g_dist_valid    = false;
volatile float    g_v_ref_mps     = 0.0f;
volatile float    g_rpm_ref       = 0.0f;

volatile float    g_rpm_meas_1    = 0.0f;
volatile float    g_rpm_meas_2    = 0.0f;
volatile int32_t  g_delta_1       = 0;
volatile int32_t  g_delta_2       = 0;

volatile float    g_pwm_cmd_1     = 0.0f;
volatile float    g_pwm_cmd_2     = 0.0f;
volatile uint8_t  g_pid1_fault    = 0U;
volatile uint8_t  g_pid2_fault    = 0U;

/* =========================================================================
 * 3. HAM KHOI TAO & DOC KHOANG CACH SIEU AM
 * ========================================================================= */
static void System_Peripherals_Init(void)
{
    Delay_Init();
    Motor_Init();
    Motor2_Init();
    Encoder_Init();
    Encoder2_Init();
    Ultrasonic_Init();
    DataLogger_Init();

    PID1_Init(MOTOR_PI_TS_S, PID1_ACCEL_RPM_S, PID1_DECEL_RPM_S);
    PID2_Init(MOTOR_PI_TS_S, PID2_ACCEL_RPM_S, PID2_DECEL_RPM_S);
    FuzzyPI_Reset(&g_fuzzy_pi);
}

static bool Read_Ultrasonic_Meters(float *out_dist_m, float *out_dist_cm)
{
    float dist_cm;

    if (Ultrasonic_IsReady() != 0U)
    {
        dist_cm = Ultrasonic_GetLatestDistance_cm();
        *out_dist_cm = dist_cm;

        if (dist_cm > 0.0f)
        {
            *out_dist_m = dist_cm / 100.0f;
            return true;
        }
    }

    return false;
}

/* =========================================================================
 * 4. HAM MAIN CHINH
 * ========================================================================= */
int main(void)
{
    uint32_t last_50ms;
    uint32_t last_100ms;
    uint32_t last_us_trig;
    float    d_tmp;
    float    cm_tmp;
    float    v_tmp;
    bool     ok_tmp;
    float    p1_tmp;
    float    p2_tmp;

    System_Peripherals_Init();

    last_50ms      = Delay_GetTick();
    last_100ms     = last_50ms;
    last_us_trig   = last_50ms;

    /* Kich xung Trigger dau tien cho HC-SR04 */
    Ultrasonic_Trigger();

    while (true)
    {
        g_now_ms = Delay_GetTick();

        /* Kich do sieu am dinh ky moi 100 ms (ngat EXTI1 tu tinh do rong Echo) */
        if ((g_now_ms - last_us_trig) >= US_TRIGGER_PERIOD_MS)
        {
            last_us_trig += US_TRIGGER_PERIOD_MS;
            Ultrasonic_Trigger();
        }

        /* Vong dieu khien ngoai chu ky 100 ms: Fuzzy-PI */
        if ((g_now_ms - last_100ms) >= FUZZY_PI_PERIOD_MS)
        {
            last_100ms += FUZZY_PI_PERIOD_MS;

            d_tmp  = g_distance_m;
            cm_tmp = g_us_dist_cm;
            (void)Read_Ultrasonic_Meters(&d_tmp, &cm_tmp);

            ok_tmp = FuzzyPI_Step(&g_fuzzy_pi, d_tmp, &v_tmp);

            g_us_dist_cm = cm_tmp;
            g_distance_m = d_tmp;
            g_dist_valid = ok_tmp;

            if (!ok_tmp)
            {
                g_v_ref_mps = 0.0f;
                g_rpm_ref   = 0.0f;
            }
            else
            {
                g_v_ref_mps = v_tmp;
                g_rpm_ref   = FuzzyPI_ToRPM(v_tmp);
            }
        }

        /* Vong dieu khien trong chu ky 50 ms: Encoder + PID1/PID2 + DataLogger */
        if ((g_now_ms - last_50ms) >= PID_LOOP_PERIOD_MS)
        {
            last_50ms += PID_LOOP_PERIOD_MS;

            Encoder_Update();
            Encoder2_Update();

            g_delta_1    = Encoder_Delta;
            g_rpm_meas_1 = Encoder_Speed_RPM;
            g_delta_2    = Encoder2_Delta;
            g_rpm_meas_2 = Encoder2_Speed_RPM;

            if (!g_dist_valid)
            {
                PID1_ForceStop();
                PID2_ForceStop();
                p1_tmp = 0.0f;
                p2_tmp = 0.0f;
            }
            else
            {
                p1_tmp = PID1_Step(g_rpm_ref, g_rpm_meas_1);
                p2_tmp = PID2_Step(g_rpm_ref, g_rpm_meas_2);
            }

            g_pwm_cmd_1  = p1_tmp;
            g_pwm_cmd_2  = p2_tmp;
            g_pid1_fault = PID1_IsFault();
            g_pid2_fault = PID2_IsFault();

            DataLogger_RecordDual(
                g_now_ms,
                g_pwm_cmd_1, g_delta_1, g_rpm_meas_1,
                g_pwm_cmd_2, g_delta_2, g_rpm_meas_2
            );
        }
    }
}
