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
#define US_MAX_MISS_CYCLES      3U                                      /* 300 ms mat tin hieu */
#define V_NO_TARGET_MPS         V_MAX                                   /* Khong thay vat: chay thang */

/* Doi rpm banh sang m/s: v = rpm * pi * D / 60 */
#define RPM_TO_MPS              (3.14159265f * WHEEL_DIAMETER_M / 60.0f)

#define PID1_ACCEL_RPM_S        200.0f
#define PID1_DECEL_RPM_S        250.0f
#define PID2_ACCEL_RPM_S        200.0f
#define PID2_DECEL_RPM_S        250.0f

/* Bu cheo (cross-coupling) theo sai lech quang duong hai banh.
 * e = tong xung banh 1 - tong xung banh 2 (co dau, chieu tien duong).
 * 1 xung = pi * 65 mm / 1320 = 0.155 mm quang duong banh.
 * ref1 = ref - corr, ref2 = ref + corr, corr = SYNC_KC * e.
 * Voi KC = 0.03: e giam theo hang so thoi gian ~0.75 s (cham hon vong PI
 * banh ~0.4-0.5 s de khong dao dong); 10 mm lech -> corr ~1.6 rpm.
 * Chi bu khi |ref| >= SYNC_MIN_REF_RPM (ngoai vung chet), ngoai ra dong bang e.
 * Dao/lac nhe: giam KC. Keo ve cham: tang dan toi ~0.06.
 * SYNC_ENABLE = 0 de tat bu cheo (so sanh truoc/sau). */
#define SYNC_ENABLE             1
#define SYNC_KC_RPM_PER_CNT     0.03f
#define SYNC_CORR_MAX_RPM       8.0f    /* gioi han tuyet doi */
#define SYNC_CORR_REF_FRAC      0.5f    /* va khong qua 50 % |ref| de banh khong bi dao chieu */
#define SYNC_MIN_REF_RPM        20.0f   /* |ref| nho hon (~0.07 m/s, gan vung chet):
                                         * khong bu va dong bang e */
#define SYNC_ERR_DEADBAND_CNT   13L     /* |e| <= 13 xung (~2 mm): khong bu */
#define SYNC_ERR_LIMIT_CNT      20000L  /* chan e de tranh tran khi bi giu banh */

#if (FILTER_N < 1U)
#error "FILTER_N must be >= 1"
#endif

/* =========================================================================
 * 2. BIEN TOAN CUC DE THEO DOI TRONG KEIL DEBUG WATCH WINDOW
 * ========================================================================= */
FuzzyPI           g_fuzzy_pi;

volatile uint32_t g_now_ms        = 0U;
volatile float    g_us_raw_cm     = -1.0f;
volatile float    g_us_dist_cm    = -1.0f;
volatile float    g_distance_m    = D_REF_M;
volatile bool     g_dist_valid    = false;
volatile bool     g_no_target     = true;   /* true: khong co vat, xe chay thang V_NO_TARGET_MPS */
volatile float    g_v_ref_mps     = 0.0f;
volatile float    g_rpm_ref       = 0.0f;

volatile float    g_rpm_meas_1    = 0.0f;
volatile float    g_rpm_meas_2    = 0.0f;
volatile float    g_v_robot_mps   = 0.0f;
volatile int32_t  g_delta_1       = 0;
volatile int32_t  g_delta_2       = 0;

volatile float    g_pwm_cmd_1     = 0.0f;
volatile float    g_pwm_cmd_2     = 0.0f;
volatile uint8_t  g_pid1_fault    = 0U;
volatile uint8_t  g_pid2_fault    = 0U;

volatile int32_t  g_sync_err_cnt  = 0;      /* tong xung banh 1 - banh 2 */
volatile float    g_sync_corr_rpm = 0.0f;   /* luong bu da cong/tru vao ref */
volatile float    g_rpm_ref_1     = 0.0f;   /* ref thuc dua vao PID1 */
volatile float    g_rpm_ref_2     = 0.0f;   /* ref thuc dua vao PID2 */

/* =========================================================================
 * 3. TRANG THAI BO LOC TRUNG BINH TRUOT VA MATTIN HIEU SIEU AM
 * ========================================================================= */
static float    s_us_hist_cm[FILTER_N];
static uint32_t s_us_hist_idx   = 0U;
static uint32_t s_us_hist_count = 0U;
static float    s_us_hist_sum   = 0.0f;
static uint8_t  s_us_miss_count = 0U;

static void Ultrasonic_Filter_Reset(void)
{
    uint32_t i;

    for (i = 0U; i < (uint32_t)FILTER_N; i++)
    {
        s_us_hist_cm[i] = 0.0f;
    }
    s_us_hist_idx   = 0U;
    s_us_hist_count = 0U;
    s_us_hist_sum   = 0.0f;
}

static float Ultrasonic_Filter_Update(float sample_cm)
{
    if (s_us_hist_count < (uint32_t)FILTER_N)
    {
        s_us_hist_cm[s_us_hist_count] = sample_cm;
        s_us_hist_sum += sample_cm;
        s_us_hist_count++;
    }
    else
    {
        s_us_hist_sum -= s_us_hist_cm[s_us_hist_idx];
        s_us_hist_cm[s_us_hist_idx] = sample_cm;
        s_us_hist_sum += sample_cm;
        s_us_hist_idx++;
        if (s_us_hist_idx >= (uint32_t)FILTER_N)
        {
            s_us_hist_idx = 0U;
        }
    }

    return s_us_hist_sum / (float)s_us_hist_count;
}

static bool Read_Ultrasonic_Meters(float *out_dist_m, float *out_filtered_cm, float *out_raw_cm)
{
    float raw_cm;
    float filt_cm;

    if (Ultrasonic_IsReady() != 0U)
    {
        raw_cm = Ultrasonic_GetLatestDistance_cm();
        *out_raw_cm = raw_cm;

        if (raw_cm > 0.0f)
        {
            filt_cm = Ultrasonic_Filter_Update(raw_cm);
            *out_filtered_cm = filt_cm;
            *out_dist_m = filt_cm / 100.0f;
            return true;
        }
    }

    return false;
}

/* =========================================================================
 * 3b. BU CHEO HAI BANH
 * ========================================================================= */
static float Sync_Absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* Cap nhat e tu delta encoder cua chu ky nay (goi moi 50 ms) */
static void Sync_Update(int32_t delta_1, int32_t delta_2, float rpm_ref)
{
    int32_t e;

    /* Gan vi tri can bang (ref nho, banh bam vung chet/tha troi): dong bang e,
     * khong de lech do tha troi tich lai roi bu dot ngot */
    if (Sync_Absf(rpm_ref) < SYNC_MIN_REF_RPM)
    {
        return;
    }

    e = g_sync_err_cnt +
        ((int32_t)W1_SPEED_DIR * delta_1) -
        ((int32_t)W2_SPEED_DIR * delta_2);

    if (e > SYNC_ERR_LIMIT_CNT)
    {
        e = SYNC_ERR_LIMIT_CNT;
    }
    else if (e < -SYNC_ERR_LIMIT_CNT)
    {
        e = -SYNC_ERR_LIMIT_CNT;
    }

    g_sync_err_cnt = e;
}

static void Sync_Reset(void)
{
    g_sync_err_cnt  = 0;
    g_sync_corr_rpm = 0.0f;
}

/* Tinh luong bu (rpm) tu e va ref chung */
static float Sync_Correction(float rpm_ref)
{
    float   corr;
    float   lim;
    float   abs_ref;
    int32_t e;

    abs_ref = Sync_Absf(rpm_ref);
    if ((SYNC_ENABLE == 0) || (abs_ref < SYNC_MIN_REF_RPM))
    {
        return 0.0f;
    }

    e = g_sync_err_cnt;
    if (e > SYNC_ERR_DEADBAND_CNT)
    {
        e -= SYNC_ERR_DEADBAND_CNT;
    }
    else if (e < -SYNC_ERR_DEADBAND_CNT)
    {
        e += SYNC_ERR_DEADBAND_CNT;
    }
    else
    {
        e = 0;
    }

    corr = SYNC_KC_RPM_PER_CNT * (float)e;

    lim = SYNC_CORR_REF_FRAC * abs_ref;
    if (lim > SYNC_CORR_MAX_RPM)
    {
        lim = SYNC_CORR_MAX_RPM;
    }

    if (corr > lim)
    {
        corr = lim;
    }
    else if (corr < -lim)
    {
        corr = -lim;
    }

    return corr;
}

/* =========================================================================
 * 4. KHOI TAO NGOAI VI VA BO DIEU KHIEN
 * ========================================================================= */
static void System_Peripherals_Init(void)
{
    Delay_Init();
    Motor_Init();
    Motor2_Init();
    Encoder_Init();
    Encoder2_Init();
    Ultrasonic_Init();

    Ultrasonic_Filter_Reset();
    PID1_Init(MOTOR_PI_TS_S, PID1_ACCEL_RPM_S, PID1_DECEL_RPM_S);
    PID2_Init(MOTOR_PI_TS_S, PID2_ACCEL_RPM_S, PID2_DECEL_RPM_S);
    FuzzyPI_Reset(&g_fuzzy_pi);
    Sync_Reset();
}

/* =========================================================================
 * 5. HAM MAIN CHINH
 * ========================================================================= */
int main(void)
	{
    uint32_t last_50ms;
    uint32_t last_100ms;
    uint32_t last_us_trig;
    float    d_tmp;
    float    filt_cm_tmp;
    float    raw_cm_tmp;
    float    us_echo_cm_tmp;
    uint8_t  us_echo_new_tmp;
    float    v_tmp;
    bool     ok_tmp;
    float    p1_tmp;
    float    p2_tmp;

    System_Peripherals_Init();

    last_50ms    = Delay_GetTick();
    DataLogger_Init(last_50ms);
    last_100ms   = last_50ms;
    last_us_trig = last_50ms;

    /* Luc khoi dong chua co mau: chay thang cho den khi thay vat */
    g_no_target = true;
    g_v_ref_mps = V_NO_TARGET_MPS;
    g_rpm_ref   = FuzzyPI_ToRPM(V_NO_TARGET_MPS);

    Ultrasonic_Trigger();

    while (true)
    {
        g_now_ms = Delay_GetTick();

        /* Kich do sieu am dinh ky moi 100 ms */

        if ((g_now_ms - last_us_trig) >= US_TRIGGER_PERIOD_MS)
        {
            last_us_trig += US_TRIGGER_PERIOD_MS;
            Ultrasonic_Trigger();
        }

        /* Vong dieu khien ngoai chu ky 100 ms: Fuzzy-PI */
        if ((g_now_ms - last_100ms) >= FUZZY_PI_PERIOD_MS)
        {
            bool has_new_sample;

            last_100ms += FUZZY_PI_PERIOD_MS;

            d_tmp       = 0.0f;
            filt_cm_tmp = -1.0f;
            raw_cm_tmp  = -1.0f;
            has_new_sample = Read_Ultrasonic_Meters(&d_tmp, &filt_cm_tmp, &raw_cm_tmp);

            /* Gia tri tho (truoc loc trong hcsr04.c) cho ultra.csv */
            us_echo_new_tmp = 0U;
            us_echo_cm_tmp  = Ultrasonic_GetLastRaw_cm(&us_echo_new_tmp);

            if (has_new_sample)
            {
                s_us_miss_count = 0U;
                g_us_raw_cm     = raw_cm_tmp;
                g_us_dist_cm    = filt_cm_tmp;
                g_distance_m    = d_tmp;

                /* Vua thay lai vat sau khi chay thang: reset fuzzy, giu v_ref hien tai
                 * lam diem xuat phat de xe khong bi giat ve 0 */
                if (g_no_target)
                {
                    g_no_target = false;
                    FuzzyPI_Reset(&g_fuzzy_pi);
                    g_fuzzy_pi.v_ref = g_v_ref_mps;
                }

                /* Bao ve khi vat can tien sat hoac vuot qua nguong an toan D_SAFE_M */
                if (d_tmp <= D_SAFE_M)
                {
                    FuzzyPI_Reset(&g_fuzzy_pi);
                    g_dist_valid = true;
                    g_v_ref_mps  = V_MIN;
                    g_rpm_ref    = FuzzyPI_ToRPM(V_MIN);
                }
                else
                {
                    ok_tmp       = FuzzyPI_Step(&g_fuzzy_pi, d_tmp, &v_tmp);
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
            }
            else
            {
                if (s_us_miss_count < US_MAX_MISS_CYCLES)
                {
                    s_us_miss_count++;
                }

                if (s_us_miss_count >= US_MAX_MISS_CYCLES)
                {
                    /* Mat vat (khong echo / qua xa) lien tuc 300 ms: chay thang, khong dung */
                    Ultrasonic_Filter_Reset();
                    FuzzyPI_Reset(&g_fuzzy_pi);
                    g_dist_valid = false;
                    g_no_target  = true;
                    g_v_ref_mps  = V_NO_TARGET_MPS;
                    g_rpm_ref    = FuzzyPI_ToRPM(V_NO_TARGET_MPS);
                }
            }

            /* Log khoang cach (100 ms): valid = 1 khi co mau moi va dang bam vat */
            DataLogger_RecordDistance(
                g_now_ms,
                g_distance_m,
                (uint8_t)((has_new_sample && g_dist_valid && !g_no_target) ? 1U : 0U)
            );

            /* Log sieu am (100 ms): tho vs sau loc, doc lap voi trang thai bam vat */
            DataLogger_RecordUltra(
                g_now_ms,
                us_echo_cm_tmp / 100.0f,
                us_echo_new_tmp,
                filt_cm_tmp / 100.0f,
                (uint8_t)(has_new_sample ? 1U : 0U)
            );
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

            Sync_Update(g_delta_1, g_delta_2, g_rpm_ref);

            if ((!g_dist_valid) && (!g_no_target))
            {
                PID1_ForceStop();
                PID2_ForceStop();
                Sync_Reset();
                g_rpm_ref_1 = 0.0f;
                g_rpm_ref_2 = 0.0f;
                p1_tmp = 0.0f;
                p2_tmp = 0.0f;
            }
            else
            {
                g_sync_corr_rpm = Sync_Correction(g_rpm_ref);
                g_rpm_ref_1     = g_rpm_ref - g_sync_corr_rpm;
                g_rpm_ref_2     = g_rpm_ref + g_sync_corr_rpm;

                p1_tmp = PID1_Step(g_rpm_ref_1, g_rpm_meas_1);
                p2_tmp = PID2_Step(g_rpm_ref_2, g_rpm_meas_2);
            }

            g_pwm_cmd_1  = p1_tmp;
            g_pwm_cmd_2  = p2_tmp;
            g_pid1_fault = PID1_IsFault();
            g_pid2_fault = PID2_IsFault();

            /* Mot banh loi da bi dung: bo bu cheo de khong tich e vo nghia */
            if ((g_pid1_fault != 0U) || (g_pid2_fault != 0U))
            {
                Sync_Reset();
            }

            /* Log van toc (50 ms): v_robot = trung binh 2 banh, v_target = v_ref dang ap,
             * them rpm tung banh, sai lech xung va luong bu cheo */
            g_v_robot_mps = 0.5f * (g_rpm_meas_1 + g_rpm_meas_2) * RPM_TO_MPS;
            DataLogger_RecordVelocity(
                g_now_ms,
                g_v_robot_mps,
                g_v_ref_mps,
                g_rpm_meas_1,
                g_rpm_meas_2,
                g_sync_err_cnt,
                g_sync_corr_rpm,
                (uint8_t)((g_dist_valid && !g_no_target) ? 1U : 0U)
            );
        }
    }
}
