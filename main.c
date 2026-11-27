
#include "stm32f4xx.h"

#include "motor.h"
#include "motor2.h"
#include "encoder.h"
#include "encoder2.h"
#include "delay.h"
#include "data_logger.h"
#include "pid.h"

/* =====================================
   DIEU KHIEN TOC DO 2 BANH, CO CHIEU TIEN / LUI (PI CO DAU)

   - Toc do dat co dau: duong = banh quay tien, am = banh quay lui.
   - PI dau ra tu -DUTY_LIMIT den +DUTY_LIMIT:
       u > 0  -> cap PWM chieu tien
       u < 0  -> cap PWM chieu lui
     Khi can giam toc, u doi dau va dong co chay nguoc de ham.
   - He so PI lay tu motor_id_pid_4runs.m: nhan dang ca chieu tien va lui,
     dung 1 bo he so chung cho 2 chieu (chenh lech 2 chieu nho).

   Moi chu ky 50 ms:
     1. Cho den moc thoi gian (khong troi)
     2. Encoder_Update() + Encoder2_Update()
     3. PI cho tung banh, ap dung duty cho chu ky ke tiep
     4. Ghi log cua 1 banh (LOG_WHEEL), duty co dau

   Ghi log: duty_percent la so co dau (duong = tien, am = lui). Neu cot nay
   ra so rat lon (4294967xxx) trong CSV, sua SaveLog.ini in bang %d voi ep
   kieu (int).
   ===================================== */

/* Banh duoc ghi log: 1 hoac 2 (chay 2 lan de co du lieu hai banh) */
#define LOG_WHEEL           1

/* He so PI chung cho 2 chieu (motor_id_pid_4runs.m, TB hinh hoc tien/lui) */
#define W1_KP               0.2498f
#define W1_KI               1.2462f
#define W2_KP               0.2863f
#define W2_KI               1.5221f

/* Chieu: kiem tra truoc khi chay (xem phan "Kiem tra chieu" ben duoi)
   *_DRIVE_DIR = +1: u > 0 goi ham Forward, tien thi xe tien
               = -1: u > 0 goi ham Reverse (banh gan nguoc chieu)
   *_SPEED_DIR = +1: Encoder doc duong khi u > 0
               = -1: Encoder doc am khi u > 0 */
#define W1_DRIVE_DIR        1
#define W1_SPEED_DIR        1
#define W2_DRIVE_DIR        1
#define W2_SPEED_DIR        1

/* Gioi han duty (%). Khi thu lan dau nen dat thap hon (vi du 70) de han che
   dong khi dao chieu o toc do cao. */
#define DUTY_LIMIT          70.0f

/* Toc do duoi muc nay va toc do dat = 0: coi nhu dung, tha troi, reset PI */
#define STOP_SPEED_RPM      5.0f

/* Neu duty cham gioi han ma banh quay nguoc chieu keo tu 1.5 s thi dung
   toan bo (nhieu kha nang sai dau SPEED_DIR hoac DRIVE_DIR) */
#define FAULT_SAMPLES       30U

/* ---- Ke hoach toc do dat (rpm, co dau) cho ca hai banh ---- */
typedef struct
{
    float    ref_rpm;
    uint32_t duration_ms;

} Step_t;

static const Step_t profile[] =
{
    {    0.0f, 1000U },
    {  100.0f, 3000U },
    {  150.0f, 3000U },
    {    0.0f, 2000U },
    { -100.0f, 3000U },
    { -150.0f, 3000U },
    {    0.0f, 2000U },
    {  100.0f, 3000U },
    { -100.0f, 3000U },     /* dao chieu truc tiep */
    {    0.0f, 2000U }
};

#define NUM_STEPS   (sizeof(profile) / sizeof(profile[0]))

/* Tong thoi gian = 22 s -> 440 mau */
#define TOTAL_SAMPLES_MS    (1000U + 3000U + 3000U + 2000U + 3000U + 3000U \
                             + 2000U + 3000U + 3000U + 2000U)
#define TOTAL_SAMPLES       (TOTAL_SAMPLES_MS / ENCODER_SAMPLE_TIME_MS)

/* Loi bien dich neu buffer log khong du */
typedef char log_buffer_size_check[(TOTAL_SAMPLES <= LOG_MAX_SAMPLES) ? 1 : -1];

static PI_Controller_t pi[2];
static uint32_t        fault_count[2];

static uint32_t log_time_ms = 0;
static uint32_t next_tick = 0;


static float absf(float x)
{
    return (x < 0.0f) ? -x : x;
}


static void Stop_All(void)
{
    Motor_Stop();
    Motor2_Stop();
}


/* Cho den moc lay mau ke tiep (chong troi thoi gian) */
static void Wait_Next_Sample(void)
{
    next_tick += ENCODER_SAMPLE_TIME_MS;

    while ((int32_t)(Delay_GetTick() - next_tick) < 0)
    {
        /* Wait */
    }
}


/* Doi ca hai dong co dung han truoc khi bat dau. Toi da 10 s. */
static void Wait_Until_Stopped(void)
{
    uint32_t still = 0;
    uint32_t guard = 0;

    Stop_All();

    next_tick = Delay_GetTick();

    while ((still < 10U) && (guard < 200U))
    {
        Wait_Next_Sample();

        Encoder_Update();
        Encoder2_Update();

        if ((Encoder_Delta  >= -1) && (Encoder_Delta  <= 1) &&
            (Encoder2_Delta >= -1) && (Encoder2_Delta <= 1))
        {
            still++;
        }
        else
        {
            still = 0;
        }

        guard++;
    }
}


/* Ap dung dau ra u (co dau, theo quy uoc banh duong = tien) cho banh w (0/1) */
static void Wheel_Apply(uint32_t w, float u)
{
    float   v;
    uint8_t duty;

    v = (w == 0U) ? (float)W1_DRIVE_DIR * u : (float)W2_DRIVE_DIR * u;

    duty = (uint8_t)(absf(v) + 0.5f);

    if (duty == 0U)
    {
        if (w == 0U) { Motor_Stop(); } else { Motor2_Stop(); }
    }
    else if (v > 0.0f)
    {
        if (w == 0U) { Motor_Forward(duty); } else { Motor2_Forward(duty); }
    }
    else
    {
        if (w == 0U) { Motor_Reverse(duty); } else { Motor2_Reverse(duty); }
    }
}


/* Chay mot doan voi toc do dat khong doi, cho ca hai banh */
static void Run_Step(float ref_rpm, uint32_t duration_ms)
{
    uint32_t samples = duration_ms / ENCODER_SAMPLE_TIME_MS;
    float    speed[2];
    float    u[2];
    int32_t  delta_log;
    uint32_t w;

    while (samples > 0U)
    {
        samples--;

        Wait_Next_Sample();

        /* Toc do trung binh cua chu ky vua qua, theo quy uoc banh duong = tien */
        Encoder_Update();
        Encoder2_Update();

        speed[0] = (float)W1_SPEED_DIR * Encoder_Speed_RPM;
        speed[1] = (float)W2_SPEED_DIR * Encoder2_Speed_RPM;

        for (w = 0U; w < 2U; w++)
        {
            if ((absf(ref_rpm) < 1.0f) && (absf(speed[w]) < STOP_SPEED_RPM))
            {
                PI_Reset(&pi[w]);
                u[w] = 0.0f;
            }
            else
            {
                u[w] = PI_Update(&pi[w], ref_rpm, speed[w]);
            }

            /* Bao ve sai dau: duty cham gioi han ma banh quay nguoc chieu keo dai */
            if ((absf(u[w]) >= (DUTY_LIMIT - 0.5f)) && ((u[w] * speed[w]) < 0.0f))
            {
                fault_count[w]++;
            }
            else
            {
                fault_count[w] = 0U;
            }

            if (fault_count[w] >= FAULT_SAMPLES)
            {
                Stop_All();
                Motor_Log_Finished = 1;
                while (1)
                {
                    __NOP();   /* dung han: kiem tra SPEED_DIR / DRIVE_DIR */
                }
            }

            Wheel_Apply(w, u[w]);
        }

        /* Ghi log cua banh LOG_WHEEL */
        log_time_ms += ENCODER_SAMPLE_TIME_MS;

#if (LOG_WHEEL == 1)
        delta_log = (int32_t)W1_SPEED_DIR * Encoder_Delta;
        w = 0U;
#else
        delta_log = (int32_t)W2_SPEED_DIR * Encoder2_Delta;
        w = 1U;
#endif

        DataLogger_Record(
            log_time_ms,
            (uint32_t)(int32_t)((u[w] >= 0.0f) ? (u[w] + 0.5f) : (u[w] - 0.5f)),
            delta_log,
            speed[w]
        );

        if (Motor_Log_Finished)
        {
            Stop_All();
            return;
        }
    }
}


/* =====================================
   MAIN
   ===================================== */

int main(void)
{
    uint32_t i;
    float    ts = (float)ENCODER_SAMPLE_TIME_MS / 1000.0f;

    Delay_Init();

    Motor_Init();
    Motor2_Init();

    Encoder_Init();
    Encoder2_Init();

    DataLogger_Init();

    PI_Init(&pi[0], W1_KP, W1_KI, ts, -DUTY_LIMIT, DUTY_LIMIT);
    PI_Init(&pi[1], W2_KP, W2_KI, ts, -DUTY_LIMIT, DUTY_LIMIT);

    fault_count[0] = 0U;
    fault_count[1] = 0U;

    Wait_Until_Stopped();

    next_tick = Delay_GetTick();

    for (i = 0; i < NUM_STEPS; i++)
    {
        Run_Step(profile[i].ref_rpm, profile[i].duration_ms);

        if (Motor_Log_Finished)
        {
            break;
        }
    }

    Stop_All();

    Motor_Log_Finished = 1;

    /* Giu du lieu trong RAM.
       Bam STOP trong debugger roi go: SaveLog()  */
    while (1)
    {
        __NOP();
    }
}

/* =====================================
   KIEM TRA CHIEU (lam truoc khi chay profile)
   Voi tung banh: cho banh chay tien khoang 30% duty, mo debugger va xem
   Encoder_Speed_RPM (banh 1) hoac Encoder2_Speed_RPM (banh 2).
     - Banh quay theo huong xe tien?  Neu khong, doi DRIVE_DIR cua banh do.
     - Toc do doc duoc duong khi banh quay tien?  Neu am, doi SPEED_DIR.
   Sai dau SPEED_DIR lam PI thanh hoi tiep duong, duty chay len gioi han;
   bao ve FAULT_SAMPLES se dung chuong trinh sau khoang 1,5 s.
   ===================================== */
