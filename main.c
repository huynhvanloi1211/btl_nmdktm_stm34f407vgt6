
#include "stm32f4xx.h"

#include "motor.h"
#include "motor2.h"
#include "encoder.h"
#include "encoder2.h"
#include "delay.h"
#include "data_logger.h"

/* =====================================
   NHAN DANG DONG CO - BUOC NHAY 10%..100% DUTY
   Chon dong co va chieu quay o day:

     IDENT_MOTOR    1 hoac 2
     IDENT_REVERSE  0 = chay tien (Motor_Forward / Motor2_Forward)
                    1 = chay lui  (Motor_Reverse / Motor2_Reverse)
   Luu y: do cung dieu kien tai (nhac banh hoac de tren san) voi lan do
   chieu tien de so sanh duoc.

   Moi mau (sample) = 1 chu ky ENCODER_SAMPLE_TIME_MS:
     1. Cho den moc thoi gian ke tiep (khong troi)
     2. Encoder_Update()  -> delta/rpm TRUNG BINH trong chu ky vua qua
     3. Ghi log voi duty DANG DUOC AP DUNG trong chu ky do
   Toc do ghi nguyen dau cua encoder (khong dao dau);
   motor_id_2motors.m tu dong doi dau khi nhan dang.
	 
   ===================================== */

#define IDENT_MOTOR         1
#define IDENT_REVERSE       0
/* ---- Cau hinh thi nghiem ---- */
#define NUM_LEVELS          10U
#define INITIAL_REST_MS     2000U   /* dong co dung yen luc dau            */
#define STEP_ON_MS          5000U   /* thoi gian chay moi muc duty         */
#define STEP_REST_MS        3000U   /* nghi (duty = 0) cho dong co dung hat */

/* Tong so mau se ghi */
#define TOTAL_SAMPLES \
    ((INITIAL_REST_MS + NUM_LEVELS * (STEP_ON_MS + STEP_REST_MS)) \
     / ENCODER_SAMPLE_TIME_MS)

/* Loi bien dich neu buffer khong du (mang kich thuoc am) */
typedef char log_buffer_size_check[(TOTAL_SAMPLES <= LOG_MAX_SAMPLES) ? 1 : -1];

static const uint8_t duty_levels[NUM_LEVELS] =
{
    10, 20, 30, 40, 50, 60, 70, 80, 90, 100
};

/* Thoi gian thi nghiem lien tuc (ms), KHONG reset giua cac doan */
static uint32_t log_time_ms = 0;

/* Moc thoi gian lay mau ke tiep (SysTick ms) */
static uint32_t next_tick = 0;


/* ---- Truu tuong hoa dong co 1 / 2 ---- */
static void Ident_Drive(uint8_t duty)
{
    if (duty == 0U)
    {
#if (IDENT_MOTOR == 1)
        Motor_Stop();
#else
        Motor2_Stop();
#endif
        return;
    }

#if (IDENT_MOTOR == 1)
    #if (IDENT_REVERSE == 0)
        Motor_Forward(duty);
    #else
        Motor_Reverse(duty);
    #endif
#else
    #if (IDENT_REVERSE == 0)
        Motor2_Forward(duty);
    #else
        Motor2_Reverse(duty);
    #endif
#endif
}

static void Ident_Stop_All(void)
{
    Motor_Stop();
    Motor2_Stop();
}

static void Ident_Encoder_Update(void)
{
#if (IDENT_MOTOR == 1)
    Encoder_Update();
#else
    Encoder2_Update();
#endif
}

static int32_t Ident_Delta(void)
{
#if (IDENT_MOTOR == 1)
    return Encoder_Delta;
#else
    return Encoder2_Delta;
#endif
}

static float Ident_Speed_RPM(void)
{
#if (IDENT_MOTOR == 1)
    return Encoder_Speed_RPM;
#else
    return Encoder2_Speed_RPM;
#endif
}


void Motor_Run_Log(
    uint8_t duty,
    uint32_t duration_ms
)
{
    uint32_t samples = duration_ms / ENCODER_SAMPLE_TIME_MS;

    /* Buffer day roi thi khong chay dong co nua */
    if (Motor_Log_Finished)
    {
        Ident_Stop_All();
        return;
    }

    /* Set motor duty (ap dung cho toan bo doan nay) */
    Ident_Drive(duty);

    while (samples > 0U)
    {
        samples--;

        /* Cho den moc lay mau (chong troi thoi gian) */
        next_tick += ENCODER_SAMPLE_TIME_MS;

        while ((int32_t)(Delay_GetTick() - next_tick) < 0)
        {
            /* Wait */
        }

        /* Doc encoder: delta cua chu ky vua qua */
        Ident_Encoder_Update();

        /* Thoi diem cuoi chu ky */
        log_time_ms += ENCODER_SAMPLE_TIME_MS;

        /* Save data into RAM */
        DataLogger_Record(
            log_time_ms,
            duty,
            Ident_Delta(),
            Ident_Speed_RPM()
        );

        /* Stop if buffer is full */
        if (Motor_Log_Finished)
        {
            Ident_Stop_All();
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

    Delay_Init();

    Motor_Init();
    Motor2_Init();

    Encoder_Init();
    Encoder2_Init();

    DataLogger_Init();

    /* Bat dau lich lay mau tu bay gio */
    next_tick = Delay_GetTick();

    /* Dong co dung yen, ghi lai goc 0 */
    Motor_Run_Log(0, INITIAL_REST_MS);

    /* Buoc nhay 10% .. 100%, moi buoc co doan nghi de dong co dung hat */
    for (i = 0; i < NUM_LEVELS; i++)
    {
        Motor_Run_Log(duty_levels[i], STEP_ON_MS);

        Motor_Run_Log(0, STEP_REST_MS);
    }

    /* Finish experiment */
    Ident_Stop_All();

    Motor_Log_Finished = 1;

    /* Giu du lieu trong RAM.
       Bam STOP trong debugger roi go: SaveLog()  */
    while (1)
    {
        __NOP();
    }
}
