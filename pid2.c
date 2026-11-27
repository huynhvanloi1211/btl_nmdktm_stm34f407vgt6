#include "pid2.h"
#include "motor2.h"

static PID2_State_t pid2;

static float PID2_Absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static void PID2_ApplyMotor(float u)
{
    float   v;
    uint8_t duty;

    v = (float)W2_DRIVE_DIR * u;
    duty = (uint8_t)(PID2_Absf(v) + 0.5f);

    if (duty == 0U)
    {
        Motor2_Stop();
    }
    else if (v > 0.0f)
    {
        Motor2_Forward(duty);
    }
    else
    {
        Motor2_Reverse(duty);
    }
}

void PID2_Init(float ts_sec)
{
    pid2.kp            = W2_KP;
    pid2.ki            = W2_KI;
    pid2.ts            = ts_sec;
    pid2.out_min       = -PID2_DUTY_LIMIT;
    pid2.out_max       = PID2_DUTY_LIMIT;
    pid2.fault_count   = 0U;
    pid2.fault_latched = 0U;
    PID2_Reset();
}

void PID2_Reset(void)
{
    pid2.integrator = 0.0f;
    pid2.last_u     = 0.0f;
}

float PID2_Step(float ref_rpm, float raw_speed_rpm)
{
    float speed;
    float error;
    float p_term;
    float i_candidate;
    float u;

    if (pid2.fault_latched != 0U)
    {
        Motor2_Stop();
        pid2.last_u = 0.0f;
        return 0.0f;
    }

    speed = (float)W2_SPEED_DIR * raw_speed_rpm;

    if ((PID2_Absf(ref_rpm) < 1.0f) && (PID2_Absf(speed) < PID2_STOP_SPEED_RPM))
    {
        PID2_Reset();
        u = 0.0f;
    }
    else
    {
        error = ref_rpm - speed;
        p_term = pid2.kp * error;
        i_candidate = pid2.integrator + (pid2.ki * pid2.ts * error);

        u = p_term + i_candidate;

        /* Anti-windup (clamping) */
        if (u > pid2.out_max)
        {
            u = pid2.out_max;
            if (error < 0.0f)
            {
                pid2.integrator = i_candidate;
            }
        }
        else if (u < pid2.out_min)
        {
            u = pid2.out_min;
            if (error > 0.0f)
            {
                pid2.integrator = i_candidate;
            }
        }
        else
        {
            pid2.integrator = i_candidate;
        }
    }

    /* Bao ve sai dau: duty cham gioi han ma banh quay nguoc chieu keo dai */
    if ((PID2_Absf(u) >= (PID2_DUTY_LIMIT - 0.5f)) && ((u * speed) < 0.0f))
    {
        pid2.fault_count++;
    }
    else
    {
        pid2.fault_count = 0U;
    }

    if (pid2.fault_count >= PID2_FAULT_SAMPLES)
    {
        pid2.fault_latched = 1U;
        Motor2_Stop();
        pid2.last_u = 0.0f;
        return 0.0f;
    }

    PID2_ApplyMotor(u);
    pid2.last_u = u;
    return u;
}

float PID2_GetLastOutput(void)
{
    return pid2.last_u;
}

uint8_t PID2_IsFault(void)
{
    return pid2.fault_latched;
}
