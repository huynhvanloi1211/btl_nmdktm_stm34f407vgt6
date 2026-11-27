#include "pid1.h"
#include "motor.h"

static PID1_State_t pid1;

static float PID1_Absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static void PID1_ApplyMotor(float u)
{
    float   v;
    uint8_t duty;

    v = (float)W1_DRIVE_DIR * u;
    duty = (uint8_t)(PID1_Absf(v) + 0.5f);

    if (duty == 0U)
    {
        Motor_Stop();
    }
    else if (v > 0.0f)
    {
        Motor_Forward(duty);
    }
    else
    {
        Motor_Reverse(duty);
    }
}

void PID1_Init(float ts_sec)
{
    pid1.kp            = W1_KP;
    pid1.ki            = W1_KI;
    pid1.ts            = ts_sec;
    pid1.out_min       = -PID1_DUTY_LIMIT;
    pid1.out_max       = PID1_DUTY_LIMIT;
    pid1.fault_count   = 0U;
    pid1.fault_latched = 0U;
    PID1_Reset();
}

void PID1_Reset(void)
{
    pid1.integrator = 0.0f;
    pid1.last_u     = 0.0f;
}

float PID1_Step(float ref_rpm, float raw_speed_rpm)
{
    float speed;
    float error;
    float p_term;
    float i_candidate;
    float u;

    if (pid1.fault_latched != 0U)
    {
        Motor_Stop();
        pid1.last_u = 0.0f;
        return 0.0f;
    }

    speed = (float)W1_SPEED_DIR * raw_speed_rpm;

    if ((PID1_Absf(ref_rpm) < 1.0f) && (PID1_Absf(speed) < PID1_STOP_SPEED_RPM))
    {
        PID1_Reset();
        u = 0.0f;
    }
    else
    {
        error = ref_rpm - speed;
        p_term = pid1.kp * error;
        i_candidate = pid1.integrator + (pid1.ki * pid1.ts * error);

        u = p_term + i_candidate;

        /* Anti-windup (clamping) */
        if (u > pid1.out_max)
        {
            u = pid1.out_max;
            if (error < 0.0f)
            {
                pid1.integrator = i_candidate;
            }
        }
        else if (u < pid1.out_min)
        {
            u = pid1.out_min;
            if (error > 0.0f)
            {
                pid1.integrator = i_candidate;
            }
        }
        else
        {
            pid1.integrator = i_candidate;
        }
    }

    /* Bao ve sai dau: duty cham gioi han ma banh quay nguoc chieu keo dai */
    if ((PID1_Absf(u) >= (PID1_DUTY_LIMIT - 0.5f)) && ((u * speed) < 0.0f))
    {
        pid1.fault_count++;
    }
    else
    {
        pid1.fault_count = 0U;
    }

    if (pid1.fault_count >= PID1_FAULT_SAMPLES)
    {
        pid1.fault_latched = 1U;
        Motor_Stop();
        pid1.last_u = 0.0f;
        return 0.0f;
    }

    PID1_ApplyMotor(u);
    pid1.last_u = u;
    return u;
}

float PID1_GetLastOutput(void)
{
    return pid1.last_u;
}

uint8_t PID1_IsFault(void)
{
    return pid1.fault_latched;
}
