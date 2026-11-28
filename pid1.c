#include "pid1.h"
#include "motor.h"

static PID1_State_t pid1;

static float PID1_Absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float PID1_MapMinDuty(float mag_u, float min_duty)
{
    float span_in;
    float span_out;
    float norm;

    if (mag_u <= 0.5f)
    {
        return 0.0f;
    }

    if ((mag_u >= PID1_DUTY_LIMIT) || (min_duty >= PID1_DUTY_LIMIT))
    {
        return PID1_DUTY_LIMIT;
    }

    span_in  = PID1_DUTY_LIMIT - 0.5f;
    span_out = PID1_DUTY_LIMIT - min_duty;
    norm     = (mag_u - 0.5f) / span_in;

    return min_duty + (norm * span_out);
}

static float PID1_UpdateTrapezoid(float current_rpm, float goal_rpm, float dt_sec)
{
    float step_up;
    float step_down;
    float diff;

    step_up   = pid1.accel_rpm_per_sec * dt_sec;
    step_down = pid1.decel_rpm_per_sec * dt_sec;
    diff      = goal_rpm - current_rpm;

    if (diff > 0.0f)
    {
        if (diff > step_up)
        {
            current_rpm += step_up;
        }
        else
        {
            current_rpm = goal_rpm;
        }
    }
    else if (diff < 0.0f)
    {
        if ((-diff) > step_down)
        {
            current_rpm -= step_down;
        }
        else
        {
            current_rpm = goal_rpm;
        }
    }

    return current_rpm;
}

static void PID1_ApplyMotor(float u)
{
    float   mag_u;
    float   min_duty;
    float   comp_mag;
    float   v;
    uint8_t duty;

    mag_u = PID1_Absf(u);
    if (mag_u <= 0.5f)
    {
        Motor_Stop();
        return;
    }

    min_duty = (u >= 0.0f) ? PID1_MIN_DUTY_FWD : PID1_MIN_DUTY_REV;
    comp_mag = PID1_MapMinDuty(mag_u, min_duty);
    v        = (float)W1_DRIVE_DIR * ((u >= 0.0f) ? comp_mag : -comp_mag);
    duty     = (uint8_t)(PID1_Absf(v) + 0.5f);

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

void PID1_Init(float ts_sec, float accel_rpm_s, float decel_rpm_s)
{
    pid1.kp                = W1_KP;
    pid1.ki                = W1_KI;
    pid1.ts                = ts_sec;
    pid1.out_min           = -PID1_DUTY_LIMIT;
    pid1.out_max           = PID1_DUTY_LIMIT;
    pid1.accel_rpm_per_sec = accel_rpm_s;
    pid1.decel_rpm_per_sec = decel_rpm_s;
    pid1.fault_count       = 0U;
    pid1.fault_latched     = 0U;
    PID1_Reset();
}

void PID1_Reset(void)
{
    pid1.integrator  = 0.0f;
    pid1.last_u      = 0.0f;
    pid1.profile_rpm = 0.0f;
}

void PID1_ForceStop(void)
{
    Motor_Stop();
    PID1_Reset();
}

float PID1_Step(float goal_rpm, float raw_speed_rpm)
{
    float speed;
    float error;
    float p_term;
    float i_candidate;
    float u;

    if (pid1.fault_latched != 0U)
    {
        Motor_Stop();
        pid1.last_u      = 0.0f;
        pid1.profile_rpm = 0.0f;
        return 0.0f;
    }

    speed = (float)W1_SPEED_DIR * raw_speed_rpm;
    pid1.profile_rpm = PID1_UpdateTrapezoid(pid1.profile_rpm, goal_rpm, pid1.ts);

    if ((PID1_Absf(goal_rpm) < 0.5f) &&
        (PID1_Absf(pid1.profile_rpm) < PID1_STOP_DEADBAND_RPM) &&
        (PID1_Absf(speed) < PID1_STOP_SPEED_RPM))
    {
        PID1_Reset();
        Motor_Stop();
        return 0.0f;
    }

    error       = pid1.profile_rpm - speed;
    p_term      = pid1.kp * error;
    i_candidate = pid1.integrator + (pid1.ki * pid1.ts * error);
    u           = p_term + i_candidate;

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
        pid1.last_u      = 0.0f;
        pid1.profile_rpm = 0.0f;
        return 0.0f;
    }

    PID1_ApplyMotor(u);
    pid1.last_u = u;
    return u;
}

float PID1_GetProfileRPM(void)
{
    return pid1.profile_rpm;
}

float PID1_GetLastOutput(void)
{
    return pid1.last_u;
}

uint8_t PID1_IsFault(void)
{
    return pid1.fault_latched;
}
