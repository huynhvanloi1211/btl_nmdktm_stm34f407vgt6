#include "pid2.h"
#include "motor2.h"

static PID2_State_t pid2;

static float PID2_Absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float PID2_MapMinDuty(float mag_u, float min_duty)
{
    float span_in;
    float span_out;
    float norm;

    if (mag_u <= 0.5f)
    {
        return 0.0f;
    }

    if ((mag_u >= PID2_DUTY_LIMIT) || (min_duty >= PID2_DUTY_LIMIT))
    {
        return PID2_DUTY_LIMIT;
    }

    span_in  = PID2_DUTY_LIMIT - 0.5f;
    span_out = PID2_DUTY_LIMIT - min_duty;
    norm     = (mag_u - 0.5f) / span_in;

    return min_duty + (norm * span_out);
}

static float PID2_UpdateTrapezoid(float current_rpm, float goal_rpm, float dt_sec)
{
    float step_up;
    float step_down;
    float diff;

    step_up   = pid2.accel_rpm_per_sec * dt_sec;
    step_down = pid2.decel_rpm_per_sec * dt_sec;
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

static void PID2_ApplyMotor(float u)
{
    float   mag_u;
    float   min_duty;
    float   comp_mag;
    float   v;
    uint8_t duty;

    mag_u = PID2_Absf(u);
    if (mag_u <= 0.5f)
    {
        Motor2_Stop();
        return;
    }

    min_duty = (u >= 0.0f) ? PID2_MIN_DUTY_FWD : PID2_MIN_DUTY_REV;
    comp_mag = PID2_MapMinDuty(mag_u, min_duty);
    v        = (float)W2_DRIVE_DIR * ((u >= 0.0f) ? comp_mag : -comp_mag);
    duty     = (uint8_t)(PID2_Absf(v) + 0.5f);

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

void PID2_Init(float ts_sec, float accel_rpm_s, float decel_rpm_s)
{
    pid2.kp                = W2_KP;
    pid2.ki                = W2_KI;
    pid2.ts                = ts_sec;
    pid2.out_min           = -PID2_DUTY_LIMIT;
    pid2.out_max           = PID2_DUTY_LIMIT;
    pid2.accel_rpm_per_sec = accel_rpm_s;
    pid2.decel_rpm_per_sec = decel_rpm_s;
    pid2.fault_count       = 0U;
    pid2.fault_latched     = 0U;
    PID2_Reset();
}

void PID2_Reset(void)
{
    pid2.integrator  = 0.0f;
    pid2.last_u      = 0.0f;
    pid2.profile_rpm = 0.0f;
}

void PID2_ForceStop(void)
{
    Motor2_Stop();
    PID2_Reset();
}

float PID2_Step(float goal_rpm, float raw_speed_rpm)
{
    float speed;
    float error;
    float p_term;
    float i_candidate;
    float u;

    if (pid2.fault_latched != 0U)
    {
        Motor2_Stop();
        pid2.last_u      = 0.0f;
        pid2.profile_rpm = 0.0f;
        return 0.0f;
    }

    speed = (float)W2_SPEED_DIR * raw_speed_rpm;
    pid2.profile_rpm = PID2_UpdateTrapezoid(pid2.profile_rpm, goal_rpm, pid2.ts);

    if ((PID2_Absf(goal_rpm) < 0.5f) &&
        (PID2_Absf(pid2.profile_rpm) < PID2_STOP_DEADBAND_RPM) &&
        (PID2_Absf(speed) < PID2_STOP_SPEED_RPM))
    {
        PID2_Reset();
        Motor2_Stop();
        return 0.0f;
    }

    error       = pid2.profile_rpm - speed;
    p_term      = pid2.kp * error;
    i_candidate = pid2.integrator + (pid2.ki * pid2.ts * error);
    u           = p_term + i_candidate;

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
        pid2.last_u      = 0.0f;
        pid2.profile_rpm = 0.0f;
        return 0.0f;
    }

    PID2_ApplyMotor(u);
    pid2.last_u = u;
    return u;
}

float PID2_GetProfileRPM(void)
{
    return pid2.profile_rpm;
}

float PID2_GetLastOutput(void)
{
    return pid2.last_u;
}

uint8_t PID2_IsFault(void)
{
    return pid2.fault_latched;
}
