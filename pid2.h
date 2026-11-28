#ifndef __PID2_H
#define __PID2_H

#include <stdint.h>

#define W2_KP                   0.2863f
#define W2_KI                   1.5221f
#define W2_DRIVE_DIR            1
#define W2_SPEED_DIR            1

#define PID2_DUTY_LIMIT         70.0f
#define PID2_MIN_DUTY_FWD       20.0f
#define PID2_MIN_DUTY_REV       26.0f
#define PID2_STOP_SPEED_RPM     5.0f
#define PID2_STOP_DEADBAND_RPM  3.0f
#define PID2_FAULT_SAMPLES      30U

typedef struct
{
    float    kp;
    float    ki;
    float    ts;
    float    out_min;
    float    out_max;
    float    integrator;
    float    last_u;
    float    profile_rpm;
    float    accel_rpm_per_sec;
    float    decel_rpm_per_sec;
    uint32_t fault_count;
    uint8_t  fault_latched;
} PID2_State_t;

void    PID2_Init(float ts_sec, float accel_rpm_s, float decel_rpm_s);
void    PID2_Reset(void);
void    PID2_ForceStop(void);
float   PID2_Step(float goal_rpm, float raw_speed_rpm);
float   PID2_GetProfileRPM(void);
float   PID2_GetLastOutput(void);
uint8_t PID2_IsFault(void);

#endif /* __PID2_H */
