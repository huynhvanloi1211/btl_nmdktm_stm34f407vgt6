#ifndef __PID1_H
#define __PID1_H

#include <stdint.h>

/* Thong so bo dieu khien PI cho Banh 1 */
#define W1_KP               0.2498f
#define W1_KI               1.2462f
#define W1_DRIVE_DIR        1
#define W1_SPEED_DIR        1

#define PID1_DUTY_LIMIT     70.0f
#define PID1_STOP_SPEED_RPM 5.0f
#define PID1_FAULT_SAMPLES  30U

typedef struct
{
    float    kp;
    float    ki;
    float    ts;
    float    out_min;
    float    out_max;
    float    integrator;
    float    last_u;
    uint32_t fault_count;
    uint8_t  fault_latched;
} PID1_State_t;

void    PID1_Init(float ts_sec);
void    PID1_Reset(void);
float   PID1_Step(float ref_rpm, float raw_speed_rpm);
float   PID1_GetLastOutput(void);
uint8_t PID1_IsFault(void);

#endif /* __PID1_H */
