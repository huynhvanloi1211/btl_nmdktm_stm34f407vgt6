#ifndef __PID2_H
#define __PID2_H

#include <stdint.h>

/* Thong so bo dieu khien PI cho Banh 2 */
#define W2_KP               0.2863f
#define W2_KI               1.5221f
#define W2_DRIVE_DIR        1
#define W2_SPEED_DIR        1

#define PID2_DUTY_LIMIT     70.0f
#define PID2_STOP_SPEED_RPM 5.0f
#define PID2_FAULT_SAMPLES  30U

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
} PID2_State_t;

void    PID2_Init(float ts_sec);
void    PID2_Reset(void);
float   PID2_Step(float ref_rpm, float raw_speed_rpm);
float   PID2_GetLastOutput(void);
uint8_t PID2_IsFault(void);

#endif /* __PID2_H */
