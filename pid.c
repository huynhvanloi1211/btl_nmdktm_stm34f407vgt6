
#include "pid.h"

void PI_Init(PI_Controller_t *pi,
             float kp, float ki, float ts,
             float out_min, float out_max)
{
    pi->Kp = kp;
    pi->Ki = ki;
    pi->Ts = ts;
    pi->out_min = out_min;
    pi->out_max = out_max;
    pi->integral = 0.0f;
}


void PI_Reset(PI_Controller_t *pi)
{
    pi->integral = 0.0f;
}


float PI_Update(PI_Controller_t *pi, float ref, float meas)
{
    float e;
    float i_new;
    float u;
    float u_sat;

    e = ref - meas;

    i_new = pi->integral + pi->Ki * pi->Ts * e;

    u = pi->Kp * e + i_new;

    /* Gioi han dau ra */
    u_sat = u;

    if (u_sat > pi->out_max)
    {
        u_sat = pi->out_max;
    }
    else if (u_sat < pi->out_min)
    {
        u_sat = pi->out_min;
    }

    /* Chong windup: chi cap nhat tich phan khi dau ra chua bao hoa,
       hoac khi sai so dang keo dau ra ra khoi vung bao hoa. */
    if ((u == u_sat) ||
        (u > pi->out_max && e < 0.0f) ||
        (u < pi->out_min && e > 0.0f))
    {
        pi->integral = i_new;
    }

    return u_sat;
}
