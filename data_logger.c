#include "data_logger.h"

Motor_Log_t      Motor_Log_Buffer[LOG_MAX_SAMPLES];
volatile uint32_t Motor_Log_Count    = 0U;
volatile uint8_t  Motor_Log_Finished = 0U;

static int32_t Round_Float_To_Int32(float x)
{
    return (int32_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

void DataLogger_Init(void)
{
    Motor_Log_Count    = 0U;
    Motor_Log_Finished = 0U;
}

void DataLogger_RecordDual(
    uint32_t time_ms,
    float    duty1_pct,
    int32_t  delta1,
    float    rpm1,
    float    duty2_pct,
    int32_t  delta2,
    float    rpm2
)
{
    uint32_t idx;

    if (Motor_Log_Finished != 0U)
    {
        return;
    }

    if (Motor_Log_Count >= LOG_MAX_SAMPLES)
    {
        Motor_Log_Finished = 1U;
        return;
    }

    idx = Motor_Log_Count;

    Motor_Log_Buffer[idx].time_ms    = time_ms;
    Motor_Log_Buffer[idx].duty1     = Round_Float_To_Int32(duty1_pct);
    Motor_Log_Buffer[idx].delta1    = delta1;
    Motor_Log_Buffer[idx].rpm1_x100 = Round_Float_To_Int32(rpm1 * 100.0f);

    Motor_Log_Buffer[idx].duty2     = Round_Float_To_Int32(duty2_pct);
    Motor_Log_Buffer[idx].delta2    = delta2;
    Motor_Log_Buffer[idx].rpm2_x100 = Round_Float_To_Int32(rpm2 * 100.0f);

    Motor_Log_Count = idx + 1U;

    if (Motor_Log_Count >= LOG_MAX_SAMPLES)
    {
        Motor_Log_Finished = 1U;
    }
}
