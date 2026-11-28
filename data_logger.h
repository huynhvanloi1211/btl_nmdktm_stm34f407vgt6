#ifndef __DATA_LOGGER_H
#define __DATA_LOGGER_H

#include <stdint.h>

#ifndef LOG_MAX_SAMPLES
#define LOG_MAX_SAMPLES     1000U
#endif

typedef struct
{
    uint32_t time_ms;
    int32_t  duty1;
    int32_t  delta1;
    int32_t  rpm1_x100;
    int32_t  duty2;
    int32_t  delta2;
    int32_t  rpm2_x100;
} Motor_Log_t;

extern Motor_Log_t      Motor_Log_Buffer[LOG_MAX_SAMPLES];
extern volatile uint32_t Motor_Log_Count;
extern volatile uint8_t  Motor_Log_Finished;

void DataLogger_Init(void);
void DataLogger_RecordDual(
    uint32_t time_ms,
    float    duty1_pct,
    int32_t  delta1,
    float    rpm1,
    float    duty2_pct,
    int32_t  delta2,
    float    rpm2
);

#endif /* __DATA_LOGGER_H */
		