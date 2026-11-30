#include "data_logger.h"

Dist_Log_t        Dist_Log_Buffer[DIST_LOG_MAX];
volatile uint32_t Dist_Log_Count = 0U;
Vel_Log_t         Vel_Log_Buffer[VEL_LOG_MAX];
volatile uint32_t Vel_Log_Count  = 0U;
Ultra_Log_t       Ultra_Log_Buffer[ULTRA_LOG_MAX];
volatile uint32_t Ultra_Log_Count = 0U;
volatile uint8_t  Log_Finished   = 0U;

static uint32_t s_log_t0_ms = 0U;

/* Doi m (hoac m/s) sang mm (hoac mm/s), lam tron va gioi han int16 */
static int16_t To_Milli_Int16(float x)
{
    float y = x * 1000.0f;

    y = (y >= 0.0f) ? (y + 0.5f) : (y - 0.5f);
    if (y > 32767.0f)
    {
        y = 32767.0f;
    }
    else if (y < -32768.0f)
    {
        y = -32768.0f;
    }
    return (int16_t)y;
}

/* Nhan he so, lam tron va gioi han int16 */
static int16_t Scale_Int16(float x, float scale)
{
    float y = x * scale;

    y = (y >= 0.0f) ? (y + 0.5f) : (y - 0.5f);
    if (y > 32767.0f)
    {
        y = 32767.0f;
    }
    else if (y < -32768.0f)
    {
        y = -32768.0f;
    }
    return (int16_t)y;
}

static int16_t Clamp_Int16(int32_t x)
{
    if (x > 32767L)
    {
        x = 32767L;
    }
    else if (x < -32768L)
    {
        x = -32768L;
    }
    return (int16_t)x;
}

static void Update_Finished(void)
{
    if ((Dist_Log_Count >= DIST_LOG_MAX) && (Vel_Log_Count >= VEL_LOG_MAX) &&
        (Ultra_Log_Count >= ULTRA_LOG_MAX))
    {
        Log_Finished = 1U;
    }
}

void DataLogger_Init(uint32_t now_ms)
{
    s_log_t0_ms    = now_ms;
    Dist_Log_Count = 0U;
    Vel_Log_Count  = 0U;
    Ultra_Log_Count = 0U;
    Log_Finished   = 0U;
}

void DataLogger_RecordDistance(uint32_t now_ms, float d_m, uint8_t valid)
{
    uint32_t idx = Dist_Log_Count;

    if (idx >= DIST_LOG_MAX)
    {
        return;
    }

    Dist_Log_Buffer[idx].t_ms  = now_ms - s_log_t0_ms;
    Dist_Log_Buffer[idx].d_mm  = (valid != 0U) ? To_Milli_Int16(d_m) : 0;
    Dist_Log_Buffer[idx].valid = valid;
    Dist_Log_Buffer[idx].pad   = 0U;
    Dist_Log_Count = idx + 1U;

    Update_Finished();
}

void DataLogger_RecordVelocity(uint32_t now_ms, float v_robot_mps,
                               float v_target_mps, float rpm1, float rpm2,
                               int32_t sync_err_cnt, float sync_corr_rpm,
                               uint8_t valid)
{
    uint32_t idx = Vel_Log_Count;

    if (idx >= VEL_LOG_MAX)
    {
        return;
    }

    Vel_Log_Buffer[idx].t_ms         = now_ms - s_log_t0_ms;
    Vel_Log_Buffer[idx].v_robot_mms  = To_Milli_Int16(v_robot_mps);
    Vel_Log_Buffer[idx].v_target_mms = To_Milli_Int16(v_target_mps);
    Vel_Log_Buffer[idx].rpm1_x10     = Scale_Int16(rpm1, 10.0f);
    Vel_Log_Buffer[idx].rpm2_x10     = Scale_Int16(rpm2, 10.0f);
    Vel_Log_Buffer[idx].sync_err_cnt = Clamp_Int16(sync_err_cnt);
    Vel_Log_Buffer[idx].sync_corr_x10 = Scale_Int16(sync_corr_rpm, 10.0f);
    Vel_Log_Buffer[idx].valid        = valid;
    Vel_Log_Count = idx + 1U;

    Update_Finished();
}

void DataLogger_RecordUltra(uint32_t now_ms, float d_raw_m, uint8_t raw_new,
                            float d_filt_m, uint8_t valid)
{
    uint32_t idx = Ultra_Log_Count;

    if (idx >= ULTRA_LOG_MAX)
    {
        return;
    }

    Ultra_Log_Buffer[idx].t_ms      = now_ms - s_log_t0_ms;
    Ultra_Log_Buffer[idx].d_raw_mm  = (raw_new != 0U) ? To_Milli_Int16(d_raw_m) : 0;
    Ultra_Log_Buffer[idx].d_filt_mm = (valid != 0U) ? To_Milli_Int16(d_filt_m) : 0;
    Ultra_Log_Buffer[idx].raw_new   = raw_new;
    Ultra_Log_Buffer[idx].valid     = valid;
    Ultra_Log_Buffer[idx].pad[0]    = 0U;
    Ultra_Log_Buffer[idx].pad[1]    = 0U;
    Ultra_Log_Count = idx + 1U;

    Update_Finished();
}
