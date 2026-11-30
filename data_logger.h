#ifndef __DATA_LOGGER_H
#define __DATA_LOGGER_H

#include <stdint.h>

/* =====================================================================
 * Ghi log vao RAM, doc ra bang debugger Keil (SaveLog.ini).
 *  - Khoang cach: moi 100 ms  -> distance.csv (t_s,d_m,valid)
 *  - Van toc    : moi 50 ms   -> velocity.csv
 *                 (t_s,v_robot_mps,v_target_mps,rpm1,rpm2,sync_err_cnt,
 *                  sync_corr_rpm,valid)
 *  - Sieu am    : moi 100 ms  -> ultra.csv
 *                 (t_s,d_raw_m,raw_new,d_filt_m,valid)
 * Luu so nguyen (ms, mm, mm/s) de gon RAM. Day bo dem thi dung ghi,
 * vong dieu khien van chay binh thuong.
 * ===================================================================== */
#define LOG_DURATION_S      60U
#define DIST_LOG_MAX        (LOG_DURATION_S * 10U)   /* 600 mau, 100 ms */
#define VEL_LOG_MAX         (LOG_DURATION_S * 20U)   /* 1200 mau, 50 ms, 20 B/mau = 24 KB */
#define ULTRA_LOG_MAX       (LOG_DURATION_S * 10U)   /* 600 mau, 100 ms, 12 B/mau = 7.2 KB */

typedef struct
{
    uint32_t t_ms;      /* thoi gian tu luc DataLogger_Init */
    int16_t  d_mm;      /* khoang cach da loc (mm), 0 khi valid = 0 */
    uint8_t  valid;     /* 1: co mau hop le va dang bam vat */
    uint8_t  pad;
} Dist_Log_t;

typedef struct
{
    uint32_t t_ms;
    int16_t  v_robot_mms;   /* van toc xe = trung binh 2 banh (mm/s) */
    int16_t  v_target_mms;  /* v_ref dang ap (mm/s) */
    int16_t  rpm1_x10;      /* toc do do banh 1 (rpm x 10) */
    int16_t  rpm2_x10;      /* toc do do banh 2 (rpm x 10) */
    int16_t  sync_err_cnt;  /* tong xung banh 1 - banh 2 (1 xung = 0.155 mm) */
    int16_t  sync_corr_x10; /* luong bu cheo (rpm x 10): ref1 = ref - corr */
    uint8_t  valid;         /* 1: dang bam vat (fuzzy dieu khien) */
    uint8_t  pad[3];
} Vel_Log_t;

typedef struct
{
    uint32_t t_ms;
    int16_t  d_raw_mm;  /* khoang cach tho tu do rong xung Echo, truoc gating/
                           median/EMA/hieu chuan (mm); 0 khi raw_new = 0 */
    int16_t  d_filt_mm; /* sau median + EMA + hieu chuan (gia tri main dung, mm);
                           0 khi valid = 0 */
    uint8_t  raw_new;   /* 1: co Echo moi trong chu ky nay */
    uint8_t  valid;     /* 1: hcsr04 tra ve mau hop le moi (sau gating, <= 3 m) */
    uint8_t  pad[2];
} Ultra_Log_t;

extern Dist_Log_t        Dist_Log_Buffer[DIST_LOG_MAX];
extern volatile uint32_t Dist_Log_Count;
extern Vel_Log_t         Vel_Log_Buffer[VEL_LOG_MAX];
extern volatile uint32_t Vel_Log_Count;
extern Ultra_Log_t       Ultra_Log_Buffer[ULTRA_LOG_MAX];
extern volatile uint32_t Ultra_Log_Count;
extern volatile uint8_t  Log_Finished;   /* 1 khi ca ba bo dem da day */

void DataLogger_Init(uint32_t now_ms);
void DataLogger_RecordDistance(uint32_t now_ms, float d_m, uint8_t valid);
void DataLogger_RecordVelocity(uint32_t now_ms, float v_robot_mps,
                               float v_target_mps, float rpm1, float rpm2,
                               int32_t sync_err_cnt, float sync_corr_rpm,
                               uint8_t valid);
void DataLogger_RecordUltra(uint32_t now_ms, float d_raw_m, uint8_t raw_new,
                            float d_filt_m, uint8_t valid);

#endif /* __DATA_LOGGER_H */
