#ifndef __HCSR04_H
#define __HCSR04_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include "pinmap.h"

/* ================= THONG SO DO LUONG (GIU NGUYEN + BO SUNG) ================= */
#define US_MAX_PULSE_US     23000U  /* Timeout ~3.9m (bat tron nguong 3m truoc scale) */
#define US_SOUND_SPEED_CM   0.0343f /* 343 m/s = 0.0343 cm/us */

/* ================= THONG SO LOC NHIEU & HIEU CHUAN ================= */
#define US_MEDIAN_SIZE      3       /* Cua so loc trung vi 5 mau */
#define US_EMA_ALPHA        0.45f   /* He so loc thong thap EMA */
#define US_CAL_GAIN         1.0558f /* He so scale thuc nghiem */
#define US_CAL_OFFSET       (-0.68f)/* Bu sai so diem 0 (da tru 2cm dau loa) */

#define US_MIN_CM           2.0f    /* Nguong duoi chong nhieu xuyen am */
#define US_RAW_MAX_CM       320.0f  /* Nguong nhan mau tho truoc khi hieu chuan */
#define US_MAX_VALID_CM     300.0f  /* Hon 300cm (3m) thuc te coi nhu ngoai tam */
#define US_MAX_MISS_COUNT   5U      /* 5 lan mat song lien tiep -> reset bo loc */

/* ================= MACRO DIEU KHIEN CHAN (GIU NGUYEN) ================= */
#define US_TRIG_HIGH()      GPIO_SetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_TRIG_LOW()       GPIO_ResetBits(US_GPIO_PORT, US_TRIG_PIN)
#define US_ECHO_READ()      GPIO_ReadInputDataBit(US_GPIO_PORT, US_ECHO_PIN)

/* ================= API (GIU NGUYEN 100% TEN HAM) ================= */
void Ultrasonic_Init(void);
void Ultrasonic_Trigger(void);
uint8_t Ultrasonic_IsReady(void);
float Ultrasonic_GetLatestDistance_cm(void);

/* Bo sung cho log: khoang cach THO (cm) cua lan Echo gan nhat, tinh tu do
 * rong xung, TRUOC range gating, median, EMA va hieu chuan.
 * *is_new = 1 neu co Echo moi tu lan goi truoc (doc xong thi xoa co).
 * Khong anh huong Ultrasonic_IsReady()/Ultrasonic_GetLatestDistance_cm(). */
float Ultrasonic_GetLastRaw_cm(uint8_t *is_new);

#ifdef __cplusplus
}
#endif

#endif
