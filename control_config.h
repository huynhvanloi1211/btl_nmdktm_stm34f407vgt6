#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

#define FUZZY_KE            3.0f
#define FUZZY_KDE           5.0f
#define FUZZY_KU            0.035f
#define D_REF_M             0.50f
#define D_SAFE_M            0.1f    /* design threshold, not a safety system */
#define V_MAX               0.25f
#define V_MIN               (-V_MAX)   /* doi xung: lui toi da = tien toi da */
#define FUZZY_TS_S          0.1f
#define MOTOR_PI_TS_S       0.05f
#define WHEEL_DIAMETER_M    0.065f
#define FILTER_N            1U      /* hcsr04.c da loc trung vi 5 + EMA, main khong loc them */

/* Nua be rong dinh phang cua tap mo hinh thang ZE (mien chuan hoa [-1, 1]).
 * Voi FUZZY_KE = 3.0f, E_ZE_FLAT = 0.09f tuong ung vung dung +-3 cm quanh 0.4 m */
#define FUZZY_E_ZE_FLAT     0.15f

/* Experimental legacy hold; 0 matches incremental V3 without hold. */
#define FUZZY_LEGACY_HOLD_ENABLE 0
#define FUZZY_HOLD_DE 0.25f

#endif
