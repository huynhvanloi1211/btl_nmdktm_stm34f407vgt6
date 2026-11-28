#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

#define FUZZY_KE            3.0f
#define FUZZY_KDE           5.0f
#define FUZZY_KU            0.035f
#define D_REF_M             0.4f
#define D_SAFE_M            0.2f    /* design threshold, not a safety system */
#define V_MAX               0.2f
#define V_MIN               (-0.1f)
#define FUZZY_TS_S          0.1f
#define MOTOR_PI_TS_S       0.05f
#define WHEEL_DIAMETER_M    0.065f
#define FILTER_N            3U

/* Nua be rong dinh phang cua tap mo hinh thang ZE (mien chuan hoa [0, 1]).
 * Voi FUZZY_KE = 3.0f, E_ZE_FLAT = 0.09f tuong ung vung dung +-3 cm quanh 0.4 m */
#define FUZZY_E_ZE_FLAT     0.09f

#endif
