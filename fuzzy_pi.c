#include "fuzzy_pi.h"
#include "control_config.h"
#include <math.h>

static float clamp(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Thay cho ham C99 fmaxf/fabsf: Keil dang build C90, ham C99 bi khai bao
 * ngam (tra ve int, tham so double) va cho ket qua sai. */
static float abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float max_f(float a, float b)
{
    return (a > b) ? a : b;
}

static int is_finite_f(float x)
{
    return ((x == x) && ((x - x) == 0.0f)) ? 1 : 0;
}

/* Ham thuoc hinh thang tong quat [a, b, c, d] */
static float trapmf(float x, float a, float b, float c, float d)
{
    if ((x <= a) || (x >= d)) {
        return 0.0f;
    }
    if ((x >= b) && (x <= c)) {
        return 1.0f;
    }
    if (x < b) {
        return (x - a) / (b - a);
    }
    return (d - x) / (d - c);
}

/* Ham thuoc tam giac [a, b, c] */
static float trimf(float x, float a, float b, float c)
{
    if ((x <= a) || (x >= c)) {
        return 0.0f;
    }
    if (x == b) {
        return 1.0f;
    }
    if (x < b) {
        return (x - a) / (b - a);
    }
    return (c - x) / (c - b);
}

/* Tinh 5 do thuoc {NB, NS, ZE, PS, PB} cho sai so khoang cach E voi ZE hinh thang */
static void FuzzyPI_EvalErrorMF(float E, float mu[5])
{
    const float f = clamp(FUZZY_E_ZE_FLAT, 0.0f, 0.35f);

    /* NB: [-1.5, -1.0, -0.5] */
    mu[0] = trimf(E, -1.5f, -1.0f, -0.5f);
    /* NS: [-1.0, -0.5, -f] -> giao nhau doi xung voi canh trai hinh thang ZE */
    mu[1] = trimf(E, -1.0f, -0.5f, -f);
    /* ZE: Hinh thang [-0.5, -f, +f, +0.5] */
    mu[2] = trapmf(E, -0.5f, -f, f, 0.5f);
    /* PS: [+f, +0.5, +1.0] -> giao nhau doi xung voi canh phai hinh thang ZE */
    mu[3] = trimf(E, f, 0.5f, 1.0f);
    /* PB: [0.5, 1.0, 1.5] */
    mu[4] = trimf(E, 0.5f, 1.0f, 1.5f);
}

void FuzzyPI_Reset(FuzzyPI *s)
{
    s->e_prev = 0.0f;
    s->v_ref = 0.0f;
    s->initialized = false;
}

float FuzzyPI_Infer(float E, float DE)
{
    static const float c[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
    static const float du[7] = {-1.0f, -2.0f/3.0f, -1.0f/3.0f, 0.0f, 1.0f/3.0f, 2.0f/3.0f, 1.0f};
    static const unsigned char rule[5][5] = {
        {0,0,1,2,3}, {0,1,2,3,4}, {1,2,3,4,5},
        {2,3,4,5,6}, {3,4,5,6,6}
    };
    float mu_e[5];
    float num = 0.0f;
    float den = 0.0f;
    int i;
    int j;

    E = clamp(E, -1.0f, 1.0f);
    DE = clamp(DE, -1.0f, 1.0f);

    FuzzyPI_EvalErrorMF(E, mu_e);

    for (i = 0; i < 5; i++) {
        if (mu_e[i] <= 0.0f) {
            continue;
        }
        for (j = 0; j < 5; j++) {
            float b = max_f(0.0f, 1.0f - 2.0f * abs_f(DE - c[j]));
            float w = mu_e[i] * b;
            num += w * du[rule[i][j]];
            den += w;
        }
    }

    return (den > 0.0f) ? (num / den) : 0.0f;
}

bool FuzzyPI_Step(FuzzyPI *s, float d_m, float *v_ref)
{
    float e;
    float de;
    float E_norm;
    float DE_norm;
    float u;

    if (!is_finite_f(d_m) || (d_m <= 0.0f)) {
        FuzzyPI_Reset(s);
        *v_ref = 0.0f;
        return false;
    }

    e = d_m - D_REF_M;
    de = s->initialized ? ((e - s->e_prev) / FUZZY_TS_S) : 0.0f;

    E_norm = FUZZY_KE * e;
    DE_norm = FUZZY_KDE * de;
    u = FuzzyPI_Infer(E_norm, DE_norm);

    /* Optional legacy hold: disabled by default to preserve moving tracking. */
#if FUZZY_LEGACY_HOLD_ENABLE
    if ((abs_f(E_norm) <= FUZZY_E_ZE_FLAT) && (abs_f(DE_norm) <= FUZZY_HOLD_DE)) {
        s->v_ref = 0.0f;
    } else
#endif
    {
        s->v_ref = clamp(s->v_ref + FUZZY_KU * u, V_MIN, V_MAX);
    }

    s->e_prev = e;
    s->initialized = true;
    *v_ref = s->v_ref;

    return true;
}

float FuzzyPI_ToRPM(float v)
{
    return v * 60.0f / (3.14159265358979323846f * WHEEL_DIAMETER_M);
}
