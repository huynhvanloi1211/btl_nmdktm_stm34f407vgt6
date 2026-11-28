#ifndef FUZZY_PI_H
#define FUZZY_PI_H
#include <stdbool.h>
typedef struct { float e_prev, v_ref; bool initialized; } FuzzyPI;
void FuzzyPI_Reset(FuzzyPI *s);
float FuzzyPI_Infer(float E, float DE);
/* Filtered distance in meters; call once per 100 ms. False requires external stop. */
bool FuzzyPI_Step(FuzzyPI *s, float d_m, float *v_ref);
float FuzzyPI_ToRPM(float v);
#endif
