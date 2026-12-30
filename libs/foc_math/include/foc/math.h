#ifndef FOC_MATH_H
#define FOC_MATH_H
#include <stdbool.h>
#define FOC_PI 3.14159265358979323846f
#define FOC_TAU 6.28318530717958647692f
#define FOC_INV_SQRT3 0.57735026918962576451f
typedef struct { float alpha,beta; } foc_ab;
typedef struct { float d,q; } foc_dq;
typedef struct { float u,v,w; } foc_abc;
float foc_wrap_pi(float x);
float foc_clip(float x,float lo,float hi);
foc_ab foc_clarke(foc_abc x);
foc_abc foc_inverse_clarke(foc_ab x);
foc_dq foc_park(foc_ab x,float sine,float cosine);
foc_ab foc_inverse_park(foc_dq x,float sine,float cosine);
bool foc_finite_ab(foc_ab x);
bool foc_finite_dq(foc_dq x);
#endif
