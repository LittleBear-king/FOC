#ifndef FOC_IDENT_H
#define FOC_IDENT_H
#include <stddef.h>
#include <stdbool.h>
/* Offline stationary-axis equation: V = R I + L dI/dt + offset.
 * Inputs must be externally qualified, synchronized, not a command-voltage proxy.
 * Double precision accumulators, column normalization and pivoted small solve. */
typedef struct {double gram[3][3],rhs[3],vv;size_t count;} foc_ident_rl;
typedef struct {double resistance,inductance,offset,rms,min_pivot;size_t count;} foc_ident_result;
void foc_ident_reset(foc_ident_rl *r);
bool foc_ident_add(foc_ident_rl *r,double current,double slope,double applied_voltage);
bool foc_ident_solve(const foc_ident_rl *r,foc_ident_result *out);
#endif
