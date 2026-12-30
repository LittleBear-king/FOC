#ifndef FOC_SALIENCY_H
#define FOC_SALIENCY_H
#include <stdbool.h>
#include <stddef.h>

/* Offline incremental permeance identification from previously qualified
 * differential flux [Wb] and current [A] pairs. No injection generation,
 * no position feedback, and no electrical/magnetic polarity determination.
 * Accumulator is single-owner, outside fast loop. */
typedef struct {
    double gram[2][2],cross[2][2],current_sq;
    size_t samples;
} foc_saliency_fit;
typedef struct {
    double min_gram_ratio,min_saliency,max_relative_residual,max_asymmetry;
} foc_saliency_limits;
typedef struct {
    double axis_mod_pi,inverse_l_high,inverse_l_low,saliency;
    double gram_ratio,relative_residual,asymmetry;
    size_t samples;
} foc_saliency_result;
typedef enum {
    FOC_SALIENCY_OK,FOC_SALIENCY_INVALID,FOC_SALIENCY_RANK,
    FOC_SALIENCY_ASYMMETRY,FOC_SALIENCY_NONPOSITIVE,
    FOC_SALIENCY_UNOBSERVABLE,FOC_SALIENCY_RESIDUAL
} foc_saliency_status;
void foc_saliency_reset(foc_saliency_fit *f);
bool foc_saliency_add(foc_saliency_fit *f,double x_alpha,double x_beta,
                      double delta_i_alpha,double delta_i_beta);
/* Only writes result on success; axis is larger eigenvalue direction of G=L^-1
 * modulo pi, not necessarily d, and never a valid full rotor-theta estimate. */
foc_saliency_status foc_saliency_solve(const foc_saliency_fit *f,
    const foc_saliency_limits *limits,foc_saliency_result *result);
#endif
