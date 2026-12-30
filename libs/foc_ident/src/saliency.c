#include "foc/saliency.h"
#include <float.h>
#include <math.h>
#include <stdint.h>

void foc_saliency_reset(foc_saliency_fit *f){if(f)*f=(foc_saliency_fit){0};}

bool foc_saliency_add(foc_saliency_fit *f,double x,double y,double ia,double ib){
    if(!f||!isfinite(x)||!isfinite(y)||!isfinite(ia)||!isfinite(ib)||
       f->samples==SIZE_MAX)return false;
    foc_saliency_fit t=*f;
    const double a[2]={x,y},b[2]={ia,ib};
    for(unsigned i=0;i<2;i++){
        for(unsigned j=0;j<2;j++){
            t.gram[i][j]+=a[i]*a[j];t.cross[i][j]+=b[i]*a[j];
            if(!isfinite(t.gram[i][j])||!isfinite(t.cross[i][j]))return false;
        }
    }
    t.current_sq+=ia*ia+ib*ib;
    if(!isfinite(t.current_sq))return false;
    t.samples++;*f=t;return true;
}
static bool frac(double x){return isfinite(x)&&x>0&&x<=1;}
foc_saliency_status foc_saliency_solve(const foc_saliency_fit *f,
        const foc_saliency_limits *l,foc_saliency_result *out){
    if(!f||!l||!out||!frac(l->min_gram_ratio)||l->min_gram_ratio>.25||
        !frac(l->min_saliency)||!frac(l->max_relative_residual)||
        !frac(l->max_asymmetry))return FOC_SALIENCY_INVALID;
    double trace=f->gram[0][0]+f->gram[1][1];
    if(f->samples<4||!isfinite(trace)||trace<=0)return FOC_SALIENCY_RANK;
    double a=f->gram[0][0]/trace,b=f->gram[0][1]/trace,d=f->gram[1][1]/trace;
    double det=a*d-b*b;
    if(!isfinite(det)||det<l->min_gram_ratio)return FOC_SALIENCY_RANK;
    double g[2][2];
    for(unsigned i=0;i<2;i++){
        double p=f->cross[i][0]/trace,q=f->cross[i][1]/trace;
        g[i][0]=(p*d-q*b)/det;g[i][1]=(q*a-p*b)/det;
        if(!isfinite(g[i][0])||!isfinite(g[i][1]))return FOC_SALIENCY_INVALID;
    }
    /* Reject non-reciprocal measured response before symmetrizing. */
    double norm=hypot(hypot(g[0][0],g[0][1]),hypot(g[1][0],g[1][1]));
    if(!isfinite(norm)||norm<=0)return FOC_SALIENCY_UNOBSERVABLE;
    double asym=fabs(g[0][1]-g[1][0])/norm;
    if(!isfinite(asym)||asym>l->max_asymmetry)return FOC_SALIENCY_ASYMMETRY;
    double off=.5*g[0][1]+.5*g[1][0];g[0][1]=g[1][0]=off;
    double mean=.5*g[0][0]+.5*g[1][1],rad=hypot(.5*(g[0][0]-g[1][1]),off);
    double high=mean+rad,low=mean-rad;
    if(!isfinite(high)||!isfinite(low)||low<=0)return FOC_SALIENCY_NONPOSITIVE;
    double saliency=rad/mean;
    if(saliency<l->min_saliency)return FOC_SALIENCY_UNOBSERVABLE;
    if(!isfinite(f->current_sq)||f->current_sq<=0)return FOC_SALIENCY_UNOBSERVABLE;
    /* Residual of the symmetric witness, not the unconstrained LS fit.
     * Normal equations are adequate only within the explicit rank/scale gate. */
    double energy=f->current_sq,linear=0,quadratic=0;
    for(unsigned i=0;i<2;i++)for(unsigned j=0;j<2;j++){
        linear+=g[i][j]*(f->cross[i][j]/energy);
        for(unsigned k=0;k<2;k++)
            quadratic+=g[i][j]*(f->gram[j][k]/energy)*g[i][k];
    }
    double rel_sq=1-2*linear+quadratic;
    if(!isfinite(rel_sq)||rel_sq < -64*DBL_EPSILON)return FOC_SALIENCY_INVALID;
    double residual=sqrt(fmax(0,rel_sq));
    if(residual>l->max_relative_residual)return FOC_SALIENCY_RESIDUAL;
    *out=(foc_saliency_result){.axis_mod_pi=.5*atan2(2*off,g[0][0]-g[1][1]),
        .inverse_l_high=high,.inverse_l_low=low,.saliency=saliency,
        .gram_ratio=det,.relative_residual=residual,.asymmetry=asym,.samples=f->samples};
    return FOC_SALIENCY_OK;
}
