#include "foc/saliency.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi=3.14159265358979323846;
static const foc_saliency_limits limits={.min_gram_ratio=.08,.min_saliency=.08,.max_relative_residual=.02,.max_asymmetry=.02};
static void dataset(foc_saliency_fit *f,double angle,double ld,double lq,bool narrow,double noise,double skew){
    foc_saliency_reset(f);
    double c=cos(angle),s=sin(angle),gd=1/ld,gq=1/lq;
    double xx=gd*c*c+gq*s*s,xy=(gd-gq)*s*c,yy=gd*s*s+gq*c*c;
    for(unsigned k=0;k<72;k++){
        double a=2*pi*(double)k/72,x=.00002*cos(a),y=narrow?0:.00002*sin(a);
        double ix=xx*x+(xy+skew)*y+noise*sin(31*a);
        double iy=xy*x+yy*y+noise*cos(27*a);
        assert(foc_saliency_add(f,x,y,ix,iy));
    }
}
static double angle_error(double a,double b){return fabs(remainder(a-b,pi));}

int main(void){
    foc_saliency_fit fit;
    foc_saliency_result r={0};
    dataset(&fit,.6,.00012,.00024,false,.00002,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_OK);
    assert(angle_error(r.axis_mod_pi,.6)<.001);
    assert(fabs(r.inverse_l_high-1/.00012)<.1);
    assert(fabs(r.inverse_l_low-1/.00024)<.1);
    assert(r.relative_residual>0&&r.relative_residual<.001);
    assert(r.saliency>.3&&r.samples==72);
    printf("synthetic axis %.9f rad, error %.9g rad, saliency %.6f, residual %.6g\n",
        r.axis_mod_pi,angle_error(r.axis_mod_pi,.6),r.saliency,r.relative_residual);
    dataset(&fit,.6+pi,.00012,.00024,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_OK);
    assert(angle_error(r.axis_mod_pi,.6)<1e-8); /* polarity remains unresolved */
    /* Saliency eigen-axis is not necessarily d: reverse L ordering. */
    dataset(&fit,.6,.00024,.00012,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_OK);
    assert(angle_error(r.axis_mod_pi,.6+pi/2)<1e-8);
    /* Coherent angle/calibration bias is consistent with the model. A small
       residual does not certify mechanical-angle truth. */
    dataset(&fit,.63,.00012,.00024,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_OK);
    assert(fabs(angle_error(r.axis_mod_pi,.6)-.03)<1e-8);
    dataset(&fit,-1.2,.00012,.00024,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_OK);
    assert(angle_error(r.axis_mod_pi,-1.2)<1e-8);
    dataset(&fit,.6,.00012,.00012,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_UNOBSERVABLE);
    dataset(&fit,.6,.00012,.00024,true,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_RANK);
    dataset(&fit,.6,.00012,.00024,false,.02,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_RESIDUAL);
    dataset(&fit,.6,.00012,.00024,false,0,8000);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_ASYMMETRY);
    foc_saliency_reset(&fit);
    assert(!foc_saliency_add(&fit,NAN,1,1,1));
    assert(!foc_saliency_add(&fit,1e200,1,1,1));
    assert(fit.samples==0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_RANK);
    /* Full-rank, non-positive incremental matrix is not physically valid. */
    dataset(&fit,.6,-.00012,.00024,false,0,0);
    assert(foc_saliency_solve(&fit,&limits,&r)==FOC_SALIENCY_NONPOSITIVE);
    /* Failed fits never replace the last valid result. */
    assert(angle_error(r.axis_mod_pi,-1.2)<1e-8);
    puts("rank / isotropic / polarity / asymmetric / noise / nonpositive / nonfinite checks passed");
}
