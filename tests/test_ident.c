#include "foc/ident.h"
#include "foc/observer.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void regression(void){
    foc_ident_rl r;foc_ident_result out;foc_ident_reset(&r);
    for(int k=0;k<1000;k++){
        double t=(double)k*.013, i=3*sin(t)+sin(2.1*t),s=39*cos(t)+27.3*cos(2.1*t);
        double v=.23*i+.00017*s+.15+.0005*sin(19*t);
        assert(foc_ident_add(&r,i,s,v));
    }
    assert(foc_ident_solve(&r,&out));
    printf("synthetic R-L: R=%.8f ohm L=%.9f H offset=%.6f V RMS=%.6f V\n",out.resistance,out.inductance,out.offset,out.rms);
    assert(fabs(out.resistance-.23)<1e-4&&fabs(out.inductance-.00017)<1e-5&&fabs(out.offset-.15)<1e-4);
    foc_ident_reset(&r);for(int k=0;k<100;k++)assert(foc_ident_add(&r,2,0,.61));
    assert(!foc_ident_solve(&r,&out));assert(!foc_ident_add(&r,NAN,0,0));
}
static void smo(float omega){
    foc_motor m={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};
    foc_smo s;assert(foc_smo_configure(&s,m,8,2,500,.5f,4000));foc_estimate e;
    foc_observation in={.dt=.00005f,.bus=24};
    float theta=.4f,err=0;unsigned n=0;
    for(unsigned k=0;k<16000;k++){
        in.applied_voltage=(foc_ab){-omega*m.flux*sinf(theta),omega*m.flux*cosf(theta)};
        assert(FOC_SMO_OBSERVER.step(&s,&in,&e));
        if(k>8000&&e.valid){float d=foc_wrap_pi(e.theta-theta);err+=d*d;n++;}
        theta=foc_wrap_pi(theta+omega*in.dt);
    }
    float rms=n?sqrtf(err/(float)n):100;printf("SMO %+.0f rad/s valid=%u RMS=%.5f rad\n",omega,n,rms);
    assert(n>7000&&rms<.15f);
    FOC_SMO_OBSERVER.reset(&s);in.applied_voltage=(foc_ab){0,0};
    for(int k=0;k<100;k++){assert(FOC_SMO_OBSERVER.step(&s,&in,&e));assert(!e.valid);}
}
static void overspeed(float omega){
    foc_motor m={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};
    foc_flux_observer flux;foc_smo s;
    assert(foc_flux_configure(&flux,m,4e6f,80,.5f,100));
    assert(foc_smo_configure(&s,m,8,2,500,.5f,100));
    foc_observation in={.dt=.00005f,.bus=24};foc_estimate a,b;float theta=.4f;
    for(unsigned k=0;k<16000;k++){
        in.applied_voltage=(foc_ab){-omega*m.flux*sinf(theta),omega*m.flux*cosf(theta)};
        assert(FOC_FLUX_OBSERVER.step(&flux,&in,&a));assert(FOC_SMO_OBSERVER.step(&s,&in,&b));
        if(k>8000){assert(!a.valid&&!b.valid);assert(fabsf(a.omega)>100&&fabsf(b.omega)>100);}
        theta=foc_wrap_pi(theta+omega*in.dt);
    }
}
int main(void){regression();smo(300);smo(-300);overspeed(300);overspeed(-300);return 0;}
