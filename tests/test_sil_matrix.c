#include "foc/axis.h"
#include "foc/control.h"
#include "foc/observer.h"
#include "pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const foc_motor NOM={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f,.inertia=.003f,.friction=.0002f,.pole_pairs=7};
enum {N=8000,STEP=2000};
typedef struct{
    const char *name;
    float start_we,bus_final,r_scale,l_scale,load,quantum,angle_bias;
    unsigned pwm_delay,adc_delay;
    bool unreachable;
} scenario;
typedef struct{
    unsigned completed,faults,scored,limited;
    double square_q,square_d;
    float q_peak,current_peak;
} result;
static const scenario cases[]={
    {"nominal",0,24,1,1,0,0,0,0,0,false},
    {"reverse_load",-420,24,1,1,-.035f,.001953125f,0,0,0,false},
    {"bus_sag",350,16,1,1,.03f,.001953125f,0,0,0,false},
    {"hot_mismatch",0,24,1.5f,.8f,.04f,.001953125f,0,0,0,false},
    {"pwm_1tick",350,24,1,1,.03f,.001953125f,0,1,0,false},
    {"pwm_2ticks",-350,24,1,1,-.02f,.001953125f,0,2,0,false},
    {"adc_1tick",350,24,1,1,.03f,.001953125f,0,0,1,false},
    {"combined",0,16,1.35f,.85f,.03f,.00390625f,.02f,1,1,false},
    {"voltage_deficit",1100,8.5f,1,1,0,.001953125f,0,1,0,true}
};
static foc_abc quantize(foc_abc i,float q){
    if(q<=0)return i;
    return(foc_abc){roundf(i.u/q)*q,roundf(i.v/q)*q,roundf(i.w/q)*q};
}
static void enqueue(foc_spsc *q,foc_command_kind kind,uint32_t seq,uint32_t k,float iq){
    foc_command c={seq,k,150,kind,{0,iq},0};assert(foc_spsc_push(q,&c));
}
static result run(const scenario *c,unsigned strategy){
    foc_axis axis;foc_pi pi;foc_dpcc dpcc;foc_dpcc_dob dob;foc_spsc cmd;foc_command queue[8];
    assert(foc_spsc_init(&cmd,queue,sizeof queue[0],8));
    assert(foc_pi_configure(&pi,NOM,2000,2000));
    assert(foc_dpcc_configure(&dpcc,NOM,.18f));
    assert(foc_dpcc_dob_configure(&dob,NOM,.18f,800,2));
    foc_axis_config cfg={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,
      .margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=1,
      .modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,
      .primary={&FOC_SENSOR_OBSERVER,NULL},
      .controller={strategy==2u?&FOC_DPCC_DOB_CONTROL:strategy==1u?&FOC_DPCC_CONTROL:&FOC_PI_CONTROL,strategy==2u?(void*)&dob:strategy==1u?(void*)&dpcc:(void*)&pi}};
    assert(foc_axis_init(&axis,&cfg,&cmd,NULL));
    pmsm p={.motor=NOM,.omega_mech=c->start_we/NOM.pole_pairs};
    foc_abc duties[3]={{.5f,.5f,.5f},{.5f,.5f,.5f},{.5f,.5f,.5f}};
    foc_ab actual_previous={0,0};foc_sample prev={0};
    uint32_t seq=1;result r={0};
    enqueue(&cmd,FOC_CMD_ARM,seq++,0,0);
    for(uint32_t k=0;k<N;k++){
        float ref=k<STEP?1.8f:(k<2*STEP?-1.8f:(k<3*STEP?.8f:1.2f));
        if(k==1||(k&&k%100==0))enqueue(&cmd,FOC_CMD_RUN,seq++,k,ref);
        if(k==STEP){p.motor.rs=NOM.rs*c->r_scale;p.motor.ld=NOM.ld*c->l_scale;p.motor.lq=NOM.lq*c->l_scale;}
        if(k>=STEP)p.load_torque=c->load;
        float bus=c->unreachable?c->bus_final:(k>=2*STEP?c->bus_final:24);
        const float dt=.00005f;
        foc_sample fresh={.tick=k,.capture_tick=k,.angle_tick=k,.dt=dt,.bus=bus,.current=quantize(pmsm_current(&p),c->quantum),
            .applied_voltage=actual_previous,.theta=foc_wrap_pi(p.theta_elec+c->angle_bias),
            .omega=p.omega_mech*NOM.pole_pairs,.sensor_valid=true,.sample_valid=true};
        foc_sample obs=(c->adc_delay&&k)?prev:fresh;
        /* Deliberate stale-content witness: arrival tick is current, but ADC/angle
           were sampled one tick before. Deliberate falsified metadata witness;
           new time gate cannot detect a producer that forges every field. */
        obs.tick=k;obs.capture_tick=obs.angle_tick=k;obs.dt=dt;obs.bus=bus;prev=fresh;
        foc_output out=foc_axis_step(&axis,&obs);
        if(k==0){assert(!out.enable&&axis.state==FOC_AXIS_ARMED);continue;}
        if(!out.enable){
            assert(axis.state==FOC_AXIS_FAULT&&axis.faults);
            r.faults=axis.faults;break; /* ideal disable; no post-trip plant claim */
        }
        assert(out.duty.u>=.02f&&out.duty.u<=.98f&&out.duty.v>=.02f&&out.duty.v<=.98f&&out.duty.w>=.02f&&out.duty.w<=.98f);
        duties[k%3]=out.duty;
        foc_abc d=k<c->pwm_delay? (foc_abc){.5f,.5f,.5f}:duties[(k-c->pwm_delay)%3];
        /* Delay duty not voltage: Vbus at actual application is used. */
        foc_ab applied=foc_clarke((foc_abc){bus*d.u,bus*d.v,bus*d.w});
        if(hypotf(applied.alpha,applied.beta)>=.98f*bus*FOC_INV_SQRT3*(1-2*cfg.margin))r.limited++;
        pmsm_step(&p,applied,dt*.5f);pmsm_step(&p,applied,dt*.5f);
        actual_previous=applied;
        assert(isfinite(p.id)&&isfinite(p.iq)&&isfinite(p.omega_mech));
        r.completed++;
        r.current_peak=fmaxf(r.current_peak,hypotf(p.id,p.iq));
        if(k%STEP>500){
            double e=(double)p.iq-ref;r.square_q+=e*e;r.square_d+=(double)p.id*p.id;
            r.q_peak=fmaxf(r.q_peak,(float)fabs(e));r.scored++;
        }
    }
    return r;
}
int main(int argc,char **argv){
    assert(argc==1||(argc==2&&!strcmp(argv[1],"--compare-dob")));
    unsigned strategies=argc==2?3u:2u;
    puts("scenario,control,completed,faults,scored,iq_rms_A,id_rms_A,iq_peak_A,vector_peak_A,near_limit_ticks");
    for(size_t i=0;i<sizeof cases/sizeof cases[0];i++)for(unsigned p=0;p<strategies;p++){
        result r=run(&cases[i],p);
        double q=r.scored?sqrt(r.square_q/r.scored):NAN,d=r.scored?sqrt(r.square_d/r.scored):NAN;
        printf("%s,%s,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,%u\n",cases[i].name,p==2?"DPCC_DOB":p==1?"DPCC":"PI",
            r.completed,r.faults,r.scored,q,d,r.q_peak,r.current_peak,r.limited);
        if(!cases[i].unreachable){
            assert(r.completed==N-1&&r.faults==0&&r.scored>5000);
            assert(q<.8&&d<.6&&r.q_peak<1.5f);
        }else{assert(r.faults||q>.8||r.limited>1000);}
    }
    return 0;
}
