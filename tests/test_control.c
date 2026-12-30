#include "foc/axis.h"
#include "foc/control.h"
#include "foc/observer.h"
#include "pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static const foc_motor MOTOR={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f,.inertia=.003f,.friction=.0002f,.pole_pairs=7};
enum{CMD_CAP=8,TELE_CAP=64};
typedef struct{
    foc_axis axis;foc_pi pi;foc_dpcc dpcc;foc_flux_observer observer;foc_spsc cmd,tele;
    foc_command cs[CMD_CAP];foc_telemetry ts[TELE_CAP];
} fixture;
static void init_policy(fixture *f,bool predictive){
    assert(foc_spsc_init(&f->cmd,f->cs,sizeof f->cs[0],CMD_CAP));
    assert(foc_spsc_init(&f->tele,f->ts,sizeof f->ts[0],TELE_CAP));
    assert(foc_pi_configure(&f->pi,MOTOR,2000.0f,2000.0f));
    assert(foc_dpcc_configure(&f->dpcc,MOTOR,.18f));
    assert(foc_flux_configure(&f->observer,MOTOR,4e6f,80,1,4000));
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,
        .max_ttl_ticks=300,.telemetry_decimation=4,.modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,
        .primary={&FOC_SENSOR_OBSERVER,NULL},.shadow={&FOC_FLUX_OBSERVER,&f->observer},.controller={predictive?&FOC_DPCC_CONTROL:&FOC_PI_CONTROL,predictive?(void*)&f->dpcc:(void*)&f->pi}};
    assert(foc_axis_init(&f->axis,&c,&f->cmd,&f->tele));
}
static void init(fixture *f){init_policy(f,false);}
static void command(fixture *f,foc_command_kind kind,uint32_t seq,uint32_t tick,float q,uint32_t ttl){
    foc_command c={seq,tick,ttl,kind,{0,q},f->axis.command_epoch};assert(foc_spsc_push(&f->cmd,&c));
}
static foc_sample sample(uint32_t tick){return (foc_sample){.tick=tick,.capture_tick=tick,.angle_tick=tick,.dt=.00005f,.bus=24,.sensor_valid=true,.sample_valid=true};}
static void modulation(void){
    for(unsigned i=0;i<360;i++){
        float t=(float)i*FOC_PI/180;foc_ab v={10*cosf(t),10*sinf(t)};
        for(int j=0;j<3;j++){
            foc_modulation_result o;assert(foc_modulate(v,24,.025f,(foc_modulation)j,&o));
            assert(!o.saturated);assert(fabsf(o.applied.alpha-v.alpha)<4e-6f);assert(fabsf(o.applied.beta-v.beta)<4e-6f);
            assert(o.duty.u>=.025f&&o.duty.u<=.975f);
        }
    }
    foc_modulation_result o;assert(foc_modulate((foc_ab){200,40},24,.025f,FOC_SVPWM,&o)&&o.saturated);
    assert(!foc_modulate((foc_ab){NAN,0},24,.025f,FOC_SVPWM,&o));
    bool ok;float e=foc_angle_blend(FOC_PI-.1f,-FOC_PI+.1f,.5f,&ok);assert(ok&&fabsf(fabsf(e)-FOC_PI)<1e-5f);
    (void)foc_angle_blend(0,FOC_PI,.5f,&ok);assert(!ok);
}
static void faults(void){
    fixture f;init(&f);foc_sample s=sample(UINT32_MAX-1u);
    assert(!foc_axis_step(&f.axis,&s).enable);
    command(&f,FOC_CMD_ARM,1,s.tick+1u,0,5);s.tick++;s.capture_tick=s.angle_tick=s.tick;
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_ARMED);
    command(&f,FOC_CMD_RUN,2,s.tick+1u,1,5);s.tick++;s.capture_tick=s.angle_tick=s.tick;
    assert(foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;s.hardware_break=true;assert(!foc_axis_step(&f.axis,&s).enable);assert(f.axis.faults&FOC_FAULT_BREAK);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;s.hardware_break=false;command(&f,FOC_CMD_RUN,3,s.tick,1,5);assert(!foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_CLEAR,4,s.tick,0,5);assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_IDLE);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_ARM,5,s.tick,0,5);assert(!foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_RUN,6,s.tick,1,2);assert(foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(foc_axis_step(&f.axis,&s).enable);s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(!foc_axis_step(&f.axis,&s).enable);assert(f.axis.faults&FOC_FAULT_TIMEOUT);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_CLEAR,7,s.tick,0,5);assert(!foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_ARM,8,s.tick,0,5);assert(!foc_axis_step(&f.axis,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;command(&f,FOC_CMD_RUN,9,s.tick,1,5);s.sensor_valid=false;assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_ANGLE);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;s.sensor_valid=true;s.bus=NAN;assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_BUS);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;s.bus=24;s.current.u=13;assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_CURRENT);
    s.tick+=2;s.capture_tick=s.angle_tick=s.tick;s.current.u=0;assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_SEQUENCE);
}
static void sample_age(void){
    fixture f;init(&f);uint32_t tick=UINT32_MAX-2u;
    foc_sample s=sample(tick);command(&f,FOC_CMD_ARM,1,tick,0,20);
    assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(++tick);command(&f,FOC_CMD_RUN,2,tick,1,20);
    assert(foc_axis_step(&f.axis,&s).enable);
    s=sample(++tick);s.capture_tick=tick-1u;
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_TIME);
    s=sample(++tick);command(&f,FOC_CMD_CLEAR,3,tick,0,20);
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_IDLE);
    s=sample(++tick);command(&f,FOC_CMD_ARM,4,tick,0,20);
    assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(++tick);command(&f,FOC_CMD_RUN,5,tick,1,20);
    assert(foc_axis_step(&f.axis,&s).enable);
    s=sample(++tick);s.angle_tick=tick+1u;
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.faults&FOC_FAULT_TIME);
    puts("capture/angle epoch guard and tick wrap PASS");
}
/* A STOP must invalidate queued commands, not merely turn off this tick. */
static void queued_stop(void){
    fixture f;init(&f);
    foc_sample s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,20);
    assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(1);command(&f,FOC_CMD_RUN,2,1,1,20);
    assert(foc_axis_step(&f.axis,&s).enable);
    command(&f,FOC_CMD_STOP,3,2,0,20);
    command(&f,FOC_CMD_ARM,4,2,0,20);
    command(&f,FOC_CMD_RUN,5,2,1,20);
    s=sample(2);assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(3);assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(4);assert(!foc_axis_step(&f.axis,&s).enable);
    assert(f.axis.state==FOC_AXIS_IDLE);
}
static foc_telemetry latest(fixture *f){
    foc_telemetry t={0};bool got=false;
    while(foc_spsc_pop(&f->tele,&t))got=true;
    assert(got);return t;
}
static void command_epoch(void){
    fixture f;init(&f);
    f.axis.cfg.telemetry_decimation=1; /* fixture before execution */
    foc_sample s=sample(0);assert(!foc_axis_step(&f.axis,&s).enable);
    foc_telemetry t=latest(&f);
    assert(t.command_epoch==0&&!t.command_seq_valid);
    command(&f,FOC_CMD_ARM,UINT32_MAX,1,0,20);s=sample(1);
    assert(!foc_axis_step(&f.axis,&s).enable);
    command(&f,FOC_CMD_RUN,0,2,1,20);s=sample(2);
    assert(foc_axis_step(&f.axis,&s).enable);
    t=latest(&f);assert(t.command_seq_valid&&t.command_seq==0);
    /* Old CLEAR, ARM, RUN queued prior to fault must all be rejected. */
    command(&f,FOC_CMD_CLEAR,1,3,0,20);
    command(&f,FOC_CMD_ARM,2,3,0,20);
    command(&f,FOC_CMD_RUN,3,3,1,20);
    s=sample(3);s.hardware_break=true;assert(!foc_axis_step(&f.axis,&s).enable);
    t=latest(&f);assert(t.command_epoch==1&&t.state==FOC_AXIS_FAULT&&!t.command_seq_valid);
    for(uint32_t k=4;k<=5;k++){s=sample(k);assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_FAULT);}
    /* These all have the observed fault epoch. CLEAR creates another fence. */
    command(&f,FOC_CMD_CLEAR,4,6,0,20);
    command(&f,FOC_CMD_ARM,5,6,0,20);
    command(&f,FOC_CMD_RUN,6,6,1,20);
    s=sample(6);assert(!foc_axis_step(&f.axis,&s).enable);
    t=latest(&f);assert(t.command_epoch==2&&t.state==FOC_AXIS_IDLE&&!t.command_seq_valid);
    for(uint32_t k=7;k<=8;k++){s=sample(k);assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_IDLE);}
    /* Stale high sequence number must not poison fresh sequence space. */
    foc_command old={UINT32_MAX/2,9,20,FOC_CMD_ARM,{0,0},1};assert(foc_spsc_push(&f.cmd,&old));
    s=sample(9);assert(!foc_axis_step(&f.axis,&s).enable);
    foc_command arm={1,10,20,FOC_CMD_ARM,{0,0},t.command_epoch};
    assert(foc_spsc_push(&f.cmd,&arm));s=sample(10);
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_ARMED);
    foc_command run={2,11,20,FOC_CMD_RUN,{0,1},t.command_epoch};
    assert(foc_spsc_push(&f.cmd,&run));s=sample(11);assert(foc_axis_step(&f.axis,&s).enable);
    old.kind=FOC_CMD_STOP;old.ttl_ticks=0;old.issue_tick=0;
    assert(foc_spsc_push(&f.cmd,&old));s=sample(12);assert(!foc_axis_step(&f.axis,&s).enable);
    t=latest(&f);assert(t.command_epoch==3&&t.state==FOC_AXIS_IDLE);
    /* Owner-only synthetic near-overflow fixture, never drive code. */
    f.axis.command_epoch=UINT32_MAX-1u;
    assert(foc_spsc_push(&f.cmd,&old));s=sample(13);assert(!foc_axis_step(&f.axis,&s).enable);
    t=latest(&f);assert(t.command_epoch==UINT32_MAX&&t.faults&FOC_FAULT_EPOCH);
    command(&f,FOC_CMD_CLEAR,1,14,0,20);s=sample(14);
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_FAULT);
    assert(foc_spsc_push(&f.cmd,&old));s=sample(15);assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.command_epoch==UINT32_MAX);
    /* A fresh boot cannot adopt an already pending queue. A boot/session
     * fence outside this object is still required for late arriving writers. */
    foc_axis a;foc_axis_config cfg=f.axis.cfg;
    assert(foc_spsc_push(&f.cmd,&arm));assert(!foc_axis_init(&a,&cfg,&f.cmd,&f.tele));
    assert(foc_spsc_pop(&f.cmd,&arm));assert(!foc_axis_init(&a,&cfg,&f.cmd,&f.tele));
    (void)latest(&f);assert(foc_axis_init(&a,&cfg,&f.cmd,&f.tele));
    puts("STOP/fault/CLEAR/epoch exhaustion/reinit isolation PASS");
}
static void lease_boundary(void){
    for(unsigned running=0;running<2;running++){
        fixture f;init(&f);uint32_t start=UINT32_MAX-1u;
        foc_sample s=sample(start);command(&f,FOC_CMD_ARM,1,start,0,running?20:2);
        assert(!foc_axis_step(&f.axis,&s).enable);
        s=sample(start+1u);
        if(running)command(&f,FOC_CMD_RUN,2,s.tick,1,1);
        assert(foc_axis_step(&f.axis,&s).enable==(running!=0));
        s=sample(start+2u);command(&f,FOC_CMD_RUN,3,s.tick,1,20);
        assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_FAULT&&
               (f.axis.faults&FOC_FAULT_TIMEOUT)&&f.axis.command_epoch==1);
    }
    fixture f;init(&f);foc_sample s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,3);
    assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(1);command(&f,FOC_CMD_RUN,2,1,1,3);assert(foc_axis_step(&f.axis,&s).enable);
    s=sample(2);assert(foc_axis_step(&f.axis,&s).enable);
    s=sample(3);command(&f,FOC_CMD_RUN,3,3,1,3);assert(foc_axis_step(&f.axis,&s).enable);
}
static void current_consistency(void){
    fixture f;init(&f);foc_sample s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,20);
    assert(!foc_axis_step(&f.axis,&s).enable);
    s=sample(1);s.current=(foc_abc){10,10,10};command(&f,FOC_CMD_RUN,2,1,1,20);
    assert(!foc_axis_step(&f.axis,&s).enable&&f.axis.state==FOC_AXIS_FAULT&&(f.axis.faults&FOC_FAULT_PHASE_SUM));
}
static void publication_loss(void){
    fixture f;init(&f);
    assert(foc_spsc_init(&f.tele,f.ts,sizeof f.ts[0],2));
    f.axis.cfg.telemetry_decimation=1;
    for(uint32_t k=0;k<3;k++){foc_sample s=sample(k);assert(!foc_axis_step(&f.axis,&s).enable);}
    assert(foc_spsc_rejected(&f.tele)==1);
    foc_telemetry t;assert(foc_spsc_pop(&f.tele,&t)&&t.sample_seq==0);
    assert(foc_spsc_pop(&f.tele,&t)&&t.sample_seq==1);
    foc_sample s=sample(3);assert(!foc_axis_step(&f.axis,&s).enable);
    assert(foc_spsc_pop(&f.tele,&t)&&t.sample_seq==3&&t.telemetry_rejected==1);
}
static void sil(bool predictive){
    fixture f;init_policy(&f,predictive);pmsm p={.motor=MOTOR};foc_ab applied={0,0};
    float square=0,peak=0;unsigned count=0,valid_shadow=0;
    command(&f,FOC_CMD_ARM,1,0,0,200);uint32_t seq=2;
    for(uint32_t k=0;k<12000;k++){
        float ref=k<3000?2.0f:k<7000?-1.0f:1.5f;
        if(k==1||!(k%100))if(k)command(&f,FOC_CMD_RUN,seq++,k,ref,200);
        foc_sample s=sample(k);s.current=pmsm_current(&p);
        /* Plausible synthetic ADC rounding and controlled bus/plant mismatch, not board data. */
        s.current.u=roundf(s.current.u*512)/512;s.current.v=roundf(s.current.v*512)/512;s.current.w=roundf(s.current.w*512)/512;
        if(k>=5000){p.motor.rs=.24f;p.motor.ld=.000165f;p.motor.lq=.000165f;s.bus=20;}
        p.load_torque=k>=8000?.03f:0;s.theta=p.theta_elec;s.omega=p.omega_mech*MOTOR.pole_pairs;s.applied_voltage=applied;
        foc_output out=foc_axis_step(&f.axis,&s);
        if(k)assert(out.enable&&f.axis.faults==0);
        applied=out.enable?out.voltage_model:(foc_ab){0,0};
        pmsm_step(&p,applied,s.dt);
        assert(isfinite(p.iq)&&isfinite(p.id));
        if((k>1000&&k<2950)||(k>4000&&k<6950)||(k>8000)){
            float e=p.iq-ref;square+=e*e;peak=fmaxf(peak,fabsf(e));count++;
        }
        foc_telemetry t;while(foc_spsc_pop(&f.tele,&t))if(t.shadow.valid)valid_shadow++;
    }
    float rms=sqrtf(square/(float)count);printf("SIL %s 12000 samples, settled iq RMS %.6f A peak %.6f A, shadow valid records %u\n",predictive?"DPCC":"PI",rms,peak,valid_shadow);
    assert(rms<(predictive?.12f:.08f)&&peak<.2f);assert(foc_spsc_rejected(&f.tele)==0);
}
static void observer_standstill(void){
    foc_flux_observer o;assert(foc_flux_configure(&o,MOTOR,4e6f,80,.5f,4000));
    foc_observation s={.dt=.00005f,.bus=24};foc_estimate e;
    for(int i=0;i<100;i++){assert(FOC_FLUX_OBSERVER.step(&o,&s,&e));assert(!e.valid);}
}
static void observer_rotating(void){
    foc_flux_observer o;assert(foc_flux_configure(&o,MOTOR,4e6f,100,.5f,4000));
    foc_observation s={.dt=.00005f,.bus=24};foc_estimate e;
    float theta=.4f,omega=300,err=0;unsigned n=0;
    for(unsigned k=0;k<16000;k++){
        s.applied_voltage=(foc_ab){-omega*MOTOR.flux*sinf(theta),omega*MOTOR.flux*cosf(theta)};
        assert(FOC_FLUX_OBSERVER.step(&o,&s,&e));
        if(k>8000&&e.valid){float d=foc_wrap_pi(e.theta-theta);err+=d*d;n++;}
        theta=foc_wrap_pi(theta+omega*s.dt);
    }
    float rms=n?sqrtf(err/(float)n):100;
    printf("synthetic flux observer settled valid=%u, RMS phase %.5f rad\n",n,rms);
    assert(n>7000&&rms<.08f);
}
int main(void){modulation();faults();sample_age();queued_stop();command_epoch();lease_boundary();current_consistency();publication_loss();observer_standstill();observer_rotating();sil(false);sil(true);puts("control PASS");return 0;}
