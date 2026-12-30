/* Source audit witnesses: pure host fixtures, no hardware. */
#define main control_test_original_main
#include "../../../tests/test_control.c"
#undef main
#include "foc/port.h"
typedef struct{foc_sample s;unsigned stages,disables;bool read_fail,write_fail;} mock;
static bool read_sample(void *p,foc_sample *s){mock *m=p;*s=m->s;return !m->read_fail;}
static bool stage(void *p,foc_abc d){mock *m=p;assert(d.u>=0&&d.u<=1);m->stages++;return !m->write_fail;}
static void disable(void *p){((mock*)p)->disables++;}
#include "foc/service.h"
static void audit_step_order(void){
    fixture f;init(&f);
    foc_sample s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,2);
    (void)foc_axis_step(&f.axis,&s);
    s=sample(1);(void)foc_axis_step(&f.axis,&s);
    s=sample(2);command(&f,FOC_CMD_RUN,2,2,1,20);
    foc_output o=foc_axis_step(&f.axis,&s);
    printf("expired_arm_deadline=%u enable=%d faults=%u epoch=%u\n",2u,o.enable,f.axis.faults,f.axis.command_epoch);
    init(&f);s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,20);(void)foc_axis_step(&f.axis,&s);
    s=sample(1);command(&f,FOC_CMD_RUN,2,1,1,2);(void)foc_axis_step(&f.axis,&s);
    s=sample(2);(void)foc_axis_step(&f.axis,&s);
    s=sample(3);command(&f,FOC_CMD_RUN,3,3,1,20);o=foc_axis_step(&f.axis,&s);
    printf("expired_run_deadline=%u enable=%d faults=%u epoch=%u\n",3u,o.enable,f.axis.faults,f.axis.command_epoch);
}
static void audit_port_snapshot(void){
    fixture f;init(&f);f.axis.cfg.telemetry_decimation=1;
    mock m={.s=sample(0)};foc_port p;foc_port_ops io={&m,read_sample,stage,disable};
    assert(foc_port_init(&p,&f.axis,&io,0));
    command(&f,FOC_CMD_ARM,1,0,0,20);foc_port_adc_irq(&p);(void)latest(&f);
    m.s=sample(1);m.write_fail=true;
    command(&f,FOC_CMD_RUN,2,1,1,20);foc_port_adc_irq(&p);
    foc_telemetry t=latest(&f);
    printf("port_stage_failed: snapshot_enable=%d state=%d faults=%u; owner_state=%d faults=%u disables=%u\n",t.output.enable,t.state,t.faults,f.axis.state,f.axis.faults,m.disables);
    m.s=sample(2);m.read_fail=true;foc_port_adc_irq(&p);
    printf("port_read_failed: published_snapshot=%d\n",foc_spsc_pop(&f.tele,&t));
}
static void audit_current_sum(void){
    fixture f;init(&f);foc_sample s=sample(0);command(&f,FOC_CMD_ARM,1,0,0,20);(void)foc_axis_step(&f.axis,&s);
    s=sample(1);s.current=(foc_abc){10,10,10};command(&f,FOC_CMD_RUN,2,1,1,20);
    foc_output out=foc_axis_step(&f.axis,&s);
    printf("phase_sum=30A dq_norm=%.3f enable=%d faults=%u\n",hypotf(foc_clarke(s.current).alpha,foc_clarke(s.current).beta),out.enable,f.axis.faults);
}
static void audit_telemetry_loss(void){
    foc_spsc q;foc_telemetry buf[2],t={0};foc_frame frame;foc_service svc;
    assert(foc_spsc_init(&q,buf,sizeof t,2));foc_service_init(&svc,&q);
    for(uint32_t i=0;i<3;i++){t.tick=i;(void)foc_spsc_push(&q,&t);}
    assert(foc_service_stream(&svc,&frame));uint32_t seq0=frame.seq;
    t.tick=3;t.telemetry_rejected=foc_spsc_rejected(&q);assert(foc_spsc_push(&q,&t));
    assert(foc_service_stream(&svc,&frame));
    printf("telemetry_rejected=%u frame_seq=%u,%u second_size=%u\n",t.telemetry_rejected,seq0,frame.seq,frame.size);
}
static void audit_music_current(void){
    fixture f;init(&f);foc_music m;static const foc_note note[]={{440,.1f,2000}};
    foc_music_config cfg={.notes=note,.count=1,.attack_ticks=80,.rate_hz=20000,.max_total_ticks=3000,.current_cap=.12f,.max_frequency_hz=600,.max_elec_speed=1,.max_angle_drift=.1f,.max_q_current=.05f};
    assert(foc_music_init(&m,&cfg));foc_axis_config ac=f.axis.cfg;ac.music=&m;
    assert(foc_axis_init(&f.axis,&ac,&f.cmd,&f.tele));
    foc_sample s=sample(0);s.music_permit=true;command(&f,FOC_CMD_ARM,1,0,0,20);(void)foc_axis_step(&f.axis,&s);
    s=sample(1);s.music_permit=true;s.current=(foc_abc){1,-.5f,-.5f};command(&f,FOC_CMD_MUSIC,2,1,0,20);
    foc_output out=foc_axis_step(&f.axis,&s);
    printf("music measured_d=1A ref_cap=.12A enable=%d faults=%u\n",out.enable,f.axis.faults);
}
static void audit_observer_limit(void){
    foc_flux_observer flux;foc_smo smo;
    assert(foc_flux_configure(&flux,MOTOR,4e6f,80,.5f,100));
    assert(foc_smo_configure(&smo,MOTOR,8,2,500,.5f,100));
    foc_observation in={.dt=.00005f,.bus=24};
    foc_estimate ef={0},es={0};float theta=.4f;unsigned vf=0,vs=0;
    for(unsigned k=0;k<16000;k++){
        in.applied_voltage=(foc_ab){-300*MOTOR.flux*sinf(theta),300*MOTOR.flux*cosf(theta)};
        assert(FOC_FLUX_OBSERVER.step(&flux,&in,&ef));
        assert(FOC_SMO_OBSERVER.step(&smo,&in,&es));
        vf+=(unsigned)(k>8000&&ef.valid);
        vs+=(unsigned)(k>8000&&es.valid);
        theta=foc_wrap_pi(theta+300*in.dt);
    }
    printf("synthetic omega=300 configured max=100; flux_valid=%u omega=%.3f; smo_valid=%u omega=%.3f\n",vf,ef.omega,vs,es.omega);
}
int main(void){audit_observer_limit();audit_music_current();audit_step_order();audit_port_snapshot();audit_current_sum();audit_telemetry_loss();return 0;}
