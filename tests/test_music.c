#include "foc/music.h"
#include "foc/axis.h"
#include "foc/control.h"
#include "foc/observer.h"
#include "pmsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stddef.h>
/* Isolated synthetic A4 tone for verifying timing and peak limits, not a song. */
static const foc_note test_tone[]={{440,.1f,2000},{0,0,400}};
static foc_music_config config(void){
    return (foc_music_config){.notes=test_tone,.count=2,.attack_ticks=80,.rate_hz=20000,.max_total_ticks=10000,.current_cap=.12f,.measured_current_cap=.15f,.max_frequency_hz=600,.max_elec_speed=1,.max_angle_drift=.1f,.max_q_current=.05f};
}
static void tone(void){
    foc_music m;foc_music_config c=config();assert(foc_music_init(&m,&c));assert(foc_music_start(&m,FOC_PI-.02f));
    assert(foc_music_guard(&m,-FOC_PI+.02f,.1f,(foc_dq){0,.01f},true));assert(!foc_music_guard(&m,0,0,(foc_dq){0,0},true));assert(!foc_music_guard(&m,FOC_PI-.02f,0,(foc_dq){.149f,.03f},true));
    float peak=0,last=0;unsigned crossings=0;foc_dq ref;
    for(int k=0;k<2400;k++){
        assert(foc_music_next(&m,.00005f,&ref)==FOC_MUSIC_ACTIVE);assert(ref.q==0);peak=fmaxf(peak,fabsf(ref.d));
        if(last<=0&&ref.d>0)crossings++;
        last=ref.d;if(k==0||k>=1999)assert(ref.d==0);
    }
    assert(crossings>=43&&crossings<=45&&peak<=.10001f&&peak>.09f);
    assert(foc_music_next(&m,.00005f,&ref)==FOC_MUSIC_DONE);assert(ref.d==0&&!m.playing);
    c.current_cap=.08f;assert(!foc_music_init(&m,&c));
    c=config();assert(foc_music_init(&m,&c));assert(foc_music_start(&m,0));
    assert(foc_music_next(&m,.0001f,&ref)==FOC_MUSIC_INVALID&&!m.playing);
    printf("A4 synthetic setpoint, crossings=%u peak=%.6f A, zero q-ref\n",crossings,peak);
}
static void axis_test(void){
    foc_music m;foc_music_config mc=config();assert(foc_music_init(&m,&mc));
    foc_pi pi;foc_motor motor={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};assert(foc_pi_configure(&pi,motor,2000,2000));
    foc_spsc cmd;foc_command storage[8];assert(foc_spsc_init(&cmd,storage,sizeof storage[0],8));
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,.modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,NULL},.controller={&FOC_PI_CONTROL,&pi},.music=&m};
    foc_axis a;assert(foc_axis_init(&a,&c,&cmd,NULL));foc_sample s={.dt=.00005f,.bus=24,.sample_valid=true,.sensor_valid=true,.music_permit=true};
    foc_command co={1,0,20,FOC_CMD_ARM,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));assert(!foc_axis_step(&a,&s).enable);
    co=(foc_command){2,1,20,FOC_CMD_MUSIC,{0,0},a.command_epoch};s.tick=1;s.capture_tick=s.angle_tick=s.tick;assert(foc_spsc_push(&cmd,&co));assert(foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_MUSIC);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(foc_axis_step(&a,&s).enable);s.tick++;s.capture_tick=s.angle_tick=s.tick;s.music_permit=false;
    assert(!foc_axis_step(&a,&s).enable&&a.faults&FOC_FAULT_MUSIC&&!m.playing);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;s.music_permit=true;assert(!foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_FAULT);
    co=(foc_command){3,s.tick+1,20,FOC_CMD_CLEAR,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(!foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_IDLE);
    /* Re-arm explicitly, renew the lease from the command queue on each 100th
     * tick. Both notes complete, the endpoint is disabled without rearming. */
    s.tick++;s.capture_tick=s.angle_tick=s.tick;co=(foc_command){4,s.tick,200,FOC_CMD_ARM,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));assert(!foc_axis_step(&a,&s).enable);
    uint32_t seq=5;
    for(unsigned i=0;i<2400;i++){
        s.tick++;s.capture_tick=s.angle_tick=s.tick;
        if(i%100==0){co=(foc_command){seq++,s.tick,200,FOC_CMD_MUSIC,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));}
        assert(foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_MUSIC);
        assert(a.reference.q==0&&fabsf(a.reference.d)<=.12f);
    }
    uint32_t music_epoch=a.command_epoch;
    co=(foc_command){seq++,s.tick,200,FOC_CMD_MUSIC,{0,0},music_epoch};assert(foc_spsc_push(&cmd,&co));
    co=(foc_command){seq++,s.tick,200,FOC_CMD_ARM,{0,0},music_epoch};assert(foc_spsc_push(&cmd,&co));
    co=(foc_command){seq++,s.tick,200,FOC_CMD_RUN,{0,1},music_epoch};assert(foc_spsc_push(&cmd,&co));
    s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(!foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_IDLE&&a.command_epoch==music_epoch+1);
    for(unsigned i=0;i<2;i++){s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(!foc_axis_step(&a,&s).enable&&a.state==FOC_AXIS_IDLE);}
    s.tick++;s.capture_tick=s.angle_tick=s.tick;co=(foc_command){seq++,s.tick,200,FOC_CMD_ARM,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));assert(!foc_axis_step(&a,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;co=(foc_command){seq++,s.tick,2,FOC_CMD_MUSIC,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));assert(foc_axis_step(&a,&s).enable);
    s.tick++;s.capture_tick=s.angle_tick=s.tick;assert(foc_axis_step(&a,&s).enable);s.tick++;s.capture_tick=s.angle_tick=s.tick;co=(foc_command){seq++,s.tick,200,FOC_CMD_MUSIC,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));assert(!foc_axis_step(&a,&s).enable&&a.faults&FOC_FAULT_TIMEOUT);
}
static void music_overcurrent(void){
    foc_music m;foc_music_config mc=config();assert(foc_music_init(&m,&mc));
    foc_pi pi;foc_motor motor={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};assert(foc_pi_configure(&pi,motor,2000,2000));
    foc_spsc cmd;foc_command storage[8];assert(foc_spsc_init(&cmd,storage,sizeof storage[0],8));
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,.modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,NULL},.controller={&FOC_PI_CONTROL,&pi},.music=&m};
    foc_axis a;assert(foc_axis_init(&a,&c,&cmd,NULL));
    foc_sample s={.dt=.00005f,.bus=24,.sample_valid=true,.sensor_valid=true,.music_permit=true};
    foc_command co={1,0,20,FOC_CMD_ARM,{0,0},0};assert(foc_spsc_push(&cmd,&co));assert(!foc_axis_step(&a,&s).enable);
    co=(foc_command){2,1,20,FOC_CMD_MUSIC,{0,0},0};s.tick=s.capture_tick=s.angle_tick=1;
    s.current=(foc_abc){1,-.5f,-.5f};assert(foc_spsc_push(&cmd,&co));
    assert(!foc_axis_step(&a,&s).enable&&a.faults&FOC_FAULT_MUSIC);
}
static void music_sil(void){
    foc_music m;foc_music_config mc=config();assert(foc_music_init(&m,&mc));
    foc_pi pi;foc_motor motor={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f,.inertia=.003f,.friction=.0002f,.pole_pairs=7};assert(foc_pi_configure(&pi,motor,2000,2000));
    foc_spsc cmd;foc_command storage[8];assert(foc_spsc_init(&cmd,storage,sizeof storage[0],8));
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,.modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,NULL},.controller={&FOC_PI_CONTROL,&pi},.music=&m};
    foc_axis a;assert(foc_axis_init(&a,&c,&cmd,NULL));pmsm p={.motor=motor};foc_ab voltage={0,0};
    uint32_t seq=1;float peak_d=0,peak_q=0,peak_speed=0;
    for(uint32_t k=0;k<2402;k++){
        if(k==0||k==1||(k>1&&k%100==1&&k<2401)){
            foc_command co={seq++,k,200,k?FOC_CMD_MUSIC:FOC_CMD_ARM,{0,0},a.command_epoch};assert(foc_spsc_push(&cmd,&co));
        }
        foc_sample s={.tick=k,.capture_tick=k,.angle_tick=k,.dt=.00005f,.bus=24,.sample_valid=true,.sensor_valid=true,.music_permit=true,.current=pmsm_current(&p),.theta=p.theta_elec,.omega=p.omega_mech*motor.pole_pairs,.applied_voltage=voltage};
        foc_output o=foc_axis_step(&a,&s);
        if(k>0&&k<2401)assert(o.enable);else assert(!o.enable);
        voltage=o.enable?o.voltage_model:(foc_ab){0,0};pmsm_step(&p,voltage,s.dt);
        peak_d=fmaxf(peak_d,fabsf(p.id));peak_q=fmaxf(peak_q,fabsf(p.iq));peak_speed=fmaxf(peak_speed,fabsf(p.omega_mech));
    }
    printf("SIL music d peak %.6f A q peak %.6f A mech speed peak %.6f rad/s\n",peak_d,peak_q,peak_speed);
    assert(peak_d>.02f&&peak_d<.12f&&peak_q<.005f&&peak_speed<.01f);
}
int main(void){tone();axis_test();music_overcurrent();music_sil();return 0;}
