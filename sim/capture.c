#include "foc/axis.h"
#include "foc/control.h"
#include "foc/observer.h"
#include "foc/service.h"
#include "pmsm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool write_frame(FILE *out,const foc_frame *f){
    uint8_t bytes[FOC_FRAME_MAX];size_t n;
    return foc_frame_encode(f,bytes,sizeof bytes,&n)&&fwrite(bytes,1,n,out)==n;
}
int main(int argc,char **argv){
    if(argc<2||argc>4){fprintf(stderr,"usage: foc_capture output.focbin [--v2] [--replace-synthetic]\n");return 2;}
    bool v2=false,replace=false;
    for(int i=2;i<argc;i++){if(!strcmp(argv[i],"--v2"))v2=true;else if(!strcmp(argv[i],"--replace-synthetic"))replace=true;else return 2;}
    FILE *out=fopen(argv[1],replace?"wb":"wbx");if(!out)return 2;
    foc_motor m={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f,.inertia=.003f,.friction=.0002f,.pole_pairs=7};
    foc_spsc cmd,tele;foc_command cs[8];foc_telemetry ts[64];foc_pi pi;foc_smo smo;
    if(!foc_spsc_init(&cmd,cs,sizeof cs[0],8)||!foc_spsc_init(&tele,ts,sizeof ts[0],64)||
       !foc_pi_configure(&pi,m,2000,2000)||!foc_smo_configure(&smo,m,8,2,500,.5f,4000)){fclose(out);return 2;}
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,
        .modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,NULL},.shadow={&FOC_SMO_OBSERVER,&smo},.controller={&FOC_PI_CONTROL,&pi}};
    foc_axis axis;if(!foc_axis_init(&axis,&c,&cmd,&tele)){fclose(out);return 2;}foc_service service;if(v2){if(!foc_service_init_v2(&service,&tele,1,c.telemetry_decimation)){fclose(out);return 2;}}else foc_service_init(&service,&tele);
    pmsm p={.motor=m};foc_ab applied={0,0};uint32_t seq=1;
    for(uint32_t k=0;k<12000;k++){
        if(k==0||k==1||k%100==0){
            float iq=k<3000?2:k<7000?-1:1.5f;
            foc_command co={seq++,k,200,k?FOC_CMD_RUN:FOC_CMD_ARM,{0,iq},0};
            if(!foc_spsc_push(&cmd,&co)){fclose(out);return 2;}
        }
        foc_sample s={.tick=k,.capture_tick=k,.angle_tick=k,.dt=.00005f,.bus=24,.sensor_valid=true,.sample_valid=true,.theta=p.theta_elec,.omega=p.omega_mech*m.pole_pairs,.current=pmsm_current(&p),.applied_voltage=applied};
        foc_output o=foc_axis_step(&axis,&s);if(k&&!o.enable){fclose(out);return 3;}
        applied=o.voltage_model;pmsm_step(&p,applied,s.dt);
        if(k%24==23){foc_frame f;while(foc_service_stream(&service,&f))if(!write_frame(out,&f)){fclose(out);return 2;}}
    }
    foc_frame f;while(foc_service_stream(&service,&f))if(!write_frame(out,&f)){fclose(out);return 2;}
    if(foc_spsc_rejected(&tele)){fclose(out);return 2;}
    return fclose(out)?2:0;
}
