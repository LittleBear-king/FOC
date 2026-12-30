#define _POSIX_C_SOURCE 200809L
#include "foc/axis.h"
#include "foc/control.h"
#include "foc/observer.h"
#include <stdlib.h>
#include <stdio.h>
#include <time.h>
#define N 100000u
static uint64_t times[N];
static uint64_t ns(void){struct timespec t;if(clock_gettime(CLOCK_MONOTONIC,&t))exit(2);return (uint64_t)t.tv_sec*1000000000u+(uint64_t)t.tv_nsec;}
static int compare(const void *a,const void *b){uint64_t x=*(const uint64_t*)a,y=*(const uint64_t*)b;return x>y?1:x<y?-1:0;}
static void run(bool shadow){
    foc_motor m={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f,.inertia=.003f,.friction=.0002f,.pole_pairs=7};
    foc_pi pi;foc_flux_observer fl;foc_spsc cmd;foc_command storage[8];
    if(!foc_spsc_init(&cmd,storage,sizeof storage[0],8)||!foc_pi_configure(&pi,m,2000,2000)||!foc_flux_configure(&fl,m,4e6f,80,.5f,4000))exit(2);
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,
        .modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,NULL},.shadow={shadow?&FOC_FLUX_OBSERVER:NULL,&fl},.controller={&FOC_PI_CONTROL,&pi}};
    foc_axis a;if(!foc_axis_init(&a,&c,&cmd,NULL))exit(2);uint32_t seq=1;
    for(uint32_t k=0;k<N+2000;k++){
        if(k==0||k==1||k%64==0){
            foc_command co={seq++,k,200,k?FOC_CMD_RUN:FOC_CMD_ARM,{0,1},0};
            if(!foc_spsc_push(&cmd,&co))exit(2);
        }
        foc_sample s={.tick=k,.capture_tick=k,.angle_tick=k,.dt=.00005f,.bus=24,.sensor_valid=true,.sample_valid=true,.theta=.5f,.omega=100};
        uint64_t start=ns();foc_output o=foc_axis_step(&a,&s);uint64_t end=ns();
        if(k&&!o.enable)exit(2);
        if(k>=2000)times[k-2000]=end-start;
    }
    qsort(times,N,sizeof times[0],compare);
    printf("host axis %s: n=%u p50=%llu ns p99=%llu ns p99.9=%llu ns max=%llu ns\n",shadow?"primary+shadow":"primary",N,
        (unsigned long long)times[N/2],(unsigned long long)times[N*99/100],(unsigned long long)times[N*999/1000],(unsigned long long)times[N-1]);
}
int main(void){run(false);run(true);return 0;}
