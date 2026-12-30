#include "foc/params.h"
#include "foc/control.h"
#include "foc/observer.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const foc_motor lo={.rs=.01f,.ld=.00001f,.lq=.00001f,.flux=.0001f,.inertia=.0000001f,.friction=0,.pole_pairs=1};
static const foc_motor hi={.rs=1,.ld=.001f,.lq=.001f,.flux=.1f,.inertia=.01f,.friction=.1f,.pole_pairs=20};
static const foc_motor base={.rs=.2f,.ld=.00015f,.lq=.00017f,.flux=.003f,.inertia=.00002f,.friction=.00001f,.pole_pairs=7};
static const uint32_t profile=0x12345678u;
static void put32(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8u*i));}
static void checksum(uint8_t *b){put32(b+FOC_PARAM_RECORD_SIZE-4,foc_param_crc32(b,FOC_PARAM_RECORD_SIZE-4));}

int main(int argc,char **argv){
    foc_param_record initial={.profile_id=profile,.revision=1,.motor=base};
    foc_param_record next=initial;next.revision=2;next.motor.rs=.23f;
    uint8_t wire[FOC_PARAM_RECORD_SIZE],bad[FOC_PARAM_RECORD_SIZE];
    assert(foc_param_crc32((const uint8_t*)"123456789",9)==0xcbf43926u);
    assert(foc_param_encode(&next,wire,sizeof wire));
    const uint8_t header[]={0x46,0x50,0x43,0x31,1,0,36,0,0x78,0x56,0x34,0x12,2,0,0,0,7,0,0,0};
    assert(memcmp(wire,header,sizeof header)==0);
    if(argc==2&&strcmp(argv[1],"--wire")==0){
        for(size_t i=0;i<sizeof wire;i++)printf("%02x",wire[i]);
        puts("");return 0;
    }
    foc_param_record dst={0};
    assert(foc_param_decode(wire,sizeof wire,&dst));
    assert(dst.profile_id==profile&&dst.revision==2&&dst.motor.pole_pairs==7&&dst.motor.rs==next.motor.rs);
    for(size_t i=0;i<sizeof wire;i++){
        memcpy(bad,wire,sizeof bad);bad[i]^=1u;
        assert(!foc_param_decode(bad,sizeof bad,&dst));
        assert(dst.revision==2&&dst.motor.rs==next.motor.rs); /* rejection does not mutate */
    }
    assert(!foc_param_decode(wire,sizeof wire-1,&dst));
    memcpy(bad,wire,sizeof bad);bad[4]=2;checksum(bad);
    assert(!foc_param_decode(bad,sizeof bad,&dst)); /* valid CRC cannot change schema */
    memcpy(bad,wire,sizeof bad);bad[18]=1;checksum(bad);
    assert(!foc_param_decode(bad,sizeof bad,&dst));
    memcpy(bad,wire,sizeof bad);put32(bad+20,0x7fc00000u);checksum(bad);
    assert(!foc_param_decode(bad,sizeof bad,&dst));
    foc_param_bank bank;
    assert(foc_param_bank_init(&bank,&initial,&lo,&hi));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,1,false)==FOC_PARAM_NOT_DISABLED);
    assert(bank.active.revision==1&&bank.active.motor.rs==base.rs);
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,0,true)==FOC_PARAM_STALE);
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,1,true)==FOC_PARAM_OK);
    assert(bank.active.revision==2&&bank.active.motor.rs==.23f);
    /* Consumers are separately initialized from one accepted snapshot. */
    foc_pi pi;foc_dpcc dpcc;foc_flux_observer flux;
    assert(foc_pi_configure(&pi,bank.active.motor,1000,1000));
    assert(foc_dpcc_configure(&dpcc,bank.active.motor,.2f));
    assert(pi.motor.rs==dpcc.motor.rs&&fabsf(pi.ki_q-230.f)<.001f);
    /* Non-salient observer must reject a valid but incompatible IPMSM record. */
    assert(!foc_flux_configure(&flux,bank.active.motor,1000,50,.1f,1000));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,2,true)==FOC_PARAM_STALE);
    next.revision=3;next.profile_id=profile+1;
    assert(foc_param_encode(&next,wire,sizeof wire));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,2,true)==FOC_PARAM_PROFILE);
    next.profile_id=profile;next.motor.rs=1.5f;
    assert(foc_param_encode(&next,wire,sizeof wire));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,2,true)==FOC_PARAM_RANGE);
    assert(bank.active.revision==2&&bank.active.motor.rs==.23f);
    next.motor=base;next.revision=4;
    assert(foc_param_encode(&next,wire,sizeof wire));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,2,true)==FOC_PARAM_STALE);
    next.revision=3;next.motor.flux=NAN;
    assert(!foc_param_encode(&next,wire,sizeof wire));
    next.motor=base;next.motor.pole_pairs=0;
    assert(!foc_param_encode(&next,wire,sizeof wire));
    foc_motor invalid=lo;invalid.ld=.002f;
    assert(!foc_param_bank_init(&bank,&initial,&invalid,&hi));
    assert(bank.active.revision==2);
    initial.revision=UINT32_MAX;
    assert(foc_param_bank_init(&bank,&initial,&lo,&hi));
    next=initial;next.revision=1;
    assert(foc_param_encode(&next,wire,sizeof wire));
    assert(foc_param_bank_commit(&bank,wire,sizeof wire,UINT32_MAX,true)==FOC_PARAM_STALE);
    puts("Parameter wire, per-byte corruption, incompatible schema/profile, stale/range/active rejection passed");
    return 0;
}
