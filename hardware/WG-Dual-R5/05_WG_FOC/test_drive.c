/* Host-only. WG_FOC dual current loops + its RK4 plant. No physical PWM. */
#include "wg_r5.h"
#include "tests/sim_pmsm.h"
#include "observer/encoder.h"
#include "observer/obs_smo.h"
#include "observer/obs_flux.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

enum { PERIOD = 7200 };
/* Both carriers in phase. Rank centers differ by 60 ADC clocks at 72 MHz.
 * For the independent plant models, the interval from sample to the shared
 * valley is 25 us +/- half this skew, the return interval is complementary. */
static double interval(unsigned axis,unsigned n)
{
    const double half_skew=30.0/72000000.0;
    return 0.000025+(axis==(n&1u)?half_skew:-half_skew);
}
static const float adc_a_per_count=3.3f/(4096.f*0.05f);
static const uint16_t zero[2][3] = {{2041,2050,2048},{2052,2046,2045}};
typedef struct {
    sim_pmsm_t plant;
    foc_encoder_t encoder;
    foc_motor_t ctl;
    uint16_t pre[3];
    bool allowed;
    unsigned rises;
    double peak, err, direct;
    unsigned samples;
} rig_t;
static rig_t axis[2];
static wg_r5_board_t hw;
static foc_dual_motor_t dual;

static void stop(void *ctx,unsigned k)
{
    rig_t *r=(rig_t *)ctx+k;
    r->allowed=false;
    r->plant.pwm_enabled=false;
}
static bool stage(void *ctx,unsigned k,uint16_t w,uint16_t v,uint16_t u)
{
    rig_t *r=(rig_t *)ctx+k;
    r->pre[0]=w;r->pre[1]=v;r->pre[2]=u;
    return true;
}
static void update(unsigned k)
{
    rig_t *r=&axis[k];
    r->plant.duty=(foc_pwm_duty_t){(float)r->pre[2]/PERIOD,(float)r->pre[1]/PERIOD,(float)r->pre[0]/PERIOD};
}
static bool ready(void *ctx,unsigned k)
{ return ((rig_t *)ctx)[k].allowed; }
static bool start(void *ctx,unsigned mask)
{
    assert(mask==3);
    for(unsigned k=0;k<2;k++){
        rig_t *r=(rig_t *)ctx+k;
        assert(!r->plant.pwm_enabled && r->allowed);
        r->plant.pwm_enabled=true; ++r->rises;
    }
    return true;
}
static foc_err_t enc_init(void *ctx){return ctx?FOC_OK:FOC_ERR_INVALID_ARG;}
static foc_err_t enc_read(void *ctx,uint32_t *count,bool *ok)
{
    *count=sim_pmsm_get_encoder_count((const sim_pmsm_t *)ctx);
    *ok=true;return FOC_OK;
}
static uint32_t enc_cpr(const void *ctx){return ((const sim_pmsm_t *)ctx)->cfg.encoder_cpr;}
static const foc_hal_encoder_ops_t encoder_port={.init=enc_init,.read_raw_count=enc_read,.get_cpr=enc_cpr};
static const wg_r5_port_t bridge={stop,stage,ready,start,axis};

static foc_obs_flux_t flux;
static foc_obs_smo_t smo;
static void sensorless_config(unsigned id,foc_controller_cfg_t *p)
{
    p->fsm_cfg.use_sensorless_startup=true;
    p->fsm_cfg.align_voltage=p->motor_param.rs*.75f;
    p->fsm_cfg.align_time_s=.22f;
    p->fsm_cfg.openloop_iq=.58f;
    p->fsm_cfg.openloop_accel_elec=230.f;
    p->fsm_cfg.handover_elec_speed=140.f;
    if(!id){
        foc_obs_flux_cfg_t settings;
        foc_obs_flux_default_cfg(&settings);
        settings.rs=p->motor_param.rs;settings.ls=p->motor_param.ld;
        settings.flux_linkage=p->motor_param.flux_linkage;
        settings.gain_gamma=250.f;settings.pll_bw_hz=80.f;
        foc_obs_flux_init(&flux,&settings);
        p->sensor=foc_obs_flux_as_sensor(&flux);
    }else{
        foc_obs_smo_cfg_t settings;
        foc_obs_smo_default_cfg(&settings);
        settings.rs=p->motor_param.rs;settings.ls=p->motor_param.ld;
        settings.min_lock_speed=60.f;settings.pll_bw_hz=80.f;
        settings.sat_width=.3f;settings.bemf_lpf_hz=350.f;settings.k_slide=3.5f;
        foc_obs_smo_init(&smo,&settings);
        p->sensor=foc_obs_smo_as_sensor(&smo);
    }
}
static void begin(bool observer)
{
    memset(axis,0,sizeof axis);
    assert(wg_r5_init(&hw,&bridge,PERIOD,20000,3.3f));
    assert(wg_r5_housekeeping(&hw,1897,2048,2048,2048,2048));
    for(unsigned k=0;k<2;++k){
        rig_t *r=&axis[k];
        sim_pmsm_cfg_t plant_cfg;
        sim_pmsm_default_cfg(&plant_cfg);
        if(k && !observer){
            plant_cfg.pole_pairs=5;
            plant_cfg.rs=.35;plant_cfg.ld=.00042;plant_cfg.lq=.00042;
        }
        sim_pmsm_init(&r->plant,&plant_cfg);
        foc_controller_cfg_t cfg;
        foc_controller_default_cfg(&cfg);
        assert(wg_r5_bind(&hw,k,&cfg));
        if(!observer){
            foc_encoder_cfg_t enc;
            foc_encoder_default_cfg(&enc);
            enc.hal=(foc_hal_encoder_t){.ctx=&r->plant,.ops=&encoder_port};
            enc.pole_pairs=plant_cfg.pole_pairs;
            enc.phase_lead_s=.00005f;
            assert(foc_encoder_init(&r->encoder,&enc)==FOC_OK);
            cfg.sensor=foc_encoder_as_sensor(&r->encoder);
        }
        cfg.motor_param.pole_pairs=plant_cfg.pole_pairs;
        cfg.motor_param.rs=(float)plant_cfg.rs;
        cfg.motor_param.ld=(float)plant_cfg.ld;
        cfg.motor_param.lq=(float)plant_cfg.lq;
        cfg.motor_param.flux_linkage=(float)plant_cfg.flux_linkage;
        if(observer){
            r->plant.mech_angle=k?.19:.25;
            sensorless_config(k,&cfg);
        }
        assert(foc_controller_init(&r->ctl,&cfg)==FOC_OK);
        foc_ctrl_path_auto_tune_current(&r->ctl.ctrl,&r->ctl.param,400.f);
        update(k);
        r->allowed=true;
        for(uint32_t i=0;i<1024;i++){
            wg_r5_frame_t raw={i,zero[k][0],zero[k][1],zero[k][2],7};
            assert(wg_r5_push(&hw,k,&raw));
            int32_t u,v,w;
            assert(cfg.hal_adc.ops->read_currents_raw(cfg.hal_adc.ctx,&u,&v,&w)==FOC_OK);
            assert(u==zero[k][0]&&v==zero[k][1]&&w==zero[k][2]);
        }
        cfg.hal_adc.ops->set_current_offsets(cfg.hal_adc.ctx,zero[k][0],zero[k][1],zero[k][2]);
        assert(foc_set_mode(&r->ctl,observer?FOC_MODE_SPEED:FOC_MODE_TORQUE_IQ)==FOC_OK);
    }
    foc_dual_motor_init(&dual,&axis[0].ctl,&axis[1].ctl,true,true);
    assert(wg_r5_housekeeping(&hw,1897,2048,2048,2048,2048));
}
static uint16_t quantize(float current,uint16_t offset)
{
    long adc=offset+lroundf(current/adc_a_per_count);
    assert(adc>0 && adc<4095);
    return (uint16_t)adc;
}
static bool tick(unsigned k,uint32_t frame)
{
    rig_t *r=&axis[k];
    foc_abc_t i;
    sim_pmsm_get_phase_currents(&r->plant,&i);
    uint8_t masks[4]={7,3,5,6};
    uint8_t valid=masks[(k+frame)%4];
    /* Deliberately replace the missing channel with a nonsensical ADC value. */
    wg_r5_frame_t f={1024+frame,(valid&1)?quantize(i.a,zero[k][0]):0,
        (valid&2)?quantize(i.b,zero[k][1]):4095,(valid&4)?quantize(i.c,zero[k][2]):0,valid};
    bool ok=wg_r5_fast(&hw,&dual,k,&f);
    r->peak=fmax(r->peak,hypot(r->plant.id,r->plant.iq));
    return ok;
}
static double angle_error(unsigned k)
{
    return remainder(axis[k].ctl.tel.elec_angle-axis[k].plant.mech_angle*axis[k].plant.cfg.pole_pairs,6.283185307179586);
}
static int sensorless_run(const char *path)
{
    FILE *out=path?fopen(path,"w"):NULL;
    assert(!path||out);
    if(out)fputs("time_ms,A_rad_s,A_est_rad_s,A_elec_err_rad,A_peak_A,B_rad_s,B_est_rad_s,B_elec_err_rad,B_peak_A,A_state,B_state\n",out);
    const float ref[2]={30.f,40.f};
    double step_ms[2]={0,0};
    begin(true);
    for(unsigned a=0;a<2;++a)foc_set_target_speed(&axis[a].ctl,ref[a]);
    for(uint32_t n=0;n<72000u;++n){
        if(n==80){
            assert(wg_r5_grant_once(&hw,3));
            assert(foc_dual_motor_enable_all(&dual)==FOC_OK);
        }
        if(n==52000)axis[0].plant.load_torque=axis[1].plant.load_torque=.02;
        if(n%40u==0u){
            assert(wg_r5_housekeeping(&hw,1897,2048,2048,2048,2048));
            foc_dual_motor_medium_isr(&dual,.001f);
        }
        if (n&1u) { update(0); update(1); }
        for(unsigned k=0; !(n&1u) && k<2; ++k) if(!tick(k,n/2)){
            fprintf(stderr,"Sensorless fault at %.3f ms, axis %u, code %u, peak %.3f %.3f, speed %.3f %.3f\n",
                    .025*n,k,(unsigned)hw.error,axis[0].peak,axis[1].peak,axis[0].plant.mech_speed,axis[1].plant.mech_speed);
            if(out)fclose(out);
            return 3;
        }
        for(unsigned a=0;a<2;a++){
            rig_t *r=&axis[a];
            sim_pmsm_step(&r->plant,interval(a,n));
            if(!step_ms[a]&&r->ctl.fsm.state==FOC_STATE_RUNNING)step_ms[a]=.025*n;
            if(n>=68000){
                ++r->samples;
                r->err+=pow(r->plant.mech_speed-ref[a],2);
                r->direct+=pow(angle_error(a),2);
            }
        }
        if(out&&n%40u==0u){
            fprintf(out,"%.3f",n*.025+.025);
            for(unsigned a=0;a<2;++a){
                rig_t *r=&axis[a];
                fprintf(out,",%.5f,%.5f,%.6f,%.5f",r->plant.mech_speed,r->ctl.tel.mech_speed,angle_error(a),r->peak);
            }
            fprintf(out,",%u,%u\n",(unsigned)axis[0].ctl.fsm.state,(unsigned)axis[1].ctl.fsm.state);
        }
    }
    if(out)fclose(out);
    for(unsigned k=0;k<2;k++){
        rig_t *r=&axis[k];
        double rms=sqrt(r->err/r->samples),err=sqrt(r->direct/r->samples);
        printf("Obs %c  %s  closed at %.1f ms, speed %.3f rad/s, speed RMSE %.4f, elec RMS %.4f rad, peak %.4f A\n",
                'A'+k,k?"SMO":"flux",step_ms[k],r->plant.mech_speed,rms,err,r->peak);
        fflush(stdout);
        if(!step_ms[k]||r->ctl.fsm.state!=FOC_STATE_RUNNING||r->rises!=1||!isfinite(rms)||!isfinite(err)||rms>2.0||err>.3)return 4;
    }
    wg_r5_trip(&hw,WG_R5_TRIPPED);
    assert(!axis[0].plant.pwm_enabled&&!axis[1].plant.pwm_enabled);
    puts("PASS  two simulated sensorless starts, 0.02 Nm load step, 36000 fast ISR calls per axis");
    return 0;
}
int main(int argc,char **argv)
{
    /* 40 kHz half-period model. A and B measure at the same peak, latch at the same valley.
       The motor model integrates average voltage, not physical gate transitions. */
    FILE *trace=argc>=2?fopen(argv[1],"w"):NULL;
    assert(argc==1||trace);
    if(trace)fputs("time_ms,A_ref_A,A_id_A,A_iq_A,A_rad_s,B_ref_A,B_id_A,B_iq_A,B_rad_s,A_latched,B_latched\n",trace);
    begin(false);
    const float targets[3][2]={{.65f,-.42f},{-.35f,.54f},{.22f,.36f}};
    for(uint32_t n=0;n<8000;n++){
        uint32_t frame=n/2;
        const unsigned idx=(n<3000?0:n<5600?1:2);
        if(n==0||n==3000||n==5600){
            for(unsigned a=0;a<2;a++)foc_set_target_iq(&axis[a].ctl,targets[idx][a]);
        }
        if (n==80) {
            assert(wg_r5_grant_once(&hw,3));
            assert(foc_dual_motor_enable_all(&dual)==FOC_OK);
        }
        if(n%40u==0u){
            assert(wg_r5_housekeeping(&hw,1897,2048,2048,2048,2048));
            foc_dual_motor_medium_isr(&dual,.001f);
        }
        if (n&1u) { update(0); update(1); }
        for(unsigned k=0; !(n&1u) && k<2; ++k) if(!tick(k,frame)){
            fprintf(stderr,"Frame %u axis %u board error %u\n",frame,k,(unsigned)hw.error);
            return 2;
        }
        for(unsigned a=0;a<2;a++){
            rig_t *r=&axis[a];
            sim_pmsm_step(&r->plant,interval(a,n));
            if((n>2000&&n<3000)||(n>4600&&n<5600)||n>7000){
                assert(r->plant.pwm_enabled);
                r->err+=pow(r->plant.iq-targets[idx][a],2);
                r->direct+=pow(r->plant.id,2);
                r->samples++;
            }
        }
        if(trace && n%4==0){
            fprintf(trace,"%.3f",n*.025+.025);
            for(unsigned a=0;a<2;a++){
                sim_pmsm_t *p=&axis[a].plant;
                fprintf(trace,",%.3f,%.7f,%.7f,%.5f",targets[idx][a],p->id,p->iq,p->mech_speed);
            }
            fprintf(trace,",%u,%u\n",(unsigned)axis[0].plant.pwm_enabled,(unsigned)axis[1].plant.pwm_enabled);
        }
    }
    if(trace)fclose(trace);
    for(unsigned k=0;k<2;k++){
        rig_t *r=&axis[k];
        double rmse=sqrt(r->err/r->samples),d=sqrt(r->direct/r->samples);
        printf("Sim %c  steps=%lu, peak=%.4f A, Iq RMSE=%.5f A, Id RMS=%.5f A, arm edges=%u\n",
                'A'+k,(unsigned long)dual.isr_count[k],r->peak,rmse,d,r->rises);
        fflush(stdout);
        assert(r->rises==1 && dual.isr_count[k]==4000 && r->samples==2997);
        assert(rmse<.06 && d<.06 && r->peak<1.2);
    }
    axis[1].allowed=false;
    assert(!tick(1,4000));
    assert(hw.error==WG_R5_NOT_READY && !axis[0].plant.pwm_enabled && !axis[1].plant.pwm_enabled);
    puts("PASS  dual encoder RK4 host simulation, 12-bit current codes, 2/3 shunt masks, W/V/U PWM counts, paired shutdown");
    return sensorless_run(argc==3 ? argv[2] : NULL);
}

