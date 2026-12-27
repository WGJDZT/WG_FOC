/* No target hardware. Linked against WG_FOC's actual dual motor controller. */
#include "wg_r5.h"
#include "wg_r5_session.h"
#include "calibration/calib_offset.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    unsigned stops[2], rises[2], updates[2];
    uint16_t cc[2][3];
    bool live[2], ready[2], reject;
} mock_t;
static mock_t mock;
static wg_r5_board_t board;
static foc_motor_t motor[2];
static foc_dual_motor_t pair;
static foc_controller_cfg_t cfg[2];
static void inhibit(void *ctx,unsigned id)
{
    mock_t *m=ctx;
    assert(id<2);
    m->stops[id]++;
    m->live[id]=false;
    m->ready[id]=false;
}
static bool stage(void *ctx,unsigned id,uint16_t w,uint16_t v,uint16_t u)
{
    mock_t *m=ctx;
    m->cc[id][0]=w; m->cc[id][1]=v; m->cc[id][2]=u;
    m->updates[id]++;
    return !m->reject;
}
static bool ready(void *ctx,unsigned id) { return ((mock_t *)ctx)->ready[id]; }
static unsigned pulses;
static bool pulse(void *ctx,unsigned mask)
{
    mock_t *m=ctx;
    for(unsigned k=0;k<2;k++) if(m->ready[k]!=!!(mask&(1u<<k)) || m->live[k])return false;
    ++pulses;
    for(unsigned k=0;k<2;k++)if(mask&(1u<<k)){
        m->rises[k]++;m->live[k]=true;
    }
    return true;
}
static const wg_r5_port_t port={inhibit,stage,ready,pulse,&mock};
static void closef(float x,float y) { assert(fabsf(x-y)<0.001f); }
static const wg_r5_slopes_t *forced_slopes;
static void pre_zero(void)
{
    memset(&mock,0,sizeof mock);
    assert(wg_r5_init(&board,&port,7200u,20000.0f,3.30f));
    if(forced_slopes) assert(wg_r5_set_slopes(&board,forced_slopes));
    assert(!wg_r5_grant_once(&board,0));
    for (unsigned k=0;k<2;k++) {
        foc_controller_default_cfg(&cfg[k]);
        assert(wg_r5_bind(&board,k,&cfg[k]));
        assert(foc_controller_init(&motor[k],&cfg[k])==FOC_OK);
        assert(mock.stops[k]>=2 && !mock.live[k] && !mock.rises[k]);
        assert(mock.cc[k][0]==3600 && mock.cc[k][1]==3600 && mock.cc[k][2]==3600);
        mock.ready[k]=true; /* Simulate external supervisor after EN wake. */
    }
    foc_dual_motor_init(&pair,&motor[0],&motor[1],true,true);
    assert(wg_r5_housekeeping(&board,1897u,2048u,2048u,2048,2048));
}
static void setup(void)
{
    pre_zero();
    for (unsigned k=0;k<2;k++) {
        foc_hal_adc_t h=motor[k].hal_adc;
        foc_calib_offset_t cal;
        foc_calib_offset_cfg_t zcfg;
        foc_calib_offset_default_cfg(&zcfg);
        zcfg.sample_count=WG_R5_MIN_ZERO_FRAMES;
        zcfg.min_valid_raw=1800;
        zcfg.max_valid_raw=2296;
        foc_calib_offset_start(&cal,&zcfg);
        for (uint32_t i=0;i<zcfg.sample_count;i++) {
            uint32_t idx=UINT32_MAX-(zcfg.sample_count-1u-i);
            wg_r5_frame_t f={idx,(i&1)?2052u:2050u,2046u,2048u,7u};
            assert(wg_r5_push(&board,k,&f));
            assert(foc_calib_offset_step(&cal,&h)==(i+1==zcfg.sample_count));
        }
        float mean,sigma;
        uint16_t pp;
        assert(cal.passed && board.axis[k].calibrated && !board.axis[k].fresh);
        assert(wg_r5_zero_stats(&board.axis[k],0,&mean,&sigma,&pp));
        closef(mean,2051); closef(sigma,1); assert(pp==2);
        closef(h.ops->get_temp_motor(h.ctx),25.0f);
        closef(h.ops->get_temp_mos(h.ctx),25.0f);
        closef(h.ops->get_vbus(h.ctx),1897.0f*3.3f*board.bus_ratio/4096.0f);
        closef(motor[k].hal_pwm.ops->get_pwm_freq(motor[k].hal_pwm.ctx),20000.0f);
    }
}
static void arm_both(void)
{
    unsigned prior=pulses;
    assert(wg_r5_grant_once(&board,3));
    assert(!wg_r5_grant_once(&board,3));
    for (unsigned k=0; k<2; k++) {
        foc_hal_pwm_t h=motor[k].hal_pwm;
        h.ops->enable_output(h.ctx,true);
        if(!k)assert(!mock.live[0]&&!mock.live[1]&&pulses==prior);
    }
    assert(mock.live[0] && mock.live[1] && mock.rises[0]==1u && mock.rises[1]==1u && pulses==prior+1);
}
static void check_inhibit(wg_r5_error_t expected)
{
    assert(board.error==expected);
    assert(!mock.live[0] && !mock.live[1] && !mock.ready[0] && !mock.ready[1]);
    assert(!wg_r5_grant_once(&board,0) && !wg_r5_grant_once(&board,1));
}
static void check_zero_errors(void)
{
    int32_t u,v,w;
    wg_r5_frame_t z={1,2048,2048,2048,7};
    pre_zero();
    foc_hal_adc_t h=motor[0].hal_adc;
    assert(wg_r5_push(&board,0,&z));
    assert(h.ops->read_currents_raw(h.ctx,&u,&v,&w)==FOC_OK);
    assert(h.ops->read_currents_raw(h.ctx,&u,&v,&w)!=FOC_OK);
    check_inhibit(WG_R5_LOST_SAMPLE);
    pre_zero();
    assert(wg_r5_push(&board,0,&z));
    ++z.index;
    assert(!wg_r5_push(&board,0,&z));check_inhibit(WG_R5_LOST_SAMPLE);
    pre_zero();
    z.valid=3;
    assert(!wg_r5_push(&board,0,&z));check_inhibit(WG_R5_BAD_OFFSET);
    z.valid=7;
    for (unsigned mode=0;mode<6u;++mode) {
        pre_zero();
        for (uint32_t i=0;i<(mode?1024u:1023u);i++) {
            z.index=i;
            z.u=2048;
            if (mode==1) z.u=(i&1)?2054:2042; /* sigma=6, span=12 */
            if (mode==2 && !i) z.u=2112;        /* sigma<4, span=64 */
            assert(wg_r5_push(&board,0,&z));
            assert(h.ops->read_currents_raw(h.ctx,&u,&v,&w)==FOC_OK);
        }
        float avg=mode==2?2048.0625f:2048.0f;
        if (mode==3) avg+=1.0f;
        if (mode==4) avg=NAN;
        if (mode==5) mock.ready[0]=false;
        h.ops->set_current_offsets(h.ctx,avg,2048,2048);
        check_inhibit(WG_R5_BAD_OFFSET);
    }
    setup(); arm_both(); mock.ready[1]=false;
    z.index=0;
    assert(!wg_r5_fast(&board,&pair,0,&z));
    check_inhibit(WG_R5_NOT_READY);
    puts("PASS  WG_FOC 1024-frame calibration, 9 calibration fault cases and active peer fault");
}
static void check_slopes(void)
{
    /* Synthetic errors are intentionally different on all six channels. */
    const wg_r5_slopes_t slopes={{{46,48,49},{51,52,54}},15.51f};
    const uint8_t masks[4]={7,3,5,6};
    forced_slopes=&slopes; setup(); forced_slopes=NULL;
    closef(board.bus,1897*15.51f*3.3f/4096);
    for (unsigned i=0;i<4;i++) for(unsigned k=0;k<2;k++) {
        int q=k?-1:1;
        wg_r5_frame_t f={i,(uint16_t)(2051+48*q),(uint16_t)(2046-12*q),(uint16_t)(2048-36*q),masks[i]};
        if (!(f.valid&1)) f.u=4095;
        if (!(f.valid&2)) f.v=4095;
        if (!(f.valid&4)) f.w=4095;
        assert(wg_r5_fast(&board,&pair,k,&f));
        float u=q*48*3300.0f/4096/slopes.mv_per_amp[k][0];
        float v=-q*12*3300.0f/4096/slopes.mv_per_amp[k][1];
        float w=-q*36*3300.0f/4096/slopes.mv_per_amp[k][2];
        if (!(f.valid&1)) u=-v-w;
        if (!(f.valid&2)) v=-u-w;
        if (!(f.valid&4)) w=-u-v;
        closef(motor[k].tel.i_abc.a,u);
        closef(motor[k].tel.i_abc.b,v);
        closef(motor[k].tel.i_abc.c,w);
        closef(motor[k].tel.v_bus,board.bus);
    }
    arm_both();
    assert(!wg_r5_set_slopes(&board,&slopes));check_inhibit(WG_R5_BAD_BIND);
    for (unsigned i=0;i<8;i++) {
        assert(wg_r5_init(&board,&port,7200,20000,3.3f));
        wg_r5_slopes_t bad=slopes;
        if(i==0) bad.mv_per_amp[1][2]=NAN;
        if(i==1) bad.mv_per_amp[0][1]=44.99f;
        if(i==2) bad.mv_per_amp[1][0]=55.01f;
        if(i==3) bad.bus_ratio=INFINITY;
        if(i==4) bad.bus_ratio=15.19f;
        if(i==5) bad.bus_ratio=16.21f;
        if(i==6) assert(wg_r5_set_slopes(&board,&slopes));
        assert(!wg_r5_set_slopes(&board,i==7?NULL:&bad));
        check_inhibit(WG_R5_BAD_BIND);
        if(i!=6) { assert(!board.slopes_set); closef(board.bus_ratio,15.7f); }
    }
    setup();assert(!wg_r5_set_slopes(&board,&slopes));check_inhibit(WG_R5_BAD_BIND);
    for(unsigned m=0;m<4;m++) {
        setup();arm_both();
        wg_r5_frame_t f={0,2051,2046,2048,7};
        if(m==0) board.axis[0].offset[2]=NAN;
        if(m==1) board.axis[0].amp_per_count[0]=NAN;
        if(m==2) board.axis[0].amp_per_count[1]=0;
        if(m==3) board.axis[0].amp_per_count[2]=0.2f;
        assert(!wg_r5_fast(&board,&pair,0,&f));
        check_inhibit(WG_R5_BAD_ADC);
    }
    setup();arm_both();board.bus_ratio=NAN;
    assert(!wg_r5_housekeeping(&board,1897,2048,2048,2048,2048)); check_inhibit(WG_R5_BAD_BIND);
    forced_slopes=&slopes; setup(); forced_slopes=NULL;arm_both();
    /* 146 counts could look like <2.5 A uncorrected, but exceed the guard with 46 mV/A. */
    wg_r5_frame_t over={0,2197,1973,1975,7};
    assert(!wg_r5_fast(&board,&pair,0,&over));check_inhibit(WG_R5_OVERCURRENT);
    puts("PASS  6 independent slopes, bus ratio, 8 valid frames, 16 new fault paths including gain-aware shutdown");
}
static void flush(void *ctx){*(unsigned *)ctx=0;}
static void disconnect_cases(void)
{
    unsigned queued=0;
    wg_r5_session_t s={.board=&board,.clear_queue=flush,.queue=&queued,.identifier=0x521};
    for(unsigned i=0;i<14;i++){
        setup();
        uint32_t t=UINT32_MAX-12;
        assert(wg_r5_local_session(&s,t,i+1));
        assert(!wg_r5_watch(&s,t,true)); /* waiting for a fresh message */
        wg_r5_metadata_t f={i+1,1,t+1,0x521,8,true,true,true,false};
        assert(wg_r5_receive(&s,t+1,true,&f)&&wg_r5_watch(&s,t+1,true));
        assert(!mock.live[0]&&!mock.live[1]); /* RX alone cannot arm */
        arm_both();
        queued=4;
        f.sequence=2; f.received_ms=t+9;
        switch(i){
        case 0:assert(wg_r5_watch(&s,t+30,true));assert(!wg_r5_watch(&s,t+31,true));break;
        case 1:assert(!wg_r5_watch(&s,t+4,false));break;
        case 2:f.epoch--;break;
        case 3:f.sequence=1;break;
        case 4:f.sequence=3;break;
        case 5:f.received_ms=t+2;break;
        case 6:f.received_ms=t+11;break;
        case 7:f.data=false;break;
        case 8:f.standard=false;break;
        case 9:f.verified=false;break;
        case 10:f.dlc=7;break;
        case 11:f.dlc=9;break;
        case 12:f.stop=true;break;
        case 13:f.id++;break;
        }
        if(i>=2)assert(!wg_r5_receive(&s,t+10,true,&f));
        assert(s.fault&&!s.live&&!queued);
        check_inhibit(WG_R5_TRIPPED);
        assert(!wg_r5_receive(&s,t+11,true,&f));
        assert(!wg_r5_local_session(&s,t+12,i+2));
    }
    setup();
    assert(!wg_r5_local_session(&s,31,s.epoch));check_inhibit(WG_R5_TRIPPED);
    puts("PASS  14 communication trip cases, timer wrap, clear queued commands, no automatic restart");
}
int main(void)
{
    assert(WG_R5_A_PU_PORT==1 && WG_R5_A_PU_PIN==8 && WG_R5_B_PU_PORT==0 && WG_R5_B_PU_PIN==10);
    assert(WG_R5_A_PW_MUX==2 && WG_R5_A_PV_MUX==2 && WG_R5_A_PU_MUX==2 && WG_R5_B_PW_MUX==1);
    assert(WG_R5_A_SU_CHANNEL==2 && WG_R5_A_SV_CHANNEL==1 && WG_R5_A_SW_CHANNEL==0);
    assert(WG_R5_B_SU_CHANNEL==5 && WG_R5_B_SV_CHANNEL==4 && WG_R5_B_SW_CHANNEL==3);
    assert(WG_R5_A_NTC_CHANNEL==13 && WG_R5_B_NTC_CHANNEL==6 && WG_R5_VDC_CHANNEL==12);
    assert(WG_R5_A_MNTC_CHANNEL==10 && WG_R5_B_MNTC_CHANNEL==11);
    assert(WG_R5_B_CS_ABZ_MUX==2 && WG_R5_A_MOSI_ABZ_MUX==2);
    float t=0;
    assert(wg_r5_ntc_c(2048,&t)); closef(t,25.0f);
    assert(wg_r5_ntc_c(526,&t)); closef(t,75.0f);
    assert(!wg_r5_ntc_c(2048,NULL));
    for(unsigned adc=0;adc<4096;adc++){
        float previous=t;
        bool in_range=wg_r5_ntc_c((uint16_t)adc,&t);
        assert(in_range==(adc>=135 && adc<=3981));
        if (in_range && adc>135) assert(previous>t);
    }
    assert(wg_r5_ntc_c(1024,&t) && t>50 && t<55);
    assert(!wg_r5_ntc_c(4095,&t) && !wg_r5_ntc_c(0,&t));
    uint16_t c[3];
    foc_pwm_duty_t d={0.2f,0.5f,0.8f};
    assert(wg_r5_pwm_counts(&d,7200,c) && c[0]==5760u && c[1]==3600u && c[2]==1440u);
    d.tb=NAN; assert(!wg_r5_pwm_counts(&d,7200,c));
    d.tb=0.99f; assert(!wg_r5_pwm_counts(&d,7200,c));
    puts("PASS  clock, pin map, NTC, duty bounds and W/V/U compare order");

    setup();
    const float gain=3.3f/(4096.0f*0.05f);
    uint8_t masks[]={3,5,6,7};
    for (uint32_t i=0;i<4096u;i++) {
        for (unsigned k=0;k<2;k++) {
            int q=k? -1:1;
            uint8_t m=masks[(i+k)%4];
            wg_r5_frame_t f={i,(m&1)?(uint16_t)(2051+48*q):0u,(m&2)?(uint16_t)(2046-12*q):0u,
                                (m&4)?(uint16_t)(2048-36*q):0u,m};
            assert(wg_r5_fast(&board,&pair,k,&f));
            closef(motor[k].tel.i_abc.a,48*q*gain);
            closef(motor[k].tel.i_abc.b,-12*q*gain);
            closef(motor[k].tel.i_abc.c,-36*q*gain);
            closef(motor[k].tel.v_bus,1897*51.81f/4096.0f);
        }
    }
    assert(pair.isr_count[0]==4096u && pair.isr_count[1]==4096u);
    assert(!mock.rises[0] && !mock.rises[1]);
    puts("PASS  8192 real WG_FOC idle fast ISR calls, isolated axes, all valid masks, sequence wrap");
    wg_r5_frame_t good={0,2051,2046,2048,7};
    wg_r5_frame_t bad=good;
    setup();arm_both();bad.valid=2;
    assert(!wg_r5_fast(&board,&pair,0,&bad));check_inhibit(WG_R5_BAD_ADC);
    setup();arm_both();bad=good;bad.index=1;
    assert(!wg_r5_fast(&board,&pair,1,&bad));check_inhibit(WG_R5_LOST_SAMPLE);
    setup();arm_both();bad=good;bad.u=4095;
    assert(!wg_r5_fast(&board,&pair,0,&bad));check_inhibit(WG_R5_BAD_ADC);
    setup();arm_both();bad=good;bad.u=2251;
    assert(!wg_r5_fast(&board,&pair,1,&bad));check_inhibit(WG_R5_OVERCURRENT);
    setup();arm_both();bad=good;bad.u=2181;bad.v=1916;
    assert(!wg_r5_fast(&board,&pair,1,&bad));check_inhibit(WG_R5_TRIPPED);
    setup();arm_both();mock.ready[0]=false;
    assert(!wg_r5_fast(&board,&pair,0,&good));check_inhibit(WG_R5_NOT_READY);
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,3200,2048,2048,2048,2048));check_inhibit(WG_R5_BAD_BUS);
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,1897,0,2048,2048,2048));check_inhibit(WG_R5_BAD_NTC);
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,1897,2048,4095,2048,2048));check_inhibit(WG_R5_BAD_NTC);
    setup();arm_both();
    mock.reject=true;
    const foc_pwm_duty_t mid={.5f,.5f,.5f};
    cfg[1].hal_pwm.ops->set_duty(cfg[1].hal_pwm.ctx,&mid);check_inhibit(WG_R5_BAD_PWM);
    setup();cfg[0].hal_pwm.ops->enable_output(cfg[0].hal_pwm.ctx,true);
    check_inhibit(WG_R5_NOT_READY); assert(!mock.rises[0]);
    setup();arm_both();
    cfg[0].hal_pwm.ops->enable_output(cfg[0].hal_pwm.ctx,true);
    check_inhibit(WG_R5_NOT_READY);assert(mock.rises[0]==1);
    setup();cfg[0].hal_adc.ops->set_current_offsets(cfg[0].hal_adc.ctx,2048,NAN,2048);
    check_inhibit(WG_R5_BAD_OFFSET);
    setup();arm_both();cfg[0].hal_pwm.ops->set_brake(cfg[0].hal_pwm.ctx);
    check_inhibit(WG_R5_BRAKE_UNSUPPORTED);
    puts("PASS  14 trip cases, paired inhibition, no automatic re-arm");
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,1897,2048,2048,4095,2048));check_inhibit(WG_R5_BAD_NTC);
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,1897,2048,2048,2048,0));check_inhibit(WG_R5_BAD_NTC);
    setup();arm_both();
    assert(!wg_r5_housekeeping(&board,1897,2048,2048,390,2048));check_inhibit(WG_R5_BAD_NTC);
    setup();assert(wg_r5_grant_once(&board,1)); /* B EN unexpectedly high */
    cfg[0].hal_pwm.ops->enable_output(cfg[0].hal_pwm.ctx,true);check_inhibit(WG_R5_TRIPPED);
    for(unsigned k=0;k<2;k++){
        setup();mock.ready[k^1]=false;
        assert(wg_r5_grant_once(&board,1u<<k));
        cfg[k].hal_pwm.ops->enable_output(cfg[k].hal_pwm.ctx,true);
        assert(mock.live[k]&&!mock.live[k^1]&&!wg_r5_grant_once(&board,3));
        wg_r5_trip(&board,WG_R5_TRIPPED);check_inhibit(WG_R5_TRIPPED);
    }
    setup();assert(wg_r5_grant_once(&board,3));
    cfg[0].hal_pwm.ops->enable_output(cfg[0].hal_pwm.ctx,true);
    mock.ready[0]=false;
    cfg[1].hal_pwm.ops->enable_output(cfg[1].hal_pwm.ctx,true);
    check_inhibit(WG_R5_NOT_READY);assert(!mock.rises[0]&&!mock.rises[1]);
    setup();assert(wg_r5_grant_once(&board,3));board.grant_ticks=80;
    assert(!wg_r5_fast(&board,&pair,0,&good));check_inhibit(WG_R5_NOT_READY);
    setup();arm_both();board.supervision_ticks=120;
    assert(!wg_r5_fast(&board,&pair,1,&good));check_inhibit(WG_R5_NOT_READY);
    puts("PASS  two motor thermistors, shared ARM single edge, peer EN mismatch, stale permits and feedback");
    check_zero_errors();
    check_slopes();
    disconnect_cases();
    printf("Host sizes only: controller=%zu, board=%zu\n",sizeof(foc_motor_t),sizeof(wg_r5_board_t));
    return 0;
}

