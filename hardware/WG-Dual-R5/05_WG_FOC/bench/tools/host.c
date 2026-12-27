/* Link against the actual WG_FOC types, HAL and Clarke implementation. */
#include "hal_readout.h"
#include "core/transform.h"
#include "link.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <limits.h>
#include <string.h>
static void close_to(foc_real_t x,float wanted){assert(fabsf(FOC_TO_FLOAT(x)-wanted)<0.001f);}
static void dual(void)
{
    wg_axis_data d[2]={0};
    foc_hal_adc_t h[2];
    foc_abc_t abc;
    foc_ab_t ab;
    int32_t x,y,z;
    wg_sample p={.sample=1,.raw={{2148,1998,1998},{1958,2068,2148}},
         .bus=1897,.board={2048,1827},.motor={2048,0}};
    for(unsigned i=0;i<2;i++){
        d[i].axis=i;
        d[i].vdda_mv=3300;
        d[i].motor_curve=wg_ntc_10k_b3950;
        h[i]=wg_adc_hal(&d[i]);
        const foc_hal_adc_ops_t *op=h[i].ops;
        assert(op->init(h[i].ctx)==FOC_ERR_INVALID_ARG);
        for(unsigned k=0;k<3;k++)d[i].amp_per_lsb[k]=(i?-0.016f:0.016f);
        assert(op->init(h[i].ctx)==FOC_OK);
        assert(op->read_currents_raw(&d[i],&x,&y,&z)==FOC_ERR_NOT_READY);
        assert(wg_feed(&d[i],&p,7));
        assert(op->read_currents_raw(&d[i],&x,&y,&z)==FOC_OK);
        assert(x==(int32_t)p.raw[i][0]&&y==(int32_t)p.raw[i][1]&&z==(int32_t)p.raw[i][2]);
        assert(op->get_phase_currents(&d[i],0,&abc)==FOC_ERR_NOT_READY);
        op->set_current_offsets(&d[i],NAN,0,0);
        assert(!d[i].zero_ok);
        if(i)op->set_current_offsets(&d[i],2058,2048,2068);
        else op->set_current_offsets(&d[i],2048,2048,2048);
        assert(op->get_phase_currents(&d[i],0,&abc)==FOC_OK);
        close_to(abc.a,1.6f);close_to(abc.b,i?-0.32f:-0.8f);close_to(abc.c,i?-1.28f:-0.8f);
        foc_clarke_3ph(&abc,&ab);
        close_to(ab.alpha,1.6f); close_to(ab.beta,i?0.554256f:0.0f);
        close_to(op->get_vbus(&d[i]),23.995f);
        close_to(op->get_temp_mos(&d[i]),i?30.0f:25.0f);
        close_to(op->get_temp_motor(&d[i]),i?200.0f:25.0f);
        assert(!wg_feed(&d[i],&p,7));
        assert(op->get_phase_currents(&d[i],4,&abc)==FOC_ERR_NOT_READY);
        for(unsigned mask=0;mask<8;mask++){
            wg_sample q=p;q.sample=2+mask;
            for(unsigned k=0;k<3;k++)if(!(mask&(1u<<k)))q.raw[i][k]=0;
            assert(wg_feed(&d[i],&q,mask));
            foc_err_t r=op->get_phase_currents(&d[i],0,&abc);
            if(mask==3||mask>=5){
                assert(r==FOC_OK);
                close_to(abc.a,1.6f);close_to(abc.b,i?-0.32f:-0.8f);close_to(abc.c,i?-1.28f:-0.8f);
            }else assert(r==FOC_ERR_NOT_READY);
        }
        wg_sample q=p;
        q.sample=10;q.raw[i][2]=0;
        assert(wg_feed(&d[i],&q,7));
        assert(op->get_phase_currents(&d[i],0,&abc)==FOC_ERR_FAULT);
        q.sample=11;q.alarms=1;
        assert(!wg_feed(&d[i],&q,7));
        close_to(op->get_vbus(&d[i]),0.0f);
        close_to(op->get_temp_motor(&d[i]),200.0f);
    }
}
static void stale(void)
{
    uint8_t b[8]={82,53,1,254,1,0,0,0};
    wg_link l={0};
    assert(wg_accept(&l,UINT32_MAX-20u,WG_LINK_ID,0,0,8,b));
    b[2]=2;b[3]=253;b[6]=1;
    assert(wg_accept(&l,UINT32_MAX-11u,WG_LINK_ID,0,0,8,b));
    wg_expire(&l,17);assert(l.state==LINK_LIVE);
    wg_expire(&l,18);assert(l.state==LINK_OFF);
    /* All possible stale sequence values, including wrap at 65535. */
    for(unsigned i=0;i<65536u;i++){
        b[6]=i&255;b[7]=i>>8;
        assert(!wg_accept(&l,19,WG_LINK_ID,0,0,8,b));
    }
    for(unsigned i=0;i<256;i++)if(i!=8)assert(!wg_accept(&l,20,WG_LINK_ID,0,0,i,NULL));
    assert(!wg_accept(&l,20,WG_LINK_ID,0,0,8,NULL));
    uint8_t hello[]={82,53,1,254,2,0,0,0};
    assert(wg_accept(&l,21,WG_LINK_ID,0,0,8,hello));
    b[4]=2;
    for(unsigned i=1;i<=65535u;i++){
        b[6]=i&255;b[7]=i>>8;
        assert(wg_accept(&l,21+i,WG_LINK_ID,0,0,8,b));
    }
    b[6]=b[7]=0;
    assert(!wg_accept(&l,65557,WG_LINK_ID,0,0,8,b));
    assert(l.state==LINK_OFF);
}
int main(void)
{
    dual();stale();
    int32_t last=INT32_MAX,t=0;
    for(unsigned i=0;i<4096u;i++){
        bool ok=wg_r5_ntc_mc(i,&t);
        assert(ok==(i>=135u&&i<=3981u));
        if(ok){assert(t<last);last=t;}
        assert(wg_millivolts(i,3300u)==(uint32_t)floor(0.5+i*3300.0*157.0/40960.0));
    }
    for(unsigned i=0;i<8;i++)
        assert(wg_hall_word(i,i>>1,i>>2)==(i==7?0:i));
    puts(FOC_USE_FLOAT ? "float PASS" : "fixed PASS");
    return 0;
}
