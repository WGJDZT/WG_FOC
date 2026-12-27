#include "hal_readout.h"
#include <math.h>
#include <stddef.h>
/* NTC ideal beta only, 10k pull-up, supply/reference matched. Run at slow rate. */
bool wg_ntc_10k_b3950(uint16_t raw,int32_t *mc)
{
    if(!mc || raw<32 || raw>4063) return false;
    float t=1.0f/(1.0f/298.15f+logf((float)raw/(4096.0f-raw))/3950.0f)-273.15f;
    if(!(t>=-40.0f && t<=150.0f)) return false;
    *mc=(int32_t)(t*1000.0f+(t>=0?0.5f:-0.5f));
    return true;
}
static bool valid_cfg(const wg_axis_data *d)
{
    if(!d || d->axis>1 || d->vdda_mv<3000 || d->vdda_mv>3600) return false;
    for(unsigned k=0;k<3;k++){
        float gain=fabsf(d->amp_per_lsb[k]);
        if(!(gain>=0.008f && gain<=0.024f)) return false;
    }
    return true;
}
static foc_err_t start(void *ctx)
{
    wg_axis_data *d=ctx;
    if(!valid_cfg(d))return FOC_ERR_INVALID_ARG;
    d->fresh=d->zero_ok=false;
    d->mask=0;
    d->image=(wg_sample){0};
    return FOC_OK;
}
bool wg_feed(wg_axis_data *d,const wg_sample *in,uint8_t valid)
{
    if(!d)return false;
    d->fresh=false;
    d->mask=0;
    if(!valid_cfg(d)||!in||!in->sample||in->alarms||valid>7u||in->bus>4095u)
        return false;
    if(d->image.sample && (int32_t)(in->sample-d->image.sample)<=0) return false;
    for(unsigned i=0;i<3u;i++)
        if(in->raw[d->axis][i]>4095u)return false;
    if(in->motor[d->axis]>4095u || in->board[d->axis]>4095u)return false;
    d->image=*in;
    d->mask=valid;
    d->fresh=true;
    return true;
}
static foc_err_t counts(void *ctx,int32_t *a,int32_t *b,int32_t *c)
{
    wg_axis_data *d=ctx;
    if(!valid_cfg(d)||!a||!b||!c)return FOC_ERR_INVALID_ARG;
    if(!d->fresh)return FOC_ERR_NOT_READY;
    *a=(int32_t)d->image.raw[d->axis][0];*b=(int32_t)d->image.raw[d->axis][1];
    *c=(int32_t)d->image.raw[d->axis][2];
    return FOC_OK;
}
static void set_zero(void *ctx,float a,float b,float c)
{
    wg_axis_data *d=ctx;
    if(!d)return;
    d->zero_ok=false;
    if(!valid_cfg(d))return;
    float z[3]={a,b,c};
    for(unsigned k=0;k<3;k++)if(!(z[k]>1536.0f && z[k]<2560.0f))return;
    for(unsigned k=0;k<3;k++)d->offset[k]=z[k];
    d->zero_ok=true;
}
static foc_err_t currents(void *ctx,uint8_t sector,foc_abc_t *out)
{
    (void)sector;
    wg_axis_data *d=ctx;
    if(!out||!valid_cfg(d))return FOC_ERR_INVALID_ARG;
    *out=(foc_abc_t){0};
    if(!d->zero_ok||!d->fresh)return FOC_ERR_NOT_READY;
    float x[3]={0};
    unsigned missing=0,where=0;
    for(unsigned k=0;k<3;k++){
        unsigned v=d->image.raw[d->axis][k];
        if(!(d->mask & (1u<<k))){missing++;where=k;continue;}
        if(v<16u||v>4079u)return FOC_ERR_FAULT;
        x[k]=((float)v-d->offset[k])*d->amp_per_lsb[k];
    }
    if(missing>1)return FOC_ERR_NOT_READY;
    if(missing==1)x[where]=-(x[(where+1)%3]+x[(where+2)%3]);
    out->a=FOC_FROM_FLOAT(x[0]);out->b=FOC_FROM_FLOAT(x[1]);out->c=FOC_FROM_FLOAT(x[2]);
    return FOC_OK;
}
static foc_real_t voltage(void *ctx)
{
    wg_axis_data *d=ctx;
    if(!valid_cfg(d)||!d->fresh)return FOC_FROM_FLOAT(0.0f);
    float mv=(float)wg_millivolts(d->image.bus,d->vdda_mv);
    return FOC_FROM_FLOAT(mv*0.001f);
}
static foc_real_t therm(void *ctx,bool external)
{
    wg_axis_data *d=ctx;
    int32_t mc=0;
    if(!valid_cfg(d)||!d->fresh)return FOC_FROM_FLOAT(200.0f);
    bool ok=external ? d->motor_curve && d->motor_curve((uint16_t)d->image.motor[d->axis],&mc)
                     : wg_r5_ntc_mc((uint16_t)d->image.board[d->axis],&mc);
    if(!ok || mc < -50000 || mc>180000)return FOC_FROM_FLOAT(200.0f);
    float deg=(float)mc*0.001f;
    return FOC_FROM_FLOAT(deg);
}
static foc_real_t board(void *ctx){return therm(ctx,false);}
static foc_real_t motor(void *ctx){return therm(ctx,true);}
foc_hal_adc_t wg_adc_hal(wg_axis_data *axis)
{
    static const foc_hal_adc_ops_t ops={
        .init=start,.read_currents_raw=counts,.set_current_offsets=set_zero,
        .get_phase_currents=currents,.get_vbus=voltage,
        .get_temp_mos=board,.get_temp_motor=motor
    };
    return (foc_hal_adc_t){.ops=&ops,.ctx=axis};
}
