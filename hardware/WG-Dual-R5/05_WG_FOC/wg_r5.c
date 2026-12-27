/* WG Dual R5. Engineering bring-up adapter. Never call grant from fault recovery. */
#include "wg_r5.h"
#include "wg_r5_ntc.h"
#include <math.h>
#include <string.h>

static bool between(float x, float lo, float hi)
{
    return isfinite(x) && x >= lo && x <= hi;
}

bool wg_r5_ntc_c(uint16_t count, float *deg_c)
{
    int32_t temp;
    if (!deg_c || !wg_r5_ntc_mc(count, &temp)) return false;
    *deg_c = (float)temp / 1000.0f;
    return true;
}

bool wg_r5_pwm_counts(const foc_pwm_duty_t *d, uint16_t arr, uint16_t cc[3])
{
    if (!d || !cc || arr < 100u ||
        !between(d->ta,0.1f,0.9f) || !between(d->tb,0.1f,0.9f) ||
        !between(d->tc,0.1f,0.9f)) return false;
    /* PWM mode 1, active high, center aligned. Both timers wire W,V,U. */
    cc[0]=(uint16_t)(d->tc*arr + 0.5f);
    cc[1]=(uint16_t)(d->tb*arr + 0.5f);
    cc[2]=(uint16_t)(d->ta*arr + 0.5f);
    return true;
}

static void off(wg_r5_axis_t *a)
{
    wg_r5_board_t *b=a->board;
    b->io.inhibit(b->io.ctx,a->id);
    a->running=false;
    a->granted=false;
    a->calibrated=false;
    a->fresh=false;
    a->seen=false;
    memset(&a->zero,0,sizeof a->zero);
}

void wg_r5_trip(wg_r5_board_t *b, wg_r5_error_t reason)
{
    if (!b) return;
    if (b->error == WG_R5_OK) b->error=(reason==WG_R5_OK) ? WG_R5_TRIPPED : reason;
    b->requested=b->pending=0;
    if (b->io.inhibit) {
        for (unsigned i=0; i<2; ++i) {
            b->io.inhibit(b->io.ctx,i);
            b->axis[i].running=false;
            b->axis[i].granted=false;
            b->axis[i].fresh=false;
            b->axis[i].calibrated=false;
        }
    }
}

static bool fail(wg_r5_board_t *b, wg_r5_error_t e)
{
    wg_r5_trip(b,e);
    return false;
}

bool wg_r5_init(wg_r5_board_t *b, const wg_r5_port_t *p, uint16_t arr,
                float hz, float vref)
{
    if (!b || !p || !p->inhibit) return false;
    wg_r5_port_t io=*p;
    io.inhibit(io.ctx,0); io.inhibit(io.ctx,1);
    memset(b,0,sizeof *b);
    b->io=io;
    if (!io.ready || !io.stage || !io.arm || arr<100u ||
        !between(hz,8000.0f,20000.0f) || !between(vref,3.15f,3.45f))
        return fail(b,WG_R5_BAD_BIND);
    b->arr=arr;
    b->pwm_hz=hz;
    b->vref=vref;
    b->bus_ratio=15.7f;
    b->peak_guard=2.5f;   /* Low-energy bring-up only, never a continuous rating. */
    for (unsigned i=0; i<2; ++i) {
        b->axis[i].board=b;
        b->axis[i].id=i;
        for (unsigned k=0;k<3;k++) b->axis[i].amp_per_count[k]=vref/(4096.0f*10.0f*0.005f);
    }
    return true;
}

bool wg_r5_set_slopes(wg_r5_board_t *b,const wg_r5_slopes_t *measured)
{
    if (!b || b->error) return false;
    if (!measured || b->bus_ok || b->slopes_set ||
        !between(b->vref,3.15f,3.45f) || !between(measured->bus_ratio,15.2f,16.2f))
        return fail(b,WG_R5_BAD_BIND);
    for (unsigned i=0;i<2;i++) {
        const wg_r5_axis_t *a=&b->axis[i];
        if (a->board!=b || a->seen || a->calibrated || a->running || a->granted || a->fresh)
            return fail(b,WG_R5_BAD_BIND);
        for (unsigned k=0;k<3;k++)
            if (!between(measured->mv_per_amp[i][k],45.0f,55.0f))
                return fail(b,WG_R5_BAD_BIND);
    }
    /* Commit all seven coefficients together, before any conversion. */
    b->bus_ratio=measured->bus_ratio;
    for (unsigned i=0;i<2;i++)
        for (unsigned k=0;k<3;k++)
            b->axis[i].amp_per_count[k]=(1000.0f*b->vref)/(4096.0f*measured->mv_per_amp[i][k]);
    b->slopes_set=true;
    return true;
}

/* Only for insulated 10k B3950 probes. Replace with actual motor curve.
 * The fit is on the slow path. No division or logarithm in the fast ISR. */
static bool winding_temp(uint16_t x,float *t)
{
    if (!x || x>=4095) return false;
    *t=1.0f/(1.0f/298.15f+logf((float)x/(4096.0f-x))/3950.0f)-273.15f;
    return between(*t,-40.0f,150.0f);
}
bool wg_r5_housekeeping(wg_r5_board_t *b, uint16_t bus, uint16_t ntc_a, uint16_t ntc_b,
                        uint16_t motor_a, uint16_t motor_b)
{
    float t[2], w[2];
    if (!b || b->error) return false;
    if (!between(b->bus_ratio,15.2f,16.2f)) return fail(b,WG_R5_BAD_BIND);
    const float voltage=bus*(b->bus_ratio*b->vref/4096.0f);
    if (!between(voltage,10.5f,25.5f)) return fail(b,WG_R5_BAD_BUS);
    if (!wg_r5_ntc_c(ntc_a,&t[0]) || !wg_r5_ntc_c(ntc_b,&t[1]) ||
        !winding_temp(motor_a,&w[0]) || !winding_temp(motor_b,&w[1]) ||
        t[0]>=75.0f || t[1]>=75.0f || w[0]>=80.0f || w[1]>=80.0f) return fail(b,WG_R5_BAD_NTC);
    b->supervision_ticks=0;
    b->bus=voltage;
    b->bus_ok=true;
    for (unsigned i=0; i<2; ++i) {
        b->axis[i].temperature=t[i]; b->axis[i].winding=w[i]; b->axis[i].ntc_ok=true;
    }
    return true;
}

/* Call in the same serialized context as the associated fast_tick. A new
 * sample is never synthesized from a previous PWM period. */
bool wg_r5_push(wg_r5_board_t *b,unsigned id,const wg_r5_frame_t *p)
{
    if (!b || b->error) return false;
    if (id>1u || !p) return fail(b,WG_R5_BAD_ADC);
    wg_r5_axis_t *a=&b->axis[id];
    if (a->fresh || (a->seen && p->index!=(uint32_t)(a->last.index+1u)))
        return fail(b,WG_R5_LOST_SAMPLE);
    if (!a->calibrated && p->valid!=7u) return fail(b,WG_R5_BAD_OFFSET);
    uint8_t m=p->valid;
    if (m!=3u && m!=5u && m!=6u && m!=7u) return fail(b,WG_R5_BAD_ADC);
    const uint16_t counts[]={p->u,p->v,p->w};
    for (unsigned k=0; k<3; ++k) {
        if ((m & (1u<<k)) && (counts[k]<320u || counts[k]>3776u)) return fail(b,WG_R5_BAD_ADC);
    }
    a->last=*p;
    a->fresh=true;
    a->seen=true;
    return true;
}

static bool ready(const wg_r5_axis_t *a)
{
    const wg_r5_board_t *b=a->board;
    return !b->error && b->bus_ok && a->calibrated && a->ntc_ok &&
           b->io.ready(b->io.ctx,a->id);
}

bool wg_r5_grant_once(wg_r5_board_t *b,unsigned mask)
{
    if (!b || b->error || !mask || mask>3u || b->requested) return false;
    for (unsigned k=0; k<2; k++) {
        wg_r5_axis_t *a=&b->axis[k];
        if (a->running || a->granted) return false;
        if ((mask & (1u<<k)) && (!a->seen || !ready(a))) return false;
    }
    b->requested=(uint8_t)mask;
    b->pending=0;
    b->grant_ticks=0;
    for(unsigned k=0;k<2;k++) b->axis[k].granted=(mask&(1u<<k))!=0;
    return true;
}

static foc_err_t init_pwm(void *ctx)
{
    if (!ctx) return FOC_ERR_INVALID_ARG;
    wg_r5_axis_t *a=ctx;
    off(a);
    return a->board->error ? FOC_ERR_FAULT : FOC_OK;
}

static void enable(void *ctx,bool on)
{
    wg_r5_axis_t *a=ctx;
    wg_r5_board_t *b=a->board;
    if (!on) {
        if (b->requested) { wg_r5_trip(b,WG_R5_TRIPPED); return; }
        off(a);
        return;
    }
    unsigned bit=1u<<a->id;
    if (!(b->requested&bit) || (b->pending&bit) || !a->granted || a->running || !ready(a)) {
        wg_r5_trip(b,WG_R5_NOT_READY); return;
    }
    b->pending|=(uint8_t)bit;
    /* A second rising edge could enable an unintentionally cleared axis.
     * Collect both requests, then issue ONE edge after checking both. */
    if (b->pending!=b->requested) return;
    const unsigned mask=b->requested;
    for(unsigned k=0;k<2;k++) if(mask&(1u<<k)) {
        if(!ready(&b->axis[k]) || !b->axis[k].granted || b->axis[k].running) {
            wg_r5_trip(b,WG_R5_NOT_READY); return;
        }
    }
    b->pending=b->requested=0;
    if(!b->io.arm(b->io.ctx,mask)){wg_r5_trip(b,WG_R5_TRIPPED);return;}
    for(unsigned k=0;k<2;k++) if(mask&(1u<<k)){
        if(!ready(&b->axis[k])){wg_r5_trip(b,WG_R5_TRIPPED);return;}
        b->axis[k].granted=false;
        b->axis[k].running=true;
    }
}

static void duty(void *ctx,const foc_pwm_duty_t *d)
{
    wg_r5_axis_t *a=ctx;
    wg_r5_board_t *b=a->board;
    uint16_t cc[3];
    if (b->error) return;
    if (a->running && !ready(a)) { wg_r5_trip(b,WG_R5_TRIPPED); return; }
    if (!wg_r5_pwm_counts(d,b->arr,cc) || !b->io.stage(b->io.ctx,a->id,cc[0],cc[1],cc[2]))
        wg_r5_trip(b,WG_R5_BAD_PWM);
}

static void brake(void *ctx)
{
    /* Do not substitute a phase short for an unspecified brake. */
    wg_r5_trip(((wg_r5_axis_t *)ctx)->board,WG_R5_BRAKE_UNSUPPORTED);
}

static float freq(const void *ctx) { return ((const wg_r5_axis_t *)ctx)->board->pwm_hz; }
static foc_err_t init_adc(void *ctx)
{
    if (!ctx) return FOC_ERR_INVALID_ARG;
    return ((wg_r5_axis_t *)ctx)->board->error ? FOC_ERR_FAULT : FOC_OK;
}

static foc_err_t read_raw(void *ctx,int32_t *u,int32_t *v,int32_t *w)
{
    wg_r5_axis_t *a=ctx;
    if (!a || !u || !v || !w) return FOC_ERR_INVALID_ARG;
    wg_r5_board_t *b=a->board;
    if (b->error) return FOC_ERR_FAULT;
    if (!a->fresh) { wg_r5_trip(b,WG_R5_LOST_SAMPLE); return FOC_ERR_NOT_READY; }
    wg_r5_zero_t *z=&a->zero;
    if (a->calibrated || a->granted || a->running || a->last.valid!=7u ||
        z->count==UINT16_MAX || !b->bus_ok || !a->ntc_ok || !b->io.ready(b->io.ctx,a->id)) {
        wg_r5_trip(b,WG_R5_BAD_OFFSET); return FOC_ERR_FAULT;
    }
    const uint16_t raw[3]={a->last.u,a->last.v,a->last.w};
    for (unsigned i=0;i<3;i++) {
        if (!z->count || raw[i]<z->lo[i]) z->lo[i]=raw[i];
        if (!z->count || raw[i]>z->hi[i]) z->hi[i]=raw[i];
        z->sum[i]+=raw[i];
        z->sumsq[i]+=(uint32_t)raw[i]*raw[i];
    }
    ++z->count;
    a->fresh=false; /* A frame used for calibration must never reach the current loop. */
    *u=raw[0]; *v=raw[1]; *w=raw[2];
    return FOC_OK;
}

bool wg_r5_zero_stats(const wg_r5_axis_t *a,unsigned i,float *mean,float *sigma,uint16_t *pp)
{
    if (!a || !mean || !sigma || !pp || i>=3u || !a->zero.count) return false;
    const wg_r5_zero_t *z=&a->zero;
    uint64_t n=z->count, sum=z->sum[i];
    *mean=(float)sum/(float)n;
    *sigma=sqrtf((float)(n*z->sumsq[i]-sum*sum))/(float)n;
    *pp=(uint16_t)(z->hi[i]-z->lo[i]);
    return true;
}

static void offsets(void *ctx,float u,float v,float w)
{
    wg_r5_axis_t *a=ctx;
    if (a->board->error || a->running || a->granted || !a->seen || a->fresh ||
        a->calibrated || a->zero.count<WG_R5_MIN_ZERO_FRAMES ||
        !a->board->io.ready(a->board->io.ctx,a->id)) {
        wg_r5_trip(a->board,WG_R5_BAD_OFFSET); return;
    }
    const float provided[3]={u,v,w};
    for (unsigned i=0;i<3;i++) {
        float mean,sigma;
        uint16_t pp;
        if (!wg_r5_zero_stats(a,i,&mean,&sigma,&pp) || !between(mean,1800,2296) ||
            !between(provided[i],mean-.01f,mean+.01f) ||
            sigma>WG_R5_ZERO_SIGMA_MAX || pp>WG_R5_ZERO_PP_MAX) {
            wg_r5_trip(a->board,WG_R5_BAD_OFFSET); return;
        }
        a->offset[i]=mean;
    }
    a->calibrated=true;
}

static foc_err_t currents(void *ctx,uint8_t sector,foc_abc_t *abc)
{
    (void)sector; /* Validity follows measured windows of the previous PWM period. */
    wg_r5_axis_t *a=ctx;
    if (!a) return FOC_ERR_INVALID_ARG;
    wg_r5_board_t *b=a->board;
    if (!abc) { wg_r5_trip(b,WG_R5_BAD_ADC); return FOC_ERR_INVALID_ARG; }
    *abc=(foc_abc_t){0,0,0};
    if (b->error) return FOC_ERR_FAULT;
    if (!a->fresh || !a->calibrated) {
        if (a->running || a->granted) wg_r5_trip(b,WG_R5_LOST_SAMPLE);
        return FOC_ERR_NOT_READY;
    }
    if ((a->running || a->granted) && !ready(a)) {
        wg_r5_trip(b,WG_R5_TRIPPED); return FOC_ERR_FAULT;
    }
    a->fresh=false;
    /* DRV8323H: SO=Vref/2-G*(SP-SN). Positive phase exits the inverter.
     * When a low side conducts, current out of the motor terminal flows
     * from GND up through the shunt. It therefore increases SO. */
    const wg_r5_frame_t *s=&a->last;
    for (unsigned k=0;k<3;k++) {
        if (!between(a->amp_per_count[k],0.0139f,0.0188f) ||
            !between(a->offset[k],1800.0f,2296.0f)) {
            wg_r5_trip(b,WG_R5_BAD_ADC); return FOC_ERR_FAULT;
        }
    }
    float u=(s->u-a->offset[0])*a->amp_per_count[0];
    float v=(s->v-a->offset[1])*a->amp_per_count[1];
    float w=(s->w-a->offset[2])*a->amp_per_count[2];
    if (!(s->valid&1u)) u=-v-w;
    if (!(s->valid&2u)) v=-w-u;
    if (!(s->valid&4u)) w=-u-v;
    if (!between(b->peak_guard,0.1f,20.0f) ||
        fmaxf(fabsf(u),fmaxf(fabsf(v),fabsf(w)))>b->peak_guard) {
        wg_r5_trip(b,WG_R5_OVERCURRENT); return FOC_ERR_FAULT;
    }
    abc->a=u; abc->b=v; abc->c=w;
    return FOC_OK;
}

static foc_real_t get_vbus(void *ctx) { return ((wg_r5_axis_t *)ctx)->board->bus; }
static foc_real_t get_temp(void *ctx) { return ((wg_r5_axis_t *)ctx)->temperature; }
static foc_real_t get_winding(void *ctx){return ((wg_r5_axis_t *)ctx)->winding;}
static const foc_hal_adc_ops_t adc_ops={init_adc,read_raw,offsets,currents,get_vbus,get_temp,get_winding};
static const foc_hal_pwm_ops_t pwm_ops={init_pwm,enable,duty,brake,freq};

bool wg_r5_bind(wg_r5_board_t *b,unsigned id,foc_controller_cfg_t *cfg)
{
    if (!b || b->error || id>1u || !cfg || b->axis[id].board!=b) return false;
    cfg->hal_pwm=(foc_hal_pwm_t){.ctx=&b->axis[id],.ops=&pwm_ops};
    cfg->hal_adc=(foc_hal_adc_t){.ctx=&b->axis[id],.ops=&adc_ops};
    cfg->svpwm_cfg.mode=FOC_SVPWM_7SEG;
    cfg->svpwm_cfg.enable_overmodulation=false;
    cfg->svpwm_cfg.enable_deadtime_comp=false;
    cfg->svpwm_cfg.duty_min=0.10f;
    cfg->svpwm_cfg.duty_max=0.90f;
    cfg->svpwm_cfg.max_mod_index=0.45f;
    cfg->motor_param.i_max=1.0f;
    cfg->monitor_cfg.i_over_limit=2.0f;
    cfg->monitor_cfg.i_over_debounce=1u;
    cfg->monitor_cfg.i_slow_limit=1.5f;
    cfg->monitor_cfg.i_slow_time_s=0.25f;
    cfg->monitor_cfg.v_bus_min=10.5f;
    cfg->monitor_cfg.v_bus_max=25.5f;
    cfg->monitor_cfg.v_bus_regen_start=24.5f;
    cfg->monitor_cfg.temp_mos_max=75.0f;
    cfg->monitor_cfg.temp_motor_max=80.0f; /* Provisional test interlock only. */
    return true;
}

bool wg_r5_fast(wg_r5_board_t *b,foc_dual_motor_t *dual,unsigned id,const wg_r5_frame_t *sample)
{
    if (!b || b->error) return false;
    if (!dual || id>1u || !dual->axis[id] || dual->axis[id]->hal_adc.ctx!=&b->axis[id] ||
        dual->axis[id]->hal_pwm.ctx!=&b->axis[id] || dual->axis[id]->hal_adc.ops!=&adc_ops ||
        dual->axis[id]->hal_pwm.ops!=&pwm_ops) return fail(b,WG_R5_BAD_BIND);
    if (b->requested && ++b->grant_ticks>80u) return fail(b,WG_R5_NOT_READY);
    if ((b->requested || b->axis[0].running || b->axis[1].running) &&
        ++b->supervision_ticks>120u) return fail(b,WG_R5_NOT_READY);
    if (!wg_r5_push(b,id,sample)) return false;
    const wg_r5_axis_t *peer=&b->axis[id^1u];
    if (!ready(&b->axis[id]) || ((peer->running || peer->granted) && !ready(peer)))
        return fail(b,WG_R5_NOT_READY);
    foc_dual_motor_fast_isr(dual,(uint8_t)id,1.0f/b->pwm_hz);
    if (b->axis[id].fresh) return fail(b,WG_R5_LOST_SAMPLE);
    if (foc_fault_has_fatal(&dual->axis[id]->fault)) return fail(b,WG_R5_TRIPPED);
    return !b->error;
}

