/* AT32F435RGT7. Bench readout only, no power stage actuation or CAN transmission. */
#include "at32f435_437.h"
#include "snapshot.h"
#include "link.h"
#ifndef WG_BUS_CHECK
#define WG_BUS_CHECK 0
#endif
#ifndef WG_MHZ
#define WG_MHZ 144
#endif
#if WG_MHZ != 144 && WG_MHZ != 288
#error "Only 144 and 288 MHz are checked"
#endif
#ifndef WG_SPI_FIXTURE
#define WG_SPI_FIXTURE 0
#endif
#define B_(n) (1u << (n))
#define MASK(k) B_(WG_R5_##k##_PIN)
#define PORT(k) ((gpio_type *)(GPIOA_BASE + (0x400u*WG_R5_##k##_PORT)))
#define ON(k) (PORT(k)->scr = MASK(k))
#define OFF(k) (PORT(k)->clr = MASK(k))
#define GET(k) (!!(PORT(k)->idt & MASK(k)))
#define MODE(k,v) config(PORT(k), WG_R5_##k##_PIN, (v), 0u)
#define MUX(k) config(PORT(k), WG_R5_##k##_PIN, GPIO_MODE_MUX, WG_R5_##k##_MUX)
#define CLK(periph) crm_periph_clock_enable(CRM_##periph##_PERIPH_CLOCK,TRUE)
#define EXPECT(test) do { uint32_t n_ = 160000u; while (!(test)) if (!--n_) return false; } while (0)
#define EN_MASK (MASK(A_EN)|MASK(B_EN))
#define APWM (MASK(A_PU)|MASK(A_PV)|MASK(A_PW))
#define BPWM (MASK(B_PU)|MASK(B_PV)|MASK(B_PW))
_Static_assert(EN_MASK==0x110 && MASK(ARM)==0x200 && APWM==0x1c0 && BPWM==0x700,"power pins");
_Static_assert(WG_R5_A_EN_PORT==2 && WG_R5_B_EN_PORT==2 && WG_R5_ARM_PORT==2,"stop port");
_Static_assert(WG_R5_A_SU_ADC==1 && WG_R5_A_SV_ADC==2 && WG_R5_A_SW_ADC==3 &&
               WG_R5_B_SU_ADC==1 && WG_R5_B_SV_ADC==2 && WG_R5_B_SW_ADC==3, "UVW ADC rank");
volatile wg_sample report;
static wg_link link_check;
static volatile uint32_t can_failed, ready_gpio;
static void motor_off(void)
{
    /* ARM low alone does not clear the flip-flops. EN_A and EN_B first. */
    GPIOC->clr=EN_MASK;
    __DSB();
    GPIOC->clr=MASK(ARM);
    GPIOB->clr=APWM;
    GPIOA->clr=BPWM;
}
static void config(gpio_type *p, unsigned pin, unsigned mode, unsigned af)
{
    unsigned s=2u*pin, a=4u*(pin%8u);
    volatile uint32_t *mux=pin<8u ? &p->muxl : &p->muxh;
    p->omode &= ~B_(pin);
    p->odrvr = (p->odrvr & ~(3u<<s)) | (2u<<s); /* moderate */
    p->pull &= ~(3u<<s);
    *mux = (*mux & ~(15u<<a)) | (af<<a);
    p->cfgr = (p->cfgr & ~(3u<<s)) | (mode<<s);
}
static void go_safe(void)
{
    CLK(GPIOA); CLK(GPIOB); CLK(GPIOC); CLK(GPIOH);
    __DSB();
    motor_off();
    MODE(A_EN,1); MODE(B_EN,1); MODE(ARM,1);
    MODE(A_PW,1); MODE(A_PV,1); MODE(A_PU,1);
    MODE(B_PW,1); MODE(B_PV,1); MODE(B_PU,1);
    OFF(SCOPE_OUT); OFF(LED_G); ON(LED_R);
    MODE(SCOPE_OUT,1); MODE(LED_G,1); MODE(LED_R,1);
    ready_gpio=1;
}
static void inputs(void)
{
    MODE(A_FLT,0); MODE(B_FLT,0);
    MODE(A_SU,3); MODE(A_SV,3); MODE(A_SW,3);
    MODE(B_SU,3); MODE(B_SV,3); MODE(B_SW,3);
    MODE(A_NTC,3); MODE(B_NTC,3); MODE(A_MNTC,3); MODE(B_MNTC,3); MODE(VDC,3);
    /* Both encoder headers high impedance in passive mode. */
    MODE(A_CS,0); MODE(A_SCK,0); MODE(A_MISO,0); MODE(A_MOSI,0);
    MODE(B_CS,0); MODE(B_SCK,0); MODE(B_MISO,0); MODE(B_MOSI,0);
    /* Only the explicitly chosen CDCTL test drives PB11. R78 holds CS high.
     * On a strap-only board PB11 is driven by U4 and PB15 is DE. */
    OFF(SPI_IO); MODE(SPI_IO,1);
#if WG_BUS_CHECK==1
    ON(CD_CS); MODE(CD_CS,1);
    OFF(SPI_CLK); MODE(SPI_CLK,1);
#else
    MODE(CD_CS,0); MODE(SPI_CLK,0);
#endif
    MODE(SPI_MISO,0); MODE(IRQ,0);
    ON(CAN_TX); MODE(CAN_TX,1); /* Recessive GPIO */
    MODE(CAN_RX,0); MODE(UTX,0); MODE(URX,0);
}
static bool clock_init(void)
{
    /* Start from reset. No user flash or option byte writes. */
    CLK(PWC);
    if(CRM->ctrlsts_bit.porrstf){
        pwc_battery_powered_domain_access(TRUE);
        crm_battery_powered_domain_reset(TRUE);
        __DSB();
        crm_battery_powered_domain_reset(FALSE);
        /* No backup state or LEXT needed. PC14 is an input. */
        pwc_battery_powered_domain_access(FALSE);
        CRM->ctrlsts_bit.rstfc=1;
        EXPECT(!CRM->ctrlsts_bit.rstfc);
    }
    pwc_ldo_output_voltage_set((WG_MHZ==288 ? PWC_LDO_OUTPUT_1V3 : PWC_LDO_OUTPUT_1V2));
    /* ES0003 para 1.5. Keep PWC clocked. At reset HICK 8 MHz,
     * 1600 explicit NOPs alone cover 200 us (>5/30000 s). */
    (void)crm_sysclk_switch_status_get();
    for(unsigned n=0;n<1600u;n++)__NOP();
    __DSB(); __ISB();
    flash_clock_divider_set((WG_MHZ==288 ? FLASH_CLOCK_DIV_3 : FLASH_CLOCK_DIV_2));
    if(FLASH->psr_bit.nzw_bst || FLASH->psr_bit.nzw_bst_sts) return false;
    crm_clock_source_enable(CRM_CLOCK_SOURCE_HEXT,TRUE);
    EXPECT(crm_flag_get(CRM_HEXT_STABLE_FLAG));
    crm_pll_config(CRM_PLL_SOURCE_HEXT,144,2,WG_MHZ==288 ? CRM_PLL_FR_4 : CRM_PLL_FR_8);
    crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL,TRUE);
    EXPECT(crm_flag_get(CRM_PLL_STABLE_FLAG));
    crm_ahb_div_set(CRM_AHB_DIV_1);
    crm_apb1_div_set(CRM_APB1_DIV_2);
    crm_apb2_div_set(CRM_APB2_DIV_2);
    crm_auto_step_mode_enable(TRUE);
    crm_sysclk_switch(CRM_SCLK_PLL);
    EXPECT(crm_sysclk_switch_status_get()==CRM_SCLK_PLL);
    crm_auto_step_mode_enable(FALSE);
    system_core_clock_update();
    report.hz=system_core_clock;
    return report.hz==WG_MHZ*1000000u;
}
static adc_type *const adc[3]={ADC1,ADC2,ADC3};
static const unsigned shunt[3][2]={
    {WG_R5_A_SU_CHANNEL,WG_R5_B_SU_CHANNEL},
    {WG_R5_A_SV_CHANNEL,WG_R5_B_SV_CHANNEL},
    {WG_R5_A_SW_CHANNEL,WG_R5_B_SW_CHANNEL}
};
static const unsigned aux[5]={
    WG_R5_A_MNTC_CHANNEL, WG_R5_B_MNTC_CHANNEL, WG_R5_VDC_CHANNEL,
    WG_R5_A_NTC_CHANNEL, WG_R5_B_NTC_CHANNEL
};
static bool adc_init(void)
{
    CLK(ADC1); CLK(ADC2); CLK(ADC3);
    adc_reset();
    adc_common_config_type common;
    adc_common_default_para_init(&common);
    common.combine_mode=ADC_PREEMPT_SMLT_ONLY_TWOSLAVE_MODE;
    common.div=WG_MHZ==288 ? ADC_HCLK_DIV_4 : ADC_HCLK_DIV_2;
    adc_common_config(&common);
    adc_base_config_type base;
    adc_base_default_para_init(&base);
    base.sequence_mode=TRUE;
    base.ordinary_channel_length=1;
    for(unsigned i=0;i<3;i++){
        adc_base_config(adc[i],&base);
        adc_resolution_set(adc[i],ADC_RESOLUTION_12B);
        adc_preempt_channel_length_set(adc[i],2);
        for(unsigned k=0;k<2;k++)
            adc_preempt_channel_set(adc[i],shunt[i][k],k+1,ADC_SAMPLETIME_47_5);
        adc_enable(adc[i],TRUE);
    }
    for(unsigned i=0;i<3;i++){
        EXPECT(adc_flag_get(adc[i],ADC_RDY_FLAG));
        adc_calibration_init(adc[i]);
        EXPECT(!adc_calibration_init_status_get(adc[i]));
        adc_calibration_start(adc[i]);
        EXPECT(!adc_calibration_status_get(adc[i]));
    }
    return true;
}
static bool capture(void)
{
    uint16_t fresh[5];
    for(unsigned i=0;i<3;i++) adc_flag_clear(adc[i], ADC_PCCE_FLAG);
    /* Diagnostic software trigger only. Not a PWM sampling strategy. */
    adc_preempt_software_trigger_enable(ADC1,TRUE);
    for(unsigned i=0;i<3;i++) EXPECT(adc_flag_get(adc[i],ADC_PCCE_FLAG));
    for(unsigned i=0;i<3;i++){
        report.raw[0][i]=adc_preempt_conversion_data_get(adc[i],ADC_PREEMPT_CHANNEL_1);
        report.raw[1][i]=adc_preempt_conversion_data_get(adc[i],ADC_PREEMPT_CHANNEL_2);
    }
    for(unsigned k=0;k<5;k++){
        adc_ordinary_channel_set(ADC1,aux[k],1,ADC_SAMPLETIME_640_5);
        adc_flag_clear(ADC1,ADC_OCCE_FLAG|ADC_OCCO_FLAG);
        adc_ordinary_software_trigger_enable(ADC1,TRUE);
        EXPECT(adc_flag_get(ADC1,ADC_OCCE_FLAG));
        if(adc_flag_get(ADC1,ADC_OCCO_FLAG)) return false;
        fresh[k]=adc_ordinary_conversion_data_get(ADC1);
    }
    report.bus=fresh[2];
    unsigned valid=0;
    for(unsigned i=0;i<2;i++){
        report.motor[i]=fresh[i]; report.board[i]=fresh[i+3];
        if(wg_board_ok(fresh[i+3])) valid |= B_(i);
        /* Motor thermistor open/short screen. Each needs its own curve. */
        if(fresh[i]>32u && fresh[i]<4063u) valid |= B_(i+2u);
    }
    report.temp_ok=valid;
    ++report.sample;
    return true;
}

#if WG_SPI_FIXTURE || WG_BUS_CHECK==1
static void spi_init_one(spi_type *s)
{
    spi_init_type mode;
    spi_default_para_init(&mode);
    mode.transmission_mode=SPI_TRANSMIT_FULL_DUPLEX;
    mode.master_slave_mode=SPI_MODE_MASTER;
    mode.mclk_freq_division=WG_MHZ==288 ? SPI_MCLK_DIV_256 : SPI_MCLK_DIV_128;
    mode.first_bit_transmission=SPI_FIRST_BIT_MSB;
    mode.frame_bit_num=SPI_FRAME_8BIT;
    mode.clock_polarity=SPI_CLOCK_POLARITY_LOW;
    mode.clock_phase=SPI_CLOCK_PHASE_1EDGE;
    mode.cs_mode_selection=SPI_CS_SOFTWARE_MODE;
    spi_init(s,&mode);
    spi_software_cs_internal_level_set(s,SPI_SWCS_INTERNAL_LEVEL_HIGHT);
    spi_enable(s,TRUE);
}
#endif
#include "buscheck.h"
#if WG_SPI_FIXTURE
/* Fixture only. Unplug all feedback cables and join 5 to 6 on each header. */
static void spi_config(void)
{
    ON(A_CS); ON(B_CS);
    MODE(A_CS,1); MODE(B_CS,1);
    CLK(SPI1); CLK(SPI3);
    spi_init_one(SPI1); spi_init_one(SPI3);
    MUX(A_SCK); MUX(A_MISO); MUX(A_MOSI);
    MUX(B_SCK); MUX(B_MISO); MUX(B_MOSI);
}
static bool loopback(spi_type *s)
{
    static const uint8_t test[]={0x96,0x69,0x00,0xff};
    for(unsigned i=0;i<sizeof(test);i++){
        EXPECT(spi_i2s_flag_get(s,SPI_I2S_TDBE_FLAG));
        spi_i2s_data_transmit(s,test[i]);
        EXPECT(spi_i2s_flag_get(s,SPI_I2S_RDBF_FLAG));
        if((uint8_t)spi_i2s_data_receive(s)!=test[i]) return false;
    }
    EXPECT(!spi_i2s_flag_get(s,SPI_I2S_BF_FLAG));
    return true;
}
static bool spi_check(void)
{
    OFF(A_CS); __DSB(); bool a=loopback(SPI1); ON(A_CS);
    OFF(B_CS); __DSB(); bool b=loopback(SPI3); ON(B_CS);
    report.spi_ok=(unsigned)a | ((unsigned)b<<1);
    return a && b;
}
#endif
static void can_lock(void)
{
    motor_off();
    if(!can_failed){
        can_failed=1;
        report.can_ests=CAN2->ests;
        NVIC_DisableIRQ(CAN2_SE_IRQn);
        can_reset(CAN2); /* discard FIFO and mailboxes, stay off until reset */
        MODE(CAN_RX,0);
    }
    wg_disconnect(&link_check);
    report.can_live=0;
}
void CAN2_SE_IRQHandler(void)
{
    can_lock(); /* high priority error path, no sending, no automatic restart */
}
static bool can_start(void)
{
    CLK(CAN2);
    can_reset(CAN2);
    MUX(CAN_RX);
    /* PB13 remains a recessive GPIO even during the controller setup steps. */
    can_base_type base;
    can_default_para_init(&base);
    base.mode_selection=CAN_MODE_LISTENONLY;
    base.prsf_enable=TRUE;
    base.aebo_enable=FALSE;
    if(can_base_init(CAN2,&base)!=SUCCESS) return false;
    can_baudrate_type br;
    can_baudrate_default_para_init(&br);
    br.baudrate_div=WG_MHZ==288 ? 18 : 9;
    br.rsaw_size=CAN_RSAW_2TQ;
    br.bts1_size=CAN_BTS1_13TQ;
    br.bts2_size=CAN_BTS2_2TQ;
    if(can_baudrate_set(CAN2,&br)!=SUCCESS) return false;
    can_filter_init_type filter;
    can_filter_default_para_init(&filter);
    filter.filter_activate_enable=TRUE;
    filter.filter_fifo=CAN_FILTER_FIFO0;
    filter.filter_number=0;
    filter.filter_mode=CAN_FILTER_MODE_ID_LIST;
    filter.filter_bit=CAN_FILTER_32BIT;
    filter.filter_id_high=filter.filter_mask_high=WG_LINK_ID<<5;
    filter.filter_id_low=filter.filter_mask_low=0;
    can_filter_init(CAN2,&filter);
    NVIC_SetPriority(CAN2_SE_IRQn,0);
    NVIC_ClearPendingIRQ(CAN2_SE_IRQn);
    can_interrupt_enable(CAN2,CAN_ETRIEN_INT|CAN_EOIEN_INT|CAN_EPIEN_INT|CAN_BOIEN_INT,TRUE);
    NVIC_EnableIRQ(CAN2_SE_IRQn);
    return true;
}
static void can_sample(uint32_t now)
{
    wg_expire(&link_check,now);
    if(!can_failed && ((CAN2->ests & 0x76u) || can_flag_get(CAN2,CAN_RF0OF_FLAG))) can_lock();
    for(unsigned i=0;i<3u && !can_failed;i++){
        if(!can_receive_message_pending_get(CAN2,CAN_RX_FIFO0)) break;
        can_rx_message_type msg={0};
        can_message_receive(CAN2,CAN_RX_FIFO0,&msg);
        report.can_id=msg.id_type==CAN_ID_STANDARD ? msg.standard_id : msg.extended_id;
        if(wg_accept(&link_check,now,report.can_id,msg.id_type!=CAN_ID_STANDARD,
                     msg.frame_type!=CAN_TFT_DATA,msg.dlc,msg.data)){
            report.can_rx++;
            report.can_last_ms=now;
        } else report.can_drop++;
    }
    report.can_seq=link_check.seq;
    report.can_session=link_check.epoch;
    report.can_live=link_check.state==LINK_LIVE;
    if(can_failed){wg_disconnect(&link_check); report.can_live=0; report.alarms|=WG_LINK;}
}
void SysTick_Handler(void)
{
    ON(SCOPE_OUT);
    uint32_t start=DWT->CYCCNT;
    motor_off();
    uint32_t now=++report.ms;
    if(!(report.alarms&WG_ADC) && !capture()) report.alarms|=WG_ADC;
    /* CLR follows EN through 1k. A low level is expected while disabled. */
    report.clr_high=GET(A_FLT) | (GET(B_FLT)<<1u);
    if(report.clr_high) report.alarms|=WG_CLEAR;
#if !WG_SPI_FIXTURE
    report.hall[0]=wg_hall_word(GET(A_MISO),GET(A_MOSI),GET(A_CS));
    report.hall[1]=wg_hall_word(GET(B_CS),GET(B_SCK),GET(B_MISO));
#endif
    can_sample(now);
#if WG_SPI_FIXTURE
    if(!(now%100u) && !(report.alarms&WG_SPI) && !spi_check()) report.alarms|=WG_SPI;
#endif
    if((now/250u)&1u) ON(LED_G); else OFF(LED_G);
    if(report.alarms || ((report.temp_ok&3u)!=3u)) ON(LED_R); else OFF(LED_R);
    report.isr_last=DWT->CYCCNT-start;
    if(report.isr_last>report.isr_max) report.isr_max=report.isr_last;
    OFF(SCOPE_OUT);
}
static void serial_init(void)
{
    CLK(USART6);
    usart_init(USART6,115200u,USART_DATA_8BITS,USART_STOP_1_BIT);
    usart_transmitter_enable(USART6,TRUE);
    usart_enable(USART6,TRUE);
    MUX(UTX);
}
static char line[430];
static unsigned len, pos;
static void decimal(uint32_t v)
{
    char t[10];
    unsigned n=0;
    do { t[n++]=(char)('0'+v%10u); v/=10u; } while(v);
    line[len++]=',';
    while(n) line[len++]=t[--n];
}
static void packet(void)
{
    wg_sample x;
    __disable_irq(); x=report; __enable_irq();
    len=pos=0;
    line[len++]='R'; line[len++]='5';
    decimal(x.hz);decimal(x.mask_version);decimal(x.ms);decimal(x.sample);decimal(x.alarms);
    decimal(x.clr_high);
    for(unsigned k=0;k<2;k++) for(unsigned i=0;i<3;i++) decimal(x.raw[k][i]);
    decimal(x.bus);decimal(wg_millivolts(x.bus,3300u));
    decimal(x.board[0]);decimal(x.board[1]);decimal(x.motor[0]);decimal(x.motor[1]);
    decimal(x.temp_ok);decimal(x.spi_ok);decimal(x.can_rx);decimal(x.can_live);
    decimal(x.can_drop);decimal(x.can_ests);decimal(x.isr_last);decimal(x.isr_max);
    decimal(x.hall[0]);decimal(x.hall[1]);decimal(x.can_session); decimal(x.can_seq);
#if WG_BUS_CHECK
    decimal(WG_BUS_CHECK);decimal(bus.version);decimal(bus.ready);decimal(bus.error);
    decimal(bus.queries);decimal(bus.drop);decimal(bus.irq_seen);
#endif
    line[len++]='\r'; line[len++]='\n';
}
static void tx_step(void)
{
    if(pos<len && usart_flag_get(USART6,USART_TDBE_FLAG))
        usart_data_transmit(USART6,(uint16_t)line[pos++]);
}
__attribute__((noreturn)) void Trap(void)
{
    __disable_irq();
    if(ready_gpio){
        motor_off();
#if WG_BUS_CHECK==2
        OFF(SPI_IO);
#endif
        OFF(SCOPE_OUT); OFF(LED_G); ON(LED_R);
        report.alarms|=WG_CPU;
    }
    for(;;)__WFI();
}
__attribute__((noinline)) void bench_init(void)
{
    go_safe();
    report.mask_version=(*(volatile uint8_t *)0x1ffff7f1u >> 4) & 7u;
    if(!clock_init()){report.alarms|=WG_CLK; Trap();}
    inputs();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    serial_init();
    if(!adc_init()) report.alarms|=WG_ADC;
#if WG_SPI_FIXTURE
    spi_config();
#endif
#if WG_BUS_CHECK
    bus_start();
#endif
    if(!can_start()) can_lock();
    if(SysTick_Config(system_core_clock/1000u)) Trap();
    NVIC_SetPriority(SysTick_IRQn,3);
}
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
__attribute__((used,section(".vectors")))
const uintptr_t vectors[128]={
    [0]=(uintptr_t)&_estack, [1]=(uintptr_t)Reset_Handler,
    [2 ... 14]=(uintptr_t)Trap,[15]=(uintptr_t)SysTick_Handler,
    [16 ... 15+CAN2_SE_IRQn]=(uintptr_t)Trap, [16+CAN2_SE_IRQn]=(uintptr_t)CAN2_SE_IRQHandler,
    [17+CAN2_SE_IRQn ... 127]=(uintptr_t)Trap
};
__attribute__((noreturn)) void Reset_Handler(void)
{
    __disable_irq();
    SCB->VTOR=FLASH_BASE;
    SCB->CPACR |= (15u<<20u);
    __DSB(); __ISB();
    uint32_t *src=&_sidata;
    for(uint32_t *dst=&_sdata;dst<&_edata;) *dst++=*src++;
    for(uint32_t *dst=&_sbss;dst<&_ebss;) *dst++=0;
    bench_init();
    __enable_irq();
    uint32_t sent=0;
    for(;;){
        if(pos==len && (uint32_t)(report.ms-sent)>=250u){sent=report.ms;packet();}
        tx_step();
#if WG_BUS_CHECK
        bus_poll();
#endif
    }
}
