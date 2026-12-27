/* R5 optional isolated 485 test. Include in bench.c only. No motion commands.
 * 1: U6 CDCTL01A, 2: U6 removed and R80, R81, R82 fitted together.
 * Default Passive and Jumpers have no 485 request or response code. */
#if WG_BUS_CHECK
#if WG_SPI_FIXTURE
#error "Bus and encoder fixtures are separate tests"
#endif
_Static_assert(WG_R5_CD_CS_PIN==11u && WG_R5_SPI_IO_PIN==15u && WG_R5_SPI_CLK_PIN==10u &&
               WG_R5_SPI_MISO_PIN==14u && WG_R5_IRQ_PIN==5u,"485 pins");
enum { DIAG_SIZE=12, CD_NODE=12, CD_HOST=13 };
enum {BUS_HARD=1, BUS_VERIFY=2, BUS_FLAG=4, BUS_IRQ=8, BUS_BURST=16,
      BUS_ECHO=32, BUS_TIMEOUT=64, BUS_BAD=128};
static volatile struct {
    uint32_t version, ready, error, queries, drop, irq_seen, last, pending;
} bus;
static void answer(uint8_t key,uint8_t *out)
{
    wg_sample x;
    __disable_irq(); x=report; __enable_irq();
    uint32_t v=wg_millivolts(x.bus,3300u);
    out[0]='R';out[1]='5';out[2]=key;out[3]=WG_BUS_CHECK;
    out[4]=(uint8_t)x.alarms;out[5]=(uint8_t)(x.alarms>>8);
    out[6]=(uint8_t)v;out[7]=(uint8_t)(v>>8);
    out[8]=(uint8_t)x.temp_ok;out[9]=(uint8_t)x.clr_high;
    out[10]=(uint8_t)x.sample;out[11]=(uint8_t)(x.sample>>8);
}
#if WG_BUS_CHECK==1
/* CDCTL01A v1.6 sections 7.5, 8 and 9. 4-wire SPI2, mode zero. */
static bool exchange(uint8_t data,uint8_t *rx)
{
    EXPECT(spi_i2s_flag_get(SPI2,SPI_I2S_TDBE_FLAG));
    spi_i2s_data_transmit(SPI2,data);
    EXPECT(spi_i2s_flag_get(SPI2,SPI_I2S_RDBF_FLAG));
    *rx=(uint8_t)spi_i2s_data_receive(SPI2);
    return true;
}
static bool cd_idle(void)
{
    EXPECT(!(SPI2->sts & SPI_I2S_BF_FLAG));
    return !(SPI2->sts & (SPI_I2S_ROERR_FLAG|SPI_MMERR_FLAG|SPI_CCERR_FLAG));
}
static bool cd_shift(uint8_t op,uint8_t *data,unsigned count)
{
    uint8_t tmp;
    OFF(CD_CS); __DSB();
    bool ok=exchange(op,&tmp);
    for(unsigned i=0;i<count && ok;i++){
        ok=exchange((op&128u) ? data[i] : 0u,&tmp);
        if(ok && !(op&128u))data[i]=tmp;
    }
    ok=ok && cd_idle();
    /* 48 NOPs >= 166 ns at 288 MHz. Required tCSH >= 78.125 ns at 16 MHz. */
    for(unsigned i=0;i<48u;i++) __NOP();
    ON(CD_CS); __DSB();
    return ok;
}
static bool wr(uint8_t reg,uint8_t v){ return cd_shift(reg|128u,&v,1); }
static bool matches(uint8_t reg,uint8_t wanted)
{
    uint8_t b;
    return cd_shift(reg,&b,1) && b==wanted;
}
static void bus_start(void)
{
    CLK(SPI2);
    spi_init_one(SPI2);
    MUX(SPI_CLK); MUX(SPI_MISO); MUX(SPI_IO);
}
static unsigned rs_check(uint32_t ms)
{
    if((uint32_t)(ms-bus.last)<(bus.ready==2u ? 2u:60u))return 0;
    bus.last=ms;
    uint8_t b=0;
    if(!bus.ready){
        if(!cd_shift(0,&b,1))return BUS_HARD;
        bus.version=b;
        if(b!=0x10u)return BUS_VERIFY;
        if(!wr(1,128))return BUS_HARD;
        bus.ready=1;
        return 0;
    }
    if(bus.ready==1u){
        /* /RE active, 16 MHz crystal, 115107.9 bit/s on both rates, IRQ on RX. */
        static const uint8_t cfg[][2]={{0x35,0x10},{0x0b,CD_NODE},{0x0c,138},{0x0d,0},
           {0x0e,138},{0x0f,0},{0x34,0},{0x02,0x11},{0x11,2}};
        if(!matches(0,0x10) || !cd_shift(0x36,&b,1) || (b&3u)!=1u)return BUS_VERIFY;
        for(unsigned i=0;i<sizeof(cfg)/sizeof(cfg[0]);i++)
            if(!wr(cfg[i][0],cfg[i][1]) || !matches(cfg[i][0],cfg[i][1]))return BUS_VERIFY;
        if(!wr(0x16,0x11)||!wr(0x17,0x11))return BUS_HARD;
        bus.ready=2;
        return 0;
    }
    if(!cd_shift(0x10,&b,1))return BUS_HARD;
    if(b&0xdcu)return BUS_FLAG;
    if(bus.pending){
        if(b&32u)bus.pending=0;
        else if((uint32_t)(ms-bus.pending)>50u)return BUS_TIMEOUT;
    }
    if(!(b&2u))return 0;
    if(GET(IRQ))return BUS_IRQ;
    ++bus.irq_seen;
    uint8_t h[3],q[4];
    if(!cd_shift(0x14,h,sizeof(h)))return BUS_HARD;
    bool ours=h[0]==CD_HOST && h[1]==CD_NODE && h[2]==sizeof(q);
    if(ours && !cd_shift(0x14,q,sizeof(q)))return BUS_HARD;
    if(!wr(0x16,3))return BUS_HARD;
    if(!ours || q[0]!='R'||q[1]!='5'||q[2]!='?'){ ++bus.drop; return 0; }
    if(!(b&32u) || bus.pending)return BUS_BURST;
    uint8_t p[3+DIAG_SIZE]={CD_NODE,CD_HOST,DIAG_SIZE};
    answer(q[3],p+3);
    /* U6 verifies the incoming and appends the outgoing CRC automatically. */
    if(!cd_shift(0x95,p,sizeof(p)) || !wr(0x17,3))return BUS_HARD;
    ++bus.queries;
    bus.pending=ms ? ms:1u;
    return 0;
}
static void quiet(void)
{
    if(bus.version==0x10u){
        (void)wr(0x17,0x11);
        (void)wr(2,0x10); /* best effort, external DE pull-down */
    }
    ON(CD_CS);
}
#elif WG_BUS_CHECK==2
/* No U6, fit R80-82. PB11 never becomes a CS output on this assembly.
 * Receiver held enabled by R74 for an independent echo comparison. */
static void bus_start(void)
{
    CLK(USART3);
    usart_init(USART3,115200u,USART_DATA_8BITS,USART_STOP_1_BIT);
    usart_transmitter_enable(USART3,TRUE);
    usart_receiver_enable(USART3,TRUE);
    usart_enable(USART3,TRUE);
    config(GPIOB,WG_R5_CD_CS_PIN,GPIO_MODE_MUX,WG_R5_CD_CS_UART_MUX);
    config(GPIOB,WG_R5_SPI_CLK_PIN,GPIO_MODE_MUX,WG_R5_SPI_CLK_UART_MUX);
    bus.ready=2;
}
static uint16_t crc16(const uint8_t *a,unsigned n)
{
    uint16_t sum=0xffffu;
    for(unsigned i=0;i<n;i++){
        sum^=a[i];
        for(unsigned j=0;j<8;j++)sum=(sum>>1)^((sum&1u)?0xa001u:0u);
    }
    return sum;
}
static bool raw_echo(uint8_t *p,unsigned n)
{
    for(unsigned i=0;i<n;i++){
        EXPECT(usart_flag_get(USART3,USART_TDBE_FLAG));
        usart_data_transmit(USART3,p[i]);
        EXPECT(usart_flag_get(USART3,USART_RDBF_FLAG));
        if((USART3->sts&15u) || usart_data_receive(USART3)!=p[i])return false;
    }
    EXPECT(usart_flag_get(USART3,USART_TDC_FLAG));
    return true;
}
static unsigned rs_check(uint32_t ms)
{
    static uint8_t q[6],cnt;
    uint32_t s=USART3->sts;
    if(s&15u){(void)USART3->dt;return BUS_BAD;}
    if((s&USART_RDBF_FLAG)!=0){
        uint8_t v=(uint8_t)usart_data_receive(USART3);
        if(bus.pending)return BUS_BURST;
        if(cnt && (uint32_t)(ms-bus.last)>3u){cnt=0; ++bus.drop;}
        if(!cnt && v!='R'){++bus.drop;return 0;}
        bus.last=ms; q[cnt++]=v;
        if(cnt==sizeof(q)){
            cnt=0;
            if(q[1]!='5'||q[2]!='?'||crc16(q,sizeof(q))){++bus.drop;return 0;}
            bus.pending=1;
        }
        return 0;
    }
    if(bus.pending && (uint32_t)(ms-bus.last)>=3u){
        bus.pending=0;
        if((uint32_t)(ms-bus.last)>10u)return BUS_TIMEOUT;
        uint8_t p[DIAG_SIZE+2];
        answer(q[3],p);
        uint16_t sum=crc16(p,DIAG_SIZE);
        p[DIAG_SIZE]=(uint8_t)sum; p[DIAG_SIZE+1]=(uint8_t)(sum>>8);
        ON(SPI_IO); __DSB();
        for(unsigned i=0;i<96u;i++)__NOP();
        bool ok=raw_echo(p,sizeof(p));
        OFF(SPI_IO); __DSB(); /* drop DE even on timeout, overrun or echo mismatch */
        if(!ok)return BUS_ECHO;
        ++bus.queries;
    }
    return 0;
}
static void quiet(void){OFF(SPI_IO);}
#else
#error "Unknown assembly"
#endif
__attribute__((noinline,used)) void bus_poll(void)
{
    if(bus.error)return;
    uint32_t e=rs_check(report.ms);
    if(e){
        motor_off();
        bus.error=e;
        quiet();
        __disable_irq();report.alarms|=WG_UART;__enable_irq();
    }
}
#endif

