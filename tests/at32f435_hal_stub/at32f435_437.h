/*
 * at32f435_437.h - Artery AT32F435/437 CMSIS 与外设库最小编译体检桩头文件
 *
 * 仅用于 CI / 本地交叉编译体检（-DWG_FOC_USE_AT32F435_HAL -Wall -Wextra -Wpedantic -Werror），
 * 覆盖 bsp/wg_dual_r5/ 下全部 AT32F435 硬件代码路径。真实烧录请链接雅特力官方
 * AT32F435_437_Firmware_Library 头文件与启动文件。
 */

#ifndef WG_FOC_TEST_AT32F435_437_STUB_H
#define WG_FOC_TEST_AT32F435_437_STUB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { FALSE = 0, TRUE = !FALSE } confirm_state;
typedef enum { RESET = 0, SET = !RESET } flag_status;

typedef enum {
	ADC1_2_3_IRQn = 18,
	EXINT9_5_IRQn = 23,
	USART3_IRQn = 39,
	EXINT15_10_IRQn = 40,
	CAN2_RX0_IRQn = 64,
	CAN2_SE_IRQn = 66,
	USART6_IRQn = 71
} IRQn_Type;

/* ==================== 1. Cortex-M4F 内核寄存器与内联原语 ==================== */

typedef struct {
	volatile uint32_t VTOR;
} scb_stub_type;

typedef struct {
	volatile uint32_t DHCSR;
	volatile uint32_t DCRSR;
	volatile uint32_t DCRDR;
	volatile uint32_t DEMCR;
} core_debug_stub_type;

typedef struct {
	volatile uint32_t CTRL;
	volatile uint32_t CYCCNT;
} dwt_stub_type;

#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24U)
#define DWT_CTRL_CYCCNTENA_Msk (1UL << 0U)

#define SCB ((scb_stub_type *)0xE000ED08UL)
#define CoreDebug ((core_debug_stub_type *)0xE000EDF0UL)
#define DWT ((dwt_stub_type *)0xE0001000UL)

static inline void __DSB(void)
{
}
static inline void __ISB(void)
{
}
static inline void __NOP(void)
{
}
static inline uint32_t __get_PRIMASK(void)
{
	return 0U;
}
static inline void __set_PRIMASK(uint32_t val)
{
	(void)val;
}
static inline void __disable_irq(void)
{
}
static inline void NVIC_DisableIRQ(IRQn_Type irqn)
{
	(void)irqn;
}
static inline void NVIC_EnableIRQ(IRQn_Type irqn)
{
	(void)irqn;
}
static inline void NVIC_SetPriority(IRQn_Type irqn, uint32_t prio)
{
	(void)irqn;
	(void)prio;
}
static inline void NVIC_SystemReset(void)
{
}
static inline uint32_t SysTick_Config(uint32_t ticks)
{
	(void)ticks;
	return 0U;
}

/* ==================== 2. GPIO / CRM / PWC / FLASH / SCFG / EXINT ==================== */

typedef struct {
	volatile uint32_t cfgr;
	volatile uint32_t omode;
	volatile uint32_t odrvr;
	volatile uint32_t pull;
	volatile uint32_t idt;
	volatile uint32_t odt;
	volatile uint32_t scr;
	volatile uint32_t wpr;
	volatile uint32_t muxl;
	volatile uint32_t muxh;
	volatile uint32_t clr;
} gpio_type;

#define GPIOA ((gpio_type *)0x40020000UL)
#define GPIOB ((gpio_type *)0x40020400UL)
#define GPIOC ((gpio_type *)0x40020800UL)
#define GPIOH ((gpio_type *)0x40021C00UL)

typedef struct {
	struct {
		volatile uint32_t porrstf;
		volatile uint32_t rstfc;
	} ctrlsts_bit;
} crm_type;

#define CRM ((crm_type *)0x40023800UL)

typedef enum {
	CRM_GPIOA_PERIPH_CLOCK = 0,
	CRM_GPIOB_PERIPH_CLOCK,
	CRM_GPIOC_PERIPH_CLOCK,
	CRM_GPIOH_PERIPH_CLOCK,
	CRM_PWC_PERIPH_CLOCK,
	CRM_ADC1_PERIPH_CLOCK,
	CRM_ADC2_PERIPH_CLOCK,
	CRM_ADC3_PERIPH_CLOCK,
	CRM_TMR1_PERIPH_CLOCK,
	CRM_TMR3_PERIPH_CLOCK,
	CRM_TMR4_PERIPH_CLOCK,
	CRM_TMR5_PERIPH_CLOCK,
	CRM_SPI1_PERIPH_CLOCK,
	CRM_SPI2_PERIPH_CLOCK,
	CRM_SPI3_PERIPH_CLOCK,
	CRM_USART3_PERIPH_CLOCK,
	CRM_USART6_PERIPH_CLOCK,
	CRM_CAN1_PERIPH_CLOCK,
	CRM_CAN2_PERIPH_CLOCK,
	CRM_SCFG_PERIPH_CLOCK
} crm_periph_clock_type;

typedef enum { CRM_CLOCK_SOURCE_HEXT = 0, CRM_CLOCK_SOURCE_PLL = 1 } crm_clock_source_type;
typedef enum { CRM_HEXT_STABLE_FLAG = 0, CRM_PLL_STABLE_FLAG = 1 } crm_flag_type;
typedef enum { CRM_PLL_SOURCE_HEXT = 0 } crm_pll_clock_source_type;
typedef enum { CRM_PLL_FR_4 = 0, CRM_PLL_FR_8 = 1 } crm_pll_fr_type;
typedef enum { CRM_AHB_DIV_1 = 0 } crm_ahb_div_type;
typedef enum { CRM_APB1_DIV_2 = 0 } crm_apb1_div_type;
typedef enum { CRM_APB2_DIV_2 = 0 } crm_apb2_div_type;
typedef enum { CRM_SCLK_HICK = 0, CRM_SCLK_PLL = 2 } crm_sclk_type;
typedef enum { PWC_LDO_OUTPUT_1V2 = 0, PWC_LDO_OUTPUT_1V3 = 1 } pwc_ldo_output_voltage_type;

static inline void crm_periph_clock_enable(crm_periph_clock_type clk, confirm_state state)
{
	(void)clk;
	(void)state;
}
static inline void pwc_battery_powered_domain_access(confirm_state state)
{
	(void)state;
}
static inline void crm_battery_powered_domain_reset(confirm_state state)
{
	(void)state;
}
static inline void pwc_ldo_output_voltage_set(pwc_ldo_output_voltage_type v)
{
	(void)v;
}
static inline crm_sclk_type crm_sysclk_switch_status_get(void)
{
	return CRM_SCLK_PLL;
}
static inline void crm_clock_source_enable(crm_clock_source_type src, confirm_state state)
{
	(void)src;
	(void)state;
}
static inline flag_status crm_flag_get(crm_flag_type flag)
{
	(void)flag;
	return SET;
}
static inline void crm_pll_config(crm_pll_clock_source_type src, uint16_t ns, uint16_t ms,
				  crm_pll_fr_type fr)
{
	(void)src;
	(void)ns;
	(void)ms;
	(void)fr;
}
static inline void crm_ahb_div_set(crm_ahb_div_type div)
{
	(void)div;
}
static inline void crm_apb1_div_set(crm_apb1_div_type div)
{
	(void)div;
}
static inline void crm_apb2_div_set(crm_apb2_div_type div)
{
	(void)div;
}
static inline void crm_auto_step_mode_enable(confirm_state state)
{
	(void)state;
}
static inline void crm_sysclk_switch(crm_sclk_type sclk)
{
	(void)sclk;
}
static inline void system_core_clock_update(void)
{
}

typedef struct {
	struct {
		volatile uint32_t nzw_bst;
		volatile uint32_t nzw_bst_sts;
	} psr_bit;
} flash_type;

#define FLASH ((flash_type *)0x40023C00UL)

typedef enum { FLASH_CLOCK_DIV_2 = 0, FLASH_CLOCK_DIV_3 = 1 } flash_clock_divider_type;
typedef enum {
	FLASH_OPERATE_BUSY = 0,
	FLASH_PROGRAM_ERROR,
	FLASH_EPP_ERROR,
	FLASH_OPERATE_DONE,
	FLASH_OPERATE_TIMEOUT
} flash_status_type;

static inline void flash_clock_divider_set(flash_clock_divider_type div)
{
	(void)div;
}
static inline void flash_unlock(void)
{
}
static inline void flash_lock(void)
{
}
static inline flash_status_type flash_sector_erase(uint32_t addr)
{
	(void)addr;
	return FLASH_OPERATE_DONE;
}
static inline flash_status_type flash_word_program(uint32_t addr, uint32_t data)
{
	(void)addr;
	(void)data;
	return FLASH_OPERATE_DONE;
}

/* EXINT / SCFG */
#define EXINT_LINE_5 (1UL << 5U)
#define EXINT_LINE_7 (1UL << 7U)
#define EXINT_LINE_9 (1UL << 9U)
#define EXINT_LINE_11 (1UL << 11U)
#define EXINT_LINE_14 (1UL << 14U)

typedef enum { EXINT_LINE_INTERRUPT = 0 } exint_line_mode_type;
typedef enum {
	EXINT_TRIGGER_RISING_EDGE = 0,
	EXINT_TRIGGER_FALLING_EDGE = 1
} exint_polarity_config_type;
typedef enum { SCFG_PORT_SOURCE_GPIOB = 1, SCFG_PORT_SOURCE_GPIOC = 2 } scfg_port_source_type;
typedef enum {
	SCFG_PINS_SOURCE5 = 5,
	SCFG_PINS_SOURCE7 = 7,
	SCFG_PINS_SOURCE9 = 9,
	SCFG_PINS_SOURCE11 = 11,
	SCFG_PINS_SOURCE14 = 14
} scfg_pins_source_type;

typedef struct {
	exint_line_mode_type line_mode;
	uint32_t line_select;
	exint_polarity_config_type line_polarity;
	confirm_state line_enable;
} exint_init_type;

static inline void scfg_exint_line_config(scfg_port_source_type port, scfg_pins_source_type pin)
{
	(void)port;
	(void)pin;
}
static inline void exint_default_para_init(exint_init_type *cfg)
{
	(void)cfg;
}
static inline void exint_init(exint_init_type *cfg)
{
	(void)cfg;
}
static inline void exint_interrupt_enable(uint32_t line, confirm_state state)
{
	(void)line;
	(void)state;
}
static inline flag_status exint_flag_get(uint32_t line)
{
	(void)line;
	return RESET;
}
static inline void exint_flag_clear(uint32_t line)
{
	(void)line;
}

/* ==================== 3. TMR / ADC / SPI / USART ==================== */

typedef struct {
	volatile uint32_t cval;
	volatile uint32_t c1dt;
	volatile uint32_t c2dt;
	volatile uint32_t c3dt;
	volatile uint32_t c4dt;
} tmr_type;

#define TMR1 ((tmr_type *)0x40010000UL)
#define TMR3 ((tmr_type *)0x40000400UL)
#define TMR4 ((tmr_type *)0x40000800UL)
#define TMR5 ((tmr_type *)0x40000C00UL)

typedef enum { TMR_COUNT_TWO_WAY_1 = 0 } tmr_count_mode_type;
typedef enum { TMR_OUTPUT_CONTROL_PWM_MODE_A = 0 } tmr_output_control_mode_type;
typedef enum { TMR_OUTPUT_ACTIVE_HIGH = 0 } tmr_polarity_active_type;
typedef enum {
	TMR_SELECT_CHANNEL_1 = 0,
	TMR_SELECT_CHANNEL_2,
	TMR_SELECT_CHANNEL_3,
	TMR_SELECT_CHANNEL_4
} tmr_channel_select_type;
typedef enum { TMR_PRIMARY_SEL_ENABLE = 0 } tmr_primary_select_type;
typedef enum { TMR_SUB_INPUT_SEL_IS0 = 0 } tmr_sub_input_select_type;
typedef enum { TMR_SUB_TRIGGER_MODE = 0 } tmr_sub_mode_select_type;
typedef enum { TMR_ENCODER_MODE_C = 0 } tmr_encoder_mode_type;
typedef enum { TMR_INPUT_RISING_EDGE = 0 } tmr_input_polarity_type;

typedef struct {
	tmr_output_control_mode_type oc_mode;
	confirm_state oc_output_state;
	tmr_polarity_active_type oc_polarity;
} tmr_output_config_type;

static inline void tmr_base_init(tmr_type *tmr, uint32_t pr, uint32_t div)
{
	(void)tmr;
	(void)pr;
	(void)div;
}
static inline void tmr_cnt_dir_set(tmr_type *tmr, tmr_count_mode_type dir)
{
	(void)tmr;
	(void)dir;
}
static inline void tmr_period_buffer_enable(tmr_type *tmr, confirm_state state)
{
	(void)tmr;
	(void)state;
}
static inline void tmr_output_default_para_init(tmr_output_config_type *cfg)
{
	(void)cfg;
}
static inline void tmr_output_channel_config(tmr_type *tmr, tmr_channel_select_type ch,
					     tmr_output_config_type *cfg)
{
	(void)tmr;
	(void)ch;
	(void)cfg;
}
static inline void tmr_output_channel_buffer_enable(tmr_type *tmr, tmr_channel_select_type ch,
						    confirm_state state)
{
	(void)tmr;
	(void)ch;
	(void)state;
}
static inline void tmr_primary_mode_select(tmr_type *tmr, tmr_primary_select_type mode)
{
	(void)tmr;
	(void)mode;
}
static inline void tmr_trigger_input_select(tmr_type *tmr, tmr_sub_input_select_type sel)
{
	(void)tmr;
	(void)sel;
}
static inline void tmr_sub_mode_select(tmr_type *tmr, tmr_sub_mode_select_type mode)
{
	(void)tmr;
	(void)mode;
}
static inline void tmr_counter_enable(tmr_type *tmr, confirm_state state)
{
	(void)tmr;
	(void)state;
}
static inline void tmr_output_enable(tmr_type *tmr, confirm_state state)
{
	(void)tmr;
	(void)state;
}
static inline void tmr_encoder_mode_config(tmr_type *tmr, tmr_encoder_mode_type mode,
					   tmr_input_polarity_type p1, tmr_input_polarity_type p2)
{
	(void)tmr;
	(void)mode;
	(void)p1;
	(void)p2;
}

typedef struct {
	volatile uint32_t pdt1;
	volatile uint32_t pdt2;
	volatile uint32_t odt;
} adc_type;

#define ADC1 ((adc_type *)0x40012000UL)
#define ADC2 ((adc_type *)0x40012100UL)
#define ADC3 ((adc_type *)0x40012200UL)

typedef enum { ADC_PREEMPT_SMLT_ONLY_TWOSLAVE_MODE = 0 } adc_combine_mode_type;
typedef enum { ADC_HCLK_DIV_2 = 0, ADC_HCLK_DIV_4 = 1 } adc_div_type;
typedef enum { ADC_RESOLUTION_12B = 0 } adc_resolution_type;
typedef enum { ADC_SAMPLETIME_47_5 = 0, ADC_SAMPLETIME_640_5 = 1 } adc_sampletime_select_type;
typedef enum { ADC_PREEMPT_TRIG_TMR1CH4 = 0 } adc_preempt_trig_select_type;
typedef enum { ADC_RDY_FLAG = 1, ADC_OCCE_FLAG = 2, ADC_PCCE_FLAG = 4 } adc_flag_type;
typedef enum { ADC_PCCE_INT = 1 } adc_int_type;

typedef struct {
	adc_combine_mode_type combine_mode;
	adc_div_type div;
} adc_common_config_type;

typedef struct {
	confirm_state sequence_mode;
	uint8_t ordinary_channel_length;
} adc_base_config_type;

static inline void adc_reset(void)
{
}
static inline void adc_common_default_para_init(adc_common_config_type *cfg)
{
	(void)cfg;
}
static inline void adc_common_config(adc_common_config_type *cfg)
{
	(void)cfg;
}
static inline void adc_base_default_para_init(adc_base_config_type *cfg)
{
	(void)cfg;
}
static inline void adc_base_config(adc_type *adc, adc_base_config_type *cfg)
{
	(void)adc;
	(void)cfg;
}
static inline void adc_resolution_set(adc_type *adc, adc_resolution_type res)
{
	(void)adc;
	(void)res;
}
static inline void adc_preempt_channel_length_set(adc_type *adc, uint8_t len)
{
	(void)adc;
	(void)len;
}
static inline void adc_preempt_channel_set(adc_type *adc, uint8_t ch, uint8_t seq,
					   adc_sampletime_select_type st)
{
	(void)adc;
	(void)ch;
	(void)seq;
	(void)st;
}
static inline void adc_ordinary_channel_set(adc_type *adc, uint8_t ch, uint8_t seq,
					    adc_sampletime_select_type st)
{
	(void)adc;
	(void)ch;
	(void)seq;
	(void)st;
}
static inline void adc_ordinary_software_trigger_enable(adc_type *adc, confirm_state state)
{
	(void)adc;
	(void)state;
}
static inline uint16_t adc_ordinary_conversion_data_get(adc_type *adc)
{
	return (uint16_t)(adc->odt & 0x0FFFU);
}
static inline void adc_enable(adc_type *adc, confirm_state state)
{
	(void)adc;
	(void)state;
}
static inline flag_status adc_flag_get(adc_type *adc, uint32_t flag)
{
	(void)adc;
	(void)flag;
	return SET;
}
static inline void adc_flag_clear(adc_type *adc, uint32_t flag)
{
	(void)adc;
	(void)flag;
}
static inline void adc_interrupt_enable(adc_type *adc, uint32_t intr, confirm_state state)
{
	(void)adc;
	(void)intr;
	(void)state;
}
static inline void adc_calibration_init(adc_type *adc)
{
	(void)adc;
}
static inline flag_status adc_calibration_init_status_get(adc_type *adc)
{
	(void)adc;
	return RESET;
}
static inline void adc_calibration_start(adc_type *adc)
{
	(void)adc;
}
static inline flag_status adc_calibration_status_get(adc_type *adc)
{
	(void)adc;
	return RESET;
}
static inline void adc_preempt_conversion_trigger_set(adc_type *adc,
						      adc_preempt_trig_select_type trig,
						      confirm_state state)
{
	(void)adc;
	(void)trig;
	(void)state;
}

typedef struct {
	volatile uint32_t sts;
} spi_type;

#define SPI1 ((spi_type *)0x40013000UL)
#define SPI2 ((spi_type *)0x40003800UL)
#define SPI3 ((spi_type *)0x40003C00UL)

#define SPI_I2S_RDBF_FLAG (1UL << 0U)
#define SPI_I2S_TDBE_FLAG (1UL << 1U)
#define SPI_CCERR_FLAG (1UL << 4U)
#define SPI_MMERR_FLAG (1UL << 5U)
#define SPI_I2S_ROERR_FLAG (1UL << 6U)
#define SPI_I2S_BF_FLAG (1UL << 7U)

typedef enum { SPI_TRANSMIT_FULL_DUPLEX = 0 } spi_transmission_mode_type;
typedef enum { SPI_MODE_MASTER = 0 } spi_master_slave_mode_type;
typedef enum { SPI_MCLK_DIV_32 = 0 } spi_mclk_freq_div_type;
typedef enum { SPI_FIRST_BIT_MSB = 0 } spi_first_bit_type;
typedef enum { SPI_FRAME_8BIT = 0 } spi_frame_bit_num_type;
typedef enum { SPI_CLOCK_POLARITY_LOW = 0, SPI_CLOCK_POLARITY_HIGH = 1 } spi_clock_polarity_type;
typedef enum { SPI_CLOCK_PHASE_1EDGE = 0, SPI_CLOCK_PHASE_2EDGE = 1 } spi_clock_phase_type;
typedef enum { SPI_CS_SOFTWARE_MODE = 0 } spi_cs_mode_type;
typedef enum { SPI_SWCS_INTERNAL_LEVEL_HIGHT = 1 } spi_software_cs_level_type;

typedef struct {
	spi_transmission_mode_type transmission_mode;
	spi_master_slave_mode_type master_slave_mode;
	spi_mclk_freq_div_type mclk_freq_division;
	spi_first_bit_type first_bit_transmission;
	spi_frame_bit_num_type frame_bit_num;
	spi_clock_polarity_type clock_polarity;
	spi_clock_phase_type clock_phase;
	spi_cs_mode_type cs_mode_selection;
} spi_init_type;

static inline void spi_default_para_init(spi_init_type *cfg)
{
	(void)cfg;
}
static inline void spi_init(spi_type *spi, spi_init_type *cfg)
{
	(void)spi;
	(void)cfg;
}
static inline void spi_software_cs_internal_level_set(spi_type *spi, spi_software_cs_level_type lv)
{
	(void)spi;
	(void)lv;
}
static inline void spi_enable(spi_type *spi, confirm_state state)
{
	(void)spi;
	(void)state;
}
static inline flag_status spi_i2s_flag_get(spi_type *spi, uint32_t flag)
{
	(void)spi;
	(void)flag;
	return SET;
}
static inline void spi_i2s_data_transmit(spi_type *spi, uint16_t data)
{
	(void)spi;
	(void)data;
}
static inline uint16_t spi_i2s_data_receive(spi_type *spi)
{
	(void)spi;
	return 0U;
}

typedef struct {
	volatile uint32_t sts;
	volatile uint32_t dt;
} usart_type;

#define USART3 ((usart_type *)0x40004800UL)
#define USART6 ((usart_type *)0x40011400UL)

typedef enum { USART_DATA_8BITS = 0 } usart_data_bit_num_type;
typedef enum { USART_STOP_1_BIT = 0 } usart_stop_bit_num_type;

#define USART_RDBF_FLAG (1UL << 5U)
#define USART_TDC_FLAG (1UL << 6U)
#define USART_TDBE_FLAG (1UL << 7U)
#define USART_RDBF_INT (1UL << 5U)

static inline void usart_init(usart_type *usart, uint32_t baud, usart_data_bit_num_type db,
			      usart_stop_bit_num_type sb)
{
	(void)usart;
	(void)baud;
	(void)db;
	(void)sb;
}
static inline void usart_transmitter_enable(usart_type *usart, confirm_state state)
{
	(void)usart;
	(void)state;
}
static inline void usart_receiver_enable(usart_type *usart, confirm_state state)
{
	(void)usart;
	(void)state;
}
static inline void usart_interrupt_enable(usart_type *usart, uint32_t intr, confirm_state state)
{
	(void)usart;
	(void)intr;
	(void)state;
}
static inline void usart_enable(usart_type *usart, confirm_state state)
{
	(void)usart;
	(void)state;
}
static inline flag_status usart_flag_get(usart_type *usart, uint32_t flag)
{
	(void)usart;
	(void)flag;
	return RESET;
}
static inline void usart_data_transmit(usart_type *usart, uint16_t data)
{
	(void)usart;
	(void)data;
}
static inline uint16_t usart_data_receive(usart_type *usart)
{
	(void)usart;
	return 0U;
}

/* ==================== 4. CAN1 / CAN2 外设库桩 ==================== */

typedef struct {
	volatile uint32_t mctrl;
	volatile uint32_t msts;
} can_type;

#define CAN1 ((can_type *)0x40006400UL)
#define CAN2 ((can_type *)0x40006800UL)

typedef enum { CAN_MODE_COMMUNICATE = 0 } can_mode_type;
typedef enum { CAN_RSAW_1TQ = 0 } can_rsaw_type;
typedef enum { CAN_BTS1_9TQ = 8, CAN_BTS1_13TQ = 12 } can_bts1_type;
typedef enum { CAN_BTS2_2TQ = 1, CAN_BTS2_4TQ = 3 } can_bts2_type;
typedef enum { CAN_FILTER_MODE_ID_MASK = 0 } can_filter_mode_type;
typedef enum { CAN_FILTER_32BIT = 1 } can_filter_bit_width_type;
typedef enum { CAN_FILTER_FIFO0 = 0 } can_filter_fifo_type;
typedef enum { CAN_RX_FIFO0 = 0 } can_rx_fifo_num_type;
typedef enum { CAN_ID_STANDARD = 0 } can_identifier_type;
typedef enum { CAN_TFT_DATA = 0 } can_trans_frame_type;
typedef enum { CAN_TX_STATUS_NO_EMPTY = 4 } can_tx_status_type;

#define CAN_RF0MIEN_INT (1UL << 1U)
#define CAN_EAIEN_INT (1UL << 8U)
#define CAN_EPIEN_INT (1UL << 9U)
#define CAN_BOIEN_INT (1UL << 10U)
#define CAN_ETRIEN_INT (1UL << 11U)
#define CAN_EOIEN_INT (1UL << 15U)

typedef struct {
	can_mode_type mode_selection;
	confirm_state ttc_enable;
	confirm_state aebo_enable;
	confirm_state aed_enable;
	confirm_state prsf_enable;
	confirm_state mdrsel_selection;
	confirm_state mmssr_selection;
} can_base_type;

typedef struct {
	uint16_t baudrate_div;
	can_rsaw_type rsaw_size;
	can_bts1_type bts1_size;
	can_bts2_type bts2_size;
} can_baudrate_type;

typedef struct {
	confirm_state filter_activate_enable;
	can_filter_mode_type filter_mode;
	can_filter_fifo_type filter_fifo;
	uint8_t filter_number;
	can_filter_bit_width_type filter_bit;
	uint16_t filter_id_high;
	uint16_t filter_id_low;
	uint16_t filter_mask_high;
	uint16_t filter_mask_low;
} can_filter_init_type;

typedef struct {
	uint32_t standard_id;
	uint32_t extended_id;
	can_identifier_type id_type;
	can_trans_frame_type frame_type;
	uint8_t dlc;
	uint8_t data[8];
} can_tx_message_type;

typedef struct {
	uint32_t standard_id;
	uint32_t extended_id;
	can_identifier_type id_type;
	can_trans_frame_type frame_type;
	uint8_t dlc;
	uint8_t data[8];
	uint8_t filter_index;
} can_rx_message_type;

static inline void can_reset(can_type *can)
{
	(void)can;
}
static inline void can_default_para_init(can_base_type *cfg)
{
	(void)cfg;
}
static inline void can_base_init(can_type *can, can_base_type *cfg)
{
	(void)can;
	(void)cfg;
}
static inline void can_baudrate_default_para_init(can_baudrate_type *cfg)
{
	(void)cfg;
}
static inline void can_baudrate_set(can_type *can, can_baudrate_type *cfg)
{
	(void)can;
	(void)cfg;
}
static inline void can_filter_default_para_init(can_filter_init_type *cfg)
{
	(void)cfg;
}
static inline void can_filter_init(can_type *can, can_filter_init_type *cfg)
{
	(void)can;
	(void)cfg;
}
static inline void can_interrupt_enable(can_type *can, uint32_t intr, confirm_state state)
{
	(void)can;
	(void)intr;
	(void)state;
}
static inline uint8_t can_message_transmit(can_type *can, can_tx_message_type *tx)
{
	(void)can;
	(void)tx;
	return 0U;
}
static inline void can_message_receive(can_type *can, can_rx_fifo_num_type fifo,
				       can_rx_message_type *rx)
{
	(void)can;
	(void)fifo;
	(void)rx;
}
static inline uint8_t can_receive_message_pending_get(can_type *can, can_rx_fifo_num_type fifo)
{
	(void)can;
	(void)fifo;
	return 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_TEST_AT32F435_437_STUB_H */
