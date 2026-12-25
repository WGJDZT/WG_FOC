/*
 * bsp_cdfoc_v4_cfg.h - CDFOC v4.3.1 驱动板 + TLE5014 磁编码器板级配置与接口
 *
 * 硬件平台（严格对应原理图 cdfoc_driver_v4.3.1.pdf 与 sensor_tle5014_v1.pdf）：
 *  - MCU      : STM32G431CBUx (UFQFPN48, Cortex-M4F @ 170 MHz, 外部 12 MHz 晶振 Y1)
 *  - 功率级   : DRV8323RS (SPI 版) + 6x BSZ105N04NSG (40V MOS), 24V 标称母线, 7A 保险丝 F1
 *  - PWM 模式 : 3x PWM 模式（无互补通道，由 DRV8323RS 内部生成下桥互补驱动与死区）
 *               A 相 -> PA10 (TIM1_CH3 -> INHA)
 *               B 相 -> PA9  (TIM1_CH2 -> INHB)
 *               C 相 -> PA8  (TIM1_CH1 -> INHC)
 *  - DRV SPI  : SPI3 (Mode 1: CPOL=0, CPHA=1, 16-bit)
 *               PC10=SCK, PB4=MISO(SDO), PB5=MOSI(SDI), PC11=nSCS, PA15=ENABLE, PB6=nFAULT
 *  - 电流采样 : DRV8323RS 内置双向 CSA + 三相 20 mOhm 下桥采样电阻 (R19/R15/R18)
 *               PA0(ADC12_IN1)=AMP_A, PA1(ADC12_IN2)=AMP_B, PA2(ADC1_IN3)=AMP_C
 *  - 电压/温度: PC4(ADC2_IN5)=VSEN (75K / 4.7K 分压), PA3(ADC1_IN4)=NTC (10K 上拉 R22)
 *  - 磁编码器 : TLE5014SP16-E0001 (15 位 GMR, CPR=32768) 经 SPI1 三线 SSC (470R 隔离)
 *               PA4=CS, PA5=SCK, PA6=MISO(经470R), PA7=MOSI(直连DATA), Mode 1 (CPOL=0, CPHA=1)
 *  - 推荐构建 : 单精度浮点路径 (FOC_USE_FLOAT=1) + 电流闭环路径 (FOC_ENABLE_CURRENT_LOOP=1)
 */

#ifndef WG_FOC_BSP_CDFOC_V4_CFG_H
#define WG_FOC_BSP_CDFOC_V4_CFG_H

#include "app/motor_app.h"
#include "bsp_cdfoc_v4_cdbus.h"
#include "bsp_cdfoc_v4_flash.h"
#include "foc_config.h"
#include "hal/hal_adc.h"
#include "hal/hal_encoder.h"
#include "hal/hal_pwm.h"
#include "hal/hal_time.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 1. 目标构建路径检查 ==================== */
#if !FOC_USE_FLOAT
/*
 * 本板卡搭载带单精度 FPU 的 STM32G431CBUx，推荐使用 FOC_USE_FLOAT=1；
 * 仍保持定点模式可编译，便于工程全矩阵 CI 校验。
 */
#endif

#if !FOC_ENABLE_CURRENT_LOOP
/*
 * CDFOC v4.3.1 配备三路 DRV8323RS 内部 CSA 下桥采样，推荐开启 FOC_ENABLE_CURRENT_LOOP=1。
 */
#endif

/* ==================== 2. 时钟与 TIM1 3x PWM 参数 ==================== */
#define CDFOC_HSE_HZ (12000000UL)      /* 外部晶振 Y1 = 12 MHz */
#define CDFOC_SYSCLK_HZ (170000000UL)  /* PLL 倍频至 170 MHz */
#define CDFOC_PWM_FREQ_HZ (20000.0f)   /* 20 kHz 中心对齐载波 */
#define CDFOC_MEDIUM_LOOP_HZ (1000.0f) /* 1 kHz 速度/位置中环 (TIM6) */
#define CDFOC_PWM_ARR (4250U)	       /* 170 MHz / (2 * 20 kHz) = 4250 */

/* ==================== 3. ADC、电流采样与分压参数 ==================== */
#define CDFOC_ADC_VREF_V (3.3f)	       /* VREF+ = +3.3V (R21=0R) */
#define CDFOC_ADC_FULL_SCALE (4096.0f) /* 12 位 ADC 满量程 */
#define CDFOC_SHUNT_OHM (0.02f)	       /* R19/R15/R18 = 0.02 Ohm (20 mOhm, 1%) */

/*
 * DRV8323RS CSA 增益配置（同时写入 0x06 寄存器 CSA_GAIN[7:6] 与电流换算系数）：
 *  - 0U ->  5 V/V  (0.10 V/A, 满量程 +-16.50 A)
 *  - 1U -> 10 V/V  (0.20 V/A, 满量程 +-8.25 A，默认，最匹配 7A 保险丝 F1)
 *  - 2U -> 20 V/V  (0.40 V/A, 满量程 +-4.125 A)
 *  - 3U -> 40 V/V  (0.80 V/A, 满量程 +-2.0625 A)
 */
#ifndef CDFOC_CSA_GAIN_REG
#define CDFOC_CSA_GAIN_REG (1U)
#endif

#if (CDFOC_CSA_GAIN_REG == 0U)
#define CDFOC_CSA_GAIN (5.0f)
#elif (CDFOC_CSA_GAIN_REG == 1U)
#define CDFOC_CSA_GAIN (10.0f)
#elif (CDFOC_CSA_GAIN_REG == 2U)
#define CDFOC_CSA_GAIN (20.0f)
#elif (CDFOC_CSA_GAIN_REG == 3U)
#define CDFOC_CSA_GAIN (40.0f)
#else
#error "CDFOC_CSA_GAIN_REG must be 0 (5V/V), 1 (10V/V), 2 (20V/V), or 3 (40V/V)"
#endif

/*
 * DRV8323RS 双向 CSA 输出公式：V_SOx = VREF/2 - G_CSA * I_shunt * R_shunt。
 * 默认反相（1）；若实测电流正方向与硬件接法相反，可覆写为 0。
 */
#ifndef CDFOC_CSA_INVERT
#define CDFOC_CSA_INVERT (1)
#endif

/* 母线电压分压：R28 = 75K (1%) 上拉，R29 = 4.7K (1%) 下拉 -> 分压比 16.957447 */
#define CDFOC_VBUS_R_TOP_OHM (75000.0f)
#define CDFOC_VBUS_R_BOT_OHM (4700.0f)
#define CDFOC_VBUS_DIV_RATIO ((CDFOC_VBUS_R_TOP_OHM + CDFOC_VBUS_R_BOT_OHM) / CDFOC_VBUS_R_BOT_OHM)

/* 电机 NTC 温度采样：R22 = 10K (1%) 上拉至 +3.3V，默认 10K B=3950 NTC */
#define CDFOC_NTC_PULLUP_OHM (10000.0f)
#define CDFOC_NTC_R25_OHM (10000.0f)
#define CDFOC_NTC_BETA (3950.0f)
#define CDFOC_NTC_T25_K (298.15f)

/* ==================== 4. TLE5014SP16-E0001 磁编码器参数 ==================== */
#define CDFOC_TLE5014_CPR (32768U)	       /* 15 位绝对值分辨率 2^15 = 32768 */
#define CDFOC_TLE5014_ANGLE_MASK (0x7FFFU)     /* 低 15 位为原始角度计数 */
#define CDFOC_TLE5014_CMD_READ_ANGLE (0x8001U) /* 读角度寄存器(0x00) + 1 个安全字 */
#define CDFOC_TLE5014_CRC_POLY (0x1DU)	       /* SAE J1850 CRC-8 多项式 x^8+x^4+x^3+x^2+1 */
#define CDFOC_TLE5014_CRC_INIT (0xFFU)

/* ==================== 5. DRV8323RS SPI 寄存器定义 ==================== */
#define CDFOC_DRV_REG_FAULT_STAT1 (0x00U)
#define CDFOC_DRV_REG_VGS_STAT2 (0x01U)
#define CDFOC_DRV_REG_DRV_CTRL (0x02U)
#define CDFOC_DRV_REG_GATE_HS (0x03U)
#define CDFOC_DRV_REG_GATE_LS (0x04U)
#define CDFOC_DRV_REG_OCP_CTRL (0x05U)
#define CDFOC_DRV_REG_CSA_CTRL (0x06U)

/* 0x02 Driver Control 关键位定义 */
#define CDFOC_DRV_CTRL_PWM_3X (1U << 5)	 /* PWM_MODE = 01b: 3x PWM 模式 */
#define CDFOC_DRV_CTRL_OTW_REP (1U << 7) /* 过温警告映射到 nFAULT */
#define CDFOC_DRV_CTRL_COAST (1U << 2)	 /* 全桥高阻态滑行 */
#define CDFOC_DRV_CTRL_BRAKE (1U << 1)	 /* 全下桥导通制动 */
#define CDFOC_DRV_CTRL_CLR_FLT (1U << 0) /* 清除锁存故障标志 */

/* 0x06 CSA Control 关键位定义 */
#define CDFOC_DRV_CSA_VREF_DIV (1U << 9) /* 双向采样中点 VREF/2 */
#define CDFOC_DRV_CSA_GAIN_SHIFT (6U)
#define CDFOC_DRV_CSA_CAL_A (1U << 4) /* A 相 CSA 输入内部短接校准位 */
#define CDFOC_DRV_CSA_CAL_B (1U << 3) /* B 相 CSA 输入内部短接校准位 */
#define CDFOC_DRV_CSA_CAL_C (1U << 2) /* C 相 CSA 输入内部短接校准位 */
#define CDFOC_DRV_CSA_CAL_ALL (CDFOC_DRV_CSA_CAL_A | CDFOC_DRV_CSA_CAL_B | CDFOC_DRV_CSA_CAL_C)
#define CDFOC_DRV_CSA_SEN_LVL_1V (0x03U) /* 采样过流阈值 1.0 V */

/* ==================== 6. DRV8323RS 故障快照结构体 ==================== */
typedef struct {
	bool nfault_active;   /* PB6 硬件 nFAULT 引脚是否为低电平有效 */
	uint16_t fault_stat1; /* 寄存器 0x00 (Fault Status 1) 低 11 位 */
	uint16_t vgs_stat2;   /* 寄存器 0x01 (VGS Status 2) 低 11 位 */
} bsp_cdfoc_drv_fault_t;

/* ISR 安全寄存器轮询超时周期计数（不依赖 SysTick/HAL_GetTick，杜绝高优先级中断死锁） */
#ifndef CDFOC_SPI_POLL_TIMEOUT
#define CDFOC_SPI_POLL_TIMEOUT (4000U)
#endif

/* 是否默认启用 TLE5014 SPI1 DMA 提前采样零等待缓存模式（0=寄存器直采, 1=DMA 零等待缓存） */
#ifndef CDFOC_TLE5014_USE_DMA
#define CDFOC_TLE5014_USE_DMA (0)
#endif

/* ==================== 7. BSP 导出接口 ==================== */

/* 获取 CDFOC v4.3.1 各外设 HAL 与专用调试串口句柄 */
foc_hal_pwm_t bsp_cdfoc_v4_pwm_hal(void);
foc_hal_adc_t bsp_cdfoc_v4_adc_hal(void);
foc_hal_encoder_t bsp_cdfoc_v4_encoder_hal(void);
foc_hal_time_t bsp_cdfoc_v4_time_hal(void);
foc_comm_if_t bsp_cdfoc_v4_dbg_uart_comm(void);

/* 一键填充 foc_app_hw_t（默认 20 kHz 快环、1 kHz 中环、TLE5014、CDBUS comm 与 DBG_TX scope_comm）
 */
foc_err_t bsp_cdfoc_v4_init_hw(foc_app_hw_t *hw);

/* 为已初始化的 foc_app_t 挂载 CDFOC v4.3.1 板级 KPCD 钩子（动态 MAC/波特率直连 CDCTL01A + 软复位）
 */
void bsp_cdfoc_v4_bind_kpcd_hooks(foc_app_t *app);

#ifndef WG_FOC_USE_STM32G4_HAL
/* 仅用于 PC 端离线单元测试：查询并复位模拟软重启触发次数与模式 */
uint32_t bsp_cdfoc_v4_sim_reboot_count(uint8_t *last_mode_out);
void bsp_cdfoc_v4_sim_reboot_reset(void);
#endif

/* DRV8323RS 驱动芯片初始化、内部短接 CSA 零偏校准控制、故障读取、清错与控制器联动 */
foc_err_t bsp_cdfoc_v4_drv8323_init(void);
foc_err_t bsp_cdfoc_v4_drv8323_set_csa_cal(bool enable);
bool bsp_cdfoc_v4_drv8323_is_csa_cal_enabled(void);
foc_err_t bsp_cdfoc_v4_drv8323_read_fault(bsp_cdfoc_drv_fault_t *out);
foc_err_t bsp_cdfoc_v4_drv8323_clear_fault(void);
void bsp_cdfoc_v4_on_drv_fault_exti(foc_motor_t *motor);
bool bsp_cdfoc_v4_poll_drv_fault(foc_motor_t *motor, bsp_cdfoc_drv_fault_t *out);

/* TLE5014 安全字 SAE J1850 CRC-8 计算、帧校验与 DMA 零等待提前采样接口 */
uint8_t bsp_cdfoc_v4_tle5014_crc8(const uint8_t *data, size_t len);
bool bsp_cdfoc_v4_tle5014_verify_frame(uint16_t cmd_word, uint16_t angle_word,
				       uint16_t safety_word);
void bsp_cdfoc_v4_tle5014_set_dma_mode(bool enable);
void bsp_cdfoc_v4_tle5014_dma_start(void);
void bsp_cdfoc_v4_tle5014_on_dma_cplt(void);
void bsp_cdfoc_v4_tle5014_feed_dma_words(uint16_t angle_word, uint16_t safety_word);

/* NTC 12 位 ADC 计数值转摄氏温度（10K 上拉 + Beta 公式） */
float bsp_cdfoc_v4_ntc_adc_to_temp_c(uint16_t raw_adc);

/* 板载状态灯控制（PB0=LED_G 绿灯, PB1=LED_R 红灯） */
void bsp_cdfoc_v4_set_leds(bool green_on, bool red_on);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_CDFOC_V4_CFG_H */
