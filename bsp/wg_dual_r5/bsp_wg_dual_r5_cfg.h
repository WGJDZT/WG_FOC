/*
 * bsp_wg_dual_r5_cfg.h - WG Dual FOC R5 (AT32F435RGT7 双轴驱动板) 板级配置与底层接口
 *
 * 硬件平台（严格对应 hardware/WG-Dual-R5 工程包与 U1_Pinout.csv）：
 *  - MCU      : AT32F435RGT7 (LQFP64, Cortex-M4F + FPU, 1024 KB Flash, 384 KB SRAM)
 *  - 外部晶振 : 16 MHz HEXT (PH0/PH1)，支持 144 MHz 调试档与 288 MHz 双轴满载档
 *  - 功率级   : 双路 DRV8323H（硬件配置版，无 DRV SPI，3x PWM 模式，外置单边沿 ARM 锁存触发器）
 *               轴 A (0) -> TMR4: PB6=CH1(W), PB7=CH2(V), PB8=CH3(U), MUX2; PC4=A_EN, PC14=A_FLT
 *               轴 B (1) -> TMR1: PA8=CH1(W), PA9=CH2(V), PA10=CH3(U), MUX1; PC8=B_EN, PC7=B_FLT
 *               共享锁存 -> PC9=ARM（单上升沿触发；关断必须先清 EN 再清 ARM 并拉低全部 6 路 INHx）
 *  - 电流采样 : ADC1/ADC2/ADC3 三路抢占同步采样 (MSSEL=10101, 12-bit, 47.5 cycles)
 *               Rank 1 (轴 A): PA2(ADC1_IN2)=A_SU, PA1(ADC2_IN1)=A_SV, PA0(ADC3_IN0)=A_SW
 *               Rank 2 (轴 B): PA5(ADC1_IN5)=B_SU, PA4(ADC2_IN4)=B_SV, PA3(ADC3_IN3)=B_SW
 *               标称灵敏度 50 mV/A (G=10, R=5 mOhm)，非反相（输出流出桥臂为正，SO 随正电流升高）
 *  - 电压/温度: ADC1 普通通道轮询 (640.5 cycles)
 *               PC2(ADC1_IN12)=VDC (147k/10k, 分压比 15.7)
 *               PC3(ADC1_IN13)=A_NTC (板载 34 点 LUT), PA6(ADC1_IN6)=B_NTC (板载 34 点 LUT)
 *               PC0(ADC1_IN10)=A_MNTC (电机绕组 NTC), PC1(ADC1_IN11)=B_MNTC (电机绕组 NTC)
 *  - 有感接口 : J7 (轴 A) 与 J8 (轴 B)，3.3V 逻辑，支持三种有感反馈：
 *               1) SPI 磁编  : 轴 A=SPI1(PB9=CS,PB3=SCK,PB4=MISO,PB5=MOSI)
 *                              轴 B=SPI3(PH2=CS,PC10=SCK,PC11=MISO,PC12=MOSI)
 *                              内置 AS5047P / MT6816 / MT6825 / MA730 / TLE5014 与自定义解码器
 *               2) ABZ 正交  : 轴 A=TMR3(PB4=A,PB5=B,PB9=Z), 轴 B=TMR5(PH2=A,PC10=B,PC11=Z)
 *                              采用防 AT32F435 ES0003 溢出错向的有符号模差展开解算
 *               3) 120° 开关霍尔: 轴 A=(PB4=H1,PB5=H2,PB9=H3), 轴 B=(PH2=H1,PC10=H2,PC11=H3)
 *  - 通信接口 : J5 USB-C (CH343P -> USART6: PA11=TX, PA12=RX)
 *               J1/J10 RS-485 (默认 CDCTL01A U6 @ SPI2: PB10/14/15, PB11=CS, PC5=IRQ, 16MHz Y2;
 *                              兼容去 U6 焊 R80-R82 的 USART3 备选通路)
 *               J11/J12 CAN2 (TJA1051T/3: PB12=RX, PB13=TX，遵循 ES0003 禁自动重传与断线锁死)
 *  - 诊断指示 : PA15=SCOPE_OUT (J4.4 示波器时序探针), PB1=LED_G, PB2=LED_R
 *  - 掉电存储 : AT32F435 1 MB 内部 Flash 末尾 4 x 4 KB 双轴独立 A/B 乒乓区
 */

#ifndef WG_FOC_BSP_WG_DUAL_R5_CFG_H
#define WG_FOC_BSP_WG_DUAL_R5_CFG_H

#include "app/dual_motor.h"
#include "core/types.h"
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

/* ==================== 1. 板卡版本与时钟/PWM 标称常量 ==================== */
#define BSP_WG_R5_HW_REV (0x0500U)	 /* WG-CDNP 硬件版本号：R5.0 */
#define BSP_WG_R5_AXIS_COUNT (2U)	 /* 双轴驱动板 */
#define BSP_WG_R5_AXIS_A (0U)		 /* 轴 A (TMR4 / J7 / SPI1 / TMR3) */
#define BSP_WG_R5_AXIS_B (1U)		 /* 轴 B (TMR1 / J8 / SPI3 / TMR5) */
#define BSP_WG_R5_AXIS_MASK_A (1U << 0U) /* 轴 A 位掩码 */
#define BSP_WG_R5_AXIS_MASK_B (1U << 1U) /* 轴 B 位掩码 */
#define BSP_WG_R5_AXIS_MASK_BOTH (BSP_WG_R5_AXIS_MASK_A | BSP_WG_R5_AXIS_MASK_B)

#define BSP_WG_R5_HEXT_HZ (16000000UL) /* 外部晶振 HEXT = 16 MHz */
#ifndef BSP_WG_R5_SYSCLK_MHZ
#define BSP_WG_R5_SYSCLK_MHZ (288UL) /* 默认 288 MHz（调试带载初期可设为 144 MHz） */
#endif
#define BSP_WG_R5_SYSCLK_HZ (BSP_WG_R5_SYSCLK_MHZ * 1000000UL)
#define BSP_WG_R5_PWM_FREQ_HZ (20000.0f)   /* 20 kHz 中心对齐载波 */
#define BSP_WG_R5_MEDIUM_LOOP_HZ (1000.0f) /* 1 kHz 外环速度/位置/监测调度 */
#define BSP_WG_R5_PWM_ARR ((uint16_t)(BSP_WG_R5_SYSCLK_HZ / (2UL * 20000UL))) /* 7200@288M */

/* 采样与物理量标称常量 */
#define BSP_WG_R5_VREF_NOM_V (3.3f)	   /* 标称基准电压 3.3 V */
#define BSP_WG_R5_ADC_FULL_SCALE (4096.0f) /* 12 位 ADC 满量程 */
#define BSP_WG_R5_SHUNT_OHM (0.005f)	   /* 下桥 5 mOhm 采样电阻 */
#define BSP_WG_R5_CSA_GAIN (10.0f)	   /* DRV8323H 固定 10 V/V 增益 */
#define BSP_WG_R5_NOM_MV_PER_AMP (50.0f)   /* 标称 50 mV/A */
#define BSP_WG_R5_BUS_RATIO_NOM (15.7f)	   /* 母线分压 (147k + 10k) / 10k = 15.7 */
#define BSP_WG_R5_DUTY_MIN (0.10f)	   /* 最小占空比，保证 >= 5 us 下桥导通窗口 */
#define BSP_WG_R5_DUTY_MAX (0.90f)	   /* 最大占空比，防止三电阻窗口失效 */
#define BSP_WG_R5_VBUS_MIN_V (10.5f)	   /* 欠压保护阈值 (V) */
#define BSP_WG_R5_VBUS_MAX_V (25.5f)	   /* 过压保护阈值 (V) */
#define BSP_WG_R5_VBUS_REGEN_V (24.5f)	   /* 再生泄放限流起始电压 (V) */
#define BSP_WG_R5_BOARD_TEMP_MAX_C (75.0f) /* 功率板 NTC 过温跳闸阈值 (°C) */
#define BSP_WG_R5_MOTOR_TEMP_MAX_C (80.0f) /* 电机绕组 NTC 过温跳闸阈值 (°C) */
#define BSP_WG_R5_PEAK_GUARD_BRINGUP_A (2.5f) /* 首次上电调试默认低能量峰值守护 (A) */
#define BSP_WG_R5_PEAK_GUARD_MAX_A (20.0f) /* 软件允许配置的最高峰值守护上限 (A) */
#define BSP_WG_R5_MIN_ZERO_FRAMES (1024U)  /* 静态零偏校准最低样本数 */
#define BSP_WG_R5_ZERO_MEAN_MIN (1800.0f)  /* 静态零偏允许下限 (ADC 码) */
#define BSP_WG_R5_ZERO_MEAN_MAX (2296.0f)  /* 静态零偏允许上限 (ADC 码) */
#define BSP_WG_R5_ZERO_SIGMA_MAX (4.0f)	   /* 静态零偏噪声标准差上限 (ADC 码) */
#define BSP_WG_R5_ZERO_PP_MAX (32U)	   /* 静态零偏峰峰值上限 (ADC 码) */
#define BSP_WG_R5_ADC_CODE_MIN (320U)	   /* 电流采样防断线/饱和下限 */
#define BSP_WG_R5_ADC_CODE_MAX (3776U)	   /* 电流采样防断线/饱和上限 */
#define BSP_WG_R5_DEFAULT_MOTOR_TEMP_C (25.0f) /* 未接电机 NTC 时的安全回退常温 (°C) */
#define BSP_WG_R5_SPI_POLL_TIMEOUT (4000U)     /* ISR 安全 SPI 轮询超时计数 */

/* ==================== 2. AT32F435RGT7 完整引脚映射常量 ==================== */
/* PORT 索引：0=GPIOA, 1=GPIOB, 2=GPIOC, 7=GPIOH */
#define BSP_WG_R5_PORT_A (0U)
#define BSP_WG_R5_PORT_B (1U)
#define BSP_WG_R5_PORT_C (2U)
#define BSP_WG_R5_PORT_H (7U)

/* 功率使能、硬件故障与共享锁存 ARM */
#define BSP_WG_R5_A_EN_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_A_EN_PIN (4U)
#define BSP_WG_R5_B_EN_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_B_EN_PIN (8U)
#define BSP_WG_R5_ARM_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_ARM_PIN (9U)
#define BSP_WG_R5_A_FLT_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_A_FLT_PIN (14U)
#define BSP_WG_R5_B_FLT_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_B_FLT_PIN (7U)

/* PWM 引脚（两路定时器 CH1/CH2/CH3 均按 W, V, U 顺序布线） */
#define BSP_WG_R5_A_PW_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_PW_PIN (6U) /* TMR4_CH1 MUX2 */
#define BSP_WG_R5_A_PV_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_PV_PIN (7U) /* TMR4_CH2 MUX2 */
#define BSP_WG_R5_A_PU_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_PU_PIN (8U) /* TMR4_CH3 MUX2 */
#define BSP_WG_R5_A_PWM_MUX (2U)

#define BSP_WG_R5_B_PW_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_B_PW_PIN (8U) /* TMR1_CH1 MUX1 */
#define BSP_WG_R5_B_PV_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_B_PV_PIN (9U) /* TMR1_CH2 MUX1 */
#define BSP_WG_R5_B_PU_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_B_PU_PIN (10U) /* TMR1_CH3 MUX1 */
#define BSP_WG_R5_B_PWM_MUX (1U)

/* 三电阻同步电流采样通道与母线/NTC 模拟通道 */
#define BSP_WG_R5_A_SU_CH (2U)	  /* PA2  ADC1_IN2 */
#define BSP_WG_R5_A_SV_CH (1U)	  /* PA1  ADC2_IN1 */
#define BSP_WG_R5_A_SW_CH (0U)	  /* PA0  ADC3_IN0 */
#define BSP_WG_R5_B_SU_CH (5U)	  /* PA5  ADC1_IN5 */
#define BSP_WG_R5_B_SV_CH (4U)	  /* PA4  ADC2_IN4 */
#define BSP_WG_R5_B_SW_CH (3U)	  /* PA3  ADC3_IN3 */
#define BSP_WG_R5_A_MNTC_CH (10U) /* PC0  ADC1_IN10 */
#define BSP_WG_R5_B_MNTC_CH (11U) /* PC1  ADC1_IN11 */
#define BSP_WG_R5_VDC_CH (12U)	  /* PC2  ADC1_IN12 */
#define BSP_WG_R5_A_NTC_CH (13U)  /* PC3  ADC1_IN13 */
#define BSP_WG_R5_B_NTC_CH (6U)	  /* PA6  ADC1_IN6 */

/* J7 轴 A 与 J8 轴 B 有感反馈引脚 */
#define BSP_WG_R5_A_CS_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_CS_PIN (9U) /* SPI1_CS / TMR3_Z(EXINT9) / Hall_H3 */
#define BSP_WG_R5_A_SCK_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_SCK_PIN (3U) /* SPI1_SCK MUX5 */
#define BSP_WG_R5_A_MISO_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_MISO_PIN (4U) /* SPI1_MISO MUX5 / TMR3_CH1(A) MUX2 / Hall_H1 */
#define BSP_WG_R5_A_MOSI_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_A_MOSI_PIN (5U) /* SPI1_MOSI MUX5 / TMR3_CH2(B) MUX2 / Hall_H2 */
#define BSP_WG_R5_A_SPI_MUX (5U)
#define BSP_WG_R5_A_ABZ_MUX (2U)

#define BSP_WG_R5_B_CS_PORT BSP_WG_R5_PORT_H
#define BSP_WG_R5_B_CS_PIN (2U) /* SPI3_CS / TMR5_CH1(A) MUX2 / Hall_H1 */
#define BSP_WG_R5_B_SCK_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_B_SCK_PIN (10U) /* SPI3_SCK MUX6 / TMR5_CH2(B) MUX2 / Hall_H2 */
#define BSP_WG_R5_B_MISO_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_B_MISO_PIN (11U) /* SPI3_MISO MUX6 / TMR5_Z(EXINT11) / Hall_H3 */
#define BSP_WG_R5_B_MOSI_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_B_MOSI_PIN (12U) /* SPI3_MOSI MUX6 */
#define BSP_WG_R5_B_SPI_MUX (6U)
#define BSP_WG_R5_B_ABZ_MUX (2U)

/* 通信、CAN2、示波探针与状态灯引脚 */
#define BSP_WG_R5_CD_SCK_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CD_SCK_PIN (10U) /* SPI2_SCK MUX5 / USART3_TX MUX7 */
#define BSP_WG_R5_CD_CS_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CD_CS_PIN (11U) /* CDCTL01A CS / USART3_RX MUX7 */
#define BSP_WG_R5_CD_MISO_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CD_MISO_PIN (14U) /* SPI2_MISO MUX5 */
#define BSP_WG_R5_CD_MOSI_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CD_MOSI_PIN (15U) /* SPI2_MOSI MUX5 / RS485 DE */
#define BSP_WG_R5_CD_IRQ_PORT BSP_WG_R5_PORT_C
#define BSP_WG_R5_CD_IRQ_PIN (5U) /* CDCTL01A INT (低电平有效) */
#define BSP_WG_R5_CD_SPI_MUX (5U)
#define BSP_WG_R5_RS485_UART_MUX (7U)

#define BSP_WG_R5_USB_TX_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_USB_TX_PIN (11U) /* USART6_TX MUX8 (CH343P) */
#define BSP_WG_R5_USB_RX_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_USB_RX_PIN (12U) /* USART6_RX MUX8 (CH343P) */
#define BSP_WG_R5_USB_UART_MUX (8U)

#define BSP_WG_R5_CAN_RX_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CAN_RX_PIN (12U) /* CAN2_RX MUX9 */
#define BSP_WG_R5_CAN_TX_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_CAN_TX_PIN (13U) /* CAN2_TX MUX9 */
#define BSP_WG_R5_CAN_MUX (9U)

#define BSP_WG_R5_SCOPE_OUT_PORT BSP_WG_R5_PORT_A
#define BSP_WG_R5_SCOPE_OUT_PIN (15U) /* J4.4 时序测量引脚 */
#define BSP_WG_R5_LED_G_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_LED_G_PIN (1U) /* 绿灯 */
#define BSP_WG_R5_LED_R_PORT BSP_WG_R5_PORT_B
#define BSP_WG_R5_LED_R_PIN (2U) /* 红灯 */

/* 有效相电流通道位图（与硬件 2/3 相重构对应） */
#define BSP_WG_R5_U_OK (1U << 0U)
#define BSP_WG_R5_V_OK (1U << 1U)
#define BSP_WG_R5_W_OK (1U << 2U)
#define BSP_WG_R5_UVW_OK (BSP_WG_R5_U_OK | BSP_WG_R5_V_OK | BSP_WG_R5_W_OK)

/* ==================== 3. 板级安全状态码与有感反馈类型 ==================== */
typedef enum {
	BSP_WG_R5_OK = 0,
	BSP_WG_R5_ERR_BAD_BIND,
	BSP_WG_R5_ERR_BAD_ADC,
	BSP_WG_R5_ERR_LOST_SAMPLE,
	BSP_WG_R5_ERR_BAD_BUS,
	BSP_WG_R5_ERR_BAD_NTC,
	BSP_WG_R5_ERR_BAD_OFFSET,
	BSP_WG_R5_ERR_NOT_READY,
	BSP_WG_R5_ERR_BAD_PWM,
	BSP_WG_R5_ERR_OVERCURRENT,
	BSP_WG_R5_ERR_TRIPPED,
	BSP_WG_R5_ERR_BRAKE_UNSUPPORTED,
	BSP_WG_R5_ERR_CAN_LOCKED
} bsp_wg_r5_err_t;

/* 有感反馈物理工作模式（J7 轴 A / J8 轴 B 独立可选） */
typedef enum {
	BSP_WG_R5_FB_SPI_ENCODER = 0, /* SPI 磁编码器（默认优先推荐） */
	BSP_WG_R5_FB_ABZ = 1,	      /* 增量 ABZ 正交编码器（TMR3/TMR5） */
	BSP_WG_R5_FB_DIGITAL_HALL = 2 /* 120° 三路开关霍尔（H1/H2/H3） */
} bsp_wg_r5_fb_mode_t;

/* 内置支持的常见 SPI 磁编码器型号 */
typedef enum {
	BSP_WG_R5_ENC_AS5047P = 0, /* 14 位 (16384 CPR), Mode 1, 偶校验 + EF 校验 */
	BSP_WG_R5_ENC_MT6816 = 1,  /* 14 位 (16384 CPR), Mode 3, NO_MAG + 偶校验 */
	BSP_WG_R5_ENC_MT6825 = 2,  /* 18 位 (262144 CPR), Mode 3, NO_MAG + OV_SPD + 双校验 */
	BSP_WG_R5_ENC_MA730 = 3,   /* 14 位 (16384 CPR), Mode 0/3 */
	BSP_WG_R5_ENC_TLE5014 = 4, /* 15 位 (32768 CPR), Mode 1, SAE J1850 CRC-8 安全字校验 */
	BSP_WG_R5_ENC_CUSTOM = 5   /* 用户自定义原始计数读取钩子 */
} bsp_wg_r5_spi_enc_type_t;

/* ==================== 4. 硬件端口回调、采样帧与标定结构 ==================== */

/*
 * 底层同步无阻塞功率端口回调（可在 20 kHz 快环 ISR 内安全调用）：
 *  - inhibit(ctx, axis): 必须先拉低对应轴 EN (PC4/PC8)，执行 __DSB()，再拉低 ARM (PC9)
 *                        并强制拉低该轴全部 3 路 INHx 引脚（严格遵循 DRV8323 8.4.1.1）。
 *  - stage(ctx, axis, c1, c2, c3): 按硬件 CCR1(W)/CCR2(V)/CCR3(U) 顺序写入预装载寄存器。
 *  - ready(ctx, axis): 检查硬件 EN、nFAULT(PC14/PC7)、联锁与监视数据有效性。
 *  - arm(ctx, axis_mask): 按轴掩码（1=A, 2=B, 3=A+B）在确认两轴 EN/联锁及 50% 零矢量预装后，
 *                         在共享 PC9 ARM 线上输出且仅输出一个上升沿脉冲。
 */
typedef struct {
	void (*inhibit)(void *ctx, uint8_t axis);
	bool (*stage)(void *ctx, uint8_t axis, uint16_t c1, uint16_t c2, uint16_t c3);
	bool (*ready)(void *ctx, uint8_t axis);
	bool (*arm)(void *ctx, uint8_t axis_mask);
	void *ctx;
} bsp_wg_r5_port_t;

/* 三相抢占同步电流采样单帧（每轴独立单调递增 index） */
typedef struct {
	uint32_t index;	  /* 转换序号（每拍严格 +1，防丢帧与旧帧复用） */
	uint16_t u, v, w; /* U/V/W 12 位原始码（A 轴 Rank1，B 轴 Rank2） */
	uint8_t valid;	  /* 有效相掩码：仅允许 3 (V+W), 5 (U+W), 6 (U+V), 7 (U+V+W) */
} bsp_wg_r5_frame_t;

/* 静态零偏统计累加器（最大支持 65535 帧，确保 uint64 方差计算零溢出） */
typedef struct {
	uint64_t sumsq[3];
	uint32_t sum[3];
	uint16_t lo[3];
	uint16_t hi[3];
	uint16_t count;
} bsp_wg_r5_zero_t;

/* 单板实测 DC 标定斜率（可选，仅在初始化后、首次采样前写入一次） */
typedef struct {
	float mv_per_amp[2][3]; /* [axis][U,V,W]，合法范围 [45.0, 55.0] mV/A */
	float bus_ratio;	/* V(J6) / V(PC2)，合法范围 [15.2, 16.2] V/V */
} bsp_wg_r5_slopes_t;

/* 单轴有感传感器配置 */
typedef struct {
	bsp_wg_r5_fb_mode_t mode;	   /* SPI 磁编 / ABZ 正交 / 120° 开关霍尔 */
	bsp_wg_r5_spi_enc_type_t spi_type; /* SPI 磁编芯片型号（mode==SPI_ENCODER 时生效） */
	uint32_t cpr; /* 机械单圈分辨率（SPI 模式填 0 按芯片型号自动推导；ABZ 必填如 4000/4096） */
	/* 可选自定义 SPI 字节收发钩子（未设置且启用 AT32F435 HAL 时自动走 SPI1/SPI3 硬件寄存器） */
	bool (*spi_xfer)(void *ctx, uint8_t axis, const uint8_t *tx, uint8_t *rx, size_t len);
	/* 可选自定义原始计数读取钩子（spi_type == BSP_WG_R5_ENC_CUSTOM 时调用） */
	foc_err_t (*custom_read)(void *ctx, uint8_t axis, uint32_t *raw_out, bool *valid_out);
	void *hook_ctx;
} bsp_wg_r5_sensor_cfg_t;

/* 单轴有感运行时上下文（支持 SPI 磁编、ES0003 安全 ABZ 展开与 120° 开关霍尔） */
typedef struct {
	bsp_wg_r5_sensor_cfg_t cfg;
	uint8_t axis_id;
	uint32_t effective_cpr;
	uint32_t last_raw;  /* 最近一次有效原始计数值 */
	uint32_t err_count; /* SPI 奇偶校验/CRC/NO_MAG/断线累计错误次数 */
	uint16_t abz_prev_cnt; /* ABZ 16 位硬件计数器上次读数（用于 ES0003 防错向模差展开） */
	int32_t abz_pos_mod;  /* ABZ 单圈展开位置 [0, cpr - 1] */
	bool abz_inited;      /* ABZ 展开首拍初始化标志 */
	bool z_index_latched; /* ABZ Z 相零脉冲锁存标志 */
	uint8_t hall_state;   /* 最近一次 3 位开关霍尔电平 (bit0=H1, bit1=H2, bit2=H3) */
	uint32_t hall_last_us;	 /* 上次霍尔边沿微秒时间戳 */
	uint32_t hall_period_us; /* 最近一次霍尔换相周期 (us) */
	bool sim_override_active; /* PC 仿真模式下是否由外部仿真器直接注入原始计数/霍尔态 */
	uint32_t sim_raw_count;	     /* PC 仿真注入的编码器原始计数 */
	bool sim_raw_valid;	     /* PC 仿真注入的有效标志 */
	uint8_t sim_hall_state;	     /* PC 仿真注入的 3 位霍尔电平 */
	uint32_t sim_hall_period_us; /* PC 仿真注入的霍尔换相间隔 (us) */
} bsp_wg_r5_sensor_t;

struct bsp_wg_r5_board;

/* 单轴功率与采样运行时上下文 */
typedef struct {
	struct bsp_wg_r5_board *board;
	uint8_t id;
	bsp_wg_r5_frame_t last;
	bsp_wg_r5_zero_t zero;
	float offset[3];	/* 本次上电实测生效的三相零偏 (ADC 码) */
	float stored_offset[3]; /* 从 Flash 恢复的参考零偏（不跳过本次上电实测） */
	float temperature;	/* 板载功率区 NTC 温度 (°C) */
	float winding;		/* 电机绕组 NTC 温度 (°C) */
	float amp_per_count[3]; /* 三相电流换算系数 (A / count) */
	bool calibrated;	/* 本次上电是否已完成 1024 帧噪声筛查零偏校准 */
	bool fresh;		/* 是否有尚未被消费的新采样帧 */
	bool seen;		/* 是否已收到过至少一帧有效采样 */
	bool granted;		/* 是否已获单次 ARM 使能授权 */
	bool running;		/* 功率级是否处于已武装运行态 */
	bool ntc_ok;		/* 温度监视数据是否合法且未超温 */
	bsp_wg_r5_sensor_t sensor; /* 本轴有感反馈状态 */
} bsp_wg_r5_axis_t;

/* WG Dual FOC R5 整板运行时上下文 */
typedef struct bsp_wg_r5_board {
	bsp_wg_r5_axis_t axis[BSP_WG_R5_AXIS_COUNT];
	bsp_wg_r5_port_t io;
	uint16_t arr;
	float pwm_hz;
	float vref;
	float bus;
	float peak_guard;      /* 瞬时相电流硬守护阈值 (A)，默认 2.5 A 调试档 */
	float bus_ratio;       /* 实际母线分压比，默认 15.7 */
	bsp_wg_r5_err_t error; /* 锁存板级故障码（须物理停机后重新初始化清除） */
	bool bus_ok;	       /* 母线电压监视是否合法 */
	bool slopes_set;       /* 是否已锁定自定义 6 通道实测斜率 */
	bool require_motor_ntc; /* true=强制校验电机绕组 NTC；false=允许无 NTC 裸电机辨识 */
	bool rezero_on_disable; /* true=每次关管均清零 calibrated（最严调试模式）；false=仅故障清 */
	bool can_locked;	    /* CAN2 是否因 ES0003 总线异常被永久锁死 */
	uint8_t requested;	    /* 当前待执行单次 ARM 授权的轴掩码 */
	uint8_t pending;	    /* 已到达 enable(true) 集合点的轴掩码 */
	uint16_t grant_ticks;	    /* 等待双轴同时 enable(true) 的拍数超时保护 */
	uint16_t supervision_ticks; /* 慢环监视数据新鲜度超时保护拍数 */
	volatile uint8_t
	    nfault_latched_mask; /* nFAULT 下降沿故障锁存掩码 (bit0=PC14轴A, bit1=PC7轴B) */
	volatile uint8_t
	    nfault_irq_enabled_mask; /* 允许响应 nFAULT 外部中断的轴掩码（防启停误触发） */
} bsp_wg_r5_board_t;

/* ==================== 5. 整板安全联锁与 HAL 绑定接口 ==================== */

/* 初始化 R5 整板上下文（首先强制拉低双轴 EN -> ARM -> 6 路 PWM） */
bool bsp_wg_r5_init(bsp_wg_r5_board_t *b, const bsp_wg_r5_port_t *port, uint16_t arr, float pwm_hz,
		    float measured_vref);

/* 可选配置：是否允许未接电机 NTC 的裸电机辨识（功率板 NTC 仍强制保护）、关管是否强制重零偏 */
void bsp_wg_r5_set_policy(bsp_wg_r5_board_t *b, bool require_motor_ntc, bool rezero_on_disable);

/* 可选配置：提高或收紧板级峰值电流软件守护阈值（范围 [0.1, 20.0] A） */
bool bsp_wg_r5_set_peak_guard(bsp_wg_r5_board_t *b, float peak_guard_a);

/* 仅允许在初始化后、首次采样前设置一次单板实测 6 通道电流斜率与母线分压比 */
bool bsp_wg_r5_set_slopes(bsp_wg_r5_board_t *b, const bsp_wg_r5_slopes_t *measured);

/* 为单轴配置有感反馈模式（SPI 磁编 / ABZ 正交 / 120° 开关霍尔） */
foc_err_t bsp_wg_r5_config_sensor(bsp_wg_r5_board_t *b, uint8_t axis,
				  const bsp_wg_r5_sensor_cfg_t *cfg);

/* 获取指定轴的 PWM / ADC / 有感编码器 / 时间 HAL 句柄（可直接填入 foc_app_hw_t） */
foc_hal_pwm_t bsp_wg_r5_pwm_hal(bsp_wg_r5_board_t *b, uint8_t axis);
foc_hal_adc_t bsp_wg_r5_adc_hal(bsp_wg_r5_board_t *b, uint8_t axis);
foc_hal_encoder_t bsp_wg_r5_encoder_hal(bsp_wg_r5_board_t *b, uint8_t axis);
foc_hal_time_t bsp_wg_r5_time_hal(void);

/* 将 R5 的安全 SVPWM（7 段、0.10..0.90 占空比）与保护阈值写入控制器配置结构体 */
bool bsp_wg_r5_apply_ctrl_safety_cfg(bsp_wg_r5_board_t *b, uint8_t axis, foc_controller_cfg_t *cfg);

/* 立即锁存故障并按 EN -> ARM -> PWM 顺序关断双轴功率级 */
void bsp_wg_r5_trip(bsp_wg_r5_board_t *b, bsp_wg_r5_err_t reason);

/* 清除非永久性板级故障与 nFAULT 锁存（须双轴停机且物理就绪，清除后仍须重新 1024 帧零偏） */
bool bsp_wg_r5_clear_fault(bsp_wg_r5_board_t *b);

/* 慢环/中环监视喂数：母线电压、双路板载 NTC 与双路电机 NTC 原始 12 位码 */
bool bsp_wg_r5_housekeeping(bsp_wg_r5_board_t *b, uint16_t bus_raw, uint16_t ntc_a_raw,
			    uint16_t ntc_b_raw, uint16_t motor_a_raw, uint16_t motor_b_raw);

/* 推送单轴一帧抢占同步电流采样（检查序号连续、有效通道掩码与防饱和边界） */
bool bsp_wg_r5_push_frame(bsp_wg_r5_board_t *b, uint8_t axis, const bsp_wg_r5_frame_t *frame);

/* 查询某轴某相静态零偏统计量（均值、总体标准差与峰峰值，单位：ADC 码） */
bool bsp_wg_r5_zero_stats(const bsp_wg_r5_axis_t *a, uint8_t phase, float *mean, float *sigma,
			  uint16_t *pp);

/* 申请单次 ARM 使能授权（mask: 1=轴A, 2=轴B, 3=双轴同步；要求两轴当前均处于停机态） */
bool bsp_wg_r5_grant_once(bsp_wg_r5_board_t *b, uint8_t axis_mask);

/* 仅查询单轴当前是否满足物理就绪与零偏/监视门禁条件 */
bool bsp_wg_r5_axis_is_ready(const bsp_wg_r5_board_t *b, uint8_t axis);

/* 按 R5 双定时器 W/V/U 顺序将三相占空比 [0.10, 0.90] 换算为硬件比较计数 cc[0..2] */
bool bsp_wg_r5_pwm_counts(const foc_pwm_duty_t *duty, uint16_t arr, uint16_t cc[3]);

/* 板载 HNTC0603-103F3950FB 34 点分段线性查表（-40..+125 °C，单位：°C） */
bool bsp_wg_r5_board_ntc_c(uint16_t raw_code, float *deg_c);

/* 电机绕组 10k B3950 NTC 分压换算（-40..+150 °C，单位：°C） */
bool bsp_wg_r5_motor_ntc_c(uint16_t raw_code, float *deg_c);

/* ==================== 6. 有感编解码器纯函数与中断辅助接口 ==================== */

/* 内置五款主流 SPI 磁编码器原生帧解析与校验函数（供硬件驱动及 PC 单元测试直接调用） */
bool bsp_wg_r5_decode_as5047p(uint16_t word, uint32_t *raw_14b);
bool bsp_wg_r5_decode_mt6816(uint8_t reg03, uint8_t reg04, uint32_t *raw_14b);
bool bsp_wg_r5_decode_mt6825(uint8_t reg03, uint8_t reg04, uint8_t reg05, uint32_t *raw_18b);
bool bsp_wg_r5_decode_ma730(uint16_t word, uint32_t *raw_14b);
uint8_t bsp_wg_r5_tle5014_crc8(const uint8_t *data, size_t len);
bool bsp_wg_r5_decode_tle5014(uint16_t cmd_word, uint16_t angle_word, uint16_t safety_word,
			      uint32_t *raw_15b);

/* ES0003 防错向 16 位 ABZ 硬件计数模差展开更新（支持正反转跨 0xFFFF/0x0000 零抖动） */
uint32_t bsp_wg_r5_abz_update(bsp_wg_r5_sensor_t *s, uint16_t hw_cnt16);

/* ABZ Z 相零脉冲外部中断回调（EXINT9=轴 A PB9, EXINT11=轴 B PC11） */
void bsp_wg_r5_abz_on_z_index(bsp_wg_r5_board_t *b, uint8_t axis, uint16_t hw_cnt16);

/* 开关霍尔电平更新与换相边沿微秒周期捕获（适用于 EXINT 边沿中断或快环轮询） */
void bsp_wg_r5_hall_update_raw(bsp_wg_r5_board_t *b, uint8_t axis, uint8_t h1, uint8_t h2,
			       uint8_t h3, uint32_t now_us);

/* ==================== 7. AT32F435 原生硬件端口、指示灯、探针与仿真接口 ==================== */

/* 获取基于 AT32F435RGT7 寄存器的原生功率端口句柄（PC 模式下退化为内置安全仿真端口） */
bsp_wg_r5_port_t bsp_wg_r5_default_port(void);

/* 在 AT32F435 上执行板级硬件初始化：时钟(144/288MHz)、安全停机 GPIO、TMR1/4、ADC123 与 DWT */
bool bsp_wg_r5_hw_platform_init(void);

/* 读取 ADC1/2/3 三路抢占同步采样双轴原始帧（在 ADC1_2_3_IRQHandler 中调用） */
bool bsp_wg_r5_hw_read_preempt_frames(bsp_wg_r5_frame_t *frame_a, bsp_wg_r5_frame_t *frame_b);

/* 轮询 ADC1 普通通道采集母线电压与四路 NTC 原始 12 位码（建议 100 Hz 慢环调用） */
bool bsp_wg_r5_hw_read_housekeeping_raw(uint16_t *bus_raw, uint16_t *ntc_a_raw, uint16_t *ntc_b_raw,
					uint16_t *motor_a_raw, uint16_t *motor_b_raw);

/* 板载指示灯 (PB1=LED_G, PB2=LED_R) 与 J4.4 时序探针 (PA15=SCOPE_OUT) 控制 */
void bsp_wg_r5_set_leds(bool green_on, bool red_on);
void bsp_wg_r5_scope_out(bool high);

/* DRV8323H nFAULT 下降沿外部中断回调（EXINT14=PC14 轴 A, EXINT7=PC7 轴 B）：锁存并立即双轴关断 */
void bsp_wg_r5_on_nfault_irq(bsp_wg_r5_board_t *b, uint8_t axis);

/* CAN2 ES0003 故障锁死处理（挂接 CAN2_SE_IRQHandler：立即拉低双轴 EN 并永久关闭 CAN2） */
void bsp_wg_r5_on_can2_error_irq(bsp_wg_r5_board_t *b);

#ifndef WG_FOC_USE_AT32F435_HAL
/* PC 端仿真/单元测试辅助接口：模拟硬件就绪状态、记录 ARM 脉冲/关断次数、注入传感器真值 */
typedef struct {
	bool hw_ready[2];
	bool en_state[2];
	bool nfault_irq_enabled[2];
	bool arm_pin_high;
	uint16_t staged_cc[2][3];
	uint32_t inhibit_calls[2];
	uint32_t arm_pulse_count;
	uint8_t last_arm_mask;
	uint32_t sim_time_us;
	bool led_green;
	bool led_red;
	bool scope_high;
} bsp_wg_r5_sim_hw_t;

bsp_wg_r5_sim_hw_t *bsp_wg_r5_sim_hw_state(void);
void bsp_wg_r5_sim_hw_reset(void);
void bsp_wg_r5_sim_advance_us(uint32_t delta_us);
void bsp_wg_r5_sim_set_sensor_raw(bsp_wg_r5_board_t *b, uint8_t axis, uint32_t raw_count,
				  bool valid);
void bsp_wg_r5_sim_set_hall(bsp_wg_r5_board_t *b, uint8_t axis, uint8_t hall_state,
			    uint32_t period_us);
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_WG_DUAL_R5_CFG_H */
