/*
 * bsp_cdfoc_v4_foc.c - CDFOC v4.3.1 (STM32G431CBUx + DRV8323RS) 与 TLE5014 磁编板级适配实现
 *
 * 关键硬件特性：
 *  1. DRV8323RS 运行于 3x PWM 模式（SPI3 寄存器 0x02 PWM_MODE=01b），MCU 仅输出
 *     PA10(TIM1_CH3->A)、PA9(TIM1_CH2->B)、PA8(TIM1_CH1->C) 三路主通道；
 *  2. 注意相序与 TIM1 通道为反序映射：A=CH3, B=CH2, C=CH1，写入 CCR 时严格对应；
 *  3. 三相 20 mOhm 下桥电阻经 DRV8323RS 内置双向 CSA 接入 PA0/PA1/PA2，支持 SVPWM 扇区重构；
 *  4. 母线电压 PC4 (75K/4.7K 分压) 与电机 NTC 温度 PA3 (10K 上拉) 均接入 HAL ADC；
 *  5. TLE5014SP16-E0001 15 位磁编码器经 SPI1 三线 SSC (470R 隔离) 读取，带 CRC-8 安全字校验。
 *
 * 使用方式：
 *  - PC 编译校验 / 单元测试：直接编入工程即可（不定义 WG_FOC_USE_STM32G4_HAL）；
 *  - 上板运行：在 STM32CubeMX 工程中定义 WG_FOC_USE_STM32G4_HAL，并确保 htim1/hadc1/
 *    hadc2/hspi1/hspi3 与引脚宏（DRV_CS/DRV_EN/DRV_FAULT/SEN_CS/LED_G/LED_R）已生成。
 */

#include "bsp_cdfoc_v4_cfg.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifdef WG_FOC_USE_STM32G4_HAL
#include "main.h"
extern TIM_HandleTypeDef htim1;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern SPI_HandleTypeDef hspi1;	  /* TLE5014 磁编码器 (Mode 1, 16-bit) */
extern SPI_HandleTypeDef hspi3;	  /* DRV8323RS 栅极驱动 (Mode 1, 16-bit) */
extern UART_HandleTypeDef huart3; /* PB10 DBG_TX 专用高速 VOFA+ 波形与日志口 */
#endif

/* 三相 ADC 零电流静态偏移（默认 12 位中点 2048，由 calib_offset 自动校准更新） */
static float s_adc_off[3] = {2048.0f, 2048.0f, 2048.0f};

/* DRV8323RS 0x06 CSA 内部短接校准模式激活标志（防止遗忘关闭导致带载瞎跑） */
static bool s_drv_csa_cal_active = false;

/* TLE5014 SPI1 DMA 提前采样零等待缓存状态 */
static bool s_tle_dma_mode = (CDFOC_TLE5014_USE_DMA != 0);
static volatile uint32_t s_tle_dma_raw = 0U;
static volatile bool s_tle_dma_valid = false;
static uint16_t s_tle_dma_rx[2] = {0U, 0U};

/* 相电流 (A/LSB) 与母线电压 (V/LSB) 换算系数 */
#define CDFOC_I_SCALE_A_PER_LSB \
	(CDFOC_ADC_VREF_V / (CDFOC_ADC_FULL_SCALE * CDFOC_SHUNT_OHM * CDFOC_CSA_GAIN))
#define CDFOC_VBUS_SCALE_V_PER_LSB \
	((CDFOC_ADC_VREF_V / CDFOC_ADC_FULL_SCALE) * CDFOC_VBUS_DIV_RATIO)

/* ==================== 1. DRV8323RS SPI3 驱动（ISR 安全直操寄存器） ==================== */

/**
 * drv8323_spi_xfer() - 以零 SysTick 依赖的直操寄存器方式通过 SPI3 收发一帧 16 位 DRV8323RS 数据
 * @tx_word: 16 位 SPI 命令帧（bit15=R/W, bit14:11=addr, bit10:0=data）
 * @rx_word: 输出接收到的 16 位寄存器回传字指针（可为 NULL）
 *
 * 采用有限 CPU 周期计数超时而非 HAL_GetTick()，确保在高优先级 ADC 快环中断中
 * 关断 PWM / 进入 COAST 时绝不发生 SysTick 优先级反转死锁。
 *
 * Return: FOC_OK 表示传输成功，FOC_ERR_TIMEOUT 表示寄存器等待超时
 */
static foc_err_t drv8323_spi_xfer(uint16_t tx_word, uint16_t *rx_word)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	SPI_TypeDef *spi = hspi3.Instance;
	uint32_t timeout;
	uint16_t rx;

	if ((spi->CR1 & SPI_CR1_SPE) == 0U)
		spi->CR1 |= SPI_CR1_SPE;

	/* 清空残留接收 FIFO */
	while ((spi->SR & SPI_SR_RXNE) != 0U)
		(void)*(volatile uint16_t *)&spi->DR;

	HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_RESET);

	timeout = CDFOC_SPI_POLL_TIMEOUT;
	while ((spi->SR & SPI_SR_TXE) == 0U) {
		if (--timeout == 0U) {
			HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_SET);
			return FOC_ERR_TIMEOUT;
		}
	}
	*(volatile uint16_t *)&spi->DR = tx_word;

	timeout = CDFOC_SPI_POLL_TIMEOUT;
	while ((spi->SR & SPI_SR_RXNE) == 0U) {
		if (--timeout == 0U) {
			HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_SET);
			return FOC_ERR_TIMEOUT;
		}
	}
	rx = *(volatile uint16_t *)&spi->DR;

	timeout = CDFOC_SPI_POLL_TIMEOUT;
	while ((spi->SR & SPI_SR_BSY) != 0U) {
		if (--timeout == 0U)
			break;
	}
	HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_SET);

	if (rx_word != NULL)
		*rx_word = rx;
	return FOC_OK;
#else
	(void)tx_word;
	if (rx_word != NULL)
		*rx_word = 0U;
	return FOC_OK;
#endif
}

/**
 * drv8323_write_reg() - 写入 DRV8323RS 指定 4 位地址寄存器
 * @addr: 寄存器地址（0x02 ~ 0x06）
 * @val11: 11 位寄存器配置值（仅保留低 11 位）
 *
 * Return: FOC_OK 表示写入成功，其余为错误码
 */
static foc_err_t drv8323_write_reg(uint8_t addr, uint16_t val11)
{
	uint16_t frame = (uint16_t)((((uint16_t)(addr & 0x0FU)) << 11) | (val11 & 0x07FFU));

	return drv8323_spi_xfer(frame, NULL);
}

/**
 * drv8323_read_reg() - 读取 DRV8323RS 指定 4 位地址寄存器低 11 位数据
 * @addr: 寄存器地址（0x00 ~ 0x06）
 * @val11: 输出 11 位寄存器值指针（不可为空）
 *
 * Return: FOC_OK 表示读取成功，FOC_ERR_INVALID_ARG 表示 val11 为空
 */
static foc_err_t drv8323_read_reg(uint8_t addr, uint16_t *val11)
{
	uint16_t frame;
	uint16_t rx = 0U;
	foc_err_t err;

	if (val11 == NULL)
		return FOC_ERR_INVALID_ARG;

	frame = (uint16_t)(0x8000U | (((uint16_t)(addr & 0x0FU)) << 11));
	err = drv8323_spi_xfer(frame, &rx);
	if (err != FOC_OK)
		return err;

	*val11 = (uint16_t)(rx & 0x07FFU);
	return FOC_OK;
}

/**
 * bsp_cdfoc_v4_drv8323_init() - 使能并初始化 DRV8323RS（3x PWM 模式与双向 CSA）
 *
 * 使能 PA15 (DRV_EN) 后等待电荷泵就绪，依次配置：
 *  - 0x02 Driver Control : 3x PWM 模式 + 过温警告映射到 nFAULT
 *  - 0x03/0x04 Gate Drive: 适中驱动电流（匹配 BSZ105N04NSG 抑制振铃）
 *  - 0x05 OCP Control    : 100 ns 硬件死区、2 us 消隐、0.75 V VDS 过流自动重试
 *  - 0x06 CSA Control    : 双向 VREF/2 中点、CDFOC_CSA_GAIN_REG 增益、1.0 V 采样过流保护
 *
 * Return: FOC_OK 表示所有寄存器写入成功，其余为错误码
 */
foc_err_t bsp_cdfoc_v4_drv8323_init(void)
{
	foc_err_t err;
	uint16_t drv_ctrl;
	uint16_t csa_ctrl;

#ifdef WG_FOC_USE_STM32G4_HAL
	/* 拉高 PA15 (DRV_EN) 使能栅极驱动芯片，等待 > 1 ms 待内部 LDO 与电荷泵稳定 */
	HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
	HAL_Delay(2U);
#endif

	/* 0x02: 3x PWM 模式 + OTW 报告 + 清除上电瞬态故障 */
	drv_ctrl =
	    (uint16_t)(CDFOC_DRV_CTRL_PWM_3X | CDFOC_DRV_CTRL_OTW_REP | CDFOC_DRV_CTRL_CLR_FLT);
	err = drv8323_write_reg(CDFOC_DRV_REG_DRV_CTRL, drv_ctrl);
	if (err != FOC_OK)
		return err;

	/* 0x03: 上桥栅极驱动 (UNLOCK=011b, IDRIVEP=150mA, IDRIVEN=300mA) */
	err = drv8323_write_reg(CDFOC_DRV_REG_GATE_HS, 0x0355U);
	if (err != FOC_OK)
		return err;

	/* 0x04: 下桥栅极驱动 (CBC=1, TDRIVE=4000ns, IDRIVEP=150mA, IDRIVEN=300mA) */
	err = drv8323_write_reg(CDFOC_DRV_REG_GATE_LS, 0x0755U);
	if (err != FOC_OK)
		return err;

	/* 0x05: 100 ns 内部死区 + 自动重试 OCP + 2 us 消隐 + 0.75 V VDS 阈值 */
	err = drv8323_write_reg(CDFOC_DRV_REG_OCP_CTRL, 0x0159U);
	if (err != FOC_OK)
		return err;

	/* 0x06: 双向 VREF/2 中点 + 指定 CSA 增益 + 1.0 V 采样过流阈值（默认退出 CSA 短接校准） */
	csa_ctrl = (uint16_t)(CDFOC_DRV_CSA_VREF_DIV |
			      (((uint16_t)CDFOC_CSA_GAIN_REG) << CDFOC_DRV_CSA_GAIN_SHIFT) |
			      CDFOC_DRV_CSA_SEN_LVL_1V);
	err = drv8323_write_reg(CDFOC_DRV_REG_CSA_CTRL, csa_ctrl);
	if (err == FOC_OK)
		s_drv_csa_cal_active = false;
	return err;
}

/**
 * bsp_cdfoc_v4_drv8323_set_csa_cal() - 控制 DRV8323RS 三路 CSA 内部短接输入校准模式
 * @enable: true 短接三相 CSA 输入至 VREF/2 以精确采集零偏，false 恢复正常相电流采样
 *
 * 严格保持 VREF/2 双向中点、CDFOC_CSA_GAIN_REG 增益与 1.0 V 过流阈值不变，仅置位/清零
 * 寄存器 0x06 的 CSA_CAL_A/B/C[4:2]。建议在 calib_offset 采样前开启，采样结束后立即关闭；
 * 即使调用方遗忘关闭，使能 TIM1 PWM 输出前也会由 cdfoc_pwm_enable() 自动强制退出。
 *
 * Return: FOC_OK 表示写入成功，其余为 SPI 传输错误码
 */
foc_err_t bsp_cdfoc_v4_drv8323_set_csa_cal(bool enable)
{
	uint16_t csa_ctrl =
	    (uint16_t)(CDFOC_DRV_CSA_VREF_DIV |
		       (((uint16_t)CDFOC_CSA_GAIN_REG) << CDFOC_DRV_CSA_GAIN_SHIFT) |
		       CDFOC_DRV_CSA_SEN_LVL_1V | (enable ? CDFOC_DRV_CSA_CAL_ALL : 0U));
	foc_err_t err;

	err = drv8323_write_reg(CDFOC_DRV_REG_CSA_CTRL, csa_ctrl);
	if (err == FOC_OK)
		s_drv_csa_cal_active = enable;
	return err;
}

/**
 * bsp_cdfoc_v4_drv8323_is_csa_cal_enabled() - 查询 DRV8323RS 当前是否处于 CSA 内部短接校准模式
 *
 * Return: true 表示已短接 CSA 输入用于零偏校准，false 表示处于正常电流采样状态
 */
bool bsp_cdfoc_v4_drv8323_is_csa_cal_enabled(void)
{
	return s_drv_csa_cal_active;
}

/**
 * bsp_cdfoc_v4_drv8323_read_fault() - 读取 PB6 nFAULT 引脚与 DRV8323RS 故障寄存器
 * @out: 输出故障快照结构体指针（不可为空）
 *
 * Return: FOC_OK 表示读取成功，FOC_ERR_INVALID_ARG 表示 out 为空
 */
foc_err_t bsp_cdfoc_v4_drv8323_read_fault(bsp_cdfoc_drv_fault_t *out)
{
	foc_err_t err;

	if (out == NULL)
		return FOC_ERR_INVALID_ARG;

	memset(out, 0, sizeof(*out));
#ifdef WG_FOC_USE_STM32G4_HAL
	out->nfault_active =
	    (HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET);
#endif
	err = drv8323_read_reg(CDFOC_DRV_REG_FAULT_STAT1, &out->fault_stat1);
	if (err != FOC_OK)
		return err;

	return drv8323_read_reg(CDFOC_DRV_REG_VGS_STAT2, &out->vgs_stat2);
}

/**
 * bsp_cdfoc_v4_drv8323_clear_fault() - 保持 3x PWM 配置并向 DRV8323RS 发送故障清除脉冲
 *
 * Return: FOC_OK 表示写入成功，其余为错误码
 */
foc_err_t bsp_cdfoc_v4_drv8323_clear_fault(void)
{
	uint16_t drv_ctrl =
	    (uint16_t)(CDFOC_DRV_CTRL_PWM_3X | CDFOC_DRV_CTRL_OTW_REP | CDFOC_DRV_CTRL_CLR_FLT);

	return drv8323_write_reg(CDFOC_DRV_REG_DRV_CTRL, drv_ctrl);
}

/**
 * bsp_cdfoc_v4_on_drv_fault_exti() - PB6 (DRV_FAULT) 下降沿外部中断即时封波并上报预驱故障
 * @motor: 关联的 FOC 电机控制器实例指针（可为 NULL，仍立即硬件封锁 TIM1 MOE）
 *
 * 零 SPI 阻塞、微秒级响应：立即硬件拉低 TIM1 MOE 保护功率管，同时向 fault 管理器锁存
 * FOC_FAULT_DRV_FAULT，具体寄存器故障位（VDS/GDF/UVLO/OTSD）留待慢环调用
 * bsp_cdfoc_v4_poll_drv_fault() 读取上报。
 */
void bsp_cdfoc_v4_on_drv_fault_exti(foc_motor_t *motor)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	__HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
#endif
	if (motor != NULL)
		foc_fault_raise(&motor->fault, FOC_FAULT_DRV_FAULT);
}

/**
 * bsp_cdfoc_v4_poll_drv_fault() - 轮询 PB6 nFAULT 与 DRV8323RS 故障寄存器并自动联动控制器故障位
 * @motor: 关联的 FOC 电机控制器实例指针（可为 NULL）
 * @out: 可选输出 DRV8323RS 故障快照指针（可为 NULL）
 *
 * Return: true 表示检测到预驱硬件故障并已上报，false 表示功率级正常
 */
bool bsp_cdfoc_v4_poll_drv_fault(foc_motor_t *motor, bsp_cdfoc_drv_fault_t *out)
{
	bsp_cdfoc_drv_fault_t snap;
	bool faulted;

	if (bsp_cdfoc_v4_drv8323_read_fault(&snap) != FOC_OK)
		return false;

	if (out != NULL)
		*out = snap;

	faulted = snap.nfault_active || (snap.fault_stat1 != 0U);
	if (faulted) {
		if (motor != NULL)
			foc_fault_raise(&motor->fault, FOC_FAULT_DRV_FAULT);
		bsp_cdfoc_v4_set_leds(false, true);
	}
	return faulted;
}

/* ==================== 2. TIM1 三相 3x PWM 驱动 ==================== */

/**
 * cdfoc_pwm_init() - 初始化 DRV8323RS 并启动 TIM1 三路 3x PWM 主通道与 CH4 触发通道
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功，其余为错误码
 */
static foc_err_t cdfoc_pwm_init(void *ctx)
{
	foc_err_t err;

	(void)ctx;
	err = bsp_cdfoc_v4_drv8323_init();
	if (err != FOC_OK)
		return err;

#ifdef WG_FOC_USE_STM32G4_HAL
	/* 3x PWM 模式：仅启动 CH1(C相/PA8)、CH2(B相/PA9)、CH3(A相/PA10) 主通道，不启动 CHxN */
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	/* CH4 输出比较事件用于触发 ADC1/ADC2 注入组采样 */
	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);
	__HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
#endif
	return FOC_OK;
}

/**
 * cdfoc_pwm_enable() - 控制 TIM1 主输出使能（MOE）与 DRV8323RS 滑行/运行状态
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @enable: true 表示解除 COAST 并使能 TIM1 MOE，false 表示立即关断 MOE 进入高阻态
 */
static void cdfoc_pwm_enable(void *ctx, bool enable)
{
	(void)ctx;
	if (enable && s_drv_csa_cal_active)
		(void)bsp_cdfoc_v4_drv8323_set_csa_cal(false);
#ifdef WG_FOC_USE_STM32G4_HAL
	if (enable) {
		(void)drv8323_write_reg(CDFOC_DRV_REG_DRV_CTRL,
					(uint16_t)(CDFOC_DRV_CTRL_PWM_3X | CDFOC_DRV_CTRL_OTW_REP));
		__HAL_TIM_MOE_ENABLE(&htim1);
	} else {
		__HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
		(void)drv8323_write_reg(CDFOC_DRV_REG_DRV_CTRL,
					(uint16_t)(CDFOC_DRV_CTRL_PWM_3X | CDFOC_DRV_CTRL_OTW_REP |
						   CDFOC_DRV_CTRL_COAST));
	}
#else
	(void)enable;
#endif
}

/**
 * cdfoc_duty_to_ccr() - 将归一化占空比换算为 TIM1 比较寄存器计数值
 * @duty: 归一化占空比（范围 [0, 1]，超界时自动钳位）
 * @arr: TIM1 自动重装载值（单位：timer ticks）
 *
 * Return: 钳位在 [0, arr] 范围内的 CCR 计数值
 */
static inline uint32_t cdfoc_duty_to_ccr(foc_real_t duty, uint32_t arr)
{
	if (duty <= FOC_ZERO)
		return 0U;
	if (duty >= FOC_ONE)
		return arr;
#if FOC_USE_FLOAT
	return (uint32_t)(duty * (float)arr + 0.5f);
#else
	return (uint32_t)(((int64_t)duty * (int64_t)arr) >> FOC_FIXED_Q);
#endif
}

/**
 * cdfoc_pwm_set_duty() - 按 CDFOC v4.3.1 反序引脚映射将三相占空比写入 TIM1
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @duty: 三相归一化占空比指针（A->CH3/PA10, B->CH2/PA9, C->CH1/PA8）
 */
static void cdfoc_pwm_set_duty(void *ctx, const foc_pwm_duty_t *duty)
{
	uint32_t ccr_a, ccr_b, ccr_c;

	(void)ctx;
	if (duty == NULL)
		return;

	ccr_a = cdfoc_duty_to_ccr(duty->ta, CDFOC_PWM_ARR);
	ccr_b = cdfoc_duty_to_ccr(duty->tb, CDFOC_PWM_ARR);
	ccr_c = cdfoc_duty_to_ccr(duty->tc, CDFOC_PWM_ARR);
#ifdef WG_FOC_USE_STM32G4_HAL
	/* 严格匹配原理图：PA10=TIM1_CH3(DRV_PWM_A), PA9=TIM1_CH2(DRV_PWM_B),
	 * PA8=TIM1_CH1(DRV_PWM_C) */
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, ccr_a);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_b);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_c);
#else
	(void)ccr_a;
	(void)ccr_b;
	(void)ccr_c;
#endif
}

/**
 * cdfoc_pwm_set_brake() - 通过 0 占空比与 DRV8323RS 下桥全导通执行能耗制动
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 */
static void cdfoc_pwm_set_brake(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
	(void)drv8323_write_reg(
	    CDFOC_DRV_REG_DRV_CTRL,
	    (uint16_t)(CDFOC_DRV_CTRL_PWM_3X | CDFOC_DRV_CTRL_OTW_REP | CDFOC_DRV_CTRL_BRAKE));
	__HAL_TIM_MOE_ENABLE(&htim1);
#endif
}

/**
 * cdfoc_pwm_get_freq() - 获取 CDFOC v4.3.1 PWM 开关频率
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: PWM 载波频率（单位：Hz）
 */
static float cdfoc_pwm_get_freq(const void *ctx)
{
	(void)ctx;
	return CDFOC_PWM_FREQ_HZ;
}

static const foc_hal_pwm_ops_t k_cdfoc_pwm_ops = {
    .init = cdfoc_pwm_init,
    .enable_output = cdfoc_pwm_enable,
    .set_duty = cdfoc_pwm_set_duty,
    .set_brake = cdfoc_pwm_set_brake,
    .get_pwm_freq = cdfoc_pwm_get_freq,
};

/* ==================== 3. ADC1/ADC2 电流、母线电压与 NTC 温度采样 ==================== */

/**
 * bsp_cdfoc_v4_ntc_adc_to_temp_c() - 将 PA3 NTC 12 位 ADC 原始值换算为摄氏温度
 * @raw_adc: 12 位 ADC 采样计数值（范围 1 ~ 4094；0 或 4095 视为开路/短路异常）
 *
 * 电路拓扑：+3.3V --[R22=10K]-- PA3 --[NTC]-- GND
 * R_ntc = R22 * raw / (4095 - raw)，再按 Beta 公式：
 * 1 / T = 1 / T25 + (1 / B) * ln(R_ntc / R25)。
 *
 * Return: 电机绕组温度（单位：deg C）；若采样触顶/触底开短路，返回 -40.0f 或 150.0f 边界值
 */
float bsp_cdfoc_v4_ntc_adc_to_temp_c(uint16_t raw_adc)
{
	float r_ntc;
	float inv_t;

	if (raw_adc >= 4095U)
		return -40.0f; /* NTC 开路或未接 */
	if (raw_adc == 0U)
		return 150.0f; /* NTC 对地短路，触发过温保护安全侧 */

	r_ntc = CDFOC_NTC_PULLUP_OHM * ((float)raw_adc / (4095.0f - (float)raw_adc));
	inv_t = (1.0f / CDFOC_NTC_T25_K) + (logf(r_ntc / CDFOC_NTC_R25_OHM) / CDFOC_NTC_BETA);
	return (1.0f / inv_t) - 273.15f;
}

/**
 * cdfoc_adc_init() - 校准并启动 ADC1/ADC2 注入组采样及中断
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * 推荐 CubeMX 注入通道分配：
 *  - ADC1 Rank1=PA0(IN1, AMP_A), Rank2=PA2(IN3, AMP_C), Rank3=PA3(IN4, NTC)
 *  - ADC2 Rank1=PA1(IN2, AMP_B), Rank2=PC4(IN5, VSEN)
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t cdfoc_adc_init(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
	HAL_ADCEx_InjectedStart_IT(&hadc1);
	HAL_ADCEx_InjectedStart(&hadc2);
#endif
	return FOC_OK;
}

/**
 * cdfoc_adc_read_raw() - 读取三相电流通道（PA0/PA1/PA2）12 位原始 ADC 计数值
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @raw_a: 输出 A 相 (PA0, ADC1_IN1) 原始值指针
 * @raw_b: 输出 B 相 (PA1, ADC2_IN2) 原始值指针
 * @raw_c: 输出 C 相 (PA2, ADC1_IN3) 原始值指针
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示任一指针为空
 */
static foc_err_t cdfoc_adc_read_raw(void *ctx, int32_t *raw_a, int32_t *raw_b, int32_t *raw_c)
{
	(void)ctx;
	if (raw_a == NULL || raw_b == NULL || raw_c == NULL)
		return FOC_ERR_INVALID_ARG;
#ifdef WG_FOC_USE_STM32G4_HAL
	*raw_a = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
	*raw_b = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
	*raw_c = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
#else
	*raw_a = 2048;
	*raw_b = 2048;
	*raw_c = 2048;
#endif
	return FOC_OK;
}

/**
 * cdfoc_adc_set_offsets() - 更新三相电流采样静态零偏（由 calib_offset 自动回填）
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @off_a: A 相零电流 ADC 均值（单位：LSB）
 * @off_b: B 相零电流 ADC 均值（单位：LSB）
 * @off_c: C 相零电流 ADC 均值（单位：LSB）
 */
static void cdfoc_adc_set_offsets(void *ctx, float off_a, float off_b, float off_c)
{
	(void)ctx;
	s_adc_off[0] = off_a;
	s_adc_off[1] = off_b;
	s_adc_off[2] = off_c;
}

/**
 * cdfoc_adc_get_currents() - 采样并按 SVPWM 扇区重构三相下桥臂物理相电流
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @svm_sector: 当前 SVPWM 扇区编号（1~6；其它值保留三路直采）
 * @i_abc: 输出三相物理电流结构体指针（单位：A）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示 i_abc 为空
 */
static foc_err_t cdfoc_adc_get_currents(void *ctx, uint8_t svm_sector, foc_abc_t *i_abc)
{
	int32_t raw_a = 2048, raw_b = 2048, raw_c = 2048;
	float sign = (CDFOC_CSA_INVERT != 0) ? -1.0f : 1.0f;
	float scale = sign * CDFOC_I_SCALE_A_PER_LSB;
	foc_real_t ia, ib, ic;

	if (i_abc == NULL)
		return FOC_ERR_INVALID_ARG;
	(void)cdfoc_adc_read_raw(ctx, &raw_a, &raw_b, &raw_c);

	ia = FOC_FROM_FLOAT(((float)raw_a - s_adc_off[0]) * scale);
	ib = FOC_FROM_FLOAT(((float)raw_b - s_adc_off[1]) * scale);
	ic = FOC_FROM_FLOAT(((float)raw_c - s_adc_off[2]) * scale);

	/* 三电阻下桥重构：剔除当前扇区占空比最大（下桥导通窗最窄）的一相，由另两相求和取反 */
	switch (svm_sector) {
	case 1U:
	case 6U:
		ia = -(ib + ic);
		break;
	case 2U:
	case 3U:
		ib = -(ia + ic);
		break;
	case 4U:
	case 5U:
		ic = -(ia + ib);
		break;
	default:
		break;
	}

	i_abc->a = ia;
	i_abc->b = ib;
	i_abc->c = ic;
	return FOC_OK;
}

/**
 * cdfoc_adc_get_vbus() - 读取 PC4 (ADC2_IN5) 母线电压并按 75K/4.7K 分压比换算
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 直流母线电压（单位：V）
 */
static foc_real_t cdfoc_adc_get_vbus(void *ctx)
{
	uint16_t raw_vbus = 1756U; /* 离线占位约 24.0 V */

	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	raw_vbus = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
#endif
	return FOC_FROM_FLOAT((float)raw_vbus * CDFOC_VBUS_SCALE_V_PER_LSB);
}

/**
 * cdfoc_adc_get_temp_motor() - 读取 PA3 (ADC1_IN4) 电机 NTC 通道并换算摄氏温度
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 电机绕组温度（单位：deg C）
 */
static foc_real_t cdfoc_adc_get_temp_motor(void *ctx)
{
	uint16_t raw_ntc = 2048U; /* 离线占位 25.0 deg C */

	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	raw_ntc = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
#endif
	return FOC_FROM_FLOAT(bsp_cdfoc_v4_ntc_adc_to_temp_c(raw_ntc));
}

static const foc_hal_adc_ops_t k_cdfoc_adc_ops = {
    .init = cdfoc_adc_init,
    .read_currents_raw = cdfoc_adc_read_raw,
    .set_current_offsets = cdfoc_adc_set_offsets,
    .get_phase_currents = cdfoc_adc_get_currents,
    .get_vbus = cdfoc_adc_get_vbus,
    .get_temp_mos = NULL, /* CDFOC v4.3.1 板载未布独立 MOS NTC，过温由 DRV8323RS OTW/OTSD 保护 */
    .get_temp_motor = cdfoc_adc_get_temp_motor,
};

/* ==================== 4. TLE5014SP16-E0001 SPI1 磁编码器驱动 ==================== */

/**
 * bsp_cdfoc_v4_tle5014_crc8() - 计算 Infineon TLE5014 安全字 SAE J1850 CRC-8 校验码
 * @data: 待校验字节数组指针（按 MSB 先行排列命令字与数据字）
 * @len: 待校验字节数
 *
 * 多项式：0x1D (x^8 + x^4 + x^3 + x^2 + 1)，初始值 0xFF，结果异或 0xFF。
 *
 * Return: 计算得到的 8 位 CRC 校验码
 */
uint8_t bsp_cdfoc_v4_tle5014_crc8(const uint8_t *data, size_t len)
{
	uint8_t crc = CDFOC_TLE5014_CRC_INIT;
	size_t i;
	uint8_t bit;

	if (data == NULL)
		return 0U;

	for (i = 0U; i < len; i++) {
		crc ^= data[i];
		for (bit = 0U; bit < 8U; bit++) {
			if ((crc & 0x80U) != 0U)
				crc = (uint8_t)((crc << 1) ^ CDFOC_TLE5014_CRC_POLY);
			else
				crc = (uint8_t)(crc << 1);
		}
	}
	return (uint8_t)(crc ^ 0xFFU);
}

/**
 * bsp_cdfoc_v4_tle5014_verify_frame() - 校验 TLE5014 读角度响应帧的 CRC-8 安全字
 * @cmd_word: 发送给 TLE5014 的 16 位读命令字
 * @angle_word: 返回的 16 位角度数据字
 * @safety_word: 返回的 16 位安全字（低 8 位为 CRC-8）
 *
 * Return: true 表示 CRC-8 校验一致，false 表示通信干扰或断线错误
 */
bool bsp_cdfoc_v4_tle5014_verify_frame(uint16_t cmd_word, uint16_t angle_word, uint16_t safety_word)
{
	uint8_t buf[4];
	uint8_t expected_crc;

	buf[0] = (uint8_t)(cmd_word >> 8);
	buf[1] = (uint8_t)(cmd_word & 0xFFU);
	buf[2] = (uint8_t)(angle_word >> 8);
	buf[3] = (uint8_t)(angle_word & 0xFFU);
	expected_crc = bsp_cdfoc_v4_tle5014_crc8(buf, sizeof(buf));
	return (expected_crc == (uint8_t)(safety_word & 0xFFU));
}

/**
 * bsp_cdfoc_v4_tle5014_set_dma_mode() - 切换 TLE5014 快环读取模式（寄存器直采 / DMA 零等待缓存）
 * @enable: true 启用 DMA 零等待缓存读取，false 使用 ISR 安全寄存器直采
 */
void bsp_cdfoc_v4_tle5014_set_dma_mode(bool enable)
{
	s_tle_dma_mode = enable;
}

/**
 * bsp_cdfoc_v4_tle5014_feed_dma_words() - 解析 TLE5014 角度字与安全字并刷新 DMA 零等待缓存
 * @angle_word: 接收到的 16 位角度数据字
 * @safety_word: 接收到的 16 位安全字（含 SAE J1850 CRC-8）
 */
void bsp_cdfoc_v4_tle5014_feed_dma_words(uint16_t angle_word, uint16_t safety_word)
{
	s_tle_dma_raw = (uint32_t)(angle_word & CDFOC_TLE5014_ANGLE_MASK);
	s_tle_dma_valid = bsp_cdfoc_v4_tle5014_verify_frame(CDFOC_TLE5014_CMD_READ_ANGLE,
							    angle_word, safety_word);
}

/**
 * bsp_cdfoc_v4_tle5014_dma_start() - 提前发起一次 TLE5014 SPI1 半双工读取（建议挂接 TIM1_CH4）
 *
 * 先以直操寄存器方式快速发出 16 位读角度命令（~2 µs），再切为接收方向启动 2×16-bit DMA 接收；
 * DMA 完成后在 HAL_SPI_RxCpltCallback() 中调用 bsp_cdfoc_v4_tle5014_on_dma_cplt()
 * 抬高片选并更新缓存， 使随后的 20 kHz ADC 快环中断读取磁编耗时接近 0 µs。
 */
void bsp_cdfoc_v4_tle5014_dma_start(void)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	SPI_TypeDef *spi = hspi1.Instance;
	uint32_t timeout = CDFOC_SPI_POLL_TIMEOUT;

	HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_RESET);
	spi->CR1 |= SPI_CR1_BIDIOE | SPI_CR1_SPE;
	while ((spi->SR & SPI_SR_TXE) == 0U && --timeout > 0U)
		;
	*(volatile uint16_t *)&spi->DR = CDFOC_TLE5014_CMD_READ_ANGLE;
	timeout = CDFOC_SPI_POLL_TIMEOUT;
	while ((spi->SR & SPI_SR_BSY) != 0U && --timeout > 0U)
		;
	/* 启动 2 个 16-bit 半双工 DMA 接收（角度字 + 安全字） */
	(void)HAL_SPI_Receive_DMA(&hspi1, (uint8_t *)s_tle_dma_rx, 2U);
#endif
}

/**
 * bsp_cdfoc_v4_tle5014_on_dma_cplt() - 在 HAL_SPI_RxCpltCallback(&hspi1) 中抬高片选并刷新角度缓存
 */
void bsp_cdfoc_v4_tle5014_on_dma_cplt(void)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_SET);
#endif
	bsp_cdfoc_v4_tle5014_feed_dma_words(s_tle_dma_rx[0], s_tle_dma_rx[1]);
}

/**
 * cdfoc_enc_init() - 初始化 TLE5014SP16-E0001 SPI1 片选引脚为空闲高电平并复位 DMA 缓存
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t cdfoc_enc_init(void *ctx)
{
	(void)ctx;
	s_tle_dma_raw = 0U;
	s_tle_dma_valid = false;
	s_tle_dma_rx[0] = 0U;
	s_tle_dma_rx[1] = 0U;
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_SET);
#endif
	return FOC_OK;
}

/**
 * cdfoc_enc_read_raw() - 读取 TLE5014 15 位原始角度与 CRC 有效性（支持 DMA 零等待或 ISR 安全直采）
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @raw_count: 输出 15 位绝对角度计数值指针（范围 0 ~ 32767，不可为空）
 * @valid: 输出帧校验有效标志指针（true 表示 SPI 正常且 CRC-8 通过，不可为空）
 *
 *  - DMA 缓存模式（s_tle_dma_mode == true）：O(1) 直接读取最近一次 DMA 刷新结果，快环零阻塞；
 *  - 直采模式（默认）：采用零 SysTick 依赖的 SPI1 半双工寄存器轮询，规避高优先级 ADC 中断死锁。
 *
 * Return: FOC_OK 表示完成本次采样，FOC_ERR_INVALID_ARG 表示输出指针为空，FOC_ERR_TIMEOUT 表示超时
 */
static foc_err_t cdfoc_enc_read_raw(void *ctx, uint32_t *raw_count, bool *valid)
{
	(void)ctx;
	if (raw_count == NULL || valid == NULL)
		return FOC_ERR_INVALID_ARG;

	if (s_tle_dma_mode) {
		*raw_count = s_tle_dma_raw;
		*valid = s_tle_dma_valid;
		return FOC_OK;
	}

#ifdef WG_FOC_USE_STM32G4_HAL
	{
		SPI_TypeDef *spi = hspi1.Instance;
		uint16_t cmd = CDFOC_TLE5014_CMD_READ_ANGLE;
		uint16_t rx_words[2] = {0U, 0U};
		uint32_t timeout;
		uint8_t idx;

		HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_RESET);

		/* 阶段 1：半双工发送方向，发出 16 位读角度+安全字命令 */
		spi->CR1 |= SPI_CR1_BIDIOE | SPI_CR1_SPE;
		timeout = CDFOC_SPI_POLL_TIMEOUT;
		while ((spi->SR & SPI_SR_TXE) == 0U) {
			if (--timeout == 0U)
				goto spi1_timeout;
		}
		*(volatile uint16_t *)&spi->DR = cmd;
		timeout = CDFOC_SPI_POLL_TIMEOUT;
		while ((spi->SR & SPI_SR_BSY) != 0U) {
			if (--timeout == 0U)
				goto spi1_timeout;
		}

		/* 阶段 2：切为半双工接收方向（释放 MOSI 避免与 DATA 竞争），读 2×16-bit */
		spi->CR1 &= ~(SPI_CR1_SPE | SPI_CR1_BIDIOE);
		while ((spi->SR & SPI_SR_RXNE) != 0U)
			(void)*(volatile uint16_t *)&spi->DR;
		spi->CR1 |= SPI_CR1_SPE;

		for (idx = 0U; idx < 2U; idx++) {
			timeout = CDFOC_SPI_POLL_TIMEOUT;
			while ((spi->SR & SPI_SR_RXNE) == 0U) {
				if (--timeout == 0U) {
					spi->CR1 &= ~SPI_CR1_SPE;
					goto spi1_timeout;
				}
			}
			rx_words[idx] = *(volatile uint16_t *)&spi->DR;
			if (idx == 0U) {
				/* 第 2 个字开始移入后立即清除 SPE 以在恰好 2 字处停止时钟 */
				spi->CR1 &= ~SPI_CR1_SPE;
			}
		}

		HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_SET);
		*raw_count = (uint32_t)(rx_words[0] & CDFOC_TLE5014_ANGLE_MASK);
		*valid = bsp_cdfoc_v4_tle5014_verify_frame(cmd, rx_words[0], rx_words[1]);
		return FOC_OK;

	spi1_timeout:
		HAL_GPIO_WritePin(SEN_CS_GPIO_Port, SEN_CS_Pin, GPIO_PIN_SET);
		*raw_count = 0U;
		*valid = false;
		return FOC_ERR_TIMEOUT;
	}
#else
	*raw_count = 0U;
	*valid = true;
	return FOC_OK;
#endif
}

/**
 * cdfoc_enc_get_cpr() - 获取 TLE5014SP16-E0001 每圈计数分辨率（32768）
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 32768U（15 位绝对值分辨率）
 */
static uint32_t cdfoc_enc_get_cpr(const void *ctx)
{
	(void)ctx;
	return CDFOC_TLE5014_CPR;
}

static const foc_hal_encoder_ops_t k_cdfoc_enc_ops = {
    .init = cdfoc_enc_init,
    .read_raw_count = cdfoc_enc_read_raw,
    .get_cpr = cdfoc_enc_get_cpr,
    .read_hall_state = NULL,
    .read_hall_period_us = NULL,
    .read_linear_hall = NULL,
};

/* ==================== 5. DWT 微秒时间与 PRIMASK 临界区 ==================== */

/**
 * cdfoc_dwt_enable() - 自动开启 Cortex-M4 CoreDebug 与 DWT->CYCCNT 周期计数器
 *
 * 幂等操作：若 CubeMX 或启动代码尚未置位 TRCENA / CYCCNTENA，自动开启周期计数，
 * 避免 DWT->CYCCNT 停在 0 导致微秒时间戳与 ISR 耗时监控失效。
 */
static void cdfoc_dwt_enable(void)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
		DWT->CYCCNT = 0U;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	}
#endif
}

/**
 * cdfoc_get_us() - 基于 Cortex-M4 DWT->CYCCNT 获取微秒级时间戳
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 当前系统微秒计数（单位：us）
 */
static uint32_t cdfoc_get_us(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	return DWT->CYCCNT / (CDFOC_SYSCLK_HZ / 1000000UL);
#else
	return 0U;
#endif
}

/**
 * cdfoc_delay_us() - 基于 DWT->CYCCNT 周期差值执行无回绕隐患的微秒级阻塞延时
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @us: 目标延时微秒数（单位：us）
 */
static void cdfoc_delay_us(void *ctx, uint32_t us)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	uint32_t start = DWT->CYCCNT;
	uint32_t ticks = us * (CDFOC_SYSCLK_HZ / 1000000UL);

	while ((uint32_t)(DWT->CYCCNT - start) < ticks)
		;
#else
	(void)us;
#endif
}

/**
 * cdfoc_enter_critical() - 保存 PRIMASK 并关闭全局中断以进入临界区
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 进入临界区前的 PRIMASK 寄存器值
 */
static uint32_t cdfoc_enter_critical(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	return primask;
#else
	return 0U;
#endif
}

/**
 * cdfoc_exit_critical() - 恢复 PRIMASK 寄存器以退出中断临界区
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @key: 由 cdfoc_enter_critical() 返回的 PRIMASK 值
 */
static void cdfoc_exit_critical(void *ctx, uint32_t key)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	__set_PRIMASK(key);
#else
	(void)key;
#endif
}

static const foc_hal_time_ops_t k_cdfoc_time_ops = {
    .get_us = cdfoc_get_us,
    .delay_us = cdfoc_delay_us,
    .enter_critical = cdfoc_enter_critical,
    .exit_critical = cdfoc_exit_critical,
};

/* ==================== 6. 状态灯与 HAL 句柄导出 ==================== */

/**
 * bsp_cdfoc_v4_set_leds() - 控制 CDFOC v4.3.1 板载绿灯 (PB0) 与红灯 (PB1)
 * @green_on: true 点亮绿灯 (LED_G)，false 熄灭
 * @red_on: true 点亮红灯 (LED_R)，false 熄灭
 */
void bsp_cdfoc_v4_set_leds(bool green_on, bool red_on)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, green_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, red_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
	(void)green_on;
	(void)red_on;
#endif
}

/**
 * bsp_cdfoc_v4_pwm_hal() - 导出 CDFOC v4.3.1 TIM1 3x PWM HAL 句柄
 *
 * Return: 已绑定 CDFOC v4.3.1 PWM 操作表的 foc_hal_pwm_t 句柄
 */
foc_hal_pwm_t bsp_cdfoc_v4_pwm_hal(void)
{
	foc_hal_pwm_t hal = {.ctx = NULL, .ops = &k_cdfoc_pwm_ops};

	return hal;
}

/**
 * bsp_cdfoc_v4_adc_hal() - 导出 CDFOC v4.3.1 ADC1/2 采样 HAL 句柄
 *
 * Return: 已绑定 CDFOC v4.3.1 ADC 操作表的 foc_hal_adc_t 句柄
 */
foc_hal_adc_t bsp_cdfoc_v4_adc_hal(void)
{
	foc_hal_adc_t hal = {.ctx = NULL, .ops = &k_cdfoc_adc_ops};

	return hal;
}

/**
 * bsp_cdfoc_v4_encoder_hal() - 导出 TLE5014SP16-E0001 SPI1 磁编码器 HAL 句柄
 *
 * Return: 已绑定 TLE5014 磁编操作表的 foc_hal_encoder_t 句柄
 */
foc_hal_encoder_t bsp_cdfoc_v4_encoder_hal(void)
{
	foc_hal_encoder_t hal = {.ctx = NULL, .ops = &k_cdfoc_enc_ops};

	return hal;
}

/**
 * bsp_cdfoc_v4_time_hal() - 自动使能 DWT 周期计数并导出 STM32G431 微秒时间与临界区 HAL 句柄
 *
 * Return: 已绑定时间操作表的 foc_hal_time_t 句柄
 */
foc_hal_time_t bsp_cdfoc_v4_time_hal(void)
{
	foc_hal_time_t hal = {.ctx = NULL, .ops = &k_cdfoc_time_ops};

	cdfoc_dwt_enable();
	return hal;
}

/**
 * cdfoc_dbg_uart_send() - 通过 PB10 (USART3_TX / DBG_TX) 专用调试口发送 VOFA+ 波形或文本日志
 * @ctx: 通信上下文指针（未使用，可为 NULL）
 * @data: 待发送字节缓冲区指针
 * @len: 待发送字节数
 *
 * 与 RS-485 CDBUS (SPI2) 完全物理隔离，避免 VOFA+ 裸二进制流干扰 KPCD 协议帧。
 *
 * Return: 实际发送字节数，发送失败或参数无效返回 0
 */
static size_t cdfoc_dbg_uart_send(void *ctx, const uint8_t *data, size_t len)
{
	(void)ctx;
	if (data == NULL || len == 0U)
		return 0U;
#ifdef WG_FOC_USE_STM32G4_HAL
	return (HAL_UART_Transmit(&huart3, (uint8_t *)(uintptr_t)data, (uint16_t)len, 5U) == HAL_OK)
		   ? len
		   : 0U;
#else
	return len;
#endif
}

/**
 * cdfoc_dbg_uart_recv() - PB10 DBG_TX 为纯单向发送引脚，接收回调始终返回 0
 * @ctx: 通信上下文指针（未使用）
 * @buf: 接收缓冲区指针（未使用）
 * @max_len: 最大长度（未使用）
 *
 * Return: 0U
 */
static size_t cdfoc_dbg_uart_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	(void)ctx;
	(void)buf;
	(void)max_len;
	return 0U;
}

static const foc_comm_ops_t k_cdfoc_dbg_uart_ops = {
    .send = cdfoc_dbg_uart_send,
    .recv = cdfoc_dbg_uart_recv,
};

/**
 * bsp_cdfoc_v4_dbg_uart_comm() - 导出绑定 PB10 (USART3_TX / DBG_TX) 的专用 VOFA+/日志通信句柄
 *
 * Return: 仅用于波形与调试输出的 foc_comm_if_t 句柄
 */
foc_comm_if_t bsp_cdfoc_v4_dbg_uart_comm(void)
{
	foc_comm_if_t comm = {.ctx = NULL, .ops = &k_cdfoc_dbg_uart_ops};

	return comm;
}

/**
 * bsp_cdfoc_v4_init_hw() - 一键填充适配 CDFOC v4.3.1 + TLE5014 + CDCTL01A 的 foc_app_hw_t 配置
 * @hw: 输出顶层应用硬件绑定结构体指针（不可为空）
 *
 * 默认绑定：20 kHz 快环（电流闭环）、1 kHz 中环、TLE5014 15 位磁编码器、
 * CDCTL01A (SPI2) RS-485 CDBUS 通信接口（hw->comm 对接 KPCD 协议）以及
 * PB10 (USART3_TX / DBG_TX) 独立波形发送口（hw->scope_comm 对接 VOFA+）。
 *
 * Return: FOC_OK 表示填充与 CDCTL01A 初始化成功，其余为错误码
 */
foc_err_t bsp_cdfoc_v4_init_hw(foc_app_hw_t *hw)
{
	foc_err_t err;

	if (hw == NULL)
		return FOC_ERR_INVALID_ARG;

	err = bsp_cdfoc_cdctl_init(NULL);
	if (err != FOC_OK)
		return err;

	memset(hw, 0, sizeof(*hw));
	hw->hal_pwm = bsp_cdfoc_v4_pwm_hal();
	hw->hal_adc = bsp_cdfoc_v4_adc_hal();
	hw->hal_encoder = bsp_cdfoc_v4_encoder_hal();
	hw->hal_time = bsp_cdfoc_v4_time_hal();
	hw->comm = bsp_cdfoc_v4_cdbus_comm();
	hw->scope_comm = bsp_cdfoc_v4_dbg_uart_comm();
	hw->nv_storage = bsp_cdfoc_v4_flash_storage();
	hw->elec_sensor_type = FOC_ELEC_SENSOR_ENCODER;
	hw->fast_loop_hz = CDFOC_PWM_FREQ_HZ;
	hw->medium_loop_hz = CDFOC_MEDIUM_LOOP_HZ;
	return FOC_OK;
}

/* ==================== 7. KPCD 总线动态改参与安全软复位钩子 ==================== */

#ifndef WG_FOC_USE_STM32G4_HAL
static uint32_t s_sim_reboot_cnt = 0UL;
static uint8_t s_sim_reboot_mode = 0U;

/**
 * bsp_cdfoc_v4_sim_reboot_count() - PC 离线测试辅助：查询软复位钩子触发次数与最后一次模式码
 * @last_mode_out: 输出最后一次重启模式指针（可为 NULL；1=Bootloader, 2=APP）
 *
 * Return: 累计触发软复位钩子的次数
 */
uint32_t bsp_cdfoc_v4_sim_reboot_count(uint8_t *last_mode_out)
{
	if (last_mode_out != NULL)
		*last_mode_out = s_sim_reboot_mode;
	return s_sim_reboot_cnt;
}

/**
 * bsp_cdfoc_v4_sim_reboot_reset() - PC 离线测试辅助：清零模拟软复位统计计数
 */
void bsp_cdfoc_v4_sim_reboot_reset(void)
{
	s_sim_reboot_cnt = 0UL;
	s_sim_reboot_mode = 0U;
}
#endif

/**
 * cdfoc_on_kpcd_bus_cfg_changed() - KPCD 修改 MAC/波特率后的板级回调，实时下发至 CDCTL01A
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @mac: 新单播地址（同步写入 CDCTL_REG_FILTER 硬件地址滤波器）
 * @baud_rate: 新通信波特率（单位：bps，合法范围 9600 ~ 10 Mbps，同步更新 DIV_LS/DIV_HS）
 */
static void cdfoc_on_kpcd_bus_cfg_changed(void *ctx, uint8_t mac, uint32_t baud_rate)
{
	(void)ctx;
	/* 先等待当前写寄存器应答帧完整移出 RS-485 总线，再切换硬件滤波与分频 */
	(void)bsp_cdfoc_cdctl_wait_tx_idle(4000U);
	(void)bsp_cdfoc_cdctl_set_mac(mac);
	if (baud_rate >= 9600UL && baud_rate <= 10000000UL)
		(void)bsp_cdfoc_cdctl_set_baud(baud_rate, baud_rate);
}

/**
 * cdfoc_on_kpcd_reboot() - KPCD 写 do_reboot 寄存器的板级回调，先安全关波排空总线再软复位
 * @ctx: 顶层应用实例指针（foc_app_t *，可为 NULL）
 * @mode: 重启目标模式（1 = 进 Bootloader，2 = 重启进 APP）
 */
static void cdfoc_on_kpcd_reboot(void *ctx, uint8_t mode)
{
	foc_app_t *app = (foc_app_t *)ctx;

	cdfoc_pwm_enable(NULL, false);
	if (app != NULL) {
		foc_disable(&app->motor);
		app->motor.pwm_enabled = false;
	}
	(void)bsp_cdfoc_cdctl_wait_tx_idle(4000U);

#ifdef WG_FOC_USE_STM32G4_HAL
	/* 若集成双区 Bootloader，可在此处依据 mode==1 写入 RTC 备份寄存器标记后复位 */
	(void)mode;
	NVIC_SystemReset();
#else
	s_sim_reboot_cnt++;
	s_sim_reboot_mode = mode;
#endif
}

/**
 * bsp_cdfoc_v4_bind_kpcd_hooks() - 为 foc_app_t 叠加 CDFOC v4.3.1 的 CDCTL01A 改参与软复位钩子
 * @app: 已通过 foc_app_init() 完成装配的顶层应用实例指针（不可为空）
 *
 * 保留 foc_app_init() 原先绑定的 on_save_conf / on_encoder_cali 钩子，叠加挂载
 * on_bus_cfg_changed（直连 CDCTL01A 硬件 MAC 滤波与波特率分频）和 on_reboot（安全封波 +
 * NVIC_SystemReset）。
 */
void bsp_cdfoc_v4_bind_kpcd_hooks(foc_app_t *app)
{
	kpcd_hooks_t hooks;

	if (app == NULL)
		return;

	hooks = app->proto.hooks;
	if (hooks.ctx == NULL)
		hooks.ctx = app;
	hooks.on_bus_cfg_changed = cdfoc_on_kpcd_bus_cfg_changed;
	hooks.on_reboot = cdfoc_on_kpcd_reboot;
	foc_protocol_set_hooks(&app->proto, &hooks);
}
