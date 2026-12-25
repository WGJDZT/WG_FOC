/*
 * kpcd_regmap.c - KPCD Rev4.4 寄存器表默认生成、小端编解码与电机双向同步实现
 */

#include "comm/kpcd_regmap.h"
#include <math.h>
#include <string.h>
#include "core/math_util.h"

#define KPCD_COUNTS_PER_REV (65536.0f)
#define KPCD_TWO_PI_F (6.28318530717958647692f)
#define KPCD_RAD_TO_COUNTS (KPCD_COUNTS_PER_REV / KPCD_TWO_PI_F)
#define KPCD_COUNTS_TO_RAD (KPCD_TWO_PI_F / KPCD_COUNTS_PER_REV)
#define KPCD_DEFAULT_CUR_SCALE (0.001f) /* 默认 1 mA / count */

/* ==================== 小端字节序读写 ==================== */

/**
 * kpcd_rd_u16() - 从小端字节流解码 16 位无符号整数
 * @b: 至少包含 2 字节的输入缓冲区指针
 *
 * Return: 解码得到的 uint16_t 数值
 */
uint16_t kpcd_rd_u16(const uint8_t *b)
{
	return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8U));
}

/**
 * kpcd_rd_i16() - 从小端字节流解码 16 位有符号整数
 * @b: 至少包含 2 字节的输入缓冲区指针
 *
 * Return: 解码得到的 int16_t 数值
 */
int16_t kpcd_rd_i16(const uint8_t *b)
{
	return (int16_t)kpcd_rd_u16(b);
}

/**
 * kpcd_rd_u32() - 从小端字节流解码 32 位无符号整数
 * @b: 至少包含 4 字节的输入缓冲区指针
 *
 * Return: 解码得到的 uint32_t 数值
 */
uint32_t kpcd_rd_u32(const uint8_t *b)
{
	return ((uint32_t)b[0]) | ((uint32_t)b[1] << 8U) | ((uint32_t)b[2] << 16U) |
	       ((uint32_t)b[3] << 24U);
}

/**
 * kpcd_rd_i32() - 从小端字节流解码 32 位有符号整数
 * @b: 至少包含 4 字节的输入缓冲区指针
 *
 * Return: 解码得到的 int32_t 数值
 */
int32_t kpcd_rd_i32(const uint8_t *b)
{
	return (int32_t)kpcd_rd_u32(b);
}

/**
 * kpcd_rd_f32() - 从小端字节流解码 IEEE 754 单精度浮点数
 * @b: 至少包含 4 字节的输入缓冲区指针
 *
 * Return: 解码得到的 float 数值
 */
float kpcd_rd_f32(const uint8_t *b)
{
	uint32_t u = kpcd_rd_u32(b);
	float f = 0.0f;

	memcpy(&f, &u, sizeof(f));
	return f;
}

/**
 * kpcd_wr_u16() - 将 16 位无符号整数按小端序写入字节流
 * @b: 至少包含 2 字节的输出缓冲区指针
 * @v: 待编码的 uint16_t 数值
 */
void kpcd_wr_u16(uint8_t *b, uint16_t v)
{
	b[0] = (uint8_t)(v & 0xFFU);
	b[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

/**
 * kpcd_wr_i16() - 将 16 位有符号整数按小端序写入字节流
 * @b: 至少包含 2 字节的输出缓冲区指针
 * @v: 待编码的 int16_t 数值
 */
void kpcd_wr_i16(uint8_t *b, int16_t v)
{
	kpcd_wr_u16(b, (uint16_t)v);
}

/**
 * kpcd_wr_u32() - 将 32 位无符号整数按小端序写入字节流
 * @b: 至少包含 4 字节的输出缓冲区指针
 * @v: 待编码的 uint32_t 数值
 */
void kpcd_wr_u32(uint8_t *b, uint32_t v)
{
	b[0] = (uint8_t)(v & 0xFFU);
	b[1] = (uint8_t)((v >> 8U) & 0xFFU);
	b[2] = (uint8_t)((v >> 16U) & 0xFFU);
	b[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

/**
 * kpcd_wr_i32() - 将 32 位有符号整数按小端序写入字节流
 * @b: 至少包含 4 字节的输出缓冲区指针
 * @v: 待编码的 int32_t 数值
 */
void kpcd_wr_i32(uint8_t *b, int32_t v)
{
	kpcd_wr_u32(b, (uint32_t)v);
}

/**
 * kpcd_wr_f32() - 将 IEEE 754 单精度浮点数按小端序写入字节流
 * @b: 至少包含 4 字节的输出缓冲区指针
 * @v: 待编码的 float 数值
 */
void kpcd_wr_f32(uint8_t *b, float v)
{
	uint32_t u = 0U;

	memcpy(&u, &v, sizeof(u));
	kpcd_wr_u32(b, u);
}

/**
 * clamp_i16() - 将单精度浮点数四舍五入并饱和限幅到 int16_t 范围
 * @x: 输入浮点数值
 *
 * Return: 饱和限幅后的 int16_t 整数（范围 [-32768, 32767]）
 */
static int16_t clamp_i16(float x)
{
	if (x > 32767.0f)
		return 32767;
	if (x < -32768.0f)
		return -32768;
	return (int16_t)lrintf(x);
}

/**
 * range_overlaps() - 判断写入寄存器区间与指定目标寄存器区间是否存在字节重叠
 * @start: 写入区间起始偏移地址
 * @len: 写入区间字节长度
 * @reg_addr: 目标寄存器起始偏移地址
 * @reg_size: 目标寄存器字节长度
 *
 * Return: 两区间存在任意重叠字节时返回 true，否则返回 false
 */
static bool range_overlaps(uint16_t start, size_t len, uint16_t reg_addr, size_t reg_size)
{
	uint32_t end = (uint32_t)start + (uint32_t)len;
	uint32_t reg_end = (uint32_t)reg_addr + (uint32_t)reg_size;

	return ((uint32_t)start < reg_end) && ((uint32_t)reg_addr < end);
}

/**
 * counts_to_foc_pos() - 将位置 counts（65536 = 1 圈）无溢出拆分为多圈位置结构体 foc_pos_t
 * @total_counts: 总位置计数（单位：count，65536 count/rev）
 *
 * Return: 拆分后的多圈位置结构体（整数圈数 turns + 单圈弧度角 angle）
 */
static foc_pos_t counts_to_foc_pos(int64_t total_counts)
{
	int32_t turns = (int32_t)(total_counts >> 16);
	uint32_t rem = (uint32_t)(total_counts & 0xFFFFLL);
	foc_real_t angle = FOC_FROM_FLOAT((float)rem * KPCD_COUNTS_TO_RAD);

	return foc_pos_make(turns, angle);
}

/**
 * get_cur_scale() - 读取当前寄存器表中的电流换算比例系数
 * @rm: KPCD 寄存器映射表结构体指针
 *
 * Return: 电流换算比例（单位：A/count，非正值时回退默认 0.001 A/count）
 */
static float get_cur_scale(const kpcd_regmap_t *rm)
{
	float s = kpcd_rd_f32(&rm->mem[KPCD_REG_CUR_SCALE]);

	return (s > 1e-9f) ? s : KPCD_DEFAULT_CUR_SCALE;
}

/* ==================== 稀疏默认值表（替代 1.2 KB RAM reg_dft） ==================== */

typedef struct {
	uint16_t offset;
	uint8_t len;
	uint8_t data[4];
} kpcd_dft_entry_t;

/* 仅保存非零默认寄存器，存放于只读常量区（Flash） */
static const kpcd_dft_entry_t k_dft_table[] = {
    {KPCD_REG_MAGIC_CODE, 2U, {0x50U, 0x4BU, 0U, 0U}},	       /* 0x4B50 */
    {KPCD_REG_CONF_VER, 2U, {0x00U, 0x01U, 0U, 0U}},	       /* 0x0100 */
    {KPCD_REG_MAC, 1U, {0xFEU, 0U, 0U, 0U}},		       /* 0xFE */
    {KPCD_REG_BAUD_RATE, 4U, {0x40U, 0x42U, 0x0FU, 0x00U}},    /* 1000000 */
    {KPCD_REG_BUS_IDLE_WAIT, 1U, {10U, 0U, 0U, 0U}},	       /* 10 bit */
    {KPCD_REG_BUS_TX_PERMIT, 2U, {20U, 0U, 0U, 0U}},	       /* 20 bit */
    {KPCD_REG_QXCHG_SET, 4U, {0x50U, 0x01U, 12U, 0U}},	       /* [0x0150, 12] */
    {KPCD_REG_QXCHG_RET, 4U, {0x01U, 0x04U, 1U, 0U}},	       /* [0x0401, 1] */
    {KPCD_REG_QXCHG_RET + 4U, 4U, {0x94U, 0x04U, 4U, 0U}},     /* [0x0494, 4] */
    {KPCD_REG_NOMINAL_VOLTAGE, 2U, {240U, 0U, 0U, 0U}},	       /* 24.0 V */
    {KPCD_REG_CUR_SCALE, 4U, {0x6FU, 0x12U, 0x83U, 0x3AU}},    /* 0.001f */
    {KPCD_REG_VOLTAGE_MIN, 2U, {80U, 0U, 0U, 0U}},	       /* 8.0 V */
    {KPCD_REG_VOLTAGE_MAX, 2U, {0x58U, 0x02U, 0U, 0U}},	       /* 60.0 V */
    {KPCD_REG_VOLTAGE_TMO, 2U, {50U, 0U, 0U, 0U}},	       /* 50 ms */
    {KPCD_REG_TEMP_ERR, 2U, {0xE8U, 0x03U, 0U, 0U}},	       /* 100.0 C */
    {KPCD_REG_TEMP_WARN, 2U, {0x52U, 0x03U, 0U, 0U}},	       /* 85.0 C */
    {KPCD_REG_TP_SPEED, 4U, {0x00U, 0x00U, 0x05U, 0x00U}},     /* 5 rev/s */
    {KPCD_REG_TP_ACCEL_S, 4U, {0x00U, 0x00U, 0x14U, 0x00U}},   /* 20 rev/s^2 */
    {KPCD_REG_TP_ACCEL_E, 4U, {0x00U, 0x00U, 0x14U, 0x00U}},   /* 20 rev/s^2 */
    {KPCD_REG_PID_POS_KP, 4U, {0x00U, 0x00U, 0x70U, 0x41U}},   /* 15.0f */
    {KPCD_REG_PID_SPEED_KP, 4U, {0x9AU, 0x99U, 0x19U, 0x3EU}}, /* 0.15f */
    {KPCD_REG_PID_SPEED_KI, 4U, {0x00U, 0x00U, 0x00U, 0x40U}}, /* 2.0f */
    {KPCD_REG_CUR_LIMIT_MIN, 2U, {0xF0U, 0xD8U, 0U, 0U}},      /* -10000 */
    {KPCD_REG_CUR_LIMIT_MAX, 2U, {0x10U, 0x27U, 0U, 0U}},      /* +10000 */
    {KPCD_REG_PID_IQ_KP, 4U, {0x00U, 0x00U, 0x00U, 0x3FU}},    /* 0.5f */
    {KPCD_REG_PID_IQ_KI, 4U, {0x00U, 0x00U, 0x48U, 0x42U}},    /* 50.0f */
    {KPCD_REG_PID_ID_KP, 4U, {0x00U, 0x00U, 0x00U, 0x3FU}},    /* 0.5f */
    {KPCD_REG_PID_ID_KI, 4U, {0x00U, 0x00U, 0x48U, 0x42U}}     /* 50.0f */
};

/**
 * kpcd_regmap_read_default() - 按稀疏默认值表动态生成指定地址区间的出厂默认寄存器字节
 * @offset: 读取起始寄存器偏移地址
 * @out: 输出缓冲区指针（NULL 或 len 为 0 时直接返回）
 * @len: 待读取的字节长度
 */
void kpcd_regmap_read_default(uint16_t offset, uint8_t *out, size_t len)
{
	size_t i;

	if (out == NULL || len == 0U)
		return;
	memset(out, 0, len);

	for (i = 0U; i < sizeof(k_dft_table) / sizeof(k_dft_table[0]); i++) {
		const kpcd_dft_entry_t *e = &k_dft_table[i];
		uint32_t r_start = offset;
		uint32_t r_end = (uint32_t)offset + (uint32_t)len;
		uint32_t e_start = e->offset;
		uint32_t e_end = (uint32_t)e->offset + (uint32_t)e->len;
		uint32_t ov_start, ov_end;

		if (r_end <= e_start || e_end <= r_start)
			continue;
		ov_start = (r_start > e_start) ? r_start : e_start;
		ov_end = (r_end < e_end) ? r_end : e_end;
		memcpy(&out[ov_start - r_start], &e->data[ov_start - e_start], ov_end - ov_start);
	}
}

/**
 * kpcd_regmap_init() - 初始化 KPCD 寄存器映射表并加载全部出厂默认寄存器值
 * @rm: KPCD 寄存器映射表结构体指针（NULL 时直接返回）
 * @motor: 绑定的电机控制器实例指针
 * @hooks: 绑定的系统/Flash 回调钩子结构体指针
 */
void kpcd_regmap_init(kpcd_regmap_t *rm, foc_motor_t *motor, const kpcd_hooks_t *hooks)
{
	if (rm == NULL)
		return;
	memset(rm, 0, sizeof(*rm));
	rm->motor = motor;
	rm->hooks = hooks;
	kpcd_regmap_read_default(0U, rm->mem, KPCD_REG_MEM_SIZE);
}

/* ==================== 电机遥测 -> 只读寄存器同步 ==================== */

/**
 * sync_faults_and_warn() - 将电机锁存故障位图与温度告警状态同步到 KPCD 只读故障寄存器
 * @rm: KPCD 寄存器映射表结构体指针
 * @tel: 当前电机遥测数据结构体指针
 */
static void sync_faults_and_warn(kpcd_regmap_t *rm, const foc_telemetry_t *tel)
{
	foc_fault_flags_t flt = foc_fault_get_latched(&rm->motor->fault);
	uint8_t ef = 0U;
	uint16_t warn_th = kpcd_rd_u16(&rm->mem[KPCD_REG_TEMP_WARN]);

	if ((flt & FOC_FAULT_OVER_CURRENT) != 0UL)
		ef |= (1U << 0);
	if ((flt & FOC_FAULT_OVER_CURRENT_SLOW) != 0UL)
		ef |= (1U << 1);
	if ((flt & FOC_FAULT_UNDER_VOLTAGE) != 0UL)
		ef |= (1U << 2);
	if ((flt & FOC_FAULT_OVER_VOLTAGE) != 0UL)
		ef |= (1U << 3);
	if ((flt & (FOC_FAULT_STALL | FOC_FAULT_FOLLOW_ERR)) != 0UL)
		ef |= (1U << 4);
	if ((flt & FOC_FAULT_DRV_FAULT) != 0UL)
		ef |= (1U << 6);
	if ((flt & (FOC_FAULT_OVER_TEMP_MOTOR | FOC_FAULT_OVER_TEMP_MOS)) != 0UL)
		ef |= (1U << 7);
	rm->mem[KPCD_REG_ERROR_FLAG] = ef;

	if (warn_th > 0U && (FOC_TO_FLOAT(tel->temp_motor) * 10.0f) >= (float)warn_th)
		rm->mem[KPCD_REG_WARN_FLAG] |= 0x80U;
	else
		rm->mem[KPCD_REG_WARN_FLAG] &= (uint8_t)(~0x80U);
}

/**
 * sync_motion_regs() - 将编码器单圈计数值、多圈位置、速度与梯形规划状态同步到寄存器表
 * @rm: KPCD 寄存器映射表结构体指针
 * @tel: 当前电机遥测数据结构体指针
 */
static void sync_motion_regs(kpcd_regmap_t *rm, const foc_telemetry_t *tel)
{
	uint16_t enc_cnt =
	    (uint16_t)((uint32_t)lrintf(FOC_TO_FLOAT(tel->mech_angle) * KPCD_RAD_TO_COUNTS) &
		       0xFFFFU);
	int32_t raw_pos = (int32_t)((int64_t)tel->mech_turns * 65536LL + (int64_t)enc_cnt);
	int32_t bias_pos = kpcd_rd_i32(&rm->mem[KPCD_REG_BIAS_POS]);
	int32_t meas_spd = (int32_t)lrintf(FOC_TO_FLOAT(tel->mech_speed) * KPCD_RAD_TO_COUNTS);
	int8_t tp_st = -1;

	const foc_traj_t *traj = foc_ctrl_path_get_traj_const(&rm->motor->ctrl);
	foc_real_t traj_vel = (traj != NULL) ? traj->vel : FOC_ZERO;

	kpcd_wr_u16(&rm->mem[KPCD_REG_MEAS_ENCODER], enc_cnt);
	kpcd_wr_i32(&rm->mem[KPCD_REG_MEAS_POS], raw_pos - bias_pos);
	kpcd_wr_i32(&rm->mem[KPCD_REG_MEAS_SPEED], meas_spd);

	if (rm->mem[KPCD_REG_STATE] == KPCD_STATE_TP_PROFILE)
		tp_st = (foc_abs(traj_vel) > FOC_R(0.01)) ? 1 : 0;
	rm->mem[KPCD_REG_TP_STATE] = (uint8_t)tp_st;
	kpcd_wr_i32(&rm->mem[KPCD_REG_TP_VEL_OUT],
		    (int32_t)lrintf(FOC_TO_FLOAT(traj_vel) * KPCD_RAD_TO_COUNTS));
}

/**
 * sync_electrical_and_hall_regs() -
 * 将相电流、母线电压电流、电角度、温度与线性霍尔原始值同步到寄存器表
 * @rm: KPCD 寄存器映射表结构体指针
 * @tel: 当前电机遥测数据结构体指针
 */
static void sync_electrical_and_hall_regs(kpcd_regmap_t *rm, const foc_telemetry_t *tel)
{
	float cur_scale = get_cur_scale(rm);
	uint16_t e_ang =
	    (uint16_t)((uint32_t)lrintf(FOC_TO_FLOAT(tel->elec_angle) * KPCD_RAD_TO_COUNTS) &
		       0xFFFFU);

	kpcd_wr_i16(&rm->mem[KPCD_REG_MEAS_IQ], clamp_i16(FOC_TO_FLOAT(tel->i_dq.q) / cur_scale));
	kpcd_wr_i16(&rm->mem[KPCD_REG_MEAS_ID], clamp_i16(FOC_TO_FLOAT(tel->i_dq.d) / cur_scale));
	kpcd_wr_i16(&rm->mem[KPCD_REG_BUS_CURRENT],
		    clamp_i16(FOC_TO_FLOAT(tel->i_bus_est) / cur_scale));
	kpcd_wr_u16(&rm->mem[KPCD_REG_TGT_ELEC_ANGLE], e_ang);
	kpcd_wr_i16(&rm->mem[KPCD_REG_BUS_VOLTAGE], clamp_i16(FOC_TO_FLOAT(tel->v_bus) * 10.0f));
	kpcd_wr_i16(&rm->mem[KPCD_REG_MOTOR_TEMP],
		    clamp_i16(FOC_TO_FLOAT(tel->temp_motor) * 10.0f));

	if (rm->linear_hall != NULL) {
		uint16_t h_ang =
		    (uint16_t)((uint32_t)lrintf(FOC_TO_FLOAT(rm->linear_hall->hall_angle) *
						KPCD_RAD_TO_COUNTS) &
			       0xFFFFU);

		kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_ANGLE], h_ang);
		kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_A], rm->linear_hall->raw_a);
		kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_B], rm->linear_hall->raw_b);
		kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_C], rm->linear_hall->raw_c);
	}
}

/**
 * kpcd_regmap_sync_from_motor() - 原子抓取电机遥测快照并刷新全部只读状态寄存器
 * @rm: KPCD 寄存器映射表结构体指针（NULL 或未绑定电机时直接返回）
 */
void kpcd_regmap_sync_from_motor(kpcd_regmap_t *rm)
{
	foc_telemetry_t tel;

	if (rm == NULL || rm->motor == NULL)
		return;
	/* 通过临界区原子抓取遥测快照，避免多圈计数与角度撕裂 */
	foc_controller_get_telemetry(rm->motor, &tel);
	sync_faults_and_warn(rm, &tel);
	sync_motion_regs(rm, &tel);
	sync_electrical_and_hall_regs(rm, &tel);
}

/**
 * kpcd_regmap_sync_config_from_motor() - 将控制器当前环路增益、限幅、规划与保护阈值回填到配置寄存器
 * @rm: KPCD 寄存器映射表结构体指针（NULL 或未绑定电机时直接返回）
 */
void kpcd_regmap_sync_config_from_motor(kpcd_regmap_t *rm)
{
	const foc_motor_t *m;
	const foc_traj_t *traj;
	foc_real_t kp = FOC_ZERO, ki = FOC_ZERO;
	float cur_scale;

	if (rm == NULL || rm->motor == NULL)
		return;

	m = rm->motor;
	cur_scale = get_cur_scale(rm);

	foc_ctrl_path_get_pos_gains(&m->ctrl, &kp, &ki);
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_POS_KP], FOC_TO_FLOAT(kp));
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_POS_KI], FOC_TO_FLOAT(ki));

	foc_ctrl_path_get_speed_gains(&m->ctrl, &kp, &ki);
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_SPEED_KP], FOC_TO_FLOAT(kp));
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_SPEED_KI], FOC_TO_FLOAT(ki));

	foc_ctrl_path_get_current_gains(&m->ctrl, true, &kp, &ki);
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_IQ_KP], FOC_TO_FLOAT(kp));
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_IQ_KI], FOC_TO_FLOAT(ki));

	foc_ctrl_path_get_current_gains(&m->ctrl, false, &kp, &ki);
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_ID_KP], FOC_TO_FLOAT(kp));
	kpcd_wr_f32(&rm->mem[KPCD_REG_PID_ID_KI], FOC_TO_FLOAT(ki));

	kpcd_wr_i16(&rm->mem[KPCD_REG_CUR_LIMIT_MIN],
		    clamp_i16(-FOC_TO_FLOAT(m->param.i_max) / cur_scale));
	kpcd_wr_i16(&rm->mem[KPCD_REG_CUR_LIMIT_MAX],
		    clamp_i16(FOC_TO_FLOAT(m->param.i_max) / cur_scale));

	traj = foc_ctrl_path_get_traj_const(&m->ctrl);
	if (traj != NULL) {
		kpcd_wr_u32(&rm->mem[KPCD_REG_TP_SPEED],
			    (uint32_t)lrintf(FOC_TO_FLOAT(traj->max_vel) * KPCD_RAD_TO_COUNTS));
		kpcd_wr_u32(&rm->mem[KPCD_REG_TP_ACCEL_S],
			    (uint32_t)lrintf(FOC_TO_FLOAT(traj->max_accel) * KPCD_RAD_TO_COUNTS));
		kpcd_wr_u32(&rm->mem[KPCD_REG_TP_ACCEL_E],
			    (uint32_t)lrintf(FOC_TO_FLOAT(traj->max_decel) * KPCD_RAD_TO_COUNTS));
	}

	kpcd_wr_u16(&rm->mem[KPCD_REG_OCP_FAST],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->monitor.cfg.i_over_limit) / cur_scale));
	kpcd_wr_u16(&rm->mem[KPCD_REG_OCP_SLOW],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->monitor.cfg.i_slow_limit) / cur_scale));
	kpcd_wr_u16(&rm->mem[KPCD_REG_VOLTAGE_MIN],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->monitor.cfg.v_bus_min) * 10.0f));
	kpcd_wr_u16(&rm->mem[KPCD_REG_VOLTAGE_MAX],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->monitor.cfg.v_bus_max) * 10.0f));
	kpcd_wr_u16(&rm->mem[KPCD_REG_TEMP_ERR],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->monitor.cfg.temp_motor_max) * 10.0f));
#if FOC_ENABLE_COMP
	rm->mem[KPCD_REG_ANTICOG_EN] = m->comp.anticog.enabled ? 1U : 0U;
	kpcd_wr_u16(&rm->mem[KPCD_REG_ANTICOG_MAX_IQ],
		    (uint16_t)clamp_i16(FOC_TO_FLOAT(m->comp.anticog.max_iq) / cur_scale));
	kpcd_wr_u16(&rm->mem[KPCD_REG_ANTICOG_CRC], m->comp.anticog.table_crc);
#endif
}

/* ==================== 寄存器写入 -> 控制器实时生效 ==================== */

/**
 * clamp_pos_input() - 按软限位寄存器 [pos_in_min, pos_in_max] 对目标位置计数进行限幅
 * @rm: KPCD 寄存器映射表结构体指针
 * @pos_cnt: 输入目标位置计数（单位：count，65536 count/rev）
 *
 * Return: 经软限位钳位后的目标位置计数（pos_in_min >= pos_in_max 时原样返回）
 */
static int32_t clamp_pos_input(const kpcd_regmap_t *rm, int32_t pos_cnt)
{
	int32_t pos_min = kpcd_rd_i32(&rm->mem[KPCD_REG_POS_IN_MIN]);
	int32_t pos_max = kpcd_rd_i32(&rm->mem[KPCD_REG_POS_IN_MAX]);

	if (pos_min < pos_max) {
		if (pos_cnt < pos_min)
			return pos_min;
		if (pos_cnt > pos_max)
			return pos_max;
	}
	return pos_cnt;
}

/**
 * apply_system_and_calib_regs() - 处理保存配置、重启、电角度零偏、清故障与零点/编码器校准寄存器写入
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 本次写入的起始寄存器偏移地址
 * @len: 本次写入的字节长度
 */
static void apply_system_and_calib_regs(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	if (range_overlaps(offset, len, KPCD_REG_SAVE_CONF, 1U) &&
	    rm->mem[KPCD_REG_SAVE_CONF] == 1U) {
		rm->mem[KPCD_REG_SAVE_CONF] = 0U;
		if (rm->hooks != NULL && rm->hooks->on_save_conf != NULL)
			rm->hooks->on_save_conf(rm->hooks->ctx);
	}

	if (range_overlaps(offset, len, KPCD_REG_DO_REBOOT, 1U) &&
	    rm->mem[KPCD_REG_DO_REBOOT] != 0U) {
		uint8_t mode = rm->mem[KPCD_REG_DO_REBOOT];

		rm->mem[KPCD_REG_DO_REBOOT] = 0U;
		if (rm->defer_post_ack) {
			rm->pending_reboot = mode;
		} else if (rm->hooks != NULL && rm->hooks->on_reboot != NULL) {
			rm->hooks->on_reboot(rm->hooks->ctx, mode);
		}
	}

	/* 总线地址 (0x000F) 与波特率 (0x0010..0x0013) 硬件动态生效回调 */
	if (range_overlaps(offset, len, KPCD_REG_MAC, 1U) ||
	    range_overlaps(offset, len, KPCD_REG_BAUD_RATE, 4U)) {
		if (rm->defer_post_ack) {
			rm->pending_bus_cfg = true;
		} else if (rm->hooks != NULL && rm->hooks->on_bus_cfg_changed != NULL) {
			rm->hooks->on_bus_cfg_changed(rm->hooks->ctx, rm->mem[KPCD_REG_MAC],
						      kpcd_rd_u32(&rm->mem[KPCD_REG_BAUD_RATE]));
		}
	}

	/* 电角度零偏实时同步 (0x00F2 bias_encoder) */
	if (range_overlaps(offset, len, KPCD_REG_BIAS_ENCODER, 2U)) {
		foc_real_t off_rad = FOC_FROM_FLOAT(
		    (float)kpcd_rd_u16(&rm->mem[KPCD_REG_BIAS_ENCODER]) * KPCD_COUNTS_TO_RAD);

		if (rm->encoder != NULL)
			foc_encoder_set_calibration(rm->encoder, rm->encoder->cfg.direction,
						    off_rad);
		if (rm->linear_hall != NULL)
			foc_linear_hall_set_calibration(rm->linear_hall,
							rm->linear_hall->cfg.direction, off_rad);
	}

	if (rm->motor == NULL)
		return;

	if (range_overlaps(offset, len, KPCD_REG_ERROR_FLAG, 1U) &&
	    rm->mem[KPCD_REG_ERROR_FLAG] == 0U)
		(void)foc_clear_fault(rm->motor);

	if (range_overlaps(offset, len, KPCD_REG_POS_CALI, 1U)) {
		uint8_t cmd = rm->mem[KPCD_REG_POS_CALI];

		rm->mem[KPCD_REG_POS_CALI] = 0U;
		if (cmd == 0x80U) {
			int32_t meas, bias;

			kpcd_regmap_sync_from_motor(rm);
			meas = kpcd_rd_i32(&rm->mem[KPCD_REG_MEAS_POS]);
			bias = kpcd_rd_i32(&rm->mem[KPCD_REG_BIAS_POS]);
			kpcd_wr_i32(&rm->mem[KPCD_REG_BIAS_POS], bias + meas);
			kpcd_wr_i32(&rm->mem[KPCD_REG_TGT_POS],
				    kpcd_rd_i32(&rm->mem[KPCD_REG_TGT_POS]) - meas);
			kpcd_wr_i32(&rm->mem[KPCD_REG_TP_POS],
				    kpcd_rd_i32(&rm->mem[KPCD_REG_TP_POS]) - meas);
		} else if (cmd == 0x01U && rm->hooks != NULL &&
			   rm->hooks->on_encoder_cali != NULL) {
			rm->hooks->on_encoder_cali(rm->hooks->ctx);
		}
	}
}

/**
 * apply_hall_and_anticog_regs() - 处理线性霍尔标定/量程及齿槽转矩补偿使能与参数寄存器写入
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 本次写入的起始寄存器偏移地址
 * @len: 本次写入的字节长度
 */
static void apply_hall_and_anticog_regs(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	if (rm->linear_hall != NULL) {
		if (range_overlaps(offset, len, KPCD_REG_HALL_CALI, 1U)) {
			if (rm->mem[KPCD_REG_HALL_CALI] == 1U) {
				foc_linear_hall_cali_start(rm->linear_hall);
			} else if (rm->linear_hall->cali_active &&
				   foc_linear_hall_cali_stop(rm->linear_hall)) {
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_A_RANGE],
					    rm->linear_hall->cfg.range_a[0]);
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_A_RANGE + 2U],
					    rm->linear_hall->cfg.range_a[1]);
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_B_RANGE],
					    rm->linear_hall->cfg.range_b[0]);
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_B_RANGE + 2U],
					    rm->linear_hall->cfg.range_b[1]);
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_C_RANGE],
					    rm->linear_hall->cfg.range_c[0]);
				kpcd_wr_u16(&rm->mem[KPCD_REG_HALL_C_RANGE + 2U],
					    rm->linear_hall->cfg.range_c[1]);
			}
		}
		if (range_overlaps(offset, len, KPCD_REG_HALL_A_RANGE, 12U)) {
			uint16_t ra[2] = {kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_A_RANGE]),
					  kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_A_RANGE + 2U])};
			uint16_t rb[2] = {kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_B_RANGE]),
					  kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_B_RANGE + 2U])};
			uint16_t rc[2] = {kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_C_RANGE]),
					  kpcd_rd_u16(&rm->mem[KPCD_REG_HALL_C_RANGE + 2U])};

			foc_linear_hall_set_ranges(rm->linear_hall, ra, rb, rc);
		}
	}

	if (rm->motor != NULL && range_overlaps(offset, len, KPCD_REG_ANTICOG_EN, 8U)) {
		float cur_scale = get_cur_scale(rm);
		uint16_t max_iq_cnt = kpcd_rd_u16(&rm->mem[KPCD_REG_ANTICOG_MAX_IQ]);
		uint32_t key = foc_controller_lock(rm->motor);

		rm->motor->comp.anticog.enabled = (rm->mem[KPCD_REG_ANTICOG_EN] != 0U);
		rm->motor->comp.anticog.max_iq = FOC_FROM_FLOAT((float)max_iq_cnt * cur_scale);
		rm->motor->comp.anticog.ratio_vq = kpcd_rd_u16(&rm->mem[KPCD_REG_ANTICOG_RATIO_VQ]);
		kpcd_wr_u16(&rm->mem[KPCD_REG_ANTICOG_CRC], rm->motor->comp.anticog.table_crc);
		foc_controller_unlock(rm->motor, key);
	}
}

/**
 * apply_protection_regs() - 将写入的过流、母线过欠压、堵转与过温保护阈值同步到安全巡检器
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 本次写入的起始寄存器偏移地址
 * @len: 本次写入的字节长度
 */
static void apply_protection_regs(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	foc_monitor_cfg_t *mc;
	float cur_scale;
	uint32_t key;

	if (rm->motor == NULL || !range_overlaps(offset, len, KPCD_REG_OCP_FAST, 22U))
		return;

	mc = &rm->motor->monitor.cfg;
	cur_scale = get_cur_scale(rm);
	key = foc_controller_lock(rm->motor);
	if (range_overlaps(offset, len, KPCD_REG_OCP_FAST, 2U))
		mc->i_over_limit =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_OCP_FAST]) * cur_scale);
	if (range_overlaps(offset, len, KPCD_REG_OCP_SLOW, 2U))
		mc->i_slow_limit =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_OCP_SLOW]) * cur_scale);
	if (range_overlaps(offset, len, KPCD_REG_OCP_SLOW_TMO, 2U))
		mc->i_slow_time_s =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_OCP_SLOW_TMO]) * 0.001f);
	if (range_overlaps(offset, len, KPCD_REG_VOLTAGE_MIN, 2U))
		mc->v_bus_min =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_VOLTAGE_MIN]) * 0.1f);
	if (range_overlaps(offset, len, KPCD_REG_VOLTAGE_MAX, 2U))
		mc->v_bus_max =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_VOLTAGE_MAX]) * 0.1f);
	if (range_overlaps(offset, len, KPCD_REG_VOLTAGE_TMO, 2U))
		mc->voltage_time_s =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_VOLTAGE_TMO]) * 0.001f);
	if (range_overlaps(offset, len, KPCD_REG_STALL_SPEED, 2U))
		mc->stall_speed_th = FOC_FROM_FLOAT(
		    (float)kpcd_rd_u16(&rm->mem[KPCD_REG_STALL_SPEED]) * KPCD_COUNTS_TO_RAD);
	if (range_overlaps(offset, len, KPCD_REG_STALL_TMO, 2U))
		mc->stall_time_s =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_STALL_TMO]) * 0.001f);
	if (range_overlaps(offset, len, KPCD_REG_TEMP_ERR, 2U))
		mc->temp_motor_max =
		    FOC_FROM_FLOAT((float)kpcd_rd_u16(&rm->mem[KPCD_REG_TEMP_ERR]) * 0.1f);
	foc_controller_unlock(rm->motor, key);
}

/**
 * apply_pid_and_imp_regs() - 将写入的三环 PID 增益、输出限幅与阻抗控制刚度阻尼参数下发至控制器
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 本次写入的起始寄存器偏移地址
 * @len: 本次写入的字节长度
 */
static void apply_pid_and_imp_regs(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	foc_motor_t *m = rm->motor;
	float cur_scale;
	uint32_t key;

	if (m == NULL ||
	    !range_overlaps(offset, len, KPCD_REG_PID_POS_KP, 0x0250U - KPCD_REG_PID_POS_KP))
		return;

	cur_scale = get_cur_scale(rm);
	key = foc_controller_lock(m);
	if (range_overlaps(offset, len, KPCD_REG_PID_POS_KP, 8U)) {
		foc_ctrl_path_set_pos_gains(
		    &m->ctrl, FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_POS_KP])),
		    FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_POS_KI])));
	}

	if (range_overlaps(offset, len, KPCD_REG_PID_POS_OUT_MIN, 8U)) {
		int32_t pos_out_min = kpcd_rd_i32(&rm->mem[KPCD_REG_PID_POS_OUT_MIN]);
		int32_t pos_out_max = kpcd_rd_i32(&rm->mem[KPCD_REG_PID_POS_OUT_MAX]);

		if (pos_out_min < pos_out_max) {
			foc_ctrl_path_set_pos_speed_limits(
			    &m->ctrl, FOC_FROM_FLOAT((float)pos_out_min * KPCD_COUNTS_TO_RAD),
			    FOC_FROM_FLOAT((float)pos_out_max * KPCD_COUNTS_TO_RAD));
		}
	}

	if (range_overlaps(offset, len, KPCD_REG_PID_SPEED_KP, 8U)) {
		foc_ctrl_path_set_speed_gains(
		    &m->ctrl, FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_SPEED_KP])),
		    FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_SPEED_KI])));
	}

	if (range_overlaps(offset, len, KPCD_REG_CUR_LIMIT_MIN, 4U)) {
		int16_t cur_min = kpcd_rd_i16(&rm->mem[KPCD_REG_CUR_LIMIT_MIN]);
		int16_t cur_max = kpcd_rd_i16(&rm->mem[KPCD_REG_CUR_LIMIT_MAX]);

		if (cur_min < cur_max) {
			foc_ctrl_path_set_current_limits(
			    &m->ctrl, FOC_FROM_FLOAT((float)cur_min * cur_scale),
			    FOC_FROM_FLOAT((float)cur_max * cur_scale));
		}
	}

	if (range_overlaps(offset, len, KPCD_REG_PID_IQ_KP, 8U)) {
		foc_ctrl_path_set_current_gains(
		    &m->ctrl, true, FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_IQ_KP])),
		    FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_IQ_KI])));
	}

	if (range_overlaps(offset, len, KPCD_REG_PID_ID_KP, 8U)) {
		foc_ctrl_path_set_current_gains(
		    &m->ctrl, false, FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_ID_KP])),
		    FOC_FROM_FLOAT(kpcd_rd_f32(&rm->mem[KPCD_REG_PID_ID_KI])));
	}
	foc_controller_unlock(m, key);

	if (range_overlaps(offset, len, KPCD_REG_IMP_KP, 8U)) {
		float imp_kp_si =
		    kpcd_rd_f32(&rm->mem[KPCD_REG_IMP_KP]) * cur_scale * KPCD_RAD_TO_COUNTS;
		float imp_kd_si =
		    kpcd_rd_f32(&rm->mem[KPCD_REG_IMP_KD]) * cur_scale * KPCD_RAD_TO_COUNTS;

		foc_set_impedance(m, FOC_FROM_FLOAT(imp_kp_si), FOC_FROM_FLOAT(imp_kd_si),
				  m->target_iq_ff);
	}
}

/**
 * apply_tp_state_and_targets() - 处理梯形规划参数、运行模式切换及位置/速度/电流/电压目标下发
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 本次写入的起始寄存器偏移地址
 * @len: 本次写入的字节长度
 */
static void apply_tp_state_and_targets(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	foc_motor_t *m = rm->motor;
	foc_traj_t *traj;
	float cur_scale;

	if (m == NULL)
		return;
	traj = foc_ctrl_path_get_traj(&m->ctrl);
	cur_scale = get_cur_scale(rm);

	/* 梯形规划器参数与最大跟随误差 (0x0150..0x0163) */
	if (range_overlaps(offset, len, KPCD_REG_TP_POS, 20U)) {
		uint32_t key = foc_controller_lock(m);

		if (traj != NULL && range_overlaps(offset, len, KPCD_REG_TP_SPEED, 4U)) {
			float tp_spd =
			    (float)kpcd_rd_u32(&rm->mem[KPCD_REG_TP_SPEED]) * KPCD_COUNTS_TO_RAD;

			if (tp_spd > 0.0f)
				traj->max_vel = FOC_FROM_FLOAT(tp_spd);
		}
		if (traj != NULL && range_overlaps(offset, len, KPCD_REG_TP_ACCEL_S, 4U)) {
			float tp_acc_s =
			    (float)kpcd_rd_u32(&rm->mem[KPCD_REG_TP_ACCEL_S]) * KPCD_COUNTS_TO_RAD;

			if (tp_acc_s > 0.0f)
				traj->max_accel = FOC_FROM_FLOAT(tp_acc_s);
		}
		if (traj != NULL && range_overlaps(offset, len, KPCD_REG_TP_ACCEL_E, 4U)) {
			float tp_acc_e =
			    (float)kpcd_rd_u32(&rm->mem[KPCD_REG_TP_ACCEL_E]) * KPCD_COUNTS_TO_RAD;

			if (tp_acc_e > 0.0f)
				traj->max_decel = FOC_FROM_FLOAT(tp_acc_e);
		}
		if (range_overlaps(offset, len, KPCD_REG_TP_MAX_ERR, 4U)) {
			float tp_err =
			    (float)kpcd_rd_u32(&rm->mem[KPCD_REG_TP_MAX_ERR]) * KPCD_COUNTS_TO_RAD;

			m->monitor.cfg.tp_max_err = FOC_FROM_FLOAT(tp_err);
		}
		foc_controller_unlock(m, key);
		if (range_overlaps(offset, len, KPCD_REG_TP_POS, 4U) &&
		    rm->mem[KPCD_REG_STATE] == KPCD_STATE_TP_PROFILE) {
			int32_t tp_cnt =
			    clamp_pos_input(rm, kpcd_rd_i32(&rm->mem[KPCD_REG_TP_POS]));
			int32_t bias = kpcd_rd_i32(&rm->mem[KPCD_REG_BIAS_POS]);
			foc_pos_t tgt = counts_to_foc_pos((int64_t)tp_cnt + (int64_t)bias);

			foc_set_target_pos_mt(m, &tgt);
		}
	}

	/* 运行模式切换 (0x0400) */
	if (range_overlaps(offset, len, KPCD_REG_STATE, 1U)) {
		uint8_t st = rm->mem[KPCD_REG_STATE];

		rm->mem[KPCD_REG_ERROR_FLAG2] &= (uint8_t)(~(1U << 4));
		switch (st) {
		case KPCD_STATE_IDLE:
			foc_disable(m);
			break;
		case KPCD_STATE_OPENLOOP_V:
			(void)foc_set_mode(m, FOC_MODE_VOLTAGE_DQ);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_CURRENT:
			(void)foc_set_mode(m, FOC_MODE_TORQUE_IQ);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_SPEED:
			(void)foc_set_mode(m, FOC_MODE_SPEED);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_POSITION:
			if (traj != NULL)
				traj->enabled = false;
			(void)foc_set_mode(m, FOC_MODE_POSITION);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_TP_PROFILE:
			if (traj != NULL)
				traj->enabled = true;
			(void)foc_set_mode(m, FOC_MODE_POSITION);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_IMPEDANCE:
			(void)foc_set_mode(m, FOC_MODE_IMPEDANCE);
			(void)foc_enable(m);
			break;
		default:
			break;
		}
	}

	/* 直接目标值下发 (0x0440..0x0454) */
	if (range_overlaps(offset, len, KPCD_REG_TGT_POS, 20U)) {
		int32_t bias = kpcd_rd_i32(&rm->mem[KPCD_REG_BIAS_POS]);

		if (range_overlaps(offset, len, KPCD_REG_TGT_POS, 4U) &&
		    rm->mem[KPCD_REG_STATE] != KPCD_STATE_TP_PROFILE) {
			int32_t cnt = clamp_pos_input(rm, kpcd_rd_i32(&rm->mem[KPCD_REG_TGT_POS]));
			foc_pos_t tgt = counts_to_foc_pos((int64_t)cnt + (int64_t)bias);

			foc_set_target_pos_mt(m, &tgt);
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_SPEED, 4U) &&
		    rm->mem[KPCD_REG_STATE] != KPCD_STATE_TP_PROFILE) {
			int32_t spd = kpcd_rd_i32(&rm->mem[KPCD_REG_TGT_SPEED]);

			foc_set_target_speed(m, FOC_FROM_FLOAT((float)spd * KPCD_COUNTS_TO_RAD));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_IQ, 2U)) {
			int16_t iq = kpcd_rd_i16(&rm->mem[KPCD_REG_TGT_IQ]);

			foc_set_target_iq(m, FOC_FROM_FLOAT((float)iq * cur_scale));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_VQ, 4U)) {
			float vbus = FOC_TO_FLOAT(m->tel.v_bus);
			float vq =
			    ((float)kpcd_rd_i16(&rm->mem[KPCD_REG_TGT_VQ]) / 32768.0f) * vbus;
			float vd =
			    ((float)kpcd_rd_i16(&rm->mem[KPCD_REG_TGT_VD]) / 32768.0f) * vbus;

			foc_set_target_voltage_dq(m, FOC_FROM_FLOAT(vd), FOC_FROM_FLOAT(vq));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_IQ_FF, 2U)) {
			float iq_ff = (float)kpcd_rd_i16(&rm->mem[KPCD_REG_TGT_IQ_FF]) * cur_scale;

			foc_set_impedance(m, m->imp_kp, m->imp_kd, FOC_FROM_FLOAT(iq_ff));
		}
	}
}

/**
 * kpcd_regmap_apply_write() - 按写入地址区间分派执行各类寄存器生效动作（系统/传感器/保护/PID/目标）
 * @rm: KPCD 寄存器映射表结构体指针
 * @offset: 写入起始寄存器偏移地址
 * @len: 写入字节长度（0 时直接返回）
 */
void kpcd_regmap_apply_write(kpcd_regmap_t *rm, uint16_t offset, size_t len)
{
	if (rm == NULL || len == 0U)
		return;
	apply_system_and_calib_regs(rm, offset, len);
	apply_hall_and_anticog_regs(rm, offset, len);
	apply_protection_regs(rm, offset, len);
	apply_pid_and_imp_regs(rm, offset, len);
	apply_tp_state_and_targets(rm, offset, len);
}

/**
 * kpcd_regmap_flush_deferred() - 派发写寄存器应答发出后延迟的总线改参（MAC/波特率）与软复位钩子
 * @rm: KPCD 寄存器映射表结构体指针
 */
void kpcd_regmap_flush_deferred(kpcd_regmap_t *rm)
{
	if (rm == NULL)
		return;

	if (rm->pending_bus_cfg) {
		rm->pending_bus_cfg = false;
		if (rm->hooks != NULL && rm->hooks->on_bus_cfg_changed != NULL) {
			rm->hooks->on_bus_cfg_changed(rm->hooks->ctx, rm->mem[KPCD_REG_MAC],
						      kpcd_rd_u32(&rm->mem[KPCD_REG_BAUD_RATE]));
		}
	}

	if (rm->pending_reboot != 0U) {
		uint8_t mode = rm->pending_reboot;

		rm->pending_reboot = 0U;
		if (rm->hooks != NULL && rm->hooks->on_reboot != NULL)
			rm->hooks->on_reboot(rm->hooks->ctx, mode);
	}
}
