/*
 * foc_protocol.c - KPCD Rev4.4 串口协议实现（端口 0x01/0x05/0x06/0x08/0x09/0x0A）
 */

#include "foc_protocol.h"
#include <math.h>
#include <string.h>
#include "foc_math.h"

#define KPCD_COUNTS_PER_REV (65536.0f)
#define KPCD_TWO_PI_F (6.28318530717958647692f)
#define KPCD_RAD_TO_COUNTS (KPCD_COUNTS_PER_REV / KPCD_TWO_PI_F)
#define KPCD_COUNTS_TO_RAD (KPCD_TWO_PI_F / KPCD_COUNTS_PER_REV)
#define KPCD_DEFAULT_CUR_SCALE (0.001f) /* 默认 1 mA / count */

/* 小端字节序读写辅助函数 */
static uint16_t rd_u16(const uint8_t *b)
{
	return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8U));
}

static int16_t rd_i16(const uint8_t *b)
{
	return (int16_t)rd_u16(b);
}

static uint32_t rd_u32(const uint8_t *b)
{
	return ((uint32_t)b[0]) | ((uint32_t)b[1] << 8U) | ((uint32_t)b[2] << 16U) |
	       ((uint32_t)b[3] << 24U);
}

static int32_t rd_i32(const uint8_t *b)
{
	return (int32_t)rd_u32(b);
}

static float rd_f32(const uint8_t *b)
{
	uint32_t u = rd_u32(b);
	float f = 0.0f;

	memcpy(&f, &u, sizeof(f));
	return f;
}

static void wr_u16(uint8_t *b, uint16_t v)
{
	b[0] = (uint8_t)(v & 0xFFU);
	b[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static void wr_i16(uint8_t *b, int16_t v)
{
	wr_u16(b, (uint16_t)v);
}

static void wr_u32(uint8_t *b, uint32_t v)
{
	b[0] = (uint8_t)(v & 0xFFU);
	b[1] = (uint8_t)((v >> 8U) & 0xFFU);
	b[2] = (uint8_t)((v >> 16U) & 0xFFU);
	b[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static void wr_i32(uint8_t *b, int32_t v)
{
	wr_u32(b, (uint32_t)v);
}

static void wr_f32(uint8_t *b, float v)
{
	uint32_t u = 0U;

	memcpy(&u, &v, sizeof(u));
	wr_u32(b, u);
}

static int16_t clamp_i16(float x)
{
	if (x > 32767.0f)
		return 32767;
	if (x < -32768.0f)
		return -32768;
	return (int16_t)lrintf(x);
}

uint16_t kpcd_crc16(const uint8_t *data, size_t len)
{
	uint16_t crc = 0xFFFFU;
	size_t i;

	for (i = 0U; i < len; i++) {
		uint8_t b;

		crc ^= (uint16_t)data[i];
		for (b = 0U; b < 8U; b++) {
			if ((crc & 0x0001U) != 0U)
				crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
			else
				crc = (uint16_t)(crc >> 1U);
		}
	}
	return crc;
}

static void kpcd_send_frame(foc_protocol_t *p, uint8_t dst_mac, uint8_t src_port, uint8_t dst_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t frame[KPCD_MAX_FRAME_LEN];
	size_t body_len;
	uint16_t crc;

	if (p == NULL || p->comm.ops == NULL || p->comm.ops->send == NULL)
		return;
	if (payload_len > KPCD_MAX_PAYLOAD_LEN)
		return;

	frame[0] = p->mac;
	frame[1] = dst_mac;
	frame[2] = (uint8_t)(payload_len + 2U);
	frame[3] = (uint8_t)(src_port & 0x7FU);
	frame[4] = (uint8_t)(dst_port & 0x7FU);
	if (payload != NULL && payload_len > 0U)
		memcpy(&frame[5], payload, payload_len);

	body_len = 5U + payload_len;
	crc = kpcd_crc16(frame, body_len);
	wr_u16(&frame[body_len], crc);
	(void)p->comm.ops->send(p->comm.ctx, frame, body_len + 2U);
}

/* 组装端口 05 返回状态字节 ret_8（bit7 全局报错，bit6 全局告警，bit3:0 命令错误码） */
static uint8_t kpcd_build_ret8(const foc_protocol_t *p, uint8_t err_code)
{
	uint8_t ret = (uint8_t)(err_code & 0x0FU);

	if (p->reg_mem[KPCD_REG_ERROR_FLAG] != 0U || p->reg_mem[KPCD_REG_ERROR_FLAG2] != 0U)
		ret |= 0x80U;
	if (p->reg_mem[KPCD_REG_WARN_FLAG] != 0U)
		ret |= 0x40U;
	return ret;
}

/* 将电机实时遥测数据同步刷新到只读寄存器区 */
static void sync_motor_to_regs(foc_protocol_t *p)
{
	const foc_motor_t *m;
	float cur_scale, mech_ang;
	foc_fault_flags_t flt;
	uint8_t ef = 0U;
	uint16_t warn_th, enc_cnt, e_ang;
	int32_t raw_pos, bias_pos, meas_pos, meas_spd;
	int8_t tp_st = -1;

	if (p->motor == NULL)
		return;
	m = p->motor;
	cur_scale = rd_f32(&p->reg_mem[KPCD_REG_CUR_SCALE]);
	if (cur_scale <= 1e-9f)
		cur_scale = KPCD_DEFAULT_CUR_SCALE;

	/* 映射故障管理器标志位到 KPCD error_flag (0x0401) */
	flt = foc_fault_get_latched(&m->fault);
	if ((flt & FOC_FAULT_OVER_CURRENT) != 0UL)
		ef |= (1U << 0);
	if ((flt & FOC_FAULT_UNDER_VOLTAGE) != 0UL)
		ef |= (1U << 2);
	if ((flt & FOC_FAULT_OVER_VOLTAGE) != 0UL)
		ef |= (1U << 3);
	if ((flt & FOC_FAULT_STALL) != 0UL)
		ef |= (1U << 4);
	if ((flt & FOC_FAULT_DRV_FAULT) != 0UL)
		ef |= (1U << 6);
	if ((flt & (FOC_FAULT_OVER_TEMP_MOTOR | FOC_FAULT_OVER_TEMP_MOS)) != 0UL)
		ef |= (1U << 7);
	p->reg_mem[KPCD_REG_ERROR_FLAG] = ef;

	/* 高温警告标志 (0x0403 bit7) */
	warn_th = rd_u16(&p->reg_mem[KPCD_REG_TEMP_WARN]);
	if (warn_th > 0U && (FOC_TO_FLOAT(m->tel.temp_motor) * 10.0f) >= (float)warn_th)
		p->reg_mem[KPCD_REG_WARN_FLAG] |= 0x80U;
	else
		p->reg_mem[KPCD_REG_WARN_FLAG] &= (uint8_t)(~0x80U);

	/* 位置与转速换算为 counts（65536 = 1 圈） */
	mech_ang = FOC_TO_FLOAT(m->tel.mech_angle);
	enc_cnt = (uint16_t)((uint32_t)lrintf(mech_ang * KPCD_RAD_TO_COUNTS) & 0xFFFFU);
	raw_pos = (int32_t)((int64_t)m->tel.mech_turns * 65536LL + (int64_t)enc_cnt);
	bias_pos = rd_i32(&p->reg_mem[KPCD_REG_BIAS_POS]);
	meas_pos = raw_pos - bias_pos;
	meas_spd = (int32_t)lrintf(FOC_TO_FLOAT(m->tel.mech_speed) * KPCD_RAD_TO_COUNTS);

	wr_u16(&p->reg_mem[KPCD_REG_MEAS_ENCODER], enc_cnt);
	wr_i32(&p->reg_mem[KPCD_REG_MEAS_POS], meas_pos);
	wr_i32(&p->reg_mem[KPCD_REG_MEAS_SPEED], meas_spd);

	/* d/q 轴电流、电角度、母线电压与温度遥测 */
	wr_i16(&p->reg_mem[KPCD_REG_MEAS_IQ], clamp_i16(FOC_TO_FLOAT(m->tel.i_dq.q) / cur_scale));
	wr_i16(&p->reg_mem[KPCD_REG_MEAS_ID], clamp_i16(FOC_TO_FLOAT(m->tel.i_dq.d) / cur_scale));

	e_ang = (uint16_t)((uint32_t)lrintf(FOC_TO_FLOAT(m->tel.elec_angle) * KPCD_RAD_TO_COUNTS) &
			   0xFFFFU);
	wr_u16(&p->reg_mem[KPCD_REG_TGT_ELEC_ANGLE], e_ang);

	wr_i16(&p->reg_mem[KPCD_REG_BUS_VOLTAGE], clamp_i16(FOC_TO_FLOAT(m->tel.v_bus) * 10.0f));
	wr_i16(&p->reg_mem[KPCD_REG_MOTOR_TEMP],
	       clamp_i16(FOC_TO_FLOAT(m->tel.temp_motor) * 10.0f));

	/* 梯形规划器运行状态与输出速度 */
	if (p->reg_mem[KPCD_REG_STATE] == KPCD_STATE_TP_PROFILE)
		tp_st = (foc_abs(m->speed_pos_loop.traj.vel) > FOC_R(0.01)) ? 1 : 0;
	p->reg_mem[KPCD_REG_TP_STATE] = (uint8_t)tp_st;
	wr_i32(&p->reg_mem[KPCD_REG_TP_VEL_OUT],
	       (int32_t)lrintf(FOC_TO_FLOAT(m->speed_pos_loop.traj.vel) * KPCD_RAD_TO_COUNTS));

	/* 线性霍尔磁角度与三路原始值遥测 (0x0480..0x0486) */
	if (p->linear_hall != NULL) {
		uint16_t h_ang =
		    (uint16_t)((uint32_t)lrintf(FOC_TO_FLOAT(p->linear_hall->hall_angle) *
						KPCD_RAD_TO_COUNTS) &
			       0xFFFFU);

		wr_u16(&p->reg_mem[KPCD_REG_HALL_ANGLE], h_ang);
		wr_u16(&p->reg_mem[KPCD_REG_HALL_A], p->linear_hall->raw_a);
		wr_u16(&p->reg_mem[KPCD_REG_HALL_B], p->linear_hall->raw_b);
		wr_u16(&p->reg_mem[KPCD_REG_HALL_C], p->linear_hall->raw_c);
	}
}

static bool range_overlaps(uint16_t start, size_t len, uint16_t reg_addr, size_t reg_size)
{
	uint32_t end = (uint32_t)start + (uint32_t)len;
	uint32_t reg_end = (uint32_t)reg_addr + (uint32_t)reg_size;

	return ((uint32_t)start < reg_end) && ((uint32_t)reg_addr < end);
}

/* 寄存器写入后同步生效到 foc_motor_t 控制器与平台回调 */
static void apply_reg_write_side_effects(foc_protocol_t *p, uint16_t offset, size_t len)
{
	foc_motor_t *m;
	float cur_scale;

	if (range_overlaps(offset, len, KPCD_REG_SAVE_CONF, 1U) &&
	    p->reg_mem[KPCD_REG_SAVE_CONF] == 1U) {
		p->reg_mem[KPCD_REG_SAVE_CONF] = 0U;
		if (p->hooks.on_save_conf != NULL)
			p->hooks.on_save_conf(p->hooks.ctx);
	}

	if (range_overlaps(offset, len, KPCD_REG_DO_REBOOT, 1U) &&
	    p->reg_mem[KPCD_REG_DO_REBOOT] != 0U) {
		uint8_t mode = p->reg_mem[KPCD_REG_DO_REBOOT];

		p->reg_mem[KPCD_REG_DO_REBOOT] = 0U;
		if (p->hooks.on_reboot != NULL)
			p->hooks.on_reboot(p->hooks.ctx, mode);
	}

	/* 线性霍尔范围标定启停 (0x00B0) 与标定范围写入 (0x00B2..0x00BD) */
	if (p->linear_hall != NULL) {
		if (range_overlaps(offset, len, KPCD_REG_HALL_CALI, 1U)) {
			if (p->reg_mem[KPCD_REG_HALL_CALI] == 1U) {
				foc_linear_hall_cali_start(p->linear_hall);
			} else if (p->linear_hall->cali_active) {
				if (foc_linear_hall_cali_stop(p->linear_hall)) {
					wr_u16(&p->reg_mem[KPCD_REG_HALL_A_RANGE],
					       p->linear_hall->cfg.range_a[0]);
					wr_u16(&p->reg_mem[KPCD_REG_HALL_A_RANGE + 2U],
					       p->linear_hall->cfg.range_a[1]);
					wr_u16(&p->reg_mem[KPCD_REG_HALL_B_RANGE],
					       p->linear_hall->cfg.range_b[0]);
					wr_u16(&p->reg_mem[KPCD_REG_HALL_B_RANGE + 2U],
					       p->linear_hall->cfg.range_b[1]);
					wr_u16(&p->reg_mem[KPCD_REG_HALL_C_RANGE],
					       p->linear_hall->cfg.range_c[0]);
					wr_u16(&p->reg_mem[KPCD_REG_HALL_C_RANGE + 2U],
					       p->linear_hall->cfg.range_c[1]);
				}
			}
		}
		if (range_overlaps(offset, len, KPCD_REG_HALL_A_RANGE, 12U)) {
			uint16_t ra[2] = {rd_u16(&p->reg_mem[KPCD_REG_HALL_A_RANGE]),
					  rd_u16(&p->reg_mem[KPCD_REG_HALL_A_RANGE + 2U])};
			uint16_t rb[2] = {rd_u16(&p->reg_mem[KPCD_REG_HALL_B_RANGE]),
					  rd_u16(&p->reg_mem[KPCD_REG_HALL_B_RANGE + 2U])};
			uint16_t rc[2] = {rd_u16(&p->reg_mem[KPCD_REG_HALL_C_RANGE]),
					  rd_u16(&p->reg_mem[KPCD_REG_HALL_C_RANGE + 2U])};

			foc_linear_hall_set_ranges(p->linear_hall, ra, rb, rc);
		}
	}

	if (p->motor == NULL)
		return;

	m = p->motor;
	cur_scale = rd_f32(&p->reg_mem[KPCD_REG_CUR_SCALE]);
	if (cur_scale <= 1e-9f)
		cur_scale = KPCD_DEFAULT_CUR_SCALE;

	/* error_flag 写 0 清除锁存故障 */
	if (range_overlaps(offset, len, KPCD_REG_ERROR_FLAG, 1U) &&
	    p->reg_mem[KPCD_REG_ERROR_FLAG] == 0U) {
		(void)foc_clear_fault(m);
	}

	/* 消齿槽转矩配置同步 (0x00E0..0x00E6) */
	if (range_overlaps(offset, len, KPCD_REG_ANTICOG_EN, 8U)) {
		uint16_t max_iq_cnt = rd_u16(&p->reg_mem[KPCD_REG_ANTICOG_MAX_IQ]);

		m->comp.anticog.enabled = (p->reg_mem[KPCD_REG_ANTICOG_EN] != 0U);
		m->comp.anticog.max_iq = FOC_FROM_FLOAT((float)max_iq_cnt * cur_scale);
		m->comp.anticog.ratio_vq = rd_u16(&p->reg_mem[KPCD_REG_ANTICOG_RATIO_VQ]);
		wr_u16(&p->reg_mem[KPCD_REG_ANTICOG_CRC], m->comp.anticog.table_crc);
	}

	/* 位置设零 (0x80) 与编码器电角度零偏校准 (0x01) */
	if (range_overlaps(offset, len, KPCD_REG_POS_CALI, 1U)) {
		uint8_t cmd = p->reg_mem[KPCD_REG_POS_CALI];

		p->reg_mem[KPCD_REG_POS_CALI] = 0U;
		if (cmd == 0x80U) {
			int32_t meas, bias;

			sync_motor_to_regs(p);
			meas = rd_i32(&p->reg_mem[KPCD_REG_MEAS_POS]);
			bias = rd_i32(&p->reg_mem[KPCD_REG_BIAS_POS]);
			wr_i32(&p->reg_mem[KPCD_REG_BIAS_POS], bias + meas);
			wr_i32(&p->reg_mem[KPCD_REG_TGT_POS],
			       rd_i32(&p->reg_mem[KPCD_REG_TGT_POS]) - meas);
			wr_i32(&p->reg_mem[KPCD_REG_TP_POS],
			       rd_i32(&p->reg_mem[KPCD_REG_TP_POS]) - meas);
		} else if (cmd == 0x01U && p->hooks.on_encoder_cali != NULL) {
			p->hooks.on_encoder_cali(p->hooks.ctx);
		}
	}

	/* 保护阈值更新 */
	if (range_overlaps(offset, len, KPCD_REG_OCP_FAST, 22U)) {
		uint16_t ocp = rd_u16(&p->reg_mem[KPCD_REG_OCP_FAST]);

		m->monitor.cfg.i_over_limit = FOC_FROM_FLOAT((float)ocp * cur_scale);
		m->monitor.cfg.v_bus_min =
		    FOC_FROM_FLOAT((float)rd_u16(&p->reg_mem[KPCD_REG_VOLTAGE_MIN]) * 0.1f);
		m->monitor.cfg.v_bus_max =
		    FOC_FROM_FLOAT((float)rd_u16(&p->reg_mem[KPCD_REG_VOLTAGE_MAX]) * 0.1f);
		m->monitor.cfg.temp_motor_max =
		    FOC_FROM_FLOAT((float)rd_u16(&p->reg_mem[KPCD_REG_TEMP_ERR]) * 0.1f);
		m->monitor.cfg.stall_speed_th = FOC_FROM_FLOAT(
		    (float)rd_u16(&p->reg_mem[KPCD_REG_STALL_SPEED]) * KPCD_COUNTS_TO_RAD);
		m->monitor.cfg.stall_time_s =
		    FOC_FROM_FLOAT((float)rd_u16(&p->reg_mem[KPCD_REG_STALL_TMO]) * 0.001f);
	}

	/* 三环 PID 参数、输出限幅与阻抗增益更新 */
	if (range_overlaps(offset, len, KPCD_REG_PID_POS_KP, 0x0250U - KPCD_REG_PID_POS_KP)) {
		int32_t pos_out_min = rd_i32(&p->reg_mem[KPCD_REG_PID_POS_OUT_MIN]);
		int32_t pos_out_max = rd_i32(&p->reg_mem[KPCD_REG_PID_POS_OUT_MAX]);
		int16_t cur_min = rd_i16(&p->reg_mem[KPCD_REG_CUR_LIMIT_MIN]);
		int16_t cur_max = rd_i16(&p->reg_mem[KPCD_REG_CUR_LIMIT_MAX]);
		float imp_kp_si, imp_kd_si, iq_ff_si;

		foc_pid_set_gains(&m->speed_pos_loop.pid_pos,
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_POS_KP])),
				  FOC_ZERO, FOC_ZERO);
		if (pos_out_min < pos_out_max) {
			foc_pid_set_limits(&m->speed_pos_loop.pid_pos,
					   FOC_FROM_FLOAT((float)pos_out_min * KPCD_COUNTS_TO_RAD),
					   FOC_FROM_FLOAT((float)pos_out_max * KPCD_COUNTS_TO_RAD));
		}

		foc_pid_set_gains(&m->speed_pos_loop.pid_speed,
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_SPEED_KP])),
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_SPEED_KI])),
				  FOC_ZERO);
		if (cur_min < cur_max) {
			foc_pid_set_limits(&m->speed_pos_loop.pid_speed,
					   FOC_FROM_FLOAT((float)cur_min * cur_scale),
					   FOC_FROM_FLOAT((float)cur_max * cur_scale));
		}

		foc_pid_set_gains(&m->current_loop.pid_iq,
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_IQ_KP])),
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_IQ_KI])),
				  FOC_ZERO);
		foc_pid_set_gains(&m->current_loop.pid_id,
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_ID_KP])),
				  FOC_FROM_FLOAT(rd_f32(&p->reg_mem[KPCD_REG_PID_ID_KI])),
				  FOC_ZERO);

		/* 阻抗增益由 counts 单位换算为物理单位 A/rad 与 A/(rad/s) */
		imp_kp_si = rd_f32(&p->reg_mem[KPCD_REG_IMP_KP]) * cur_scale * KPCD_RAD_TO_COUNTS;
		imp_kd_si = rd_f32(&p->reg_mem[KPCD_REG_IMP_KD]) * cur_scale * KPCD_RAD_TO_COUNTS;
		iq_ff_si = (float)rd_i16(&p->reg_mem[KPCD_REG_TGT_IQ_FF]) * cur_scale;
		foc_set_impedance(m, FOC_FROM_FLOAT(imp_kp_si), FOC_FROM_FLOAT(imp_kd_si),
				  FOC_FROM_FLOAT(iq_ff_si));
	}

	/* 梯形速度规划参数 (0x0150..0x0160) */
	if (range_overlaps(offset, len, KPCD_REG_TP_POS, 16U)) {
		float tp_spd = (float)rd_u32(&p->reg_mem[KPCD_REG_TP_SPEED]) * KPCD_COUNTS_TO_RAD;
		float tp_acc_s =
		    (float)rd_u32(&p->reg_mem[KPCD_REG_TP_ACCEL_S]) * KPCD_COUNTS_TO_RAD;
		float tp_acc_e =
		    (float)rd_u32(&p->reg_mem[KPCD_REG_TP_ACCEL_E]) * KPCD_COUNTS_TO_RAD;

		if (tp_spd > 0.0f)
			m->speed_pos_loop.traj.max_vel = FOC_FROM_FLOAT(tp_spd);
		if (tp_acc_s > 0.0f)
			m->speed_pos_loop.traj.max_accel = FOC_FROM_FLOAT(tp_acc_s);
		if (tp_acc_e > 0.0f)
			m->speed_pos_loop.traj.max_decel = FOC_FROM_FLOAT(tp_acc_e);

		if (p->reg_mem[KPCD_REG_STATE] == KPCD_STATE_TP_PROFILE) {
			int32_t tp_pos_cnt = rd_i32(&p->reg_mem[KPCD_REG_TP_POS]);
			int32_t pos_min = rd_i32(&p->reg_mem[KPCD_REG_POS_IN_MIN]);
			int32_t pos_max = rd_i32(&p->reg_mem[KPCD_REG_POS_IN_MAX]);
			int32_t bias = rd_i32(&p->reg_mem[KPCD_REG_BIAS_POS]);

			if (pos_min < pos_max) {
				if (tp_pos_cnt < pos_min)
					tp_pos_cnt = pos_min;
				else if (tp_pos_cnt > pos_max)
					tp_pos_cnt = pos_max;
			}
			foc_set_target_pos(
			    m, FOC_FROM_FLOAT((float)(tp_pos_cnt + bias) * KPCD_COUNTS_TO_RAD));
		}
	}

	/* 电机运行模式切换 (0x0400) */
	if (range_overlaps(offset, len, KPCD_REG_STATE, 1U)) {
		uint8_t st = p->reg_mem[KPCD_REG_STATE];

		/* 重新设置 state 时自动清除通讯超时标志 */
		p->reg_mem[KPCD_REG_ERROR_FLAG2] &= (uint8_t)(~(1U << 4));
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
			m->speed_pos_loop.traj.enabled = false;
			(void)foc_set_mode(m, FOC_MODE_POSITION);
			(void)foc_enable(m);
			break;
		case KPCD_STATE_TP_PROFILE:
			m->speed_pos_loop.traj.enabled = true;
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

	/* 直接控制目标值更新 (0x0440..0x0454) */
	if (range_overlaps(offset, len, KPCD_REG_TGT_POS, 20U)) {
		int32_t bias = rd_i32(&p->reg_mem[KPCD_REG_BIAS_POS]);

		if (range_overlaps(offset, len, KPCD_REG_TGT_POS, 4U) &&
		    p->reg_mem[KPCD_REG_STATE] != KPCD_STATE_TP_PROFILE) {
			int32_t pos_cnt = rd_i32(&p->reg_mem[KPCD_REG_TGT_POS]);
			int32_t pos_min = rd_i32(&p->reg_mem[KPCD_REG_POS_IN_MIN]);
			int32_t pos_max = rd_i32(&p->reg_mem[KPCD_REG_POS_IN_MAX]);

			if (pos_min < pos_max) {
				if (pos_cnt < pos_min)
					pos_cnt = pos_min;
				else if (pos_cnt > pos_max)
					pos_cnt = pos_max;
			}
			foc_set_target_pos(
			    m, FOC_FROM_FLOAT((float)(pos_cnt + bias) * KPCD_COUNTS_TO_RAD));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_SPEED, 4U) &&
		    p->reg_mem[KPCD_REG_STATE] != KPCD_STATE_TP_PROFILE) {
			int32_t spd_cnt = rd_i32(&p->reg_mem[KPCD_REG_TGT_SPEED]);

			foc_set_target_speed(m,
					     FOC_FROM_FLOAT((float)spd_cnt * KPCD_COUNTS_TO_RAD));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_IQ, 2U)) {
			int16_t iq_cnt = rd_i16(&p->reg_mem[KPCD_REG_TGT_IQ]);

			foc_set_target_iq(m, FOC_FROM_FLOAT((float)iq_cnt * cur_scale));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_VQ, 4U)) {
			float vbus = FOC_TO_FLOAT(m->tel.v_bus);
			float vq = ((float)rd_i16(&p->reg_mem[KPCD_REG_TGT_VQ]) / 32768.0f) * vbus;
			float vd = ((float)rd_i16(&p->reg_mem[KPCD_REG_TGT_VD]) / 32768.0f) * vbus;

			foc_set_target_voltage_dq(m, FOC_FROM_FLOAT(vd), FOC_FROM_FLOAT(vq));
		}
		if (range_overlaps(offset, len, KPCD_REG_TGT_IQ_FF, 2U)) {
			float iq_ff = (float)rd_i16(&p->reg_mem[KPCD_REG_TGT_IQ_FF]) * cur_scale;

			m->target_iq_ff = FOC_FROM_FLOAT(iq_ff);
		}
	}
}

/* 端口 0x01：基础信息查询与 0x10 条件查找（地址冲突处理） */
static void handle_port_info(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			     const uint8_t *payload, size_t payload_len)
{
	if (payload_len == 0U) {
		p->port05_muted = false;
		kpcd_send_frame(p, src_mac, KPCD_PORT_INFO, src_port, (const uint8_t *)p->info_str,
				strlen(p->info_str));
		return;
	}

	if (payload[0] == 0x10U && payload_len >= 5U) {
		/* 格式：[0x10, max_time_16, mac_start, mac_end, "string"] */
		uint8_t mac_start = payload[3];
		uint8_t mac_end = payload[4];
		size_t str_len = payload_len - 5U;
		bool mac_match = (p->mac >= mac_start) && (p->mac <= mac_end);
		bool str_match = true;

		if (str_len > 0U) {
			char needle[64];
			size_t copy_len =
			    (str_len < sizeof(needle) - 1U) ? str_len : (sizeof(needle) - 1U);

			memcpy(needle, &payload[5], copy_len);
			needle[copy_len] = '\0';
			str_match = (strstr(p->info_str, needle) != NULL);
		}

		if (mac_match && str_match) {
			p->port05_muted = false;
			kpcd_send_frame(p, src_mac, KPCD_PORT_INFO, src_port,
					(const uint8_t *)p->info_str, strlen(p->info_str));
		} else {
			/* 未命中时静音端口 05，直至收到基础查询或匹配查找 */
			p->port05_muted = true;
		}
	}
}

/* 端口 0x05：寄存器读/读默认/写/无回复写 */
static void handle_port_reg(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t subcmd;
	uint16_t offset;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];

	if (p->port05_muted || payload_len < 3U)
		return;

	subcmd = payload[0];
	offset = rd_u16(&payload[1]);
	sync_motor_to_regs(p);

	if (subcmd == KPCD_REG_CMD_READ || subcmd == KPCD_REG_CMD_READ_DFT) {
		uint8_t rlen;
		const uint8_t *src;

		if (payload_len < 4U)
			return;
		rlen = payload[3];
		if ((uint32_t)offset + (uint32_t)rlen > KPCD_REG_MEM_SIZE ||
		    (size_t)rlen + 1U > sizeof(resp)) {
			resp[0] = kpcd_build_ret8(p, 1U);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
			return;
		}
		resp[0] = kpcd_build_ret8(p, 0U);
		src = (subcmd == KPCD_REG_CMD_READ) ? p->reg_mem : p->reg_dft;
		memcpy(&resp[1], &src[offset], rlen);
		kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, (size_t)rlen + 1U);
	} else if (subcmd == KPCD_REG_CMD_WRITE || subcmd == KPCD_REG_CMD_WRITE_NR) {
		size_t wlen = payload_len - 3U;
		uint8_t err = 0U;

		if ((uint32_t)offset + wlen > KPCD_REG_MEM_SIZE) {
			err = 1U;
		} else if (wlen > 0U) {
			memcpy(&p->reg_mem[offset], &payload[3], wlen);
			apply_reg_write_side_effects(p, offset, wlen);
		}
		if (subcmd == KPCD_REG_CMD_WRITE) {
			resp[0] = kpcd_build_ret8(p, err);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
		}
	}
}

/* 端口 0x06：单轴/多轴寄存器快速读写（qxchg） */
static void handle_port_qxchg(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			      const uint8_t *payload, size_t payload_len)
{
	bool is_multi = ((src_port & 0x10U) != 0U);
	bool no_reply = ((src_port & 0x08U) != 0U);
	const uint8_t *in_ptr = payload;
	size_t in_rem = payload_len;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];
	size_t resp_len = 0U;
	uint8_t i;

	if (is_multi) {
		uint16_t m_off = rd_u16(&p->reg_mem[KPCD_REG_QXCHG_MCAST]);
		uint8_t m_len = p->reg_mem[KPCD_REG_QXCHG_MCAST + 2U];

		if (m_len == 0U || (size_t)m_off + (size_t)m_len > payload_len) {
			if (!no_reply)
				kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		in_ptr = &payload[m_off];
		in_rem = m_len;
	}

	/* 按 qxchg_set[4] 定义依次写入（支持仅写入前面部分字节） */
	for (i = 0U; i < 4U && in_rem > 0U; i++) {
		const uint8_t *entry = &p->reg_mem[KPCD_REG_QXCHG_SET + (size_t)i * 4U];
		uint16_t reg_off = rd_u16(entry);
		uint16_t reg_len = rd_u16(entry + 2U);
		size_t chunk;

		if (reg_len == 0U)
			break;
		chunk = (in_rem < reg_len) ? in_rem : reg_len;
		if ((uint32_t)reg_off + chunk > KPCD_REG_MEM_SIZE) {
			if (!no_reply)
				kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		memcpy(&p->reg_mem[reg_off], in_ptr, chunk);
		apply_reg_write_side_effects(p, reg_off, chunk);
		in_ptr += chunk;
		in_rem -= chunk;
	}

	if (no_reply)
		return;

	sync_motor_to_regs(p);

	/* 按 qxchg_ret[5] 定义依次拼装返回遥测数据 */
	for (i = 0U; i < 5U; i++) {
		const uint8_t *entry = &p->reg_mem[KPCD_REG_QXCHG_RET + (size_t)i * 4U];
		uint16_t reg_off = rd_u16(entry);
		uint16_t reg_len = rd_u16(entry + 2U);

		if (reg_len == 0U)
			break;
		if ((uint32_t)reg_off + (uint32_t)reg_len > KPCD_REG_MEM_SIZE ||
		    resp_len + (size_t)reg_len > sizeof(resp)) {
			kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		memcpy(&resp[resp_len], &p->reg_mem[reg_off], reg_len);
		resp_len += reg_len;
	}
	kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, resp, resp_len);
}

/* 端口 0x08：IAP Flash 擦除/写入/读取/CRC 校验 */
static void handle_port_iap(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t subcmd;
	uint32_t addr;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];

	if (payload_len < 5U)
		return;
	subcmd = payload[0];
	addr = rd_u32(&payload[1]);

	if (subcmd == KPCD_IAP_CMD_ERASE && payload_len >= 9U) {
		uint32_t elen = rd_u32(&payload[5]);
		foc_err_t err = (p->hooks.flash_erase != NULL)
				    ? p->hooks.flash_erase(p->hooks.ctx, addr, elen)
				    : FOC_ERR_UNSUPPORTED;

		resp[0] = (err == FOC_OK) ? 0U : 1U;
		kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
	} else if (subcmd == KPCD_IAP_CMD_WRITE || subcmd == KPCD_IAP_CMD_WRITE_NR) {
		size_t wlen = payload_len - 5U;
		foc_err_t err = (p->hooks.flash_write != NULL)
				    ? p->hooks.flash_write(p->hooks.ctx, addr, &payload[5], wlen)
				    : FOC_ERR_UNSUPPORTED;

		if (subcmd == KPCD_IAP_CMD_WRITE) {
			resp[0] = (err == FOC_OK) ? 0U : 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
		}
	} else if (subcmd == KPCD_IAP_CMD_READ && payload_len >= 6U) {
		uint8_t rlen = payload[5];
		foc_err_t err;

		if ((size_t)rlen + 1U > sizeof(resp) || p->hooks.flash_read == NULL) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
			return;
		}
		err = p->hooks.flash_read(p->hooks.ctx, addr, &resp[1], rlen);
		if (err != FOC_OK) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
		} else {
			resp[0] = 0U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp,
					(size_t)rlen + 1U);
		}
	} else if (subcmd == KPCD_IAP_CMD_CAL_CRC && payload_len >= 9U) {
		uint32_t rem = rd_u32(&payload[5]);
		uint32_t cur = addr;
		uint16_t crc = 0xFFFFU;
		uint8_t chunk[64];
		bool ok = true;

		if (p->hooks.flash_read == NULL) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
			return;
		}
		while (rem > 0U) {
			size_t n = (rem > sizeof(chunk)) ? sizeof(chunk) : (size_t)rem;
			size_t i;

			if (p->hooks.flash_read(p->hooks.ctx, cur, chunk, n) != FOC_OK) {
				ok = false;
				break;
			}
			for (i = 0U; i < n; i++) {
				uint8_t b;

				crc ^= (uint16_t)chunk[i];
				for (b = 0U; b < 8U; b++) {
					if ((crc & 1U) != 0U)
						crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
					else
						crc = (uint16_t)(crc >> 1U);
				}
			}
			cur += (uint32_t)n;
			rem -= (uint32_t)n;
		}
		if (!ok) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
		} else {
			resp[0] = 0U;
			wr_u16(&resp[1], crc);
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 3U);
		}
	}
}

static void dispatch_frame(foc_protocol_t *p, const uint8_t *frame, size_t total_len)
{
	uint8_t src_mac = frame[0];
	uint8_t dst_mac = frame[1];
	uint8_t len = frame[2];
	uint8_t src_port = frame[3];
	uint8_t dst_port = frame[4];
	const uint8_t *payload = &frame[5];
	size_t payload_len = (size_t)len - 2U;
	bool addr_ok;

	(void)total_len;

	/* 地址过滤：本机单播、广播 (0xFF) 或组播地址 */
	addr_ok = (dst_mac == p->mac) || (dst_mac == KPCD_MAC_BROADCAST) ||
		  (p->multicast_mac != KPCD_MAC_BROADCAST && dst_mac == p->multicast_mac);
	if (!addr_ok)
		return;

	/* 校验 CDNET L0 端口规则：最高位为 0，源端口 >= 0x40，目标功能端口 < 0x40 */
	if ((src_port & 0x80U) != 0U || (dst_port & 0x80U) != 0U || src_port < 0x40U ||
	    dst_port >= 0x40U)
		return;

	p->host_mac = src_mac;
	p->comm_idle_ms = 0U;

	switch (dst_port) {
	case KPCD_PORT_INFO:
		handle_port_info(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_REG:
		handle_port_reg(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_QXCHG:
		handle_port_qxchg(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_IAP:
		handle_port_iap(p, src_mac, src_port, payload, payload_len);
		break;
	default:
		break;
	}
}

static void init_default_reg_table(foc_protocol_t *p)
{
	memset(p->reg_mem, 0, sizeof(p->reg_mem));
	wr_u16(&p->reg_mem[KPCD_REG_MAGIC_CODE], 0x4B50U);
	wr_u16(&p->reg_mem[KPCD_REG_CONF_VER], 0x0100U);
	p->reg_mem[KPCD_REG_CONF_FROM] = 0U;
	p->reg_mem[KPCD_REG_MAC] = KPCD_MAC_SLAVE_DEFAULT;
	wr_u32(&p->reg_mem[KPCD_REG_BAUD_RATE], 1000000UL);
	p->reg_mem[0x001DU] = 10U;	   /* bus_idle_wait_len */
	wr_u16(&p->reg_mem[0x001EU], 20U); /* bus_tx_permit_len */

	/* 默认快速写配置：[0x0150, 12]（tp_pos, tp_speed, tp_accel_s） */
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_SET], KPCD_REG_TP_POS);
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_SET + 2U], 12U);

	/* 默认快速读返回：[0x0401, 1]（error_flag）、[0x0494, 4]（meas_pos） */
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_RET], KPCD_REG_ERROR_FLAG);
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_RET + 2U], 1U);
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_RET + 4U], KPCD_REG_MEAS_POS);
	wr_u16(&p->reg_mem[KPCD_REG_QXCHG_RET + 6U], 4U);

	wr_u16(&p->reg_mem[KPCD_REG_NOMINAL_VOLTAGE], 240U); /* 24.0 V */
	wr_f32(&p->reg_mem[KPCD_REG_CUR_SCALE], KPCD_DEFAULT_CUR_SCALE);

	wr_u16(&p->reg_mem[KPCD_REG_VOLTAGE_MIN], 80U);	 /* 8.0 V */
	wr_u16(&p->reg_mem[KPCD_REG_VOLTAGE_MAX], 600U); /* 60.0 V */
	wr_u16(&p->reg_mem[KPCD_REG_TEMP_ERR], 1000U);	 /* 100.0 C */
	wr_u16(&p->reg_mem[KPCD_REG_TEMP_WARN], 850U);	 /* 85.0 C */

	wr_u32(&p->reg_mem[KPCD_REG_TP_SPEED], 327680UL);    /* 5 圈/秒 */
	wr_u32(&p->reg_mem[KPCD_REG_TP_ACCEL_S], 1310720UL); /* 20 圈/秒^2 */
	wr_u32(&p->reg_mem[KPCD_REG_TP_ACCEL_E], 1310720UL);

	wr_f32(&p->reg_mem[KPCD_REG_PID_POS_KP], 15.0f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_SPEED_KP], 0.15f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_SPEED_KI], 2.0f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_IQ_KP], 0.5f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_IQ_KI], 50.0f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_ID_KP], 0.5f);
	wr_f32(&p->reg_mem[KPCD_REG_PID_ID_KI], 50.0f);
	wr_i16(&p->reg_mem[KPCD_REG_CUR_LIMIT_MIN], -10000);
	wr_i16(&p->reg_mem[KPCD_REG_CUR_LIMIT_MAX], 10000);

	memcpy(p->reg_dft, p->reg_mem, sizeof(p->reg_mem));
}

void foc_protocol_init(foc_protocol_t *proto, foc_comm_if_t comm, foc_motor_t *motor)
{
	if (proto == NULL)
		return;
	memset(proto, 0, sizeof(*proto));
	proto->comm = comm;
	proto->motor = motor;
	proto->mac = KPCD_MAC_SLAVE_DEFAULT;
	proto->multicast_mac = KPCD_MAC_BROADCAST;
	proto->host_mac = KPCD_MAC_HOST_DEFAULT;
	(void)strncpy(proto->info_str, "M: wgfoc; S: 00000001; HW: v1.0; BL: v1.0; SW: v1.0",
		      sizeof(proto->info_str) - 1U);
	init_default_reg_table(proto);
}

void foc_protocol_set_linear_hall(foc_protocol_t *proto, foc_linear_hall_t *lh)
{
	if (proto == NULL)
		return;
	proto->linear_hall = lh;
	if (lh != NULL) {
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_A_RANGE], lh->cfg.range_a[0]);
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_A_RANGE + 2U], lh->cfg.range_a[1]);
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_B_RANGE], lh->cfg.range_b[0]);
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_B_RANGE + 2U], lh->cfg.range_b[1]);
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_C_RANGE], lh->cfg.range_c[0]);
		wr_u16(&proto->reg_mem[KPCD_REG_HALL_C_RANGE + 2U], lh->cfg.range_c[1]);
	}
}

void foc_protocol_set_info(foc_protocol_t *proto, const char *info_str)
{
	if (proto == NULL || info_str == NULL)
		return;
	(void)strncpy(proto->info_str, info_str, sizeof(proto->info_str) - 1U);
	proto->info_str[sizeof(proto->info_str) - 1U] = '\0';
}

void foc_protocol_set_hooks(foc_protocol_t *proto, const kpcd_hooks_t *hooks)
{
	if (proto == NULL || hooks == NULL)
		return;
	proto->hooks = *hooks;
}

/* 从流缓冲区中逐帧解析并校核 Modbus CRC-16 */
static void try_parse_rx_buffer(foc_protocol_t *p)
{
	while (p->rx_len >= 7U) {
		uint8_t len = p->rx_buf[2];
		size_t total;
		uint16_t calc_crc, recv_crc;

		if (len < 2U || len > 253U) {
			memmove(p->rx_buf, &p->rx_buf[1], p->rx_len - 1U);
			p->rx_len--;
			continue;
		}
		total = (size_t)len + 5U;
		if (p->rx_len < total)
			break;

		calc_crc = kpcd_crc16(p->rx_buf, total - 2U);
		recv_crc = rd_u16(&p->rx_buf[total - 2U]);
		if (calc_crc == recv_crc) {
			size_t rem = p->rx_len - total;

			dispatch_frame(p, p->rx_buf, total);
			if (rem > 0U)
				memmove(p->rx_buf, &p->rx_buf[total], rem);
			p->rx_len = rem;
		} else {
			/* CRC 校验失败时右移 1 字节重新寻找帧头 */
			memmove(p->rx_buf, &p->rx_buf[1], p->rx_len - 1U);
			p->rx_len--;
		}
	}
}

void foc_protocol_feed_bytes(foc_protocol_t *proto, const uint8_t *data, size_t len)
{
	size_t idx = 0U;

	if (proto == NULL || data == NULL || len == 0U)
		return;
	while (idx < len) {
		size_t space = sizeof(proto->rx_buf) - proto->rx_len;
		size_t take;

		if (space == 0U) {
			proto->rx_len = 0U;
			space = sizeof(proto->rx_buf);
		}
		take = ((len - idx) < space) ? (len - idx) : space;
		memcpy(&proto->rx_buf[proto->rx_len], &data[idx], take);
		proto->rx_len += take;
		idx += take;
		try_parse_rx_buffer(proto);
	}
}

void foc_protocol_poll(foc_protocol_t *proto)
{
	uint8_t tmp[64];
	size_t n;

	if (proto == NULL)
		return;
	sync_motor_to_regs(proto);
	if (proto->comm.ops == NULL || proto->comm.ops->recv == NULL)
		return;
	n = proto->comm.ops->recv(proto->comm.ctx, tmp, sizeof(tmp));
	if (n > 0U)
		foc_protocol_feed_bytes(proto, tmp, n);
}

void foc_protocol_tick_ms(foc_protocol_t *proto, uint32_t elapsed_ms)
{
	uint16_t tmo;

	if (proto == NULL || elapsed_ms == 0U)
		return;
	tmo = rd_u16(&proto->reg_mem[KPCD_REG_COMM_TMO]);
	if (tmo == 0U) {
		proto->comm_idle_ms = 0U;
		return;
	}
	proto->comm_idle_ms += elapsed_ms;
	if (proto->comm_idle_ms >= (uint32_t)tmo) {
		proto->reg_mem[KPCD_REG_ERROR_FLAG2] |= (1U << 4);
		proto->reg_mem[KPCD_REG_STATE] = KPCD_STATE_IDLE;
		if (proto->motor != NULL)
			foc_disable(proto->motor);
	}
}

void kpcd_send_debug_print(foc_protocol_t *proto, const char *text)
{
	size_t n;

	if (proto == NULL || text == NULL || proto->reg_mem[KPCD_REG_DBG_EN] == 0U)
		return;
	n = strlen(text);
	if (n > KPCD_MAX_PAYLOAD_LEN)
		n = KPCD_MAX_PAYLOAD_LEN;
	kpcd_send_frame(proto, proto->host_mac, 0x40U, KPCD_PORT_DBG_PRINT, (const uint8_t *)text,
			n);
}

void kpcd_send_waveform(foc_protocol_t *proto, uint8_t wave_index, const uint8_t *payload,
			size_t payload_len)
{
	uint8_t src_port;

	if (proto == NULL || payload == NULL || payload_len == 0U ||
	    proto->reg_mem[KPCD_REG_DBG_RAW_EN] == 0U)
		return;
	src_port = (uint8_t)(0x40U | (wave_index & 0x0FU));
	kpcd_send_frame(proto, proto->host_mac, src_port, KPCD_PORT_DBG_WAVE, payload, payload_len);
}
