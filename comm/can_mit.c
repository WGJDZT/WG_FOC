/*
 * can_mit.c - 机器人关节电机 CAN 8 字节 MIT 运控协议编解码实现（纯 C99，零动态分配）
 */

#include "comm/can_mit.h"
#include <string.h>

#if FOC_ENABLE_CAN_MIT

/**
 * float_to_uint_bits() - 将连续浮点物理量按线性量程量化为无符号定宽整数
 * @x: 输入物理量
 * @x_min: 量程下限
 * @x_max: 量程上限
 * @bits: 量化位宽（12 或 16）
 *
 * Return: 限幅量化后的无符号整数编码值
 */
static uint32_t float_to_uint_bits(float x, float x_min, float x_max, uint8_t bits)
{
	float span = x_max - x_min;
	uint32_t max_val = (1UL << bits) - 1UL;
	float norm;

	if (span <= 1e-6f)
		return 0U;
	if (x < x_min)
		x = x_min;
	else if (x > x_max)
		x = x_max;
	norm = (x - x_min) / span;
	return (uint32_t)(norm * (float)max_val + 0.5f);
}

/**
 * uint_bits_to_float() - 将无符号定宽整数编码按线性量程反量化为连续浮点物理量
 * @x_int: 无符号整数编码值
 * @x_min: 量程下限
 * @x_max: 量程上限
 * @bits: 量化位宽（12 或 16）
 *
 * Return: 反量化后的物理量浮点值
 */
static float uint_bits_to_float(uint32_t x_int, float x_min, float x_max, uint8_t bits)
{
	uint32_t max_val = (1UL << bits) - 1UL;

	if (x_int > max_val)
		x_int = max_val;
	return ((float)x_int * (x_max - x_min)) / (float)max_val + x_min;
}

/**
 * foc_can_mit_default_cfg() - 初始化标准 MIT 运控协议默认物理量程与转矩常数配置
 * @cfg: MIT 协议配置结构体指针（NULL 时直接返回）
 * @motor_id: 本机 CAN 节点 ID（回传于反馈帧第 0 字节）
 * @kt: 电机转矩常数 Kt（单位：N*m/A，<= 0 时默认按 0.1 N*m/A 处理）
 */
void foc_can_mit_default_cfg(foc_can_mit_cfg_t *cfg, uint8_t motor_id, float kt)
{
	if (cfg == NULL)
		return;
	cfg->motor_id = motor_id;
	cfg->p_min = -12.5f;
	cfg->p_max = 12.5f;
	cfg->v_min = -30.0f;
	cfg->v_max = 30.0f;
	cfg->kp_min = 0.0f;
	cfg->kp_max = 500.0f;
	cfg->kd_min = 0.0f;
	cfg->kd_max = 5.0f;
	cfg->t_min = -18.0f;
	cfg->t_max = 18.0f;
	cfg->kt = (kt > 1e-4f) ? kt : 0.1f;
}

/**
 * foc_can_mit_pack_cmd() - 将 MIT 运控物理量指令按大端位序打包为 8 字节 CAN 负载
 * @cfg: MIT 协议量程配置指针
 * @cmd: 待发送的 MIT 目标指令结构体指针
 * @data: 输出的 8 字节 CAN 数据缓冲区
 */
void foc_can_mit_pack_cmd(const foc_can_mit_cfg_t *cfg, const foc_can_mit_cmd_t *cmd,
			  uint8_t data[8])
{
	uint32_t p_int, v_int, kp_int, kd_int, t_int;

	if (cfg == NULL || cmd == NULL || data == NULL)
		return;

	p_int = float_to_uint_bits(cmd->pos_rad, cfg->p_min, cfg->p_max, 16U);
	v_int = float_to_uint_bits(cmd->vel_rad_s, cfg->v_min, cfg->v_max, 12U);
	kp_int = float_to_uint_bits(cmd->kp_nm_rad, cfg->kp_min, cfg->kp_max, 12U);
	kd_int = float_to_uint_bits(cmd->kd_nm_s_rad, cfg->kd_min, cfg->kd_max, 12U);
	t_int = float_to_uint_bits(cmd->torque_ff_nm, cfg->t_min, cfg->t_max, 12U);

	data[0] = (uint8_t)(p_int >> 8);
	data[1] = (uint8_t)(p_int & 0xFFU);
	data[2] = (uint8_t)(v_int >> 4);
	data[3] = (uint8_t)(((v_int & 0x0FU) << 4) | ((kp_int >> 8) & 0x0FU));
	data[4] = (uint8_t)(kp_int & 0xFFU);
	data[5] = (uint8_t)(kd_int >> 4);
	data[6] = (uint8_t)(((kd_int & 0x0FU) << 4) | ((t_int >> 8) & 0x0FU));
	data[7] = (uint8_t)(t_int & 0xFFU);
}

/**
 * foc_can_mit_unpack_cmd() - 解析 8 字节 MIT CAN 接收帧（支持特殊控制命令与阻抗指令）
 * @cfg: MIT 协议量程配置指针
 * @data: 收到的 8 字节 CAN 负载
 * @cmd_out: 输出的解码物理量指令指针（仅返回 FOC_CAN_MIT_FRAME_CONTROL 时写入）
 *
 * Return: 解析识别出的 MIT 帧类型枚举值
 */
foc_can_mit_frame_type_t foc_can_mit_unpack_cmd(const foc_can_mit_cfg_t *cfg, const uint8_t data[8],
						foc_can_mit_cmd_t *cmd_out)
{
	uint32_t p_int, v_int, kp_int, kd_int, t_int;
	bool is_special = true;
	int i;

	if (cfg == NULL || data == NULL)
		return FOC_CAN_MIT_FRAME_INVALID;

	for (i = 0; i < 7; i++) {
		if (data[i] != 0xFFU) {
			is_special = false;
			break;
		}
	}
	if (is_special) {
		if (data[7] == 0xFCU)
			return FOC_CAN_MIT_FRAME_ENABLE;
		if (data[7] == 0xFDU)
			return FOC_CAN_MIT_FRAME_DISABLE;
		if (data[7] == 0xFEU)
			return FOC_CAN_MIT_FRAME_SET_ZERO;
		return FOC_CAN_MIT_FRAME_INVALID;
	}

	if (cmd_out == NULL)
		return FOC_CAN_MIT_FRAME_CONTROL;

	p_int = ((uint32_t)data[0] << 8) | (uint32_t)data[1];
	v_int = ((uint32_t)data[2] << 4) | ((uint32_t)data[3] >> 4);
	kp_int = (((uint32_t)data[3] & 0x0FU) << 8) | (uint32_t)data[4];
	kd_int = ((uint32_t)data[5] << 4) | ((uint32_t)data[6] >> 4);
	t_int = (((uint32_t)data[6] & 0x0FU) << 8) | (uint32_t)data[7];

	cmd_out->pos_rad = uint_bits_to_float(p_int, cfg->p_min, cfg->p_max, 16U);
	cmd_out->vel_rad_s = uint_bits_to_float(v_int, cfg->v_min, cfg->v_max, 12U);
	cmd_out->kp_nm_rad = uint_bits_to_float(kp_int, cfg->kp_min, cfg->kp_max, 12U);
	cmd_out->kd_nm_s_rad = uint_bits_to_float(kd_int, cfg->kd_min, cfg->kd_max, 12U);
	cmd_out->torque_ff_nm = uint_bits_to_float(t_int, cfg->t_min, cfg->t_max, 12U);
	return FOC_CAN_MIT_FRAME_CONTROL;
}

/**
 * foc_can_mit_pack_feedback() - 将电机实时位置、速度、力矩与热/故障状态打包为 8 字节 MIT 反馈帧
 * @cfg: MIT 协议量程配置指针
 * @pos_rad: 当前机械角位置（单位：rad）
 * @vel_rad_s: 当前机械角速度（单位：rad/s）
 * @torque_nm: 当前估算输出力矩（单位：N*m）
 * @temp_mos_c: 当前功率管温度（单位：deg C，限幅至 [0, 255]）
 * @fault_code: 当前故障码低 8 位摘要
 * @data: 输出的 8 字节 CAN 反馈帧缓冲区
 */
void foc_can_mit_pack_feedback(const foc_can_mit_cfg_t *cfg, float pos_rad, float vel_rad_s,
			       float torque_nm, float temp_mos_c, uint8_t fault_code,
			       uint8_t data[8])
{
	uint32_t p_int, v_int, t_int;
	int temp_i;

	if (cfg == NULL || data == NULL)
		return;

	p_int = float_to_uint_bits(pos_rad, cfg->p_min, cfg->p_max, 16U);
	v_int = float_to_uint_bits(vel_rad_s, cfg->v_min, cfg->v_max, 12U);
	t_int = float_to_uint_bits(torque_nm, cfg->t_min, cfg->t_max, 12U);

	temp_i = (int)(temp_mos_c + 0.5f);
	if (temp_i < 0)
		temp_i = 0;
	else if (temp_i > 255)
		temp_i = 255;

	data[0] = cfg->motor_id;
	data[1] = (uint8_t)(p_int >> 8);
	data[2] = (uint8_t)(p_int & 0xFFU);
	data[3] = (uint8_t)(v_int >> 4);
	data[4] = (uint8_t)(((v_int & 0x0FU) << 4) | ((t_int >> 8) & 0x0FU));
	data[5] = (uint8_t)(t_int & 0xFFU);
	data[6] = (uint8_t)temp_i;
	data[7] = fault_code;
}

/**
 * foc_can_mit_handle_motor() - 解析 MIT 接收帧并一站式驱动 foc_motor_t 阻抗控制与生成状态反馈帧
 * @cfg: MIT 协议配置指针（含节点 ID、量程与转矩常数 Kt）
 * @motor: 单轴 FOC 总控实例指针
 * @rx_data: 接收到的 8 字节 CAN 负载
 * @tx_data: 输出的 8 字节 CAN 反馈帧（NULL 时跳过打包）
 *
 * Return: 识别并执行的 MIT 帧类型
 */
foc_can_mit_frame_type_t foc_can_mit_handle_motor(const foc_can_mit_cfg_t *cfg, foc_motor_t *motor,
						  const uint8_t rx_data[8], uint8_t tx_data[8])
{
	foc_can_mit_cmd_t cmd;
	foc_can_mit_frame_type_t ftype;
	foc_telemetry_t tel;
	float inv_kt, pos_rad, vel_rad_s, torque_nm;

	if (cfg == NULL || motor == NULL || rx_data == NULL)
		return FOC_CAN_MIT_FRAME_INVALID;

	ftype = foc_can_mit_unpack_cmd(cfg, rx_data, &cmd);
	inv_kt = (cfg->kt > 1e-4f) ? (1.0f / cfg->kt) : 10.0f;

	if (ftype == FOC_CAN_MIT_FRAME_ENABLE) {
		(void)foc_set_mode(motor, FOC_MODE_IMPEDANCE);
		(void)foc_enable(motor);
	} else if (ftype == FOC_CAN_MIT_FRAME_DISABLE) {
		foc_disable(motor);
	} else if (ftype == FOC_CAN_MIT_FRAME_CONTROL) {
		/* 将物理 SI 单位（N*m, N*m/rad）通过 Kt 换算为控制器 q 轴电流单位（A, A/rad） */
		(void)foc_set_mode(motor, FOC_MODE_IMPEDANCE);
		foc_set_target_pos(motor, FOC_FROM_FLOAT(cmd.pos_rad));
		foc_set_target_speed(motor, FOC_FROM_FLOAT(cmd.vel_rad_s));
		foc_set_impedance(motor, FOC_FROM_FLOAT(cmd.kp_nm_rad * inv_kt),
				  FOC_FROM_FLOAT(cmd.kd_nm_s_rad * inv_kt),
				  FOC_FROM_FLOAT(cmd.torque_ff_nm * inv_kt));
	}

	if (tx_data != NULL) {
		foc_controller_get_telemetry(motor, &tel);
		pos_rad = (float)tel.mech_turns * 6.2831853f + FOC_TO_FLOAT(tel.mech_angle);
		vel_rad_s = FOC_TO_FLOAT(tel.mech_speed);
		torque_nm = FOC_TO_FLOAT(tel.i_dq.q) * cfg->kt;
		foc_can_mit_pack_feedback(
		    cfg, pos_rad, vel_rad_s, torque_nm, FOC_TO_FLOAT(tel.temp_mos),
		    (uint8_t)(foc_fault_get_latched(&motor->fault) & 0xFFUL), tx_data);
	}
	return ftype;
}

#else
typedef int foc_can_mit_disabled_t;
#endif /* FOC_ENABLE_CAN_MIT */
