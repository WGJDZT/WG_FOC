/*
 * can_mit.h - 机器人关节电机标准 CAN 8 字节 MIT 运控协议编解码与阻抗模式桥接模块
 *
 * 帧格式（与 MIT Cheetah / 达妙 / 灵足等标准 8 字节大端位打包一致）：
 *  - 控制帧（8 字节）：pos[16] | vel[12] | kp[12] | kd[12] | torque_ff[12]
 *  - 特殊指令帧（前 7 字节全 0xFF）：0xFC 使能 / 0xFD 失能 / 0xFE 设当前位置为零位
 *  - 反馈帧（8 字节）：id[8] | pos[16] | vel[12] | torque[12] | temp_mos[8] | fault_low[8]
 */

#ifndef WG_FOC_CAN_MIT_H
#define WG_FOC_CAN_MIT_H

#include "core/controller.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_CAN_MIT_FRAME_INVALID = 0,
	FOC_CAN_MIT_FRAME_CONTROL,  /* 常规 MIT 阻抗控制帧 */
	FOC_CAN_MIT_FRAME_ENABLE,   /* 0xFF..0xFC 进入使能态 */
	FOC_CAN_MIT_FRAME_DISABLE,  /* 0xFF..0xFD 退出使能态 */
	FOC_CAN_MIT_FRAME_SET_ZERO, /* 0xFF..0xFE 设零位指令 */
} foc_can_mit_frame_type_t;

/* MIT 协议物理量映射量程与电机转矩常数配置 */
typedef struct {
	uint8_t motor_id; /* 本机节点 ID（填入反馈帧 Byte0） */
	float p_min;	  /* 位置映射下限 (rad，默认 -12.5) */
	float p_max;	  /* 位置映射上限 (rad，默认 +12.5) */
	float v_min;	  /* 速度映射下限 (rad/s，默认 -30.0) */
	float v_max;	  /* 速度映射上限 (rad/s，默认 +30.0) */
	float kp_min;	  /* 刚度映射下限 (N*m/rad，默认 0.0) */
	float kp_max;	  /* 刚度映射上限 (N*m/rad，默认 500.0) */
	float kd_min;	  /* 阻尼映射下限 (N*m*s/rad，默认 0.0) */
	float kd_max;	  /* 阻尼映射上限 (N*m*s/rad，默认 5.0) */
	float t_min;	  /* 力矩映射下限 (N*m，默认 -18.0) */
	float t_max;	  /* 力矩映射上限 (N*m，默认 +18.0) */
	float kt;	  /* 电机转矩常数 Kt (N*m/A，用于力矩与 Iq 换算) */
} foc_can_mit_cfg_t;

/* 解码后的 MIT 运控目标指令（物理 SI 单位） */
typedef struct {
	float pos_rad;	    /* 目标机械角位置 (rad) */
	float vel_rad_s;    /* 目标机械角速度 (rad/s) */
	float kp_nm_rad;    /* 位置刚度 (N*m/rad) */
	float kd_nm_s_rad;  /* 速度阻尼 (N*m*s/rad) */
	float torque_ff_nm; /* 前馈力矩 (N*m) */
} foc_can_mit_cmd_t;

void foc_can_mit_default_cfg(foc_can_mit_cfg_t *cfg, uint8_t motor_id, float kt);

/* 编码 8 字节 MIT 运控指令帧（上位机或双机主控发送使用） */
void foc_can_mit_pack_cmd(const foc_can_mit_cfg_t *cfg, const foc_can_mit_cmd_t *cmd,
			  uint8_t data[8]);

/* 解码 8 字节 MIT 接收帧，返回帧类型并填充 cmd_out（仅 CONTROL 帧有效） */
foc_can_mit_frame_type_t foc_can_mit_unpack_cmd(const foc_can_mit_cfg_t *cfg, const uint8_t data[8],
						foc_can_mit_cmd_t *cmd_out);

/* 编码 8 字节 MIT 状态反馈帧（含位置、速度、力矩、MOS 温度与故障低 8 位） */
void foc_can_mit_pack_feedback(const foc_can_mit_cfg_t *cfg, float pos_rad, float vel_rad_s,
			       float torque_nm, float temp_mos_c, uint8_t fault_code,
			       uint8_t data[8]);

/*
 * 慢环/CAN 接收中断一站式处理接口：
 * 解析 8 字节接收帧并直接驱动 foc_motor_t（使能/失能/阻抗目标写入），同时生成 8 字节反馈帧。
 */
foc_can_mit_frame_type_t foc_can_mit_handle_motor(const foc_can_mit_cfg_t *cfg, foc_motor_t *motor,
						  const uint8_t rx_data[8], uint8_t tx_data[8]);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CAN_MIT_H */
