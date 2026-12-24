/*
 * types.h - 基础数据类型、浮点/定点运算原语、坐标系、多圈位置与枚举定义
 */

#ifndef WG_FOC_TYPES_H
#define WG_FOC_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "foc_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#if FOC_USE_FLOAT
typedef float foc_real_t;

#define FOC_R(x) ((foc_real_t)(x))
#define FOC_FROM_FLOAT(x) ((foc_real_t)(x))
#define FOC_TO_FLOAT(x) ((float)(x))
#define FOC_FROM_INT(x) ((foc_real_t)(x))
#define FOC_TO_INT(x) ((int32_t)(x))

static inline foc_real_t foc_mul(foc_real_t a, foc_real_t b)
{
	return a * b;
}

static inline foc_real_t foc_div(foc_real_t a, foc_real_t b)
{
	return a / b;
}
#else
/*
 * 有符号 IQ 定点数（默认 IQ20：1 位符号 + 11 位整数 + 20 位小数）
 * 注意：FOC_R(x) 仅用于编译期常量折叠；运行期浮点转换使用精确 2^Q 单精度乘法，
 * 避免在无 FPU MCU 上引入体积庞大的软双精度（double）库。
 */
typedef int32_t foc_real_t;

#define FOC_FIXED_SCALE ((double)(1LL << FOC_FIXED_Q))
#define FOC_FIXED_SCALE_F ((float)(1UL << FOC_FIXED_Q))
#define FOC_FIXED_INV_SCALE_F (1.0f / (float)(1UL << FOC_FIXED_Q))
#define FOC_R(x) \
	((foc_real_t)((x) >= 0.0 ? ((x) * FOC_FIXED_SCALE + 0.5) : ((x) * FOC_FIXED_SCALE - 0.5)))
#define FOC_FROM_FLOAT(x)                                                   \
	((foc_real_t)((x) >= 0.0f ? ((float)(x) * FOC_FIXED_SCALE_F + 0.5f) \
				  : ((float)(x) * FOC_FIXED_SCALE_F - 0.5f)))
#define FOC_TO_FLOAT(x) ((float)(x) * FOC_FIXED_INV_SCALE_F)
#define FOC_FROM_INT(x) ((foc_real_t)((int32_t)(x) << FOC_FIXED_Q))
#define FOC_TO_INT(x) ((int32_t)((x) >> FOC_FIXED_Q))

static inline foc_real_t foc_mul(foc_real_t a, foc_real_t b)
{
	int64_t prod = ((int64_t)a * (int64_t)b) >> FOC_FIXED_Q;

#if FOC_FIXED_SATURATE
	if (prod > INT32_MAX)
		return INT32_MAX;
	if (prod < INT32_MIN)
		return INT32_MIN;
#endif
	return (foc_real_t)prod;
}

static inline foc_real_t foc_div(foc_real_t a, foc_real_t b)
{
	int64_t q;

	if (b == 0)
		return (a >= 0) ? INT32_MAX : INT32_MIN;
	q = (((int64_t)a) << FOC_FIXED_Q) / (int64_t)b;
	if (q > INT32_MAX)
		return INT32_MAX;
	if (q < INT32_MIN)
		return INT32_MIN;
	return (foc_real_t)q;
}
#endif /* FOC_USE_FLOAT */

/* 常用数学常量 */
#define FOC_ZERO FOC_R(0.0)
#define FOC_ONE FOC_R(1.0)
#define FOC_HALF FOC_R(0.5)
#define FOC_PI FOC_R(3.14159265358979323846)
#define FOC_TWO_PI FOC_R(6.28318530717958647692)
#define FOC_HALF_PI FOC_R(1.57079632679489661923)
#define FOC_SQRT2 FOC_R(1.41421356237309504880)
#define FOC_SQRT3 FOC_R(1.73205080756887729352)
#define FOC_INV_SQRT3 FOC_R(0.57735026918962576451)
#define FOC_SQRT3_BY_2 FOC_R(0.86602540378443864676)
#define FOC_TWO_BY_3 FOC_R(0.66666666666666666667)
#define FOC_ONE_BY_3 FOC_R(0.33333333333333333333)

/* 统一返回错误码 */
typedef enum {
	FOC_OK = 0,
	FOC_ERR_INVALID_ARG = -1,
	FOC_ERR_NOT_READY = -2,
	FOC_ERR_BUSY = -3,
	FOC_ERR_FAULT = -4,
	FOC_ERR_UNSUPPORTED = -5,
	FOC_ERR_TIMEOUT = -6,
	FOC_ERR_CRC = -7
} foc_err_t;

/* 三相静止坐标系 (a, b, c) */
typedef struct {
	foc_real_t a;
	foc_real_t b;
	foc_real_t c;
} foc_abc_t;

/* 两相静止坐标系 (alpha, beta) */
typedef struct {
	foc_real_t alpha;
	foc_real_t beta;
} foc_ab_t;

/* 两相旋转坐标系 (d, q) */
typedef struct {
	foc_real_t d;
	foc_real_t q;
} foc_dq_t;

/* 三相归一化 PWM 占空比，范围 [0.0, 1.0] */
typedef struct {
	foc_real_t ta;
	foc_real_t tb;
	foc_real_t tc;
} foc_pwm_duty_t;

/* 多圈机械位置（整圈数 + 单圈角 [0, 2*pi)），消除定点大圈数溢出与浮点尾数漂移 */
typedef struct {
	int32_t turns;	  /* 累计整圈数 */
	foc_real_t angle; /* 单圈机械角 [0, 2*pi) (rad) */
} foc_pos_t;

/* 电机控制运行模式 */
typedef enum {
	FOC_MODE_DISABLED = 0,
	FOC_MODE_OPENLOOP_VOLTAGE,
	FOC_MODE_VOLTAGE_DQ,
	FOC_MODE_TORQUE_IQ,
	FOC_MODE_SPEED,
	FOC_MODE_POSITION,
	FOC_MODE_IMPEDANCE
} foc_ctrl_mode_t;

/* FOC 顶层状态机状态 */
typedef enum {
	FOC_STATE_IDLE = 0,
	FOC_STATE_CALIB_OFFSET,
	FOC_STATE_CALIB_MOTOR,
	FOC_STATE_CALIB_ENCODER,
	FOC_STATE_CALIB_ANTICOG,
	FOC_STATE_ALIGN,
	FOC_STATE_OPENLOOP_START,
	FOC_STATE_FLYING_START, /* 高阻态飞车测速捕捉（无冲击切环） */
	FOC_STATE_RUNNING,
	FOC_STATE_FAULT
} foc_state_t;

/* 电机电气与机械参数 */
typedef struct {
	uint8_t pole_pairs;	 /* 极对数 */
	foc_real_t rs;		 /* 相电阻 (Ohm) */
	foc_real_t ld;		 /* d 轴电感 (H) */
	foc_real_t lq;		 /* q 轴电感 (H) */
	foc_real_t flux_linkage; /* 永磁体磁链 (Wb) */
	foc_real_t i_max;	 /* 最大相电流峰值 (A) */
	foc_real_t v_max;	 /* 最大电压限幅 (V, 0 表示随母线电压自动计算) */
	foc_real_t speed_max;	 /* 最大机械角速度 (rad/s) */
} foc_motor_param_t;

/* 实时遥测快照（快/中环更新，慢环经临界区原子拷贝读取） */
typedef struct {
	foc_abc_t i_abc;       /* 采样三相电流 (A) */
	foc_ab_t i_ab;	       /* alpha/beta 轴电流 (A) */
	foc_dq_t i_dq;	       /* d/q 轴反馈电流 (A) */
	foc_dq_t i_dq_ref;     /* d/q 轴目标电流 (A) */
	foc_dq_t u_dq;	       /* d/q 轴输出电压 (V) */
	foc_ab_t u_ab;	       /* alpha/beta 轴输出电压 (V) */
	foc_pwm_duty_t duty;   /* 三相 PWM 占空比 [0, 1] */
	uint8_t svm_sector;    /* SVPWM 扇区号 [1..6] */
	foc_real_t elec_angle; /* 电角度 [0, 2*pi) (rad) */
	foc_real_t elec_speed; /* 电角速度 (rad/s) */
	foc_real_t mech_angle; /* 机械单圈角 [0, 2*pi) (rad) */
	foc_real_t mech_speed; /* 机械角速度 (rad/s) */
	int32_t mech_turns;    /* 多圈累计机械圈数 */
	foc_real_t v_bus;      /* 直流母线电压 (V) */
	foc_real_t i_bus_est;  /* 基于功率守恒估算的直流母线电流 (A) */
	foc_real_t temp_mos;   /* 功率管温度 (deg C) */
	foc_real_t temp_motor; /* 电机绕组温度 (deg C) */
} foc_telemetry_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_TYPES_H */
