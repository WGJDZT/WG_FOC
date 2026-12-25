/*
 * kpcd_regmap.h - KPCD Rev4.4 FOC Servo 寄存器地址表、小端编解码与电机参数同步接口
 */

#ifndef WG_FOC_KPCD_REGMAP_H
#define WG_FOC_KPCD_REGMAP_H

#include "core/controller.h"
#include "observer/encoder.h"
#include "observer/linear_hall.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== KPCD FOC Servo 寄存器字节偏移表 ==================== */

#define KPCD_REG_MAGIC_CODE (0x0000U)	    /* u16: 固定魔数 0x4B50 */
#define KPCD_REG_CONF_VER (0x0002U)	    /* u16: 寄存器表版本号 */
#define KPCD_REG_CONF_FROM (0x0004U)	    /* u8 (R): 配置来源标志 */
#define KPCD_REG_DO_REBOOT (0x0005U)	    /* u8: 1=重启进 BL, 2=重启进 APP */
#define KPCD_REG_KEEP_BL (0x0006U)	    /* u8: 保持在 Bootloader */
#define KPCD_REG_SAVE_CONF (0x0007U)	    /* u8: 写 1 保存配置到 Flash */
#define KPCD_REG_MAC (0x000FU)		    /* u8: 从机单播地址 */
#define KPCD_REG_BAUD_RATE (0x0010U)	    /* u32: 串口波特率 (bps) */
#define KPCD_REG_BUS_IDLE_WAIT (0x001DU)    /* u8: 总线空闲判定时间 (bit) */
#define KPCD_REG_BUS_TX_PERMIT (0x001EU)    /* u16: 空闲后允许发送延时 (bit) */
#define KPCD_REG_DBG_EN (0x0030U)	    /* u8: 调试打印使能等级 */
#define KPCD_REG_DBG_RAW_EN (0x0031U)	    /* u8: 波形调试上报使能 */
#define KPCD_REG_DBG_RAW (0x0032U)	    /* {u16,u16}[6]: 波形数据源 */
#define KPCD_REG_QXCHG_MCAST (0x0060U)	    /* {u16,u8}: 组播快速读写偏移与长度 */
#define KPCD_REG_QXCHG_SET (0x0064U)	    /* {u16,u16}[4]: 快速写目标寄存器列表 */
#define KPCD_REG_QXCHG_RET (0x0074U)	    /* {u16,u16}[5]: 快速读返回寄存器列表 */
#define KPCD_REG_NOMINAL_VOLTAGE (0x00A0U)  /* u16: 额定工作电压 (0.1 V) */
#define KPCD_REG_CUR_SCALE (0x00A4U)	    /* f32 (R): 电流 counts 转安培系数 */
#define KPCD_REG_HALL_CALI (0x00B0U)	    /* u8: 为 1 校准线性霍尔数值范围 */
#define KPCD_REG_HALL_A_RANGE (0x00B2U)	    /* u16[2]: Hall A 标定范围 [min, max] */
#define KPCD_REG_HALL_B_RANGE (0x00B6U)	    /* u16[2]: Hall B 标定范围 [min, max] */
#define KPCD_REG_HALL_C_RANGE (0x00BAU)	    /* u16[2]: Hall C 标定范围 [min, max] */
#define KPCD_REG_ANTICOG_EN (0x00E0U)	    /* u8: 为 1 启用消齿槽转矩功能 */
#define KPCD_REG_ANTICOG_MAX_IQ (0x00E2U)   /* u16: 齿槽转矩表最大 Iq 值 (counts) */
#define KPCD_REG_ANTICOG_RATIO_VQ (0x00E4U) /* u16: 齿槽转矩表 Iq/Vq 标定比值 */
#define KPCD_REG_ANTICOG_CRC (0x00E6U)	    /* u16: 齿槽转矩表 CRC16 校验 */
#define KPCD_REG_BIAS_ENCODER (0x00F2U)	    /* u16: 编码器电角度零偏 (counts) */
#define KPCD_REG_BIAS_POS (0x00F4U)	    /* i32: 输出轴位置零偏 (counts) */
#define KPCD_REG_POS_IN_MIN (0x00F8U)	    /* i32: 输入位置限幅下限 (counts) */
#define KPCD_REG_POS_IN_MAX (0x00FCU)	    /* i32: 输入位置限幅上限 (counts) */

#define KPCD_REG_OCP_FAST (0x0120U)	/* u16: 快速过流保护阈值 (counts) */
#define KPCD_REG_OCP_SLOW (0x0122U)	/* u16: 慢速过流保护阈值 (counts) */
#define KPCD_REG_OCP_SLOW_TMO (0x0124U) /* u16: 慢速过流触发时长 (ms) */
#define KPCD_REG_VOLTAGE_MIN (0x0126U)	/* u16: 母线欠压阈值 (0.1 V) */
#define KPCD_REG_VOLTAGE_MAX (0x0128U)	/* u16: 母线过压阈值 (0.1 V) */
#define KPCD_REG_VOLTAGE_TMO (0x012AU)	/* u16: 母线电压保护触发时长 (ms) */
#define KPCD_REG_STALL_SPEED (0x012CU)	/* u16: 堵转低速阈值 (counts/s) */
#define KPCD_REG_STALL_TMO (0x012EU)	/* u16: 堵转触发时长 (ms) */
#define KPCD_REG_TEMP_ERR (0x0130U)	/* u16: 电机过温保护阈值 (0.1 C) */
#define KPCD_REG_TEMP_WARN (0x0132U)	/* u16: 电机高温警告阈值 (0.1 C) */
#define KPCD_REG_COMM_TMO (0x0134U)	/* u16: 通讯超时保护时长 (ms, 0 关闭) */

#define KPCD_REG_TP_POS (0x0150U)     /* i32: 梯形规划目标位置 (counts) */
#define KPCD_REG_TP_SPEED (0x0154U)   /* u32: 梯形规划目标速度 (counts/s) */
#define KPCD_REG_TP_ACCEL_S (0x0158U) /* u32: 梯形规划加速度 (counts/s^2) */
#define KPCD_REG_TP_ACCEL_E (0x015CU) /* u32: 梯形规划减速度 (counts/s^2) */
#define KPCD_REG_TP_MAX_ERR (0x0160U) /* u32: 规划位置最大跟随误差 (counts) */
#define KPCD_REG_TP_STATE (0x017FU)   /* i8 (R): 规划器状态 (-1停用/0空闲/1规划中) */
#define KPCD_REG_TP_VEL_OUT (0x0180U) /* i32 (R): 规划器当前输出速度 (counts/s) */

#define KPCD_REG_PID_POS_KP (0x01B0U)	   /* f32: 位置环 Kp */
#define KPCD_REG_PID_POS_KI (0x01B4U)	   /* f32: 位置环 Ki */
#define KPCD_REG_PID_POS_OUT_MIN (0x01BCU) /* i32: 位置环输出最小速度 (counts/s) */
#define KPCD_REG_PID_POS_OUT_MAX (0x01C0U) /* i32: 位置环输出最大速度 (counts/s) */
#define KPCD_REG_IMP_KP (0x01C4U)	   /* f32: 阻抗模式刚度 */
#define KPCD_REG_IMP_KD (0x01C8U)	   /* f32: 阻抗模式阻尼 */
#define KPCD_REG_PID_SPEED_KP (0x01E0U)	   /* f32: 速度环 Kp */
#define KPCD_REG_PID_SPEED_KI (0x01E4U)	   /* f32: 速度环 Ki */
#define KPCD_REG_CUR_LIMIT_MIN (0x01ECU)   /* i16: 电流限幅最小值 (counts) */
#define KPCD_REG_CUR_LIMIT_MAX (0x01EEU)   /* i16: 电流限幅最大值 (counts) */
#define KPCD_REG_PID_IQ_KP (0x0210U)	   /* f32: 电流环 Iq Kp */
#define KPCD_REG_PID_IQ_KI (0x0214U)	   /* f32: 电流环 Iq Ki */
#define KPCD_REG_PID_IQ_OUT_MIN (0x021CU)  /* i16: Iq 环输出电压下限 (counts) */
#define KPCD_REG_PID_IQ_OUT_MAX (0x021EU)  /* i16: Iq 环输出电压上限 (counts) */
#define KPCD_REG_PID_ID_KP (0x0240U)	   /* f32: 电流环 Id Kp */
#define KPCD_REG_PID_ID_KI (0x0244U)	   /* f32: 电流环 Id Ki */
#define KPCD_REG_PID_ID_OUT_MIN (0x024CU)  /* i16: Id 环输出电压下限 (counts) */
#define KPCD_REG_PID_ID_OUT_MAX (0x024EU)  /* i16: Id 环输出电压上限 (counts) */

#define KPCD_REG_POS_CALI (0x03FEU) /* u8: 0x80 设当前位为零位, 0x01 校准编码器零偏 */
#define KPCD_REG_STATE (0x0400U)    /* u8: 电机运行状态/模式 (0..6) */
#define KPCD_REG_ERROR_FLAG (0x0401U)  /* u8: 故障标志（写 0 清除） */
#define KPCD_REG_ERROR_FLAG2 (0x0402U) /* u8: 扩展故障标志（bit4 通讯超时） */
#define KPCD_REG_WARN_FLAG (0x0403U)   /* u8: 告警标志（bit7 高温告警） */

#define KPCD_REG_TGT_POS (0x0440U)	  /* i32: 目标位置 (counts, 65536=1圈) */
#define KPCD_REG_TGT_SPEED (0x0444U)	  /* i32: 目标速度 (counts/s) */
#define KPCD_REG_TGT_IQ (0x0448U)	  /* i16: 目标电流 Iq (counts) */
#define KPCD_REG_TGT_VQ (0x044CU)	  /* i16: 目标电压 Vq (counts) */
#define KPCD_REG_TGT_VD (0x044EU)	  /* i16: 目标电压 Vd (counts) */
#define KPCD_REG_TGT_ELEC_ANGLE (0x0450U) /* u16 (R): 当前目标电角度 (counts) */
#define KPCD_REG_TGT_IQ_FF (0x0452U)	  /* i16: 阻抗模式前馈电流 Iq (counts) */

#define KPCD_REG_HALL_ANGLE (0x0480U)	/* u16 (R): 线性霍尔磁角度 (counts) */
#define KPCD_REG_HALL_A (0x0482U)	/* u16 (R): Hall A 传感器原始值 */
#define KPCD_REG_HALL_B (0x0484U)	/* u16 (R): Hall B 传感器原始值 */
#define KPCD_REG_HALL_C (0x0486U)	/* u16 (R): Hall C 传感器原始值 */
#define KPCD_REG_MEAS_ENCODER (0x0490U) /* u16 (R): 单圈编码器位置 (counts) */
#define KPCD_REG_MEAS_POS (0x0494U)	/* i32 (R): 当前多圈位置 (counts) */
#define KPCD_REG_MEAS_SPEED (0x0498U)	/* i32 (R): 当前转速 (counts/s) */
#define KPCD_REG_MEAS_IQ (0x049CU)	/* i16 (R): 当前电机电流 Iq (counts) */
#define KPCD_REG_MEAS_ID (0x049EU)	/* i16 (R): 当前电机电流 Id (counts) */
#define KPCD_REG_BUS_CURRENT (0x04A0U)	/* i16 (R): 当前估算母线电流 (counts) */
#define KPCD_REG_BUS_VOLTAGE (0x04A2U)	/* i16 (R): 当前母线电压 (0.1 V) */
#define KPCD_REG_MOTOR_TEMP (0x04A4U)	/* i16 (R): 当前电机温度 (0.1 C) */
#define KPCD_REG_MEAS_POS2 (0x04B0U)	/* i32 (R): 二号编码器位置 (counts) */
#define KPCD_REG_MEM_SIZE (0x04B4U)

/* state 寄存器 (0x0400) 模式定义 */
#define KPCD_STATE_IDLE (0U)	   /* 悬空停机 */
#define KPCD_STATE_OPENLOOP_V (1U) /* 电压开环 */
#define KPCD_STATE_CURRENT (2U)	   /* 电流闭环 */
#define KPCD_STATE_SPEED (3U)	   /* 速度闭环 */
#define KPCD_STATE_POSITION (4U)   /* 直接位置闭环 */
#define KPCD_STATE_TP_PROFILE (5U) /* 梯形速度规划位置模式 */
#define KPCD_STATE_IMPEDANCE (6U)  /* 阻抗（混合）控制模式 */

/* 可选平台回调钩子：IAP Flash 操作、配置保存、系统重启、总线参数动态更新与编码器校准 */
typedef struct {
	void *ctx;
	foc_err_t (*flash_erase)(void *ctx, uint32_t addr, uint32_t len);
	foc_err_t (*flash_write)(void *ctx, uint32_t addr, const uint8_t *data, size_t len);
	foc_err_t (*flash_read)(void *ctx, uint32_t addr, uint8_t *data, size_t len);
	void (*on_save_conf)(void *ctx);
	void (*on_reboot)(void *ctx, uint8_t mode);
	void (*on_encoder_cali)(void *ctx);
	void (*on_bus_cfg_changed)(void *ctx, uint8_t mac, uint32_t baud_rate);
} kpcd_hooks_t;

/* 寄存器表上下文（无冗余 reg_dft 镜像，节省 1.2 KB RAM） */
typedef struct {
	uint8_t mem[KPCD_REG_MEM_SIZE];
	foc_motor_t *motor;
	foc_encoder_t *encoder; /* 可选磁编句柄（用于 bias_encoder 实时写入） */
	foc_linear_hall_t *linear_hall; /* 可选线性霍尔句柄（用于 hall_* 寄存器联动） */
	const kpcd_hooks_t *hooks;
	bool defer_post_ack; /* true 时将总线改参/重启回调延后至写应答发出后执行 */
	bool pending_bus_cfg;	/* 存在待派发的 MAC/波特率硬件生效事件 */
	uint8_t pending_reboot; /* 存在待派发的软复位模式（0 表示无） */
} kpcd_regmap_t;

/* 小端编解码公共辅助函数 */
uint16_t kpcd_rd_u16(const uint8_t *b);
int16_t kpcd_rd_i16(const uint8_t *b);
uint32_t kpcd_rd_u32(const uint8_t *b);
int32_t kpcd_rd_i32(const uint8_t *b);
float kpcd_rd_f32(const uint8_t *b);

void kpcd_wr_u16(uint8_t *b, uint16_t v);
void kpcd_wr_i16(uint8_t *b, int16_t v);
void kpcd_wr_u32(uint8_t *b, uint32_t v);
void kpcd_wr_i32(uint8_t *b, int32_t v);
void kpcd_wr_f32(uint8_t *b, float v);

/* 初始化寄存器镜像为 FOC Servo 默认配置 */
void kpcd_regmap_init(kpcd_regmap_t *rm, foc_motor_t *motor, const kpcd_hooks_t *hooks);

/* 按偏移读取寄存器默认值（通过 Flash 稀疏默认表动态生成，零额外 RAM 占用） */
void kpcd_regmap_read_default(uint16_t offset, uint8_t *out, size_t len);

/* 将电机实时遥测与故障标志原子同步至只读寄存器区 */
void kpcd_regmap_sync_from_motor(kpcd_regmap_t *rm);

/* 将控制器当前生效的环路增益、限幅与保护配置反向同步至寄存器镜像（启动/校准后调用） */
void kpcd_regmap_sync_config_from_motor(kpcd_regmap_t *rm);

/* 将上位机写入的寄存器变更生效到控制器与平台钩子 */
void kpcd_regmap_apply_write(kpcd_regmap_t *rm, uint16_t offset, size_t len);

/* 在写寄存器应答帧发出后派发被延迟的 MAC/波特率切换与软复位回调 */
void kpcd_regmap_flush_deferred(kpcd_regmap_t *rm);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_KPCD_REGMAP_H */
