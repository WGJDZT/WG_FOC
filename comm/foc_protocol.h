/*
 * foc_protocol.h - KPCD Rev4.4 串口协议（基于 CDBUS/CDNET L0）
 *
 * 支持功能：
 *  - 帧格式：[SRC_MAC][DST_MAC][LEN][SRC_PORT][DST_PORT][PAYLOAD...][CRC_L][CRC_H]（Modbus CRC-16）
 *  - 端口 0x01：设备信息字符串查询与 0x10 条件查找（地址冲突处理/端口 05 静音）
 *  - 端口 0x05：按真实字节偏移编址的 FOC Servo 寄存器表（read / read_dft / write / write_nr）
 *  - 端口 0x06：单轴/多轴寄存器快速读写（qxchg，支持部分写入与无回复位）
 *  - 端口 0x08：IAP Flash 擦除、写入、读取与 CRC 校验（通过外部回调挂载）
 *  - 端口 0x09：调试字符串主动上报
 *  - 端口 0x0A：波形调试数据主动上报（Type 0 / Type 1）
 */

#ifndef WG_FOC_PROTOCOL_H
#define WG_FOC_PROTOCOL_H

#include "foc_comm_if.h"
#include "foc_controller.h"
#include "foc_linear_hall.h"

#ifdef __cplusplus
extern "C" {
#endif

/* KPCD 帧长限制与常用地址/端口号 */
#define KPCD_MAX_PAYLOAD_LEN (251U)
#define KPCD_MAX_FRAME_LEN (258U)
#define KPCD_MAC_HOST_DEFAULT (0x00U)
#define KPCD_MAC_SLAVE_DEFAULT (0xFEU)
#define KPCD_MAC_BROADCAST (0xFFU)

#define KPCD_PORT_INFO (0x01U)
#define KPCD_PORT_REG (0x05U)
#define KPCD_PORT_QXCHG (0x06U)
#define KPCD_PORT_IAP (0x08U)
#define KPCD_PORT_DBG_PRINT (0x09U)
#define KPCD_PORT_DBG_WAVE (0x0AU)

/* 端口 0x05 寄存器读写子命令 */
#define KPCD_REG_CMD_READ (0x00U)
#define KPCD_REG_CMD_READ_DFT (0x01U)
#define KPCD_REG_CMD_WRITE (0x20U)
#define KPCD_REG_CMD_WRITE_NR (0xA0U)

/* 端口 0x08 IAP 子命令 */
#define KPCD_IAP_CMD_READ (0x00U)
#define KPCD_IAP_CMD_CAL_CRC (0x10U)
#define KPCD_IAP_CMD_WRITE (0x20U)
#define KPCD_IAP_CMD_ERASE (0x2FU)
#define KPCD_IAP_CMD_WRITE_NR (0xA0U)

/* KPCD FOC Servo 寄存器字节偏移表（对应协议 4.1 与 4.2 节） */
#define KPCD_REG_MAGIC_CODE (0x0000U)	    /* u16: 固定魔数 0x4B50 */
#define KPCD_REG_CONF_VER (0x0002U)	    /* u16: 寄存器表版本号 */
#define KPCD_REG_CONF_FROM (0x0004U)	    /* u8 (R): 配置来源标志 */
#define KPCD_REG_DO_REBOOT (0x0005U)	    /* u8: 1=重启进 BL, 2=重启进 APP */
#define KPCD_REG_KEEP_BL (0x0006U)	    /* u8: 保持在 Bootloader */
#define KPCD_REG_SAVE_CONF (0x0007U)	    /* u8: 写 1 保存配置到 Flash */
#define KPCD_REG_MAC (0x000FU)		    /* u8: 从机单播地址 */
#define KPCD_REG_BAUD_RATE (0x0010U)	    /* u32: 串口波特率 (bps) */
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

#define KPCD_REG_HALL_ANGLE (0x0480U)	/* u16 (R): 线性霍尔磁角度 (counts, 65536=360度) */
#define KPCD_REG_HALL_A (0x0482U)	/* u16 (R): Hall A 传感器原始值 */
#define KPCD_REG_HALL_B (0x0484U)	/* u16 (R): Hall B 传感器原始值 */
#define KPCD_REG_HALL_C (0x0486U)	/* u16 (R): Hall C 传感器原始值 */
#define KPCD_REG_MEAS_ENCODER (0x0490U) /* u16 (R): 单圈编码器位置 (counts) */
#define KPCD_REG_MEAS_POS (0x0494U)	/* i32 (R): 当前多圈位置 (counts) */
#define KPCD_REG_MEAS_SPEED (0x0498U)	/* i32 (R): 当前转速 (counts/s) */
#define KPCD_REG_MEAS_IQ (0x049CU)	/* i16 (R): 当前电机电流 Iq (counts) */
#define KPCD_REG_MEAS_ID (0x049EU)	/* i16 (R): 当前电机电流 Id (counts) */
#define KPCD_REG_BUS_CURRENT (0x04A0U)	/* i16 (R): 当前母线电流 (counts) */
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

/* 可选平台回调钩子：IAP Flash 操作、配置保存、系统重启与编码器校准 */
typedef struct {
	void *ctx;
	foc_err_t (*flash_erase)(void *ctx, uint32_t addr, uint32_t len);
	foc_err_t (*flash_write)(void *ctx, uint32_t addr, const uint8_t *data, size_t len);
	foc_err_t (*flash_read)(void *ctx, uint32_t addr, uint8_t *data, size_t len);
	void (*on_save_conf)(void *ctx);
	void (*on_reboot)(void *ctx, uint8_t mode);
	void (*on_encoder_cali)(void *ctx);
} kpcd_hooks_t;

typedef struct {
	foc_comm_if_t comm;
	foc_motor_t *motor;
	foc_linear_hall_t *linear_hall; /* 可选线性霍尔实例（用于 hall_* 寄存器联动） */
	kpcd_hooks_t hooks;

	uint8_t mac;	       /* 本机单播地址（默认 0xFE） */
	uint8_t multicast_mac; /* 可选组播地址（0xFF 表示未启用） */
	uint8_t host_mac;      /* 最近一次通信的主机地址（默认 0x00） */
	bool port05_muted;     /* 端口 01 条件查找未命中时静音端口 05 */
	char info_str[96];     /* 端口 01 返回的设备身份信息字符串 */

	/* 按真实字节偏移组织的寄存器镜像与默认值镜像 */
	uint8_t reg_mem[KPCD_REG_MEM_SIZE];
	uint8_t reg_dft[KPCD_REG_MEM_SIZE];

	/* 接收流帧重组缓冲区 */
	uint8_t rx_buf[FOC_COMM_RX_BUF_SIZE];
	size_t rx_len;

	/* 通讯超时看门狗计数 (ms) */
	uint32_t comm_idle_ms;
} foc_protocol_t;

/* 计算 Modbus CRC-16（多项式 0xA001，初值 0xFFFF） */
uint16_t kpcd_crc16(const uint8_t *data, size_t len);

/* 初始化 KPCD Rev4.4 协议栈与默认 FOC Servo 寄存器表 */
void foc_protocol_init(foc_protocol_t *proto, foc_comm_if_t comm, foc_motor_t *motor);

/* 绑定可选线性霍尔实例，使能 KPCD hall_* 寄存器读写与范围标定 */
void foc_protocol_set_linear_hall(foc_protocol_t *proto, foc_linear_hall_t *lh);

/* 设置端口 01 返回的设备信息字符串 */
void foc_protocol_set_info(foc_protocol_t *proto, const char *info_str);

/* 绑定 IAP Flash、保存配置、重启与校准回调 */
void foc_protocol_set_hooks(foc_protocol_t *proto, const kpcd_hooks_t *hooks);

/* 直接喂入接收字节流（适用于 DMA 环形缓冲或单元测试） */
void foc_protocol_feed_bytes(foc_protocol_t *proto, const uint8_t *data, size_t len);

/* 慢环轮询：同步实时遥测寄存器并处理收到的 KPCD 帧 */
void foc_protocol_poll(foc_protocol_t *proto);

/* 推进通讯超时看门狗计时（建议在 1 kHz 中环调用） */
void foc_protocol_tick_ms(foc_protocol_t *proto, uint32_t elapsed_ms);

/* 端口 0x09：向主机上报调试打印文本（dbg_en != 0 时生效） */
void kpcd_send_debug_print(foc_protocol_t *proto, const char *text);

/* 端口 0x0A：向主机上报波形调试数据包（dbg_raw_en != 0 时生效） */
void kpcd_send_waveform(foc_protocol_t *proto, uint8_t wave_index, const uint8_t *payload,
			size_t payload_len);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PROTOCOL_H */
