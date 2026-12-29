/*
 * wg_cdnp_defs.h - WG-CDNP v2 协议常量、能力位掩码与扩展 SI 寄存器地址表
 *
 * 注意：本文件由 scripts/gen_wg_cdnp.py 从 comm/wg_cdnp_schema.json 自动生成，
 *       请修改 JSON Schema 后重新生成以保证固件与上位机零协议漂移。
 */

#ifndef WG_FOC_WG_CDNP_DEFS_H
#define WG_FOC_WG_CDNP_DEFS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WG_CDNP_PROTO_VER (0x0200U)
#define WG_CDNP_SCHEMA_HASH (0xB63FCCFDUL)
#define WG_CDNP_EXT_REG_BASE (0x0500U)
#define WG_CDNP_EXT_REG_END (0x0740U)

/* ==================== WG-CDNP v2 扩展功能端口 (0x10..0x14) ==================== */
/* 32B 结构化设备能力自发现（控制路径/数值精度/传感器/编译特性位/环路频率/Schema哈希） */
#define WG_CDNP_PORT_CAPABILITY (0x10U)
/* 统一异步校准、参数辨识与板端系统任务 RPC（启动/查进度/中止/取结果） */
#define WG_CDNP_PORT_RPC (0x11U)
/* 分片大块二进制对象传输（64 帧二进制黑匣子、256 点齿槽表、64 点编码器 INL 表、掉电参数镜像） */
#define WG_CDNP_PORT_BLOB (0x12U)
/* 32B 实时故障、驱动板硬件诊断 (DRV8323RS SPI 或 R5 板级联锁状态)、温升降额与快环 ISR 耗时快照 */
#define WG_CDNP_PORT_DIAG (0x13U)
/* 多轴目标预装与 0xFF 广播微秒级同步触发（ARM_TARGET / EXEC_SYNC / REARM_BB） */
#define WG_CDNP_PORT_SYNC (0x14U)

/* ==================== 硬件板型版本号 (CAPABILITY.hw_rev) ==================== */
/* CDFOC v4.3.1 (STM32G431 + DRV8323RS 单轴) */
#define WG_HW_REV_CDFOC_V4 (0x0431U)
/* WG Dual FOC R5 (AT32F435RGT7 双轴隔离驱动) */
#define WG_HW_REV_WG_DUAL_R5 (0x0500U)

/* ==================== 有感电角度传感器标准类型 ID (elec_sensor_type) ==================== */
/* SPI 绝对磁编码器 (AS5047P/MT6816/MT6825/MA730/TLE5014) */
#define WG_SENSOR_TYPE_SPI_ENCODER (0U)
/* 三路/两路线性霍尔磁角度传感 */
#define WG_SENSOR_TYPE_LINEAR_HALL (1U)
/* ABZ 正交增量编码器 */
#define WG_SENSOR_TYPE_ABZ_ENCODER (2U)
/* 120° 开关霍尔 + 自适应 PLL */
#define WG_SENSOR_TYPE_DIGITAL_HALL (3U)

/* ==================== 端口 0x10 能力自发现特征位图 (uint32_t) ==================== */
/* 单精度浮点内核（0 表示 IQ 定点内核） */
#define WG_CAP_FLOAT (1UL << 0U)
/* 编译启用 d/q 轴电流 PI 闭环 */
#define WG_CAP_CURRENT_LOOP (1UL << 1U)
/* 编译启用电机稳态电压模型与安全包络限幅 */
#define WG_CAP_MOTOR_MODEL (1UL << 2U)
/* 编译启用电流环交叉耦合与反电动势解耦 */
#define WG_CAP_DECOUPLING (1UL << 3U)
/* 编译启用电压裕度弱磁拓速控制 */
#define WG_CAP_FIELD_WEAKENING (1UL << 4U)
/* 编译启用 2 级级联机械谐振二阶陷波器 */
#define WG_CAP_NOTCH (1UL << 5U)
/* 编译启用 d/q 自适应谐波准比例谐振抑制器 */
#define WG_CAP_HARMONIC_PR (1UL << 6U)
/* 编译启用 IPMSM 最大转矩电流比 (MTPA) 分配 */
#define WG_CAP_MTPA (1UL << 7U)
/* 编译启用直流母线再生制动过压主动限流 */
#define WG_CAP_REGEN_LIMIT (1UL << 8U)
/* 编译启用功率管与电机绕组温升软降额 */
#define WG_CAP_THERMAL_DERATING (1UL << 9U)
/* 编译启用定子绕组铜阻 Rs 在线温度补偿 */
#define WG_CAP_RS_TEMP_COMP (1UL << 10U)
/* 编译启用死区、静/动摩擦与齿槽转矩前馈补偿 */
#define WG_CAP_COMP (1UL << 11U)
/* 编译启用 64 点磁编码器单圈非线性 INL 补偿 */
#define WG_CAP_ENC_INL (1UL << 12U)
/* 编译启用掉电参数表持久化 256 点齿槽与 64 点 INL 表 */
#define WG_CAP_NV_LUTS (1UL << 13U)
/* 编译启用 64 帧快环故障黑匣子循环录波器 */
#define WG_CAP_BLACKBOX (1UL << 14U)
/* 编译启用高速无锁 VOFA+ / 动态通道波形流 */
#define WG_CAP_SCOPE (1UL << 15U)
/* 编译启用单电阻移相采样与三相电流重构 */
#define WG_CAP_SINGLE_SHUNT (1UL << 16U)
/* 编译启用机器人关节 CAN 8 字节 MIT 运控协议 */
#define WG_CAP_CAN_MIT (1UL << 17U)
/* 编译启用高速飞车无冲击捕捉启动 */
#define WG_CAP_FLYING_START (1UL << 18U)
/* 编译支持磁编码器 / 正交编码器 */
#define WG_CAP_ENCODER (1UL << 19U)
/* 编译支持 120° 开关霍尔 + PLL 锁相解算 */
#define WG_CAP_HALL (1UL << 20U)
/* 编译支持三路/两路线形霍尔磁角度解算 */
#define WG_CAP_LINEAR_HALL (1UL << 21U)
/* 编译支持无感滑模观测器 (SMO) */
#define WG_CAP_SMO (1UL << 22U)
/* 编译支持无感非线性磁链观测器 */
#define WG_CAP_FLUX_OBS (1UL << 23U)
/* 编译支持零低速脉振高频注入 (HFI) 观测器 */
#define WG_CAP_HFI (1UL << 24U)

/* ==================== 端口 0x11 异步校准/任务 RPC 子命令与任务 ID ==================== */
/* 启动指定异步校准/辨识/系统任务 */
#define WG_RPC_CMD_START (0x01U)
/* 查询当前任务运行状态、进度百分比与辨识结果 */
#define WG_RPC_CMD_STATUS (0x02U)
/* 安全中止当前异步任务并切回悬空态 */
#define WG_RPC_CMD_ABORT (0x03U)

/* 空闲无任务 */
#define WG_RPC_TASK_NONE (0U)
/* ADC 三相零电流静态零偏校准 */
#define WG_RPC_TASK_CALIB_OFFSET (1U)
/* 定子相电阻 Rs 与电感 Ls 辨识 */
#define WG_RPC_TASK_CALIB_MOTOR (2U)
/* 编码器/线性霍尔方向与电角度零偏对齐 */
#define WG_RPC_TASK_CALIB_ENC (3U)
/* 恒速稳态永磁磁链 psi_f 与 Kt 辨识 */
#define WG_RPC_TASK_CALIB_FLUX (4U)
/* 单圈 256 点齿槽转矩扫描辨识 */
#define WG_RPC_TASK_CALIB_COG (5U)
/* 正弦力矩激励转动惯量 J / 粘滞阻尼 B 辨识 */
#define WG_RPC_TASK_CALIB_INERTIA (6U)
/* 基于当前 J/B/Kt 触发慢环离线双精度 DARE 增益重算 */
#define WG_RPC_TASK_RECALC_LQR (7U)
/* 解除故障黑匣子冻结并重装待命循环录波 */
#define WG_RPC_TASK_REARM_BB (8U)
/* 一键全套有感电机参数辨识流水线（零偏/Rs-Ls/极对数与对齐/磁链Kt/惯量J-B/写Flash） */
#define WG_RPC_TASK_FULL_MOTOR_ID (9U)

/* ==================== 端口 0x12 分片大对象 BLOB 子命令与对象 ID ==================== */
#define WG_BLOB_CMD_INFO (0x00U)   /* 查询对象总字节数与 CRC16 */
#define WG_BLOB_CMD_READ (0x01U)   /* 分片读取对象数据 */
#define WG_BLOB_CMD_WRITE (0x02U)  /* 分片写入对象数据 */
#define WG_BLOB_CMD_COMMIT (0x03U) /* 校验整块 CRC16 并原子激活生效 */

/* 64 帧故障黑匣子二进制快照（每帧 32B: 7*f32 + u32 fault，共 2048B） */
#define WG_BLOB_ID_BLACKBOX (1U)
/* 256 点单圈齿槽转矩前馈表 int8_t[256]（读写并校 CRC16） */
#define WG_BLOB_ID_ANTICOG_LUT (2U)
/* 64 点磁编码器单圈非线性 INL 补偿表 int8_t[64]（读写并校 CRC16） */
#define WG_BLOB_ID_ENC_INL_LUT (3U)
/* 完整掉电参数表镜像 foc_nv_params_t（带 CRC32，支持产线克隆） */
#define WG_BLOB_ID_NV_PARAMS (4U)

/* ==================== 端口 0x14 多轴同步与原子事务子命令 ==================== */
#define WG_SYNC_CMD_ARM_TARGET (0x01U) /* 预装目标模式与 SI 目标物理量 */
#define WG_SYNC_CMD_EXEC_SYNC (0x02U)  /* 广播/单播同步生效全部已预装目标 */
#define WG_SYNC_CMD_DISARM (0x03U)     /* 取消当前预装槽位 */

/* ==================== 动态高速波形信号通道 ID (0..15) ==================== */
/* 实测 d 轴电流 Id (A) */
#define WG_SCOPE_SIG_ID_MEAS (0U)
/* 实测 q 轴电流 Iq (A) */
#define WG_SCOPE_SIG_IQ_MEAS (1U)
/* 实时电角度 (rad) */
#define WG_SCOPE_SIG_ELEC_ANGLE (2U)
/* 实时机械角速度 (rad/s) */
#define WG_SCOPE_SIG_MECH_SPEED (3U)
/* 目标 d 轴电流 Id_ref (A) */
#define WG_SCOPE_SIG_ID_REF (4U)
/* 目标 q 轴电流 Iq_ref (A) */
#define WG_SCOPE_SIG_IQ_REF (5U)
/* d 轴输出电压 Ud (V) */
#define WG_SCOPE_SIG_UD_OUT (6U)
/* q 轴输出电压 Uq (V) */
#define WG_SCOPE_SIG_UQ_OUT (7U)
/* 单圈机械角 (rad) */
#define WG_SCOPE_SIG_MECH_ANGLE (8U)
/* 直流母线电压 Vbus (V) */
#define WG_SCOPE_SIG_VBUS (9U)
/* 估算直流母线电流 Ibus (A) */
#define WG_SCOPE_SIG_IBUS_EST (10U)
/* 电机绕组温度 (°C) */
#define WG_SCOPE_SIG_TEMP_MOTOR (11U)
/* A 相实测电流 Ia (A) */
#define WG_SCOPE_SIG_IA_MEAS (12U)
/* B 相实测电流 Ib (A) */
#define WG_SCOPE_SIG_IB_MEAS (13U)
/* C 相实测电流 Ic (A) */
#define WG_SCOPE_SIG_IC_MEAS (14U)
/* 外环位置跟随误差 (rad) */
#define WG_SCOPE_SIG_POS_ERR (15U)

/* ==================== 扩展零 RAM 稀疏 SI 寄存器地址 (0x0500..0x073F) ==================== */
/* u8: 电机极对数 Np */
#define WG_REG_POLE_PAIRS (0x0500U)
/* u8: 运行期切换无电流环稳态电压模型前馈 (0=电流环, 1=电压模型) */
#define WG_REG_USE_VOLTAGE_MODEL (0x0501U)
/* u8: 当前电角度源 (0=SPI磁编, 1=线性霍尔, 2=ABZ正交, 3=120°开关霍尔) */
#define WG_REG_ELEC_SENSOR_TYPE (0x0502U)
/* u8: SVPWM 调制方式 (0=7段式低谐波, 1=5段式低开关损耗) */
#define WG_REG_SVPWM_MODE (0x0503U)
/* f32: 参考温度下标称定子相电阻 Rs0 (Ω) */
#define WG_REG_RS_NOMINAL (0x0504U)
/* f32: 标称电阻 Rs0 对应参考温度 (°C) */
#define WG_REG_RS_TEMP_REF (0x0508U)
/* f32: 经绕组铜温在线补偿后的当前等效相电阻 Rs(T) (Ω) */
#define WG_REG_RS_EFFECTIVE (0x050CU)
/* f32: d 轴定子相电感 Ld (H) */
#define WG_REG_LD_H (0x0510U)
/* f32: q 轴定子相电感 Lq (H) */
#define WG_REG_LQ_H (0x0514U)
/* f32: 永磁体磁链 ψf (Wb) */
#define WG_REG_FLUX_WB (0x0518U)
/* f32: 最大相电流峰值限幅 I_max (A) */
#define WG_REG_I_MAX_A (0x051CU)
/* f32: 最大相电压幅值限幅 V_max (V, 0=随 Vbus 自动计算) */
#define WG_REG_V_MAX_V (0x0520U)
/* f32: 最大机械角速度限幅 (rad/s) */
#define WG_REG_SPEED_MAX_RAD_S (0x0524U)
/* f32: 电机+负载等效转动惯量 J (kg·m²) */
#define WG_REG_INERTIA_J (0x0528U)
/* f32: 机械粘滞阻尼系数 B (N·m·s/rad) */
#define WG_REG_DAMPING_B (0x052CU)
/* f32: 期望电流环极零点带宽 (Hz，写入后自动重算 d/q 电流 PI) */
#define WG_REG_CURR_BW_HZ (0x0540U)
/* f32: HYBRID_LQR 三态位置 LQI 位置反馈增益 K_pos */
#define WG_REG_LQR_POS_K_POS (0x0544U)
/* f32: HYBRID_LQR 三态位置 LQI 速度阻尼增益 K_vel */
#define WG_REG_LQR_POS_K_VEL (0x0548U)
/* f32: HYBRID_LQR 三态位置 LQI 积分刚度增益 K_int */
#define WG_REG_LQR_POS_K_INT (0x054CU)
/* f32: HYBRID_LQR 轨迹加速度前馈增益 K_acc_ff (J/Kt) */
#define WG_REG_LQR_POS_K_ACC_FF (0x0550U)
/* f32: HYBRID_LQR 位置积分分离死区阈值 (rad) */
#define WG_REG_LQR_POS_INT_ZONE (0x0554U)
/* f32: HYBRID_LQR 二态速度 LQI 比例增益 K_vel */
#define WG_REG_LQR_SPD_K_VEL (0x0558U)
/* f32: HYBRID_LQR 二态速度 LQI 积分增益 K_int */
#define WG_REG_LQR_SPD_K_INT (0x055CU)
/* f32: ADRC 速度环控制器带宽 wc (Hz) */
#define WG_REG_ADRC_WC_HZ (0x0560U)
/* f32: ADRC 线性扩张状态观测器带宽 wo (Hz) */
#define WG_REG_ADRC_WO_HZ (0x0564U)
/* f32: ADRC 物理控制增益缩放项 b0_ms = (Kt/J)*1e-3 */
#define WG_REG_ADRC_B0_MS (0x0568U)
/* u8: 第 1 级机械谐振二阶陷波器使能 */
#define WG_REG_NOTCH0_EN (0x0580U)
/* f32: 第 1 级机械谐振陷波中心频率 f0 (Hz) */
#define WG_REG_NOTCH0_F0_HZ (0x0584U)
/* f32: 第 1 级机械谐振陷波品质因数 Q = f0 / BW */
#define WG_REG_NOTCH0_Q (0x0588U)
/* u8: 第 2 级机械谐振二阶陷波器使能 */
#define WG_REG_NOTCH1_EN (0x0590U)
/* f32: 第 2 级机械谐振陷波中心频率 f0 (Hz) */
#define WG_REG_NOTCH1_F0_HZ (0x0594U)
/* f32: 第 2 级机械谐振陷波品质因数 Q = f0 / BW */
#define WG_REG_NOTCH1_Q (0x0598U)
/* u8: d/q 轴自适应频率谐波准比例谐振 (Quasi-PR) 使能 */
#define WG_REG_HPR_EN (0x05A0U)
/* u8: 抑制谐波次数（6 对应 5/7 次空间谐波，12 对应 11/13 次） */
#define WG_REG_HPR_ORDER (0x05A1U)
/* f32: 谐波准谐振峰增益 Kr (V/A) */
#define WG_REG_HPR_KR (0x05A4U)
/* f32: 谐波准谐振阻尼带宽 wc (rad/s) */
#define WG_REG_HPR_WC_RAD_S (0x05A8U)
/* f32: 谐波准谐振补偿电压安全限幅 (V) */
#define WG_REG_HPR_OUT_LIMIT_V (0x05ACU)
/* u8: 逆变器死区时间非线性补偿使能 */
#define WG_REG_DT_EN (0x0600U)
/* u8: 死区极性源 (1=参考电流轻载更静音, 0=实测电流) */
#define WG_REG_DT_USE_REF_CUR (0x0601U)
/* f32: MOSFET 桥臂死区时间 (ns) */
#define WG_REG_DT_NS (0x0604U)
/* f32: 死区过零平滑过渡电流阈值 (A) */
#define WG_REG_DT_CUR_TH_A (0x0608U)
/* u8: 静/库仑/粘滞摩擦前馈补偿使能 */
#define WG_REG_FRIC_EN (0x0610U)
/* f32: 静摩擦启动突破补偿电流 (A) */
#define WG_REG_FRIC_I_STATIC (0x0614U)
/* f32: 库仑动摩擦补偿电流 (A) */
#define WG_REG_FRIC_I_COULOMB (0x0618U)
/* f32: 粘滞摩擦前馈系数 (A/(rad/s)) */
#define WG_REG_FRIC_K_VISCOUS (0x061CU)
/* f32: 静/动摩擦平滑过渡转速阈值 (rad/s) */
#define WG_REG_FRIC_SPEED_TH (0x0620U)
/* u8: 256 点单圈齿槽转矩查表前馈使能 */
#define WG_REG_ANTICOG_EN (0x0624U)
/* f32: 256 点齿槽表满量程 (127) 对应最大补偿电流 (A) */
#define WG_REG_ANTICOG_MAX_IQ_A (0x0628U)
/* u8: 64 点磁编码器单圈非线性 INL 补偿使能 */
#define WG_REG_ENC_INL_EN (0x062CU)
/* f32: 64 点编码器 INL 表满量程最大误差角 (rad) */
#define WG_REG_ENC_INL_MAX_ERR (0x0630U)
/* f32: S/T 轨迹规划器最大巡航速度 (rad/s) */
#define WG_REG_TRAJ_MAX_VEL (0x0640U)
/* f32: S/T 轨迹规划器最大加速度 (rad/s²) */
#define WG_REG_TRAJ_MAX_ACCEL (0x0644U)
/* f32: S/T 轨迹规划器最大减速度 (rad/s²) */
#define WG_REG_TRAJ_MAX_DECEL (0x0648U)
/* f32: S 型曲线加加速度上限 J_max (rad/s³, 0=传统T型, >0=S型平滑) */
#define WG_REG_TRAJ_MAX_JERK (0x064CU)
/* u32: 高速波形 4 通道动态信号 ID（低到高 4 字节依次为 CH0..CH3，默认 0/1/2/3） */
#define WG_REG_SCOPE_CH_SEL (0x0650U)
/* u16: 高速波形降采样分频系数（如 20kHz / 20 = 1kHz） */
#define WG_REG_SCOPE_DECIMATION (0x0654U)
/* f32: SI 实时 d 轴电流 Id (A) */
#define WG_REG_TEL_ID_A (0x0700U)
/* f32: SI 实时 q 轴电流 Iq (A) */
#define WG_REG_TEL_IQ_A (0x0704U)
/* f32: SI 实时目标 d 轴电流 Id_ref (A) */
#define WG_REG_TEL_ID_REF_A (0x0708U)
/* f32: SI 实时目标 q 轴电流 Iq_ref (A) */
#define WG_REG_TEL_IQ_REF_A (0x070CU)
/* f32: SI 实时 d 轴输出电压 Ud (V) */
#define WG_REG_TEL_UD_V (0x0710U)
/* f32: SI 实时 q 轴输出电压 Uq (V) */
#define WG_REG_TEL_UQ_V (0x0714U)
/* f32: SI 实时电角度 [0, 2π) (rad) */
#define WG_REG_TEL_ELEC_ANGLE (0x0718U)
/* f32: SI 实时单圈机械角 [0, 2π) (rad) */
#define WG_REG_TEL_MECH_ANGLE (0x071CU)
/* i32: SI 实时多圈累计整圈数 */
#define WG_REG_TEL_MECH_TURNS (0x0720U)
/* f32: SI 实时机械角速度 (rad/s) */
#define WG_REG_TEL_MECH_SPEED (0x0724U)
/* f32: SI 实时直流母线电压 Vbus (V) */
#define WG_REG_TEL_VBUS_V (0x0728U)
/* f32: SI 实时估算母线电流 Ibus (A) */
#define WG_REG_TEL_IBUS_A (0x072CU)
/* f32: SI 实时功率管 MOSFET 温度 (°C) */
#define WG_REG_TEL_TEMP_MOS (0x0730U)
/* f32: SI 实时电机绕组温度 (°C) */
#define WG_REG_TEL_TEMP_MOTOR (0x0734U)
/* u32: 完整 32 位锁存故障位图 (foc_fault_flags_t) */
#define WG_REG_TEL_FAULT_FLAGS (0x0738U)
/* u32: 快环 ISR 历史峰值执行耗时 (μs) */
#define WG_REG_TEL_ISR_US_MAX (0x073CU)

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_WG_CDNP_DEFS_H */
