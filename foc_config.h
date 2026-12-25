/*
 * foc_config.h - WG_FOC 全局编译期配置开关
 */

#ifndef WG_FOC_CONFIG_H
#define WG_FOC_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* 数值精度选择：1 = 单精度浮点（带 FPU 主控），0 = IQ 定点（无 FPU 主控） */
#ifndef FOC_USE_FLOAT
#define FOC_USE_FLOAT 1
#endif

/* 定点模式下的小数位宽（默认 IQ20：范围 +-2048，分辨率约 9.5e-7） */
#ifndef FOC_FIXED_Q
#define FOC_FIXED_Q 20
#endif

/* 定点乘法饱和保护开关：1 = 溢出钳位到 INT32_MAX/MIN 防止符号回卷，0 = 极限性能不饱和 */
#ifndef FOC_FIXED_SATURATE
#define FOC_FIXED_SATURATE 1
#endif

/* 应用层支持的最大电机实例数 */
#ifndef FOC_MOTOR_NUM
#define FOC_MOTOR_NUM 1
#endif

/* 可选硬件数学加速开关（如 Cortex-M4/M7 CMSIS-DSP） */
#ifndef FOC_USE_ARM_MATH
#define FOC_USE_ARM_MATH 0
#endif

/* 是否启用快速查表线性插值三角函数 */
#ifndef FOC_USE_FAST_TRIG_LUT
#define FOC_USE_FAST_TRIG_LUT 1
#endif

/* SVPWM 默认调制模式：0 = 7 段式，1 = 5 段式 */
#ifndef FOC_SVPWM_DEFAULT_MODE
#define FOC_SVPWM_DEFAULT_MODE 0
#endif

/*
 * 控制算法路径编译期选择（不同路径对应独立源文件，由编译系统择一链接）：
 *  - FOC_CTRL_PATH_CASCADE_PID (1)：纯 PID 串级路径（默认，位置 PID -> 速度 PI -> 电流 d/q PI）
 *  - FOC_CTRL_PATH_HYBRID_LQR  (2)：混用 LQR 路径（外环全状态反馈 LQI/LQR + 内环 FOC 电流环）
 *  - FOC_CTRL_PATH_ADRC        (3)：线性自抗扰路径（位置 PID -> 速度 LADRC + 内环 FOC 电流环）
 */
#define FOC_CTRL_PATH_CASCADE_PID 1
#define FOC_CTRL_PATH_HYBRID_LQR 2
#define FOC_CTRL_PATH_ADRC 3

#ifndef FOC_CTRL_PATH
#define FOC_CTRL_PATH FOC_CTRL_PATH_CASCADE_PID
#endif

/* 有感模块开关（默认启用） */
#ifndef FOC_ENABLE_ENCODER
#define FOC_ENABLE_ENCODER 1
#endif

#ifndef FOC_ENABLE_HALL
#define FOC_ENABLE_HALL 1
#endif

#ifndef FOC_ENABLE_LINEAR_HALL
#define FOC_ENABLE_LINEAR_HALL 1
#endif

/* 无感观测器开关（默认关闭预留，置 1 启用） */
#ifndef FOC_ENABLE_SMO
#define FOC_ENABLE_SMO 0
#endif

#ifndef FOC_ENABLE_FLUX_OBS
#define FOC_ENABLE_FLUX_OBS 0
#endif

#ifndef FOC_ENABLE_HFI
#define FOC_ENABLE_HFI 0
#endif

/* 电流环交叉耦合与反电动势前馈解耦开关 */
#ifndef FOC_ENABLE_DECOUPLING
#define FOC_ENABLE_DECOUPLING 1
#endif

/* 电压裕度弱磁控制（Field Weakening）开关（默认关闭，高速拓速场景置 1 启用） */
#ifndef FOC_ENABLE_FIELD_WEAKENING
#define FOC_ENABLE_FIELD_WEAKENING 0
#endif

/* 机械谐振抑制二阶陷波滤波器（2 级级联）开关（默认启用，运行期默认关闭按需配置） */
#ifndef FOC_ENABLE_NOTCH
#define FOC_ENABLE_NOTCH 1
#endif

/* 内置式永磁电机（IPMSM, Lq > Ld）MTPA 最大转矩电流比分配开关（表贴式自动零开销旁路） */
#ifndef FOC_ENABLE_MTPA
#define FOC_ENABLE_MTPA 1
#endif

/* 直流母线再生制动过压主动限流开关（逼近过压上限前线性收窄发电象限电流） */
#ifndef FOC_ENABLE_REGEN_LIMIT
#define FOC_ENABLE_REGEN_LIMIT 1
#endif

/* 功率管与电机绕组温升软降额开关（逼近过温上限前平滑收窄最大电流，防突断力矩） */
#ifndef FOC_ENABLE_THERMAL_DERATING
#define FOC_ENABLE_THERMAL_DERATING 1
#endif

/* 定子绕组铜阻 Rs 温度在线补偿开关（按铜温度系数 0.00393/°C 修正等效 Rs，防高温观测与前馈漂移） */
#ifndef FOC_ENABLE_RS_TEMP_COMP
#define FOC_ENABLE_RS_TEMP_COMP 1
#endif

/* 电机稳态电压模型开关（用于无电流环前馈解算与电压直驱/开环安全电压包络限幅） */
#ifndef FOC_ENABLE_MOTOR_MODEL
#define FOC_ENABLE_MOTOR_MODEL 1
#endif

/*
 * 电流 PI 闭环开关（默认 1 启用常规电流闭环）：
 * 置 0 时编译期旁路电流 PI 环，配合 FOC_ENABLE_MOTOR_MODEL=1 以“无电流采样电压型 FOC”运行，
 * 外环速度/位置/阻抗与摩擦、齿槽、温升降额、再生限流等全部无缝复用。
 */
#ifndef FOC_ENABLE_CURRENT_LOOP
#define FOC_ENABLE_CURRENT_LOOP 1
#endif

/* 单电阻母线移相采样窗口计算与三相电流重构模块开关（低成本单电阻硬件适用） */
#ifndef FOC_ENABLE_SINGLE_SHUNT
#define FOC_ENABLE_SINGLE_SHUNT 1
#endif

/* 机器人关节 CAN 8 字节 MIT 运控协议编解码模块开关（无缝对接阻抗控制模式） */
#ifndef FOC_ENABLE_CAN_MIT
#define FOC_ENABLE_CAN_MIT 1
#endif

/* 高速飞车无冲击启动（Flying-Start / Catch-Spin）与电流环反电势积分预加载开关 */
#ifndef FOC_ENABLE_FLYING_START
#define FOC_ENABLE_FLYING_START 1
#endif

/* d/q 轴 6 次谐波准比例谐振（Quasi-PR）电流脉动抑制器开关（运行期默认关闭按需配置） */
#ifndef FOC_ENABLE_HARMONIC_PR
#define FOC_ENABLE_HARMONIC_PR 1
#endif

/* 故障黑匣子循环录波器开关（快环零浮点循环录制，致命故障按前 75%+后 25% 窗口冻结） */
#ifndef FOC_ENABLE_BLACKBOX
#define FOC_ENABLE_BLACKBOX 1
#endif

/* 故障黑匣子环形录波深度（须为 2 的幂，默认 64 帧） */
#ifndef FOC_BLACKBOX_DEPTH
#define FOC_BLACKBOX_DEPTH 64U
#endif

/* 死区/静摩擦/齿槽转矩补偿模块开关 */
#ifndef FOC_ENABLE_COMP
#define FOC_ENABLE_COMP 1
#endif

/* 齿槽转矩补偿查找表点数（需为 2 的幂，默认 256 点覆盖 0..360 度机械角） */
#ifndef FOC_ANTICOG_LUT_SIZE
#define FOC_ANTICOG_LUT_SIZE 256U
#endif

/* 磁编码器单圈非线性误差（INL / 偏心）查表补偿开关与点数（须为 2 的幂，默认 64 点） */
#ifndef FOC_ENABLE_ENC_INL
#define FOC_ENABLE_ENC_INL 1
#endif

#ifndef FOC_ENC_INL_LUT_SIZE
#define FOC_ENC_INL_LUT_SIZE 64U
#endif

/* 非易失参数表持久化 256 点齿槽表与 64 点编码器 INL 表开关（约增 332 B，Flash 极小 MCU 可置 0） */
#ifndef FOC_ENABLE_NV_LUTS
#define FOC_ENABLE_NV_LUTS 1
#endif

/* 高速波形上报模块开关 */
#ifndef FOC_ENABLE_SCOPE
#define FOC_ENABLE_SCOPE 1
#endif

/* 波形上报最大通道数 */
#ifndef FOC_SCOPE_MAX_CHANNELS
#define FOC_SCOPE_MAX_CHANNELS 8
#endif

/* 波形无锁 SPSC 环形缓冲深度（须为 2 的幂，默认 8 帧，防止慢环抖动丢帧） */
#ifndef FOC_SCOPE_RING_DEPTH
#define FOC_SCOPE_RING_DEPTH 8U
#endif

/*
 * 快环全速域速度解算器（speed_est）分频系数（默认 1 表示每拍执行）：
 * 针对 Cortex-M0+ / 72 MHz F103 等低主频无 FPU 主控，可设为 2 或 4（如 20 kHz / 4 = 5 kHz），
 * 其余快环拍仍实时更新精确电角度与多圈计数并沿用最新速度，可降低快环约 20%~25% CPU 负载。
 */
#ifndef FOC_SPEED_EST_DIV
#define FOC_SPEED_EST_DIV 1U
#endif

/* 通信收发缓冲区大小（KPCD 单帧最大 258 字节） */
#ifndef FOC_COMM_RX_BUF_SIZE
#define FOC_COMM_RX_BUF_SIZE 260
#endif

#ifndef FOC_COMM_TX_BUF_SIZE
#define FOC_COMM_TX_BUF_SIZE 260
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CONFIG_H */
