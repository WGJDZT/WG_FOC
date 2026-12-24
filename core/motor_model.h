/*
 * motor_model.h - PMSM 稳态电磁电压模型（无电流环前馈解算与安全电压包络限幅）
 *
 * 适用场景：
 *  1. 无电流传感器（或运行期旁路电流 PI 环）的电压型 FOC：直接由目标电流 (Id_ref, Iq_ref)
 *     与当前电角速度 we 通过 PMSM 稳态方程解析计算 (Ud, Uq)，自动兼容反电动势与交叉感抗；
 *  2. 电压直驱（FOC_MODE_VOLTAGE_DQ）与开环电压拉转（FOC_MODE_OPENLOOP_VOLTAGE）模式：
 *     基于相电阻 Rs、电感 Ld/Lq、永磁磁链 psi_f 与有效安全电流上限 I_max_eff 构造以反电动势
 *     (0, we*psi_f) 为中心的阻抗安全电压包络，低速堵转防烧管、高速不误限速。
 */

#ifndef WG_FOC_MOTOR_MODEL_H
#define WG_FOC_MOTOR_MODEL_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 计算母线与配置允许的最大相电压矢量幅值上限 V_max = min(v_max, v_bus / sqrt(3))。
 */
foc_real_t foc_motor_model_vbus_limit(const foc_motor_param_t *param, foc_real_t v_bus);

/*
 * 无电流环前馈电压解算（Voltage-Model FOC，快环零浮点）：
 *  Ud = Rs * Id_ref - we * Lq * Iq_ref
 *  Uq = Rs * Iq_ref + we * Ld * Id_ref + we * psi_f
 * 计算结果经母线圆形电压包络限幅后写入 u_dq_out。
 */
void foc_motor_model_calc_vdq(const foc_motor_param_t *param, const foc_dq_t *i_dq_ref,
			      foc_real_t elec_speed, foc_real_t v_bus, foc_dq_t *u_dq_out);

/*
 * 基于电机稳态阻抗与反电动势的安全电压包络限幅（快环零浮点）：
 *  - 先以反电动势矢量 (0, we * psi_f) 为中心、以稳态阻抗 Zd = hypot(Rs, we*Ld) 与
 *    Zq = hypot(Rs, we*Lq) 为尺度，将等效稳态相电流幅值约束在 i_max_eff 以内；
 *  - 再经母线圆形电压包络 V_max 限幅，确保电压直驱与开环拉转工况下既不过流也不超调制。
 */
void foc_motor_model_limit_vdq(const foc_motor_param_t *param, foc_real_t i_max_eff,
			       foc_real_t elec_speed, foc_real_t v_bus, foc_dq_t *u_dq_io);

/*
 * 由当前施加电压 u_dq 与电角速度 we 反推稳态等效 d/q 电流（供无电流采样遥测诊断使用，零浮点）。
 */
void foc_motor_model_est_idq(const foc_motor_param_t *param, const foc_dq_t *u_dq,
			     foc_real_t elec_speed, foc_dq_t *i_dq_out);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_MOTOR_MODEL_H */
