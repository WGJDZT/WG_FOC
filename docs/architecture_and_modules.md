# WG_FOC 传感器解算、非线性补偿、通信协议与编译裁剪参考

> 返回主介绍：[README.md](../README.md)

本文档汇总 `WG_FOC` 各子系统的核心实现细节、协议定义、编译期宏开关以及全仓目录文件职责索引。

---

## 目录

- [1. 全速域传感器电角度锁相与速度解算](#1-全速域传感器电角度锁相与速度解算)
- [2. 非线性补偿、单电阻移相与 64 帧故障黑匣子](#2-非线性补偿单电阻移相与-64-帧故障黑匣子)
- [3. 通信协议详解（KPCD Rev4.4 + WG-CDNP v2 / CAN MIT）](#3-通信协议详解kpcd-rev44--wg-cdnp-v2--can-mit)
- [4. 编译期功能宏裁剪速查表](#4-编译期功能宏裁剪速查表)
- [5. 完整目录结构与每文件职责总览](#5-完整目录结构与每文件职责总览)

---

## 1. 全速域传感器电角度锁相与速度解算

针对磁编码器/ABZ 编码器、线性霍尔、开关霍尔与无感观测器，框架通过统一 [`observer/sensor_if.h`](../observer/sensor_if.h) 契约无缝切换：

| 传感器 / 观测器 | 实现文件 | 电角度解算（含 PLL 锁相） | 全速域速度解算 |
| :--- | :--- | :--- | :--- |
| **磁编 / ABZ 编码器** | [`observer/encoder.c`](../observer/encoder.c)<br>[`observer/speed_est.c`](../observer/speed_est.c) | 原始机械角 + 64 点单圈 INL/偏心查表补偿 × $N_p - \theta_{\text{off}}$ + 1.5 拍相位超前补偿，多圈无溢出计数 | CPR 自动推导 2-LSB M/T 低速死区 + 转速/误差双触发自适应带宽三阶 ESO（快起缓降 + 飞车重同步），支持 `FOC_SPEED_EST_DIV` 分频降负载 |
| **线性霍尔（3 路 120° / 2 路 90°）** | [`observer/linear_hall.c`](../observer/linear_hall.c)<br>[`observer/speed_est.c`](../observer/speed_est.c) | 归一化 Clarke / 正交 `atan2` 解算原始角，经**独立高速正交 PLL**（`angle_pll`，默认 120 Hz，与测速解耦）抑制 ADC 噪声与空间谐波 + 1.5 拍相位超前 | 独立全速域自适应 M/T + 三阶 ESO（默认 12~100 Hz），支持 `FOC_SPEED_EST_DIV` 分频 |
| **三路开关霍尔（6 扇区）** | [`observer/hall.c`](../observer/hall.c) | 6 扇区解码 + **扇区安全窗（±35°）约束自适应正交 PLL**（正交鉴相 + 6 扇区速度锚定 + 换向/失锁重同步），消除 60° 换相跳变 | 低速单扇区 M/T（支持可选硬件微秒捕获 `read_hall_period_us`）+ 中高速 6 扇区 360° 整周期滑动均值 + 1.25× 减速包络归零 |
| **无感磁链 / SMO / HFI + 热备** | [`observer/obs_flux.c`](../observer/obs_flux.c)<br>[`observer/obs_smo.c`](../observer/obs_smo.c)<br>[`observer/obs_hfi.c`](../observer/obs_hfi.c)<br>[`observer/sensor_redundancy.c`](../observer/sensor_redundancy.c) | 归一化磁链（防 IQ20 小磁链平方下溢）、SMO（动态 LPF 相位滞后解析补偿 + 正反转极性自适应）、HFI（脉冲饱和 N/S 极性判别） | 正交锁相环输出平滑电角速度；`sensor_redundancy` 支持有感为主 + 无感热备防抖平滑切换 |

---

## 2. 非线性补偿、单电阻移相与 64 帧故障黑匣子

| 模块 | 实现文件 | 原理与工程处理 | 关键接口 / 宏 |
| :--- | :--- | :--- | :--- |
| **死区补偿** | [`core/comp.c`](../core/comp.c) / [`core/svpwm.c`](../core/svpwm.c) | 按 $\Delta D = t_{\text{dead}} \cdot f_{\text{pwm}}$ 叠加过零平滑死区补偿，支持切换至**参考电流方向模式**消除轻载采样噪声抖动 | `foc_comp_set_deadtime()`<br>`foc_comp_set_deadtime_ref_mode()` |
| **静/库仑/粘滞摩擦前馈** | [`core/comp.c`](../core/comp.c) | 静止意图启动突破静摩擦 $I_{\text{static}}$，低速区 Stribeck 平滑过渡至库仑动摩擦 $I_{\text{coulomb}}$ + 粘滞项 $K_v \omega_m$ | `foc_comp_set_friction()` |
| **256 点齿槽转矩补偿** | [`core/comp.c`](../core/comp.c) / [`calib_anticog.c`](../calibration/calib_anticog.c) | 机械单圈 256 点归一化 `int8_t` 查表线性插值；内置正反转均值消摩擦自动标定状态机与 Modbus CRC16 校验 | `foc_app_start_anticog_calib()`<br>KPCD `0x00E0..0x00E6` |
| **2 级机械谐振陷波器** | [`control/notch.c`](../control/notch.c) | 2 级级联 Direct Form II 转置二阶陷波滤波器（定点零浮点），作用于外环输出 $I_{q,\text{ref}}$ 抑制弹性传动共振峰 | `foc_controller_set_notch()`<br>`FOC_ENABLE_NOTCH` |
| **6 次谐波 Quasi-PR 抑制** | [`control/harmonic_pr.c`](../control/harmonic_pr.c) | 自适应频率 SOGI 准谐振器实时跟踪 $6|\omega_e|$，抑制死区与 5/7 次空间谐波引发的 d/q 电流脉动（快环零浮点） | `foc_controller_set_harmonic_pr()`<br>`FOC_ENABLE_HARMONIC_PR` |
| **单电阻非对称移相重构** | [`core/single_shunt.c`](../core/single_shunt.c) | 左半周期移相保证最小 ADC 建立窗口、右半周期等量反向补偿（零基波电压畸变），基尔霍夫定律重构三相电流 | `foc_single_shunt_calc_window()`<br>`foc_single_shunt_reconstruct()` |
| **64 帧故障黑匣子录波** | [`protection/blackbox.c`](../protection/blackbox.c) | 快环零浮点循环录波（`id/iq/ud/uq/v_bus/θe/ωm/fault`），致命故障自动保留前 75% + 续录后 25% 后冻结，按时间正序导出 | `foc_blackbox_read()`<br>`FOC_ENABLE_BLACKBOX` |

---

## 3. 通信协议详解（KPCD Rev4.4 + WG-CDNP v2 / CAN MIT）

### 3.1 KPCD Rev4.4 + WG-CDNP v2（串口 / USB-C / RS-485 CDBUS）

帧格式（100% 沿用 Duke CDBUS/CDNET L0，Modbus CRC-16 覆盖包头到负载；在 CDFOC v4.3.1 与 WG Dual FOC R5 上自动与 `CDCTL01A` 硬件 CRC 无缝桥接）：

```text
+---------+---------+-----+----------+----------+-----------------+-------+-------+
| SRC_MAC | DST_MAC | LEN | SRC_PORT | DST_PORT | PAYLOAD (0~251) | CRC_L | CRC_H |
+---------+---------+-----+----------+----------+-----------------+-------+-------+
```

| 端口 | 名称 | 归属 | 核心功能 |
| :---: | :--- | :-: | :--- |
| `0x01` | 信息查询与查找 | KPCD 兼容 | 空包查询设备型号/序列号/版本；子命令 `0x10` 支持按地址段与字符串错峰查找 |
| `0x05` | 寄存器读写 | 兼容 + 扩展 | `0x0000..0x04B4` 100% 兼容原版；**`0x0500..0x073F` 零 RAM 稀疏映射 WG_FOC 全量 SI 物理寄存器**（电机模型/温补、LQR/ADRC 专属增益、2 级陷波、谐波 PR、死区/摩擦/齿槽/INL、S 型 Jerk、动态 4 通道波形选择与 64B 连续 SI 遥测） |
| `0x06` | 寄存器快速读写 | KPCD 兼容 | 单轴 `write` 与多轴组播 `write_multi`（`src_port bit4`），支持部分写入与无回复位 |
| `0x08` | IAP 固件升级 | KPCD 兼容 | `erase (0x2F)`、`write (0x20)`、`write_nr (0xA0)`、`read (0x00)`、`cal_crc (0x10)`（R5 严格写保护 `BOOT 32 KB` 与 `NV_PARAM 16 KB`） |
| `0x09` / `0x0A` | 调试打印 / 波形 | KPCD 兼容 | 文本日志上报与 Type 0 / Type 1 二进制波形上报 |
| **`0x10`** | **`CAPABILITY`** | **WG-CDNP v2** | **32B 结构化能力自发现**：连接 1 帧返回协议版本、控制路径、电角度源、25 位 `WG_CAP_*` 特征位图、Schema SHA-256 指纹 (`0xB63FCCFD`) 与快/中环频率 |
| **`0x11`** | **`RPC`** | **WG-CDNP v2** | **统一异步校准/系统任务 RPC**：`START / STATUS / ABORT` 调度 6 类自校准、惯量 $J/B$ 辨识、重算 LQR DARE、重装黑匣子与**一键全套有感参数辨识 (`WG_RPC_TASK_FULL_MOTOR_ID = 9`)** |
| **`0x12`** | **`BLOB`** | **WG-CDNP v2** | **分片大块二进制对象传输（带 CRC-16）**：单根 RS-485 线直接拉取 64 帧二进制黑匣子（`BLOB_ID=1`），双向读写 256 点齿槽表（`BLOB_ID=2`）与 64 点 INL 表（`BLOB_ID=3`） |
| **`0x13`** | **`DIAG`** | **WG-CDNP v2** | **32B 实时诊断快照**：原子返回 32 位活动/锁存故障、DRV8323/R5 联锁与 `nFAULT` 锁存位、状态机/模式、黑匣子状态、温升降额系数与快环 ISR 平均/峰值耗时（$\mu\text{s}$） |
| **`0x14`** | **`SYNC`** | **WG-CDNP v2** | **多轴同步触发**：各轴单播 `ARM_TARGET` 预装 SI 模式与目标值，主站 1 帧广播 `0xFF EXEC_SYNC` 实现全总线微秒级同步启动（R5 自动汇聚至单次 `PC9 ARM` 上升沿） |

> **单一真相源（Single Source of Truth）**：修改 [`comm/wg_cdnp_schema.json`](../comm/wg_cdnp_schema.json) 后运行 `python3 scripts/gen_wg_cdnp.py`，同步刷新固件 [`comm/wg_cdnp_defs.h`](../comm/wg_cdnp_defs.h) 与 `WG_FOC_Studio` 的 `wg_cdnp_defs.py`，杜绝偏移漂移。

### 3.2 机器人关节 CAN 8 字节 MIT 运控协议（[`comm/can_mit.h`](../comm/can_mit.h)）
- **控制帧（8B 大端位打包）**：`pos[16] | vel[12] | kp[12] | kd[12] | torque_ff[12]`；
- **特殊指令帧**（前 7 字节全 `0xFF`）：`0xFC` 使能、`0xFD` 失能、`0xFE` 设当前位置为零位；
- **反馈帧（8B）**：`id[8] | pos[16] | vel[12] | torque[12] | temp_mos[8] | fault_low[8]`。

---

## 4. 编译期功能宏裁剪速查表

所有功能均可在 [`foc_config.h`](../foc_config.h) 或编译器 `-D` 选项中自由裁剪，未启用模块零 Flash / 零 RAM 开销：

| 宏名称 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `FOC_USE_FLOAT` | `1` | `1` = 单精度 `float`（带 FPU MCU）；`0` = `int32_t` IQ 定点（无 FPU MCU，全热路径零浮点） |
| `FOC_FIXED_Q` / `FOC_FIXED_SATURATE` | `20` / `1` | IQ 定点小数位宽与 64 位防回卷饱和乘法开关 |
| `FOC_CTRL_PATH` | `1` | `1` = `CASCADE_PID`（串级 PID）；`2` = `HYBRID_LQR`；`3` = `ADRC` |
| `FOC_ENABLE_CURRENT_LOOP` | `1` | `1` = 常规 d/q 电流 PI 闭环；`0` = 编译期旁路电流环，纯电机稳态模型电压型 FOC |
| `FOC_ENABLE_MOTOR_MODEL` | `1` | 电机稳态前馈模型与电压直驱/开环/预定位安全电压包络限幅 |
| `FOC_ENABLE_SINGLE_SHUNT` | `1` | 单电阻母线非对称移相采样窗口计算与三相电流重构模块 |
| `FOC_ENABLE_CAN_MIT` | `1` | 机器人关节 CAN 8 字节 MIT 运控协议编解码与阻抗模式一站式桥接 |
| `FOC_ENABLE_FLYING_START` | `1` | 高速飞车无冲击启动（高阻态捕捉初速 + 反电动势积分预加载直切闭环） |
| `FOC_ENABLE_HARMONIC_PR` | `1` | 自适应频率 6 次谐波准比例谐振（Quasi-PR / SOGI）电流脉动抑制器 |
| `FOC_ENABLE_BLACKBOX` / `FOC_BLACKBOX_DEPTH` | `1` / `64U` | 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75%+后 25% 冻结） |
| `FOC_ENABLE_DECOUPLING` / `FOC_ENABLE_FIELD_WEAKENING` | `1` / `0` | 电流环交叉耦合+反电势前馈解耦 / 高速电压裕度弱磁拓速 |
| `FOC_ENABLE_MTPA` / `FOC_ENABLE_NOTCH` | `1` / `1` | 内置式 IPMSM 最大转矩电流比分配 / 2 级机械谐振陷波滤波器 |
| `FOC_ENABLE_REGEN_LIMIT` / `FOC_ENABLE_THERMAL_DERATING` | `1` / `1` | 再生制动母线防过压主动限流 / 功率管与绕组温升软降额 |
| `FOC_ENABLE_RS_TEMP_COMP` | `1` | 定子绕组铜阻 $R_s(T)$ 温度在线补偿（铜温度系数 `0.00393/°C`） |
| `FOC_ENABLE_COMP` / `FOC_ENABLE_ENC_INL` | `1` / `1` | 死区/摩擦/齿槽补偿模块 / 64 点磁编单圈 INL 偏心修正表 |
| `FOC_ENABLE_NV_LUTS` | `1` | 参数表 v4 持久化 256 点齿槽表 + 64 点编码器 INL 表（约 332 B，小 Flash 可置 `0`） |
| `FOC_ENABLE_SMO` / `FOC_ENABLE_FLUX_OBS` / `FOC_ENABLE_HFI` | `0` / `0` / `0` | 无感滑模 / 归一化非线性磁链 / 高频注入观测器（按需置 `1` 启用） |
| `FOC_SPEED_EST_DIV` | `1U` | 快环全速域测速分频比（低端 MCU 设为 `2U`/`4U` 可降快环 ~20%~25% 负载） |
| `FOC_ENABLE_SCOPE` / `FOC_SCOPE_RING_DEPTH` | `1` / `8U` | VOFA+ JustFloat 波形上报开关与无锁 SPSC 环形队列深度（2 的幂） |

---

## 5. 完整目录结构与每文件职责总览

```text
WG_FOC/
├── CMakeLists.txt                   # 顶层构建脚本（支持 -DFOC_USE_FLOAT 与 -DFOC_CTRL_PATH）
├── Doxyfile                         # Doxygen 一键离线中文 HTML API 参考手册配置（doxygen Doxyfile）
├── foc_config.h                     # 全局编译期宏开关（精度、控制路径、内环模式、补偿与裁剪）
├── .clang-format                    # Linux 内核 C 代码风格配置
│
├── docs/                            # 【专题技术文档】控制路径详解、模块协议速查、R5 线序与移植指南
│
├── core/                            # 【核心基础设施层】纯 C99，硬件无关且与具体控制算法解耦
│   ├── types.h                      # 基础类型、零双精度 IQ 定点原语（饱和乘/除）、多圈 foc_pos_t 与枚举
│   ├── math_util.h / .c             # 单次互补查表 2× 提速 sin/cos、三阶定点 atan2、hypot/sqrt_mul、CRC16、正交 PLL
│   ├── transform.h / .c             # 等幅值 Clarke / Park / 反变换
│   ├── svpwm.h / .c                 # 7 段/5 段 SVPWM、六边形等相角过调制与死区补偿
│   ├── comp.h / .c                  # 死区（实测/参考电流）、静/动摩擦、齿槽转矩查表插值补偿
│   ├── traj.h / .c                  # 多圈无溢出 T 型 / 精确 7 段式在线无超调 S 型轨迹规划器（含加速度前馈）
│   ├── fsm.h / .c                   # 电机运行状态机（四类自校准态、高速飞车无冲击启动、无感拖转切环与故障停机）
│   ├── motor_model.h / .c           # PMSM 稳态电磁电压模型（无电流环前馈解算、阻抗/反电势安全电压包络、稳态电流估算）
│   ├── single_shunt.h / .c          # 单电阻非对称移相采样窗口计算（零基波畸变）与三相电流重构（零浮点）
│   └── controller.h / .c            # 单轴 FOC 总控调度（临界区锁、无扰切模式、2 级陷波、MTPA、再生限流、温升降额与 Rs 温补）
│
├── control/                         # 【独立控制器与编译期可选控制路径层】
│   ├── ctrl_path.h                  # 控制路径统一契约（电流/速度/位置/阻抗，编译期择一绑定，零虚函数开销）
│   ├── pid.h / .c                   # 独立积木：离散 PID（条件钳位/回算抗饱和、微分低通、前馈）
│   ├── current_loop.h / .c          # 独立积木：d/q 电流环（极零点自整定、解耦、飞车反电势预加载、d 轴优先电压圆与弱磁）
│   ├── notch.h / .c                 # 独立积木：2 级级联机械谐振抑制二阶陷波滤波器（DF-II 转置零浮点）
│   ├── harmonic_pr.h / .c           # 独立积木：自适应频率 6 次谐波准比例谐振（Quasi-PR / SOGI，零浮点）
│   ├── lqr.h / .c                   # 独立积木：LQR/LQI 状态反馈控制器（含离线双精度 2x2/3x3 DARE 求解器）
│   ├── adrc.h / .c                  # 独立积木：一阶线性自抗扰速度控制器（LADRC，二阶 LESO 主动抗扰）
│   ├── path_cascade_pid.h / .c      # 【默认控制路径】纯 PID 串级：位置 PID -> 速度 PI -> 电流 d/q PI
│   ├── path_hybrid_lqr.h / .c       # 【混用 LQR 路径】外环全状态反馈 LQI/LQR + 内环 FOC 电流环
│   └── path_adrc.h / .c             # 【ADRC 自抗扰路径】位置 PID -> 速度 LADRC + 内环 FOC 电流环
│
├── observer/                        # 【传感器与观测器层】
│   ├── sensor_if.h                  # 统一传感器/观测器虚函数表接口
│   ├── speed_est.h / .c             # 低/中/高速全覆盖自适应速度解算器（M/T + 自适应三阶 ESO）
│   ├── encoder.h / .c               # 磁编/ABZ 解算、64 点单圈 INL/偏心查表补偿、多圈计数、CPR 自适配与分频测速
│   ├── linear_hall.h / .c           # 线性霍尔（3 路 120° / 2 路 90°）独立高速正交 PLL 锁相与全速域测速
│   ├── hall.h / .c                  # 开关霍尔 6 扇区解码、扇区约束自适应正交 PLL 锁相、6 扇区均值测速与硬件捕获
│   ├── obs_{smo,flux,hfi}.h / .c    # 无感观测器（动态相位补偿 SMO / 归一化非线性磁链 / HFI 极性判别）
│   └── sensor_redundancy.h / .c     # 双模传感器热备容错聚合器（有感为主 + 无感热备防抖平滑切换）
│
├── calibration/                     # 【参数辨识与自校准层】
│   ├── calib_offset.h / .c          # ADC 电流零偏自动校准（float 计数防 IQ20 溢出）
│   ├── calib_motor.h / .c           # 相电阻 Rs、零压泄放/扣电阻压降相电感 Ls 与恒速稳态永磁磁链 psi_f 辨识
│   ├── calib_encoder.h / .c         # 编码器/线性霍尔方向检测、极对数校验与双向圆平均消摩擦零偏对齐
│   ├── calib_anticog.h / .c         # 正反转均值消摩擦的 256 点齿槽转矩自动标定
│   └── calib_inertia.h / .c         # 正弦激励锁相解调机械转动惯量 J 与阻尼 B 辨识（直连 LQR DARE / ADRC b0）
│
├── protection/                      # 【安全与故障保护层】
│   ├── fault.h / .c                 # 32 位故障位图、锁存与清除管理（含三相断相/不平衡致命故障）
│   ├── monitor.h / .c               # 快/慢过流、超压瞬时抑止与定时过欠压、再生限流、温升软降额、断相、堵转与跟随超差
│   └── blackbox.h / .c              # 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75%+后 25% 窗口冻结）
│
├── hal/                             # 【硬件抽象接口层】纯头文件契约
│   └── hal_{pwm,adc,encoder,time}.h # PWM、ADC、编码器/霍尔（含硬件周期捕获）、微秒时间与临界区接口
│
├── hardware/WG-Dual-R5/             # 【WG Dual FOC R5 开源硬件工程包】（AT32F435RGT7 双轴四层板，12–24 V）
│   ├── 01_EDA/                      # 嘉立创 EDA 专业版工程及独立 ZIP
│   ├── 02_Drawings/                 # 三维渲染、原理图、铜层、装配、线序和首件检查表
│   ├── 03_CAM/                      # Gerber、钻孔、钢网与工艺说明
│   ├── 04_BOM/                      # 采购清单、贴装坐标、线束和成本估算
│   ├── 05_WG_FOC/                   # 双轴硬件核对、上电诊断与主机测试脚本
│   ├── 06_Checks/                   # 电气、制造、采样时序与验证记录
│   └── 07_Source/                   # 手工走线、过孔与铜区坐标
│
├── bsp/                             # 【板级移植模板与实机支持包】
│   ├── template/                    # 最小编译验证桩模板（bsp_board_cfg.h, bsp_*.c）
│   ├── stm32g4/                     # STM32G4 通用参考 BSP（6x 互补 PWM + ADC 注入 + DWT + SPI 磁编 + Hall 捕获）
│   ├── cdfoc_v4/                    # CDFOC v4.3.1 单轴实机 BSP（STM32G431 + DRV8323RS + TLE5014 + CDCTL01A + A/B Flash）
│   └── wg_dual_r5/                  # WG Dual FOC R5 双轴实机 BSP（AT32F435RGT7 + 链接脚本 + 7 路中断例程 + PC14/PC7 nFAULT 下降沿短脉冲锁存 + CAN2 MIT + 0x08 IAP + 双 MAC 路由 + 一键辨识 + 双轴 A/B Flash）
│
├── comm/                            # 【通信与调试层】
│   ├── comm_if.h                    # UART/RS-485/USB/CAN 传输抽象接口
│   ├── kpcd_regmap.h / .c           # KPCD Rev4.4 寄存器表、Flash 稀疏默认表、临界区同步与应答后改参/复位派发
│   ├── kpcd_protocol.h / .c         # KPCD/CDBUS L0 帧重组、端口路由（0x01..0x0A + WG-CDNP v2 0x10..0x14）与超时看门狗
│   ├── wg_cdnp_schema.json          # WG-CDNP v2 单一真相源协议 Schema（与上位机共享 SHA-256 指纹）
│   ├── wg_cdnp_defs.h               # 由 Schema 自动生成的 WG-CDNP v2 端口、25 位能力掩码与 0x0500..0x073F SI 寄存器地址表
│   ├── wg_cdnp.h / .c               # WG-CDNP v2 协议扩展引擎（能力自发现、零 RAM SI 寄存器、RPC、BLOB、DIAG 与 SYNC）
│   ├── scope.h / .c                 # VOFA+ JustFloat 波形上报（快环零浮点 8 帧无锁 SPSC 队列、16 路动态信号切换）
│   └── can_mit.h / .c               # 机器人关节 CAN 8 字节 MIT 运控协议编解码（使能/失能/设零/阻抗控制与回包）
│
├── scripts/
│   └── gen_wg_cdnp.py               # 单一真相源协议代码生成器（同步输出固件 C 头文件与 WG_FOC_Studio Python 定义）
│
├── tools/
│   └── wg_dual_r5_hil_bridge.c      # 真 C 固件 ↔ WG_FOC_Studio Linux POSIX PTY 跨语言联调桥（双轴 RK4 PMSM + 真实 wg_dual_r5_app.c）
│
├── app/                             # 【应用集成层】
│   ├── param_store.h / .c           # 带 CRC32 的掉电参数表 v4（PID/LQR/ADRC、Rs 参考温度、摩擦、256 点齿槽与 64 点 INL 表）
│   ├── motor_app.h / .c             # 单轴顶层装配入口（独立 scope_comm、六类自校准/磁链/惯量自整定、RPC 与黑匣子导出）
│   └── dual_motor.h / .c            # 双轴 FOC 错相 180° 同步调度、跨轴故障联动急停与总母线电流估算
│
├── .github/workflows/ci.yml         # GitHub Actions CI（9 任务：六矩阵测试/零浮点 + 宏裁剪 + ARM M4F/AT32F435 HAL/M3 + clang-format）
│
└── tests/                           # 【PC 仿真与单元测试】
    ├── at32f435_hal_stub/           # Artery AT32F435/437 CMSIS/外设库编译体检桩头文件（覆盖 -DWG_FOC_USE_AT32F435_HAL -Werror）
    ├── sim_pmsm.h / .c              # RK4 PMSM 连续物理模型（含编码器与线性霍尔模拟）
    ├── test_transform_svpwm.c       # 数学库、变换、SVPWM、弱磁、补偿、S/T 轨迹、单电阻、MIT、谐波 PR、黑匣子与 CDFOC 单测
    ├── test_closedloop.c            # 磁编 + 3 路/2 路线性霍尔完整三环闭环仿真测试
    ├── test_kpcd_protocol.c         # KPCD Rev4.4 官方报文 + WG-CDNP v2 能力/SI 寄存器/BLOB/RPC/DIAG/SYNC 全套单测
    ├── test_sensorless_calib.c      # 无感磁链/SMO 切环 + Rs/Ls/磁链/编码器/惯量辨识 + 电压型 FOC + 飞车启动仿真
    └── test_wg_dual_r5.c            # WG Dual FOC R5 11 套全链路测试（安全联锁、5 款 SPI/ABZ/霍尔、双轴 Flash、双 MAC、一键辨识、SYNC、CAN2 MIT、0x08 IAP 与 PC14/PC7 8 µs nFAULT 下降沿短脉冲捕获/恢复）
```
