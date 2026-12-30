<div align="center">

# WG_FOC

**纯 C99、零动态分配、面向工业伺服与机器人关节的永磁同步电机（PMSM / BLDC）开源矢量控制框架与双轴硬件平台**

[![CI](https://github.com/WGJDZT/WG_FOC/actions/workflows/ci.yml/badge.svg)](https://github.com/WGJDZT/WG_FOC/actions/workflows/ci.yml)
![Language](https://img.shields.io/badge/Language-C99-00599C?style=flat-square&logo=c)
![Style](https://img.shields.io/badge/Style-Linux%20Kernel-FCC624?style=flat-square&logo=linux&logoColor=black)
![Precision](https://img.shields.io/badge/Math-Float%20%7C%20IQ20%20Fixed--Point-2EA043?style=flat-square)
![Control](https://img.shields.io/badge/Control-PID%20%7C%20LQR%20%7C%20ADRC-8B5CF6?style=flat-square)
![Protocol](https://img.shields.io/badge/Protocol-WG--CDNP%20v2%20%7C%20CAN%20MIT-FF6F00?style=flat-square)

<a href="hardware/WG-Dual-R5/02_Drawings/look-front.png">
  <img src="hardware/WG-Dual-R5/02_Drawings/look-front.png" width="540" alt="WG Dual FOC R5 双轴控制板三维装配图">
</a>

**[WG Dual FOC R5 双轴控制板](hardware/WG-Dual-R5/)** · `AT32F435RGT7` (288 MHz M4F) · 12–24 V DC · 99 × 98 mm · [原理图](hardware/WG-Dual-R5/02_Drawings/Schematic.pdf) · [嘉立创工程](hardware/WG-Dual-R5/01_EDA/WG-Dual-R5-JLCEDA.zip?raw=true)

<sub>三维装配渲染图（工程样板，待投板验证）· 点击查看原图</sub>

[快速上手](#快速上手) · [上位机展示](#配套上位机-wg_foc_studio) · [系统架构](#系统架构与实时调度) · [控制路径选型](#控制路径与内环选型) · [硬件与 BSP](#wg-dual-foc-r5-与实机-bsp) · [算力基线](#资源占用与-mcu-算力基线) · [专题文档](#专题文档导航)

</div>

---

## 核心亮点

- **硬核嵌入式纯 C99 工程底座**：多实例句柄设计、**零 `malloc`/`free`**、临界区原子保护、Linux 内核代码风格（`clang-format` 强制门禁）与全仓中文 kernel-doc 注释（支持 `doxygen Doxyfile` 一键生成离线手册）。
- **三大编译期外环路径 × 双内环架构**：
  - 外环按 `FOC_CTRL_PATH` 编译期择一链接（零未用 Flash/RAM）：**`CASCADE_PID`**（串级 PID，默认）、**`HYBRID_LQR`**（全状态反馈 LQI + 离线 DARE 黎卡提自整定）、**`ADRC`**（速度一阶 LADRC + 二阶 LESO 自抗扰）；
  - 内环同时支持 **高带宽 d/q 电流 PI 闭环**（解耦 + d 轴优先圆限幅 + 6 次谐波 Quasi-PR + 可选弱磁）与 **无电流环 PMSM 稳态电压模型**，全链路复用 T/7 段 S 型轨迹规划、2 级陷波、MTPA、再生限流、温升降额、摩擦/256 点齿槽/死区补偿及 64 帧故障黑匣子。
- **浮点 / IQ20 定点双精度 + CI 零软浮点断言**：`FOC_USE_FLOAT=0` 时在 Cortex-M3 上经 `objdump` 反汇编强制校验核心热路径**零浮点指令**，无 FPU 芯片也能稳定跑 16–20 kHz。
- **全传感器覆盖与热备容错**：原生支持 **SPI 磁编**（AS5047P/MT6816/MT6825/MA730/TLE5014，64 点 INL 补偿）、**ABZ**、**线性霍尔**（独立正交 PLL）、**开关霍尔**（扇区约束 PLL + 正反转自动学习）与 **无感磁链 / SMO / HFI + 双模热备无缝切环**。
- **软硬件 + 上位机端到端闭环**：完整提供开源双轴板 **[`WG Dual FOC R5`](hardware/WG-Dual-R5/)** + 实机固件 BSP（含 `PC14/PC7 nFAULT` 8 µs 短脉冲外部中断锁存、`CAN2 MIT`、`0x08 IAP` 与一键参数辨识）+ 配套跨平台调试上位机 **[WG_FOC_Studio](https://github.com/WGJDZT/WG_FOC_Studio)**，并在 PC 上支持真实 C 固件 Linux PTY 跨语言联调。

---

## 快速上手

### 1. PC 端一键编译与闭环物理仿真测试（含 R5 全链路 11 套测试）

```bash
# 默认路径：单精度浮点 + 纯 PID 串级（可选 HYBRID_LQR / ADRC，或 -DFOC_USE_FLOAT=OFF 测 IQ20 定点）
cmake -S . -B build -DFOC_USE_FLOAT=ON -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build -j
ctest --test-dir build --output-on-failure
```

### 2. 启动真实 C 固件 HIL 联调桥，直连 `WG_FOC_Studio` 上位机

```bash
# 启动双轴 RK4 物理电机 + 真实 wg_dual_r5_app.c 固件的 POSIX PTY 串口桥
./build/wg_dual_r5_hil_bridge --speedup 25

# 终端打印 PTY=/dev/pts/N 后，可直接用 WG_FOC_Studio 图形界面或 CLI 连接：
#   wg-foc-cli --port /dev/pts/N --baud 115200 scan
#   wg-foc-cli --port /dev/pts/N --baud 115200 --mac 0x01 motor-id
```

### 3. 按需裁剪编译与生成离线 API 文档

```bash
# 例：无 FPU 定点 + 启用无感观测器 + 弱磁 + 4 分频测速 + 无电流采样电压型 FOC
cmake -S . -B build_custom -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=ADRC \
      -DCMAKE_C_FLAGS="-DFOC_ENABLE_FLUX_OBS=1 -DFOC_ENABLE_FIELD_WEAKENING=1 -DFOC_ENABLE_CURRENT_LOOP=0 -DFOC_SPEED_EST_DIV=4U"
cmake --build build_custom -j

# 生成中文 HTML API 参考手册（需安装 doxygen）
doxygen Doxyfile
```

---

## 配套上位机 [WG_FOC_Studio](https://github.com/WGJDZT/WG_FOC_Studio)

配合同源协议 **KPCD Rev4.4 + WG-CDNP v2**（由 [`comm/wg_cdnp_schema.json`](comm/wg_cdnp_schema.json) 单一真相源同步生成 C/Python 定义），提供 PySide6 + pyqtgraph 桌面界面与零 Qt 产测命令行 `wg-foc-cli`：

| 实时仪表盘与多轴遥测控制 | 高速波形示波器与频域 / 参数调优 |
| :---: | :---: |
| <img src="https://raw.githubusercontent.com/WGJDZT/WG_FOC_Studio/main/docs/images/01_dashboard.png" alt="WG_FOC_Studio 主控仪表盘" width="440"> | <img src="https://raw.githubusercontent.com/WGJDZT/WG_FOC_Studio/main/docs/images/02_scope_bode.png" alt="WG_FOC_Studio 示波器与调参视图" width="440"> |

- **能力自发现（Port `0x10`）**：连上 1 帧自动识别控制路径、传感器类型、25 位编译特征与 Schema 指纹；
- **一键参数辨识（Port `0x11` RPC）**：全自动推进 1024 帧零偏 → `Rs/Ls` → 编码器/霍尔对齐 → 磁链 `psi_f`/`Kt` → 惯量 `J/B` → 写 Flash；
- **64 帧故障黑匣子 & LUT 传输（Port `0x12` BLOB）**：直接导出故障前后波形，读写 256 点齿槽表与 64 点 INL 表；
- **多轴微秒级同步启动（Port `0x14` SYNC）** 与 **在线升级（Port `0x08` IAP）**。

---

## 系统架构与实时调度

```mermaid
flowchart TD
    subgraph APP["应用与通信层 (app/ · comm/)"]
        A1["motor_app / dual_motor / param_store v4 (CRC32 + LUTs)"]
        A2["KPCD Rev4.4 + WG-CDNP v2 (0x10..0x14) / CAN 8B MIT / VOFA+ SPSC"]
    end

    subgraph CTRL["编译期可插拔控制层 (control/ctrl_path.h)"]
        P1["CASCADE_PID<br/>串级 PID (默认)"]
        P2["HYBRID_LQR<br/>全状态 LQI + DARE"]
        P3["ADRC<br/>速度 LADRC + LESO"]
        IN["current_loop (d 轴优先圆限幅 / 弱磁) · notch · harmonic_pr"]
    end

    subgraph CORE["核心算法与安全层 (core/ · calibration/ · protection/)"]
        C1["controller · motor_model · single_shunt · traj (T/7段S) · fsm · svpwm · comp"]
        C2["5 类在线/离线辨识 (零偏 / Rs-Ls-磁链 / 编码器 / 256点齿槽 / 正弦惯量 J)"]
        C3["32 位故障位图 · 断相/再生/温升降额 · 64 帧故障黑匣子"]
    end

    subgraph OBS["传感器与观测器层 (observer/sensor_if.h)"]
        O1["encoder (64点INL) · linear_hall (PLL) · hall (6扇区PLL) · speed_est (M/T+ESO)"]
        O2["obs_flux · obs_smo · obs_hfi · sensor_redundancy (有感+无感热备)"]
    end

    subgraph HW["硬件抽象与平台层 (hal/ · bsp/ · tests/)"]
        H1["hal_{pwm,adc,encoder,time}.h 纯契约"]
        H2["bsp/wg_dual_r5 (AT32F435双轴) · bsp/cdfoc_v4 (STM32G431) · bsp/stm32g4 · sim_pmsm"]
    end

    APP --> CORE
    CORE --> CTRL
    P1 --> IN
    P2 --> IN
    P3 --> IN
    CORE --> OBS
    CORE --> HW
    OBS --> HW
```

### 三级实时调度模型

| 调度层级 | 典型频率 | 触发源 | 核心职责 |
| :--- | :---: | :--- | :--- |
| **Fast Loop（快环）** | 16 ~ 40 kHz | PWM 谷底触发 ADC 注入中断 | 相电流重构 → 瞬时过流保护 → 传感器/观测器电角度与测速 → 摩擦/齿槽前馈 → d/q 电流 PI（或稳态电压模型）→ SVPWM + 死区补偿 → 64 帧黑匣子与 VOFA+ 零浮点入队 |
| **Medium Loop（中环）** | 1 ~ 4 kHz | 定时中断 / 快环分频 | 温度采样与 $R_s(T)$ 温补 → 过欠压/断相/堵转/跟随超差监测 → 状态机与 7 段 S 型轨迹规划 → 外环（PID / LQR / ADRC）→ 2 级陷波 / 再生限流 / MTPA / 温升降额 |
| **Slow Loop（慢环）** | 10 ~ 200 Hz | `main()` 主循环 | 原子遥测抓取 → KPCD / WG-CDNP v2 / CAN MIT 协议帧解析与错峰回包 → 一键辨识状态机推进 → 波形出队发送 → CRC32 参数写 Flash |

---

## 控制路径与内环选型

> 逐条数学推导、Mermaid 信号流框图、状态机、调参步骤与公式详解请阅读：**[`docs/control_paths.md`](docs/control_paths.md)**。

### 三大外环路径横向对比（`-DFOC_CTRL_PATH=...`）

| 路径 | 核心算法 | 模型依赖 | 动态跟踪 | 抗负载/变惯量扰动 | 推荐场景 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **`CASCADE_PID`**（默认） | 多圈位置 PI → 速度 PI（条件抗饱和 + 轨迹速度前馈） | 无 | 良好 | 中等 | 通用伺服、云台、入门与基准验证 |
| **`HYBRID_LQR`** | 三态/二态全状态反馈 LQI + 离线双精度 DARE 自整定 + 加速度前馈 | 需 $J, B, K_t$（可自动辨识） | **最优** | 优秀 | 机械臂关节、精密转台、高速点位定位 |
| **`ADRC`** | 位置 PI → 速度一阶 LADRC + 二阶 LESO 总扰动主动抵消 | 弱依赖（粗估 $b_0$） | 优秀 | **最优** | 变载机械爪、卷绕机、强外部冲击现场 |

### 双内环路径（兼容全部外环）

- **高带宽 d/q 电流 PI 闭环（默认，`FOC_ENABLE_CURRENT_LOOP=1`）**：极零点自整定、前馈解耦、d 轴优先动态电压圆限幅、6 次谐波 Quasi-PR、可选弱磁与飞车反电势预加载。
- **无电流环 PMSM 稳态电压模型（`FOC_ENABLE_CURRENT_LOOP=0` 或运行期热切）**：基于 $U_d = R_s I_d - \omega_e L_q I_q,\; U_q = R_s I_q + \omega_e L_d I_d + \omega_e \psi_f$ 解析前馈并执行阻抗/反电势安全电压包络保护，无电流采样硬件也能无缝复用全部外环与补偿模块。

---

## WG Dual FOC R5 与实机 BSP

### WG Dual FOC R5 双轴驱动板核心设计

- **硬件规格**：`AT32F435RGT7`（288 MHz M4F / 1 MB Flash / 384 KB SRAM）+ 双路 `DRV8323H`（12–24 V，目标 10 A RMS/轴，20 kHz 中心对齐）+ `ADC1/2/3` 三路抢占同步采样（50 mV/A）+ `USB-C` / `RS-485 (CDCTL01A)` / `CAN2 (TJA1051T/3)`；
- **硬核安全联锁**：
  - **`PC14`（A 轴）/ `PC7`（B 轴）`nFAULT` 下降沿外部中断锁存**：捕获 20 kHz 帧间 8 µs 短脉冲并同步双轴硬件关断与 `FOC_STATE_FAULT` 状态机，启停期间自动屏蔽防止误触，同时保留原有 GPIO 轮询；
  - **共享 `PC9 ARM` 单上升沿授权**：双轴停机严格按 `EN → __DSB() → ARM → 6 路 PWM` 顺序执行，且上电强制通过 1024 帧静态零偏噪声筛查后方可武装出力；
  - **ES0003 硬件规避**：ABZ 有符号 16 位模差展开防错向、`CAN2` 禁自动重传与异常永久锁死、端口 `0x08 IAP` 严格写保护 `BOOT (32 KB)` 与 `NV_PARAM (16 KB)`。

> 完整 J2/J3/J7/J8 线序表、RS-485/CAN 级联与调试口说明见 **[`docs/porting_and_hardware.md`](docs/porting_and_hardware.md)**，硬件全套 EDA/Gerber/BOM 位于 **[`hardware/WG-Dual-R5/`](hardware/WG-Dual-R5/)**。

### 内置实机 BSP 一览

| 板级支持包 | 主控 MCU | 轴数与功率级 | 有感反馈 | 通信与特色 |
| :--- | :--- | :--- | :--- | :--- |
| **[`bsp/wg_dual_r5/`](bsp/wg_dual_r5/README.md)**（主推） | `AT32F435RGT7` (288 MHz M4F) | **双轴** `2× DRV8323H`（`TMR1/4` 锁相 + `PC14/PC7` EXINT + `PC9` 联锁） | 5 款 SPI 磁编 / ABZ / 开关霍尔 | USB-C + CDCTL01A 双 MAC + CAN2 MIT + 0x08 IAP + 双轴 A/B Flash + 一键辨识 + 链接脚本与 7 路中断例程 |
| **[`bsp/cdfoc_v4/`](bsp/cdfoc_v4/README.md)** | `STM32G431CBUx` (170 MHz M4F) | 单轴 `DRV8323RS`（SPI3 + `CSA_CAL` 短接校准） | `TLE5014` 15 位 SPI1（直采/DMA + CRC-8） | CDCTL01A RS-485 + A/B Flash + 开箱例程 |
| **[`bsp/stm32g4/`](bsp/stm32g4/README.md)** | STM32G4 通用 | 6x 互补 PWM + ADC 注入 | SPI 磁编 + Hall 硬件捕获 | 快速移植通用参考模板 |

---

## 资源占用与 MCU 算力基线

### 1. 静态内存（RAM）与 ARM Flash 占用（`arm-none-eabi-gcc -O2`）

| 编译路径 | `foc_ctrl_path_t` | `foc_motor_t`（含黑匣子） | `foc_app_t`（含协议/校准） | `foc_nv_params_t`（含 LUT） | Cortex-M4F 全量 Flash | Cortex-M3 IQ20 核心 Flash |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`CASCADE_PID`** | 268 B | 3264 B | 8960 B | 432 B（关 LUT 100 B） | **51.5 KB** | **27.4 KB**（零软浮点） |
| **`HYBRID_LQR`** | 232 B | 3224 B | 8920 B | 432 B（关 LUT 100 B） | **55.1 KB** | **31.1 KB**（零软浮点） |
| **`ADRC`** | 252 B | 3248 B | 8944 B | 432 B（关 LUT 100 B） | **52.2 KB** | **28.7 KB**（零软浮点） |

> 小资源 MCU 关闭 `FOC_ENABLE_BLACKBOX=0` 与 `FOC_ENABLE_NV_LUTS=0` 后，`foc_motor_t` 立即降至约 `1.1 KB`，`foc_nv_params_t` 降至 `100 B`。

### 2. 典型 MCU 中断耗时参考（20 kHz 快环 = `50 µs`，1 kHz 中环 = `1000 µs`）

| MCU 平台 | 推荐精度 | 单轴快环耗时 | 20 kHz 负载 (`50 µs`) | 40 kHz 负载 (`25 µs`) | 中环耗时 (`1 kHz`) | 工程建议 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **AT32F435RGT7** (M4F @ 288 MHz，R5 主控) | 浮点 (`1`) | **~4.0 ~ 5.5 µs** | **~8% ~ 11%**（双轴 ~18%–22%） | **~16% ~ 22%** | **~3 ~ 5 µs** | 双轴 20 kHz 同步余量极充裕 |
| **STM32G431 / G474** (M4F @ 170 MHz) | 浮点 (`1`) | **6.5 ~ 9.0 µs** | **13% ~ 18%** | **26% ~ 36%** | **5 ~ 8 µs** | 支持双轴 180° 错相 20 kHz |
| **STM32F405 / F407** (M4F @ 168 MHz) | 浮点 (`1`) | **6.5 ~ 9.5 µs** | **13% ~ 19%** | **26% ~ 38%** | **5 ~ 9 µs** | 充裕 |
| **STM32F103** (M3 @ 72 MHz，无 FPU) | IQ20 (`0`) | **19 ~ 26 µs** | **38% ~ 52%** | 不建议 | **18 ~ 30 µs** | 16–20 kHz，配合 `FOC_SPEED_EST_DIV=4U` 可再降 ~25% |
| **Cortex-M0+ @ 64 MHz** (无 FPU/硬除) | IQ20 (`0`) | **50 ~ 75 µs** | 超时风险 | 超时 | **45 ~ 70 µs** | 建议 10–12 kHz + `FOC_SPEED_EST_DIV=4U` |

---

## 专题文档导航

想深入阅读某一部分？直接按需查阅对应专题文档：

| 专题文档 | 涵盖内容 |
| :--- | :--- |
| **[控制路径与流程图详解](docs/control_paths.md)** | `CASCADE_PID` / `HYBRID_LQR` (ZOH+DARE) / `ADRC` (LESO) 逐条框图、公式、调参指南、双内环、全链路补偿流程图与状态机 |
| **[模块、协议与宏裁剪参考](docs/architecture_and_modules.md)** | 全速域传感器 PLL/测速、非线性补偿、单电阻移相、黑匣子、KPCD + WG-CDNP v2 (`0x01..0x14`)、CAN MIT、全量宏开关与**逐文件职责目录树** |
| **[R5 接口线序与 MCU 移植指南](docs/porting_and_hardware.md)** | WG Dual FOC R5 硬件规格、J2/J3/J7/J8 SPI/ABZ/霍尔线序、RS-485/CAN/SWD 调试口与通用 MCU 四步移植流程 |
| **[WG Dual FOC R5 BSP 手册](bsp/wg_dual_r5/README.md)** | R5 安全红线、一键有感辨识全流程、`wg_dual_r5_main_example.c` 7 路中断优先级表与 HIL 联调说明 |
| **[CDFOC v4.3.1 BSP 手册](bsp/cdfoc_v4/README.md)** | STM32G431 + DRV8323RS + TLE5014 + CDCTL01A 单轴实机适配与例程说明 |

### 一级目录速览

```text
WG_FOC/
├── core/         核心基础设施（变换、SVPWM、7段S/T轨迹、状态机、稳态电压模型、单电阻、补偿、总控）
├── control/      独立积木（PID/LQR/ADRC/陷波/谐波PR/电流环）与 3 条编译期可选控制路径
├── observer/     磁编(INL)、线性霍尔(PLL)、开关霍尔(PLL)、全速域测速、无感(磁链/SMO/HFI)与热备切换
├── calibration/  五类自校准与辨识（ADC 零偏、Rs/Ls/磁链、编码器对齐、256点齿槽、正弦惯量 J/B）
├── protection/   32 位故障管理、全工况监测（断相/再生/温升降额）与 64 帧故障黑匣子
├── comm/         KPCD Rev4.4 + WG-CDNP v2（含统一 Schema）、CAN 8B MIT 与 VOFA+ 无锁队列
├── app/          单轴装配、双轴 180° 错相调度与 CRC32 掉电参数表 v4
├── hal/ & bsp/   硬件抽象契约 + WG Dual R5 / CDFOC v4.3.1 / STM32G4 实机支持包
├── hardware/     WG Dual FOC R5 开源四层板全套资料（EDA / 原理图 / Gerber / BOM / 核对报告）
├── tools/        真 C 固件 ↔ WG_FOC_Studio POSIX PTY 跨语言 HIL 联调桥
├── tests/        RK4 PMSM 物理仿真器、AT32F435 HAL 桩与全链路单元测试（含 R5 11 套套件）
└── docs/         深度专题技术文档（控制路径、模块协议宏速查、R5 线序与移植指南）
```