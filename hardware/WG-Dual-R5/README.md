# WG Dual FOC R5 · 双轴电机控制板

[嘉立创 EDA 工程 ZIP](01_EDA/WG-Dual-R5-JLCEDA.zip?raw=true) · [原理图](02_Drawings/Schematic.pdf) · [四层走线](02_Drawings/Layers.pdf) · [接线图 1–3](02_Drawings/Wiring-01-03.pdf) · [调试与测点 4](02_Drawings/Wiring-04.pdf) · [BOM 与坐标](04_BOM/README.md) · [程序接入](05_WG_FOC/README.md)

R5 用一颗 **AT32F435RGT7** 控制两台三相电机。主控最高 288 MHz，带单精度 FPU。板框 99 × 98 mm，四层，12–24 V 直流供电。每轴有一套 DRV8323H、独立三相电流采样、编码器接口和电机温度输入。

> **工程样板，尚未投板或通电验证。** 每轴 10 A 指正弦相电流有效值设计目标。双轴连续运行、堵转、回灌和散热能力都需要实测。试制前请核对[工艺确认单](02_Drawings/Fab_signoff.pdf)，首次上电按[首件检查表](02_Drawings/Bringup.pdf)限能分步验证。

![WG Dual FOC R5 正面装配渲染，三相与编码器接口在上侧，左侧为供电和 RS-485，右侧为 CAN](02_Drawings/look-front.png)

*装配渲染图。连接器伸出板框，机壳需要另留对插和线束空间。*

## 从哪里开始

|用途|文件|使用要点|
|---|---|---|
|编辑硬件|[原生工程目录](01_EDA/) · [完整工程包](01_EDA/WG-Dual-R5-JLCEDA.zip?raw=true)|完整解压，用嘉立创 EDA 专业版打开 `WG-Dual.eprj3`，保留同目录的 `pcb` 和 `sch`|
|核对设计|[12 页原理图](02_Drawings/Schematic.pdf) · [铜层](02_Drawings/Layers.pdf) · [装配位号](02_Drawings/Assembly.pdf)|从位号追到元件封装、信号和连接器方向|
|准备试制|[制造要求](03_CAM/README.md) · [Gerber ZIP](03_CAM/WG-Dual-R5_Gerber.zip?raw=true) · [钢网](02_Drawings/Solder.pdf)|只用 Gerber ZIP 作为制板输入，先确认 MR60 成品孔槽和驱动器底部分窗|
|准备贴装|[选用 BOM 和 CPL](04_BOM/README.md) · [器件与采购](04_BOM/Purchase_Check.csv) · [成本估算](04_BOM/WG-Dual-R5_Cost.xlsx?raw=true)|默认装 U6，R80 至 R82 留空。确认 CDCTL01A 供货和客供要求|
|接线与调试|[接线总图、电机和总线](02_Drawings/Wiring-01-03.pdf) · [SWD、USB 与测点](02_Drawings/Wiring-04.pdf) · [线束标签](02_Drawings/Harness_tags.pdf) · [64 脚分配](05_WG_FOC/U1_Pinout.csv) · [上电诊断](05_WG_FOC/bench/README.md)|先断开电机和级联供电，核对极性、保护与关断|
|查验证依据|[电气与制造检查](06_Checks/README.md) · [散热模型](02_Drawings/Cooling.pdf) · [首件记录](06_Checks/First_article.csv)|区分软件检查、计算与待实测项目|

## 接口速查

下表按板端脚号排列。[接线图第 1–3 页](02_Drawings/Wiring-01-03.pdf)列出电机、反馈和总线端口，[第 4 页](02_Drawings/Wiring-04.pdf)列出调试口与测点。文件保留原图页码。认方向时注意线束端看过去会镜像。

|板端|功能|引脚与限制|
|---|---|---|
|J6|主母线焊线|1 为直流正，2 为 GND。电机主电源只从这里接入|
|J2 / J3|A / B 轴卧插 MR60PW|1、2、3 分别为 U、V、W|
|J7 / J8|A / B 轴 1.5 mm 卧插反馈|SPI 模式依次为 3V3、G、CS、SCK、MISO、MOSI、测温回线、绝缘 NTC。每轴 3.3 V 供电按 40 mA 预算，ABZ 和数字霍尔见[引脚表](05_WG_FOC/README.md)|
|J1 / J10|共用一路半双工 RS-485|V、G、485A、485B。U6 通过 SPI2 连接主控，U4 收发差分信号|
|J11 / J12|共用一路经典 CAN 2.0A/B|V、G、CANL、CANH。主控不支持 CAN FD 帧|
|J4 / J5|SWD 与 USB-C|J4 第 4 脚为 PA15 高阻测时口。J5 经 CH343P 接 USART6，主板需另供电|

**同型插头要核对线序。** 按上图方向，左侧 485 的 1 脚在上，右侧 CAN 的 1 脚在下。四个 V 脚均接带保险的主母线，纯通信时留空。每口下游辅助负载合计按不超过 1 A 规划，禁止通过通信口为电机供电或并联独立电源。

## 试制和运行条件

- **供电和制动**　J6 初步按两轴及附件合计平均不超过 18 A 规划。外部配置限流、熔断、防反接、预充、放电、回灌吸能与独立断电。24 V 母线升至 26 V 时，按电容偏低 20% 估算，仅能多容纳约 0.097 J。详见[回灌核算](06_Checks/Link_network.md)。
- **散热**　裸板弱风条件不足以确认双轴连续 10 A。指定风冷、三处绝缘导热接触和共用铝底板的模型给出约 42–53 K 顶面温升。该数值受散热接触和损耗影响，不能用作结温或堵转额定值。
- **控制和停机**　程序以 [WG_FOC 基线 f677f9b](https://github.com/WGJDZT/WG_FOC/tree/f677f9b1f2f544eef566a18ae3bb98188a6012d7)复核，提供浮点适配、仿真和无电机诊断源码。真实闭环仍需板级驱动、采样同步、反馈接入、标定和保护验证。停机先撤两轴 EN，再停 PWM 并清除命令。仅拉低 ARM 或 PWM 不能保证断能。

## 下载校验

[SHA256SUMS.txt](SHA256SUMS.txt) 覆盖本目录随附资料。进入本目录后可用 `sha256sum -c SHA256SUMS.txt` 或 `python -B verify_release.py` 检查文件。脚本还核对两个压缩包、工程源文件、BOM 和坐标。修改工程后，须重新铺铜、检查并成套导出生产文件。
