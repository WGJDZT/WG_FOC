# 上电和总线检查

默认程序不发转矩指令。两路 EN、共享 ARM 与六根三相输入均保持低，定时器没有复用到这些引脚。对准 R5 的 AT32F435RGT7、16 MHz 晶体和默认 U6 装配。不要用于其他板、未核对的硬件或与实际装配不一致的构建。所有组合均不驱动电机。默认 Passive 和可选 Jumpers 不提供 485 收发。485 诊断另有两个专用构建。

## 构建

使用 [Artery AT32F435_437 外设库](https://github.com/ArteryTek/AT32F435_437_Firmware_Library/tree/e170ffdbc9f19037a85f93d936db9d0c75238b78) v2.2.7 和 [WG_FOC](https://github.com/WGJDZT/WG_FOC/tree/f677f9b1f2f544eef566a18ae3bb98188a6012d7)。在本目录执行。下例假定 `WG_FOC` 与 `AT32F435_437_Firmware_Library` 为同级文件夹，若布局不同请调整 `--sdk`。脚本仅调用编译器与仿真工具，不连接下载器。ARM 工具链为 arm-none-eabi-gcc 15.2.1 及配套 binutils。

```powershell
python build.py --sdk ../../../../../AT32F435_437_Firmware_Library --out build
```

默认生成 `R5_144_Passive` 的 ELF、HEX、BIN 及校验信息。Flash 链接起点为 0x08000000，使用各 SRAM 选项都支持的前 64 KB RAM。向目标写入会覆盖原程序，脚本不做这一步。先在断电和限流条件下核实极性、供电、接线与外部断电措施，移除电机和级联电源。只适合完成[首件检查](../../02_Drawings/Bringup.pdf)相应步骤的样板。

- `--mhz 288` 为高频复验，先检查 3.3 V 供电、功耗、时钟与温度。
- `--jumpers` 为 SPI 跳线版。**拔掉两根编码器线束**，断电后仅各自短接 J7.5 与 J7.6、J8.5 与 J8.6。不能接到电源、地、霍尔输出或编码器。SPI1 和 SPI3 工作在 562.5 kHz，依次回读 96、69、00、FF（十六进制）。测试后断电拆下短接线，换回 Passive。
- 默认 Passive 使编码器信号为输入，可查看三路数字霍尔组合值。无上拉或悬空时数字读数没有意义。1 kHz 采样只用于静态慢转检查。不要用本程序给电流检测放大器校零，EN 低时模拟输出未工作。
- 启动时先将清零信号送到端口输出锁存器，再切换引脚。使用复位时钟启动，先处理备份域上电复位，再设置内核供电。留出超过 5 个 LICK 周期且保持 PWC 时钟。处理器读到异常时钟状态后保持关断并停留，红灯常亮，串口可能无数据。请在 SWD 下检查 report 和供电。

## 读数

绿色 D2 跟随 1 kHz 软件节拍每 250 ms 翻转一次，红色 D6 在启动时亮，错误锁存或任一板温读数超范围时亮。电机探头缺失通过 temp_ok 上报。PA15 在 SysTick 处理区间输出脉冲，J4.4 信号、J4.3 地。DWT 周期计数不含完整的异常进出和端口开销。此处的周期数不能用作 FOC 中断耗时。

J5 通过 CH343P 每 250 ms 发送一行十进制 CSV，115200 bit/s、8N1。板子需独立供电，UART 不接受控制命令。列顺序如下。

```text
R5,hz,mask,ms,sample,alarms,clr_high,AU,AV,AW,BU,BV,BW,bus_raw,bus_mV,boardA,boardB,motorA,motorB,temp_ok,spi_ok,can_rx,can_live,can_drop,can_ests,isr_last,isr_max,hallA,hallB,epoch,sequence
```

|字段|解释|
|---|---|
|mask、sample|硅版本码，0=A，1=B。sample 仅在一整组采集成功后递增|
|alarms|按位或。1 ADC、2 SPI、4 CAN、16 时钟、32 异常、64 禁止时清零线意外升高。串口问题通过缺帧判断|
|clr_high|位 0/1 为 A/B 故障线读到高。EN 低时正常值为 0|
|bus_mV|以 3300 mV 和 15.7 名义换算，不能代替表计|
|temp_ok|低四位依次为板 A、板 B、电机 A、电机 B。电机只筛查开短路，不代表温度安全|
|spi_ok|Passive 固定 0，跳线版两路均通过时为 3|
|can_rx、can_drop|符合诊断格式和被软件舍弃的计数。硬件过滤掉的帧不计入|
|can_ests|锁存时的错误寄存器。FIFO 溢出时寄存器可能为 0|
|hallA、hallB|H1 为最低位。000、111 和跳线版读数报 0，须另查线序|

## 经典 CAN 监听

本板 TXD 保持高电平，CAN2 也设为仅监听。台架用两个能正常互相应答的标准 CAN 节点，保持共地，两端终接。J11/J12 的第 3 脚为 L，第 4 脚为 H。第 1 脚有母线电压，信号测试不接该脚。诊断格式独立于 WG_FOC 和 CDBUS。

标准数据帧 ID=0x5A5，DLC=8，500 kbit/s。开始发 `52 35 01 FE 01 00 00 00`。后续每 10 ms 发 `52 35 02 FD 01 00 xx xx`，末两字节是从 1 起每次加 1 的小端序号。先连续发至少 500 ms 再看 can_live。停止帧为 `52 35 03 FC 01 00 00 00`。间隔达到 30 ms 后掉线，不能续传旧帧。重新开始要把第 5、6 字节小端会话号改成更大非零值。序号到 65535 前开始下一会话。总线关闭、填充等协议错误、接收溢出时保持关断并锁存，停机排查后复位。本测试不会解除硬件禁止。

## 485 通信自检

只在独立测试总线上运行，拔掉电机，硬件上保持禁止。J1、J10 只接 G、A、B，不接带母线电压的 V。连接一个已验证、能自动收发换向的 USB 转 RS-485 适配器，只保留两端终接。核地差、极性、115200 8N1 和方向切换。轮流从两座查询，再核对两座直通。改线前断电放电。严禁把 CDCTL 版用于旁路板，PB11 会和 U4 的 RX 输出冲突。

|编译选项|板上装配|程序行为|
|---|---|---|
|默认或 `--jumpers`|按主物料表检查|PB11 输入，由 R78 保持 U6 片选高。PB15 为低。无 485 发射|
|`--cdctl`|主物料表，装 U6，R80、R81、R82 空|SPI2 的 4 线模式 0，562.5 kHz。PB11 输出片选，PC5 读 RX 低有效中断。检查 U6 版本 0x10、寄存器回读及 16 MHz 时钟选择|
|`--bypass`|**仅改装测试板**，不装 U6，三处旁路均焊 0 Ω|USART3，PB10 发、PB11 收，PB15 只在应答时使能 DE。U4 接收一直使能，逐字节核对本机回显|

两种方式都保持 CAN 只监听。485 检查程序在 J5 原输出之后增加七列 `link,version,ready,error,queries,drop,irq_seen`。link 为 1 或 2。U6 版本按十进制显示 16，旁路为 0。ready=2 且 error=0 再查询。queries 是成功交给 U6 或本机回显一致的应答数，不能代替对端收到的数据。irq_seen 是轮询读到的 U6 有效接收中断次数。alarms 的 8 位权表示 485 检查错误，error 保留首个错误。1 接口失败、2 寄存器、4 状态异常、8 IRQ 不符、16 忙或请求过密、32 回显错误或超时、64 发送超时、128 串口错误。停止使用并断电排查，测试程序不自动恢复。

使用独立诊断报文，不能发送给其他设备。USB 口直接读 CSV。485 对端读到完整应答再发下一条，两次请求至少间隔 100 ms。以下为查询号 0x79 的示例。

|方式|线上请求字节（十六进制）|说明|
|---|---|---|
|CDCTL|0D 0C 04 52 35 3F 79 E6 68|来自 0x0D，发往 0x0C，4 字节内容。两个分频值均 138，理论 115108 bit/s。器件处理仲裁和 CRC|
|旁路|52 35 3F 79 D0 80|独立测试，末两字节为 Modbus CRC16，低字节在先。查询间隙至少 3 ms|

答复内容为 12 字节，依次是 ASCII R、5、查询号、装配编号、alarms 两字节、名义母线 mV 两字节、temp_ok、clr_high 和 sample 低 16 位，均为小端。CDCTL 在内容之前带源、目的和长度 0C 0D 0C，两种方式最后都有 CRC。此处的查询号仅用于匹配响应。帧定义参考 [Duke CDBUS](https://github.com/dukelec/cdbus) 与 [CDCTL01A 手册](https://dukelec.com/files/cdctl01a_datasheet_v1.6_cn.pdf)第 7.5、8、9 节。

```powershell
python query.py --test
python query.py --log captured.csv
```

以上检查不访问设备。实板可单独安装 pyserial 并明确指定端口。J5 只读一行用 `python query.py --mode usb --port COM7`。适配器所接的独立测试总线使用 `python query.py --mode cdctl --port COM8` 或 `--mode bypass`，只发送一条诊断查询。COM 号均为示例。退出码 2 表示需要复查，不能把返回 0 当作整板签收。`--log` 读取没有表头、没有时间戳前缀的 USB 原始 CSV，核对字段、250 ms 间隔、连续采样、主频及版本。电机探头未装单独列出。

## 如何复验

完整测试另需 gcc、Python、unicorn 2.1.4、pyelftools 0.32。使用本地虚拟环境时先安装 `tools/requirements.txt` 所列两项。

```powershell
python verify.py --sdk ../../../../../AT32F435_437_Firmware_Library --repo ../../../.. --out build
```

[485 仿真](../RS485_model.json)另测两种装配与两种主频的问答、异常、DE 控制与中断输入。U6 的仲裁和硬件 CRC 以正常工作为前提，仍要在实物重测。[构建日志](../Build.json)记录编译器、源文件哈希、二进制哈希和温度表、序列号等主机检查。[ARM 仿真](../ARM_model.json)执行四个编译组合的复位向量、SysTick 和 CAN 错误入口，按脚本注入就绪、转换、FIFO 和时钟寄存器状态，检查 GPIO、SPI、USART、总线状态、采样顺序和超时。它不会测量真实晶体、功率管、热、信号、PLL 锁定或中断延迟。

`hal_readout.c` 独立演示单个相干快照与 WG_FOC 电流接口、原库 Clarke 变换的浮点及定点连接。由调用方提供实测斜率、偏置和有效掩码。温度无效返回 200 ℃ 哨兵。板级看门狗和真实保护仍须独立实现。主项目使用上一级目录的浮点双轴控制适配层，两个示例不叠加写同一个 HAL。


[构建记录](../Build.json)使用基线提交中五个 WG_FOC 文件的 LF 字节计算 SHA-256。在 Windows 使用 CRLF 检出时这五个源文件的哈希会变化。两种检出方式的八组诊断 HEX 和 BIN 以及 ARM 和 RS-485 仿真结果已经逐项比对，一致。生成物请留在独立构建目录中。
