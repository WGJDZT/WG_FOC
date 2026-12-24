# WG_FOC

纯 C99 编写的模块化永磁同步电机（PMSM / BLDC）矢量控制（FOC）框架：

- **浮点 / 定点编译期切换**：通过 `FOC_USE_FLOAT` 在 `float`（带 FPU 主控）与 `int32_t` IQ 定点（无 FPU 主控，默认 IQ20）之间一键切换。
- **有感优先、无感预留**：默认启用磁编/正交编与霍尔驱动及自校准；预留 SMO、非线性磁链观测器与 HFI 接口，按宏按需裁剪。
- **KPCD Rev4.4 串口协议**：内置 Modbus CRC-16 帧解析、端口 `#01/#05/#06/#08/#09/#0a` 与 FOC Servo 寄存器表，支持梯形规划、单/多轴快速读写、阻抗（混合）控制及 IAP 钩子。
- **硬件解耦与 PC 闭环仿真**：支持在 PC 端通过 RK4 PMSM 物理模型验证三环闭环及协议报文，再通过 `bsp/` 移植到目标 MCU。

## PC 端编译与测试

```bash
# 浮点模式构建与测试
cmake -S . -B build_float -DFOC_USE_FLOAT=ON
cmake --build build_float
ctest --test-dir build_float --output-on-failure

# 定点（IQ20）模式构建与测试
cmake -S . -B build_fixed -DFOC_USE_FLOAT=OFF
cmake --build build_fixed
ctest --test-dir build_fixed --output-on-failure
```