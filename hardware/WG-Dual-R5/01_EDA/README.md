# 嘉立创 EDA 专业版工程

[下载完整工程 ZIP](WG-Dual-R5-JLCEDA.zip?raw=true) · [原理图 PDF](../02_Drawings/Schematic.pdf) · [PCB 图层](../02_Drawings/Layers.pdf) · [返回硬件首页](../README.md)

1. 解压工程包，或从克隆的仓库复制本目录。保留 `pcb`、`sch`、`WG-Dual.ecfg` 与工程描述文件的相对位置。
2. 用嘉立创 EDA 专业版打开 [WG-Dual.eprj3](WG-Dual.eprj3)。[PCB](pcb/WG-Dual.epcb2) 与 [12 张原理图](sch/WG-Dual/) 属于同一块 R5。核验使用 4.1.105。
3. 工程包和目录中的 16 份原生文件逐字节相同。原件和图纸的对应关系见[重开记录](../06_Checks/EDA_Reopen.json)。保留工程内的封装、镀槽、阻焊、钢网和 DNP 设置，核对[封装差异](../06_Checks/Land_review.csv)后再做替换。

|图页|功能|
|---|---|
|01|供电、降压与测点|
|02 / 03、04 / 05|A、B 两轴各自的三相桥、预驱、分流与硬件关断|
|06 / 07|AT32F435RGT7、时钟、采样、温度和指示灯|
|08|两路编码器、测温和 SWD|
|09 / 10|CDBUS、半双工 RS-485 和带保护的级联支路|
|11 / 12|USB-C 串口与经典 CAN|

走线以手工指定坐标为准。元件面左上角为设计原点，X 向右、Y 向下，单位 mm。[线段表](../07_Source/Manual_routes.csv)、[过孔表](../07_Source/Via_map.csv)和[铜区边界](../07_Source/Copper_areas.json)可用于对照。贴装坐标 Y 轴方向另见[贴装说明](../04_BOM/README.md)。

改板后请重铺铜、保存、重开、跑完整 ERC 和 DRC，并从同一修改版重导制造文件、物料表及坐标。请勿将本目录中的工程 ZIP 当作制板文件。
