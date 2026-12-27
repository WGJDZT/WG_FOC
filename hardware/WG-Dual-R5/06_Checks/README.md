# R5 验证记录

[返回硬件首页](../README.md) · [可填写的首件记录](../02_Drawings/Bringup.pdf) · [140 项验收清单](First_article.csv) · [测温记录模板](Heat_log.csv)

**以下记录来自 EDA 检查、制造文件解析、计算和软件测试。实物检查栏仍为空。** 复核只适用于随附版本。修改封装、铜层、叠层、物料或坐标后须重新检查。

|范围|已完成|仍需验证|
|---|---|---|
|原生工程|[专业版 4.1.105 解压重开](EDA_Reopen.json)，12 页 ERC、板级 DRC、详细检查和未连线均为零。[器件库核对](Local_library.json)|查接插件配合与供应商封装修订，见[焊盘审查](Land_review.csv)|
|制板资料|[发布 Gerber](CAM_Release.json)与[第二套解析](Other_Parser.json)核对 160 个网络、806 个焊盘及 1,362 个 IPC 连接点。未检出开短路。解析器另记两条钻孔文件 G90 格式提示，孔数已复核|按[制造要求](../03_CAM/README.md)确认成品孔槽、层叠和盖油，复核[钻偏](Post_drill.json)、[对位](Registration.csv)和[开膏](Stencil.csv)|
|双轴与信号|[六相路径](Phase_paths.csv) · [预驱匹配](../02_Drawings/Bridge.pdf) · [主控说明](../02_Drawings/Controller.pdf) · [参考面及信号](../02_Drawings/Signal.pdf)|示波器核对门极、死区、振铃、相序、采样偏置与共模噪声|
|电源与热|[电气余量](Power_limits.md) · [母线及回灌](Link_network.md) · [散热模型](../02_Drawings/Cooling.pdf)|核实外部保护、断能和吸能。分级测量电流、端子温升、MOS 与底板接触温度|
|控制与诊断|[采样窗口](Sampling.md) · [有感及无感仿真](../02_Drawings/Control.pdf) · [总线与上电测试](../05_WG_FOC/bench/README.md)|完成实板驱动、传感器标定、同步与故障注入。用 J4 的 PA15 测最坏中断时间|

先断电核线、测阻，再限能检查各路供电和硬件关断。电机保持断开，完成[首件检查](../02_Drawings/Bringup.pdf)对应项目后再逐轴加载，最后双轴联测。不要以仿真中的峰值或诊断程序的时钟配置作为验收结果。
