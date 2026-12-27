# WG Dual R5 制板与钢网

**唯一制板输入为 [WG-Dual-R5_Gerber.zip](WG-Dual-R5_Gerber.zip)。** 工程、原始导出、钢网对照图和整包 ZIP 均不要混入制板上传文件。先让板厂和装配厂按[工艺确认单](../02_Drawings/Fab_signoff.pdf)回签。尚未向任何厂商下单。

## 文件与层序

|项目|数据和要求|
|---|---|
|板框|99 × 98 mm，名义 1.60 mm，FR-4，四层。外形以 GKO 为准|
|铜层|从上到下依次 GTL、G1、G2、GBL。L1 元件面，L2 地，L3 分区电源和局部地，L4 背面。内外层都选 1 oz|
|阻焊与丝印|GTS、GBS 为两面阻焊，GTO、GBO 为两面丝印。过孔按工程双面盖油|
|钢网|GTP 仅元件面，788 个独立窗口。R80 至 R82 不开膏，本版不装|
|钻孔|两个 DRL 分开处理。620 个金属化孔位包含 556 个过孔、56 个插件圆孔及 8 个镀槽。另有 6 个非金属化孔|
|抽核|[IPC 连接点](WG-Dual-R5.ipc)共 1,362 处。[装配层](Gerber_TopAssemblyLayer.GTA)和[钻孔示意](Gerber_DrillDrawingLayer.GDD)仅用于检图|

压缩包共 12 个文件，SHA-256 为 `d2a37f5658b097197751b65ecda118857a33909f6656350c50177dd4f71fb6f8`。发布文件逐项保持 EDA 原始导出的字节。已移出装配图、钻孔图及重复的过孔数据。不需要将辅助文件叠加成额外加工层。[独立读回](../06_Checks/Other_Parser.json)和[逐层读回](../06_Checks/CAM_Release.json)均对照了本包。

## 不能省略的制造确认

1. 按[嘉立创阻抗模板 JLC041611-7628](https://tools.jlc.com/jlcTools/#/impedanceCalculateNew?isTemplatePage=true&templateAccessId=0b5d7775c15f40e9beca27e4925a71eb&plateLayerNumber=4&plateThickness=1.6&innerCopperThickness=1&cuprumThickness=1)核叠层。场求解按外层 35 µm、内层 30 µm、两侧介质各约 0.203 mm、中间芯板 1.03 mm。核实成品面铜、内铜和孔铜，孔铜按 20 µm 建模，另复算 18 µm 及外铜减薄工况。若换叠层，重新评估阻抗、参考面、温升和载流。颜色不作为电气验收依据。
2. 两个 MR60PW 的三相成品圆孔取 Ø2.95 mm，[AMASS 图纸](https://www.china-amass.com/public/upload/20240530/b96cfb0ffabb422135a2a15093576222.pdf)给出的 Ø2.90 至 3.00 mm 范围窄于[板厂常规插件孔公差](https://www.jlc.com/portal/vtechnology.html)按标称值推得的范围。固定脚镀槽为 0.85 × 1.95 mm。请单独确认成品孔、槽及定位公差，实际端子或通止规试插。不能仅凭标称尺寸或 3D 配合放行。若工艺达不到，先确认端子实测尺寸与允许配合再更改孔图。
3. J5 信号脚贴装，外壳四脚为插入式镀槽，另有两个 Ø0.65 mm 定位孔。核长短槽、槽向和焊后应力。J1/J10/J11/J12 注意弯针座出线方向。打印 [Assembly 第 5 页](../02_Drawings/Assembly.pdf#page=5)使用实际大小并核尺。纸样不代替成品孔检查。
4. 两颗 DRV8323H 的 41 脚各为一块 4.50 mm 方形地铜，下面有 6 个 Ø0.25 mm 的[散热过孔](Thermal_vias.csv)。各保留 3 × 4 阻焊窗与 3 × 4 钢网窗。阻焊筋 0.15 mm，钢网桥 0.25 mm，开膏比阻焊内缩至少 0.05 mm，覆盖中心铜面积约 54.74%。不得合窗。核盖油平整度、偏移和吸锡，禁止擅自扩窗露孔。盖油不等同于树脂填孔。工艺需变更时重审。
5. [钢网图](../02_Drawings/Solder.pdf)与[窗口清单](../06_Checks/Stencil.csv)配套。建议先评估 0.10～0.12 mm，结合钢网厂能力与锡膏检验确定。U5、U6 与功率 MOS 各保留 2 × 2 底部分窗。细间距查连锡及少锡，底部焊盘需首件 X 光。双面过孔、钻偏和蚀刻检查见[孔位预算](../06_Checks/Registration.csv)与[成品复核](../06_Checks/Post_drill.json)。
6. 强电区大面积直连，插件需单独评估预热、透锡、补焊和热应力。J6 为裸焊线区，须另做线束固定、绝缘和应力释放。已配套绝缘导热接触区假设，背面不得有高出限制的脚尾、锡珠、金属紧固件或翘曲。

[选用贴装文件](../04_BOM/README.md)　·　[制造检查索引](../06_Checks/README.md)　·　[返回总览](../README.md)
