# 项目B｜成员A（结构与机构）—— AGV-A03 关节臂 + AGV-A04 高料箱升降与前伸定位变体

> **范围**：只完成A｜结构与机构：场景抽象、机器人外形/质量/载荷约束、二维栅格地图与安全膨胀、SolidWorks结构与关节臂展开Motion。  
> **不包含**：B的传感/扰动/驱动执行器、C的跟踪控制/状态机、D的A*/视觉识别。  
> **交付状态**：概念方案与运动学验证，**不是加工定型包**；只包含A结构与机构，未改B/C/D文件。  
> **改型说明**：按你提供的关节臂小车照片与“这种现代化，而不是那种杆子锁链”的反馈，主方案已从门架/双丝杠/两级伸缩叉彻底切换为**四轮全向底盘+回转台+多关节臂+夹爪**。现代化不是把外壳改为白色；旧的白色门架尝试已撤销。

## 新增变体：AGV-A04 高料箱升降与前伸定位移动机器人（缩比教学版）

按用户后续提供的潮新闻/浙江公路技师学院文章，本包另建一套**蓝色低底盘+银色双导柱固定门架+蓝色升降托台+伸缩货叉**的缩比教学变体A04。A04没有关节臂，蓝色托台上集成两台随托台升降的前视相机：下层小相机+顶部明显外露的双目相机；Motion为升降Y +1322 mm、货叉X +300 mm两个真实`AEMLinearMotor`。该变体不覆盖、不删除原A03文件和A03的16页设计说明。

> **能力边界**：A04只验证“托台高位可达 + 货叉前伸定位”，**没有放箱/取箱动作**；蓝色料箱/包裹是`TransferFork`固定实体，收叉会把料箱带回，当前没有货架承托、脱叉、抓取或释放。A04沿用**A包**六层货架（最高1.80 m）、50×40格、0.20 m/格、R=2；团队主工程当前是四层L1–L4（最高1.0 m）、0.10 m/格、R=1，两套基线不直接混用，A04暂不直接并入当前主工程。

> **连接修正（2026-12-28）**：检查真实A04总装后，已补三处实体接触——`ToteFrame`新增设备安装台（y=235..260）承托计算机/LiDAR/急停，侧梁外扩使`Accent`侧条嵌入，`LiftCarriage`新增相机安装臂把相机立柱接到托台。修复后实体数为`ToteFrame` 34、`LiftCarriage` 31；Motion仍为托台Y +1322 mm、货叉X +300 mm、41帧。**这只是几何连接，不是承载/FEA校核。** 图中左侧相机安装示意仅为流程示意、不是CAD侧视，省略了连接件；接触关系以总装为准。

- [A04结构总览](outputs/solidworks_tote/A04_high_tote_overview.png)
- [A04相机二维码接口、内容校验与边界](outputs/solidworks_tote/A04_qr_workflow.png)
- [A04高料箱升降与前伸定位说明](docs/AGV-A04_高料箱存取车说明.md)
- [A04总装](outputs/solidworks_tote/AGV_Cainiao_Tote.SLDASM)、[A04 STEP](outputs/solidworks_tote/AGV_Cainiao_Tote.step)
- [A04参数](parameters_tote.json)、[A04 Motion报告](outputs/solidworks_tote/motion_report.json)、[A04动画](outputs/solidworks_tote/AGV_Tote_Motion_Demo.gif)

> **A04的二维码口径（已按审查修正）**：下层相机随托台升到约1.8 m目标层，镜头对目标轴线偏离约1.7°；顶部相机无俯仰/FOV，对同一1.8 m目标轴线需下压约47.8°，只能作为更高位置/上层二维码的可见辅助预留，不能宣称能读1.8 m目标。允许前伸的条件应是**`qr_success && content == 目标格口二维码`**，而当前团队状态机只看`qr_success`，存在扫到隔壁码也动作的风险。团队主状态机没有RAISE/FORK，3D脚本已有“识码后举升”；A04需要把举升前移到识码前，并把DROP拆成伸叉定位（未来再补落箱/取箱）。本A包只提接口建议，未改B/C/D文件，参考文章也没有写“摄像头识别包裹二维码”。详细边界见A04说明。

## 先看这些

| 内容 | 文件 |
|---|---|
| 现代关节臂机器人总览（折叠/展开） | [outputs/A_structure_overview.png](outputs/A_structure_overview.png) |
| 结构与零件索引（侧视实拍） | [outputs/A_arm_detail.png](outputs/A_arm_detail.png) |
| Motion关节臂展开序列 | [outputs/A_motion_sequence.png](outputs/A_motion_sequence.png) |
| 关节臂展开动画（由求解姿态逐帧导出） | [outputs/solidworks/AGV_Motion_Demo.gif](outputs/solidworks/AGV_Motion_Demo.gif) |
| 原始驿站地图（50×40，0.20 m/格） | [outputs/map_raw.png](outputs/map_raw.png) |
| 安全膨胀地图（R=2格=0.40 m） | [outputs/map_inflated.png](outputs/map_inflated.png) |
| 六层货架平面布置 | [outputs/six_layer_shelves.png](outputs/six_layer_shelves.png) |
| 连通性校验示意（BFS，不是A*） | [outputs/map_connectivity_check.png](outputs/map_connectivity_check.png) |

## 方案一句话

**AGV-A03**：四轮麦克纳姆全向移动底盘 + 四自由度关节臂（回转台+肩/肘/腕俯仰）+ 宽口两指夹爪，面向校园菜鸟驿站末端投递。  
- 折叠行驶：模型实测 **640×418×776 mm**；设计包络 **640×440×780 mm**，外包圆半径仍为0.40 m→地图R=2格；  
- 展开（Motion 4 s）：整体外包 **997×418×853 mm**，腕末端中心从(53.74,668.11) mm到(660.24,740.54) mm；只在目标位定点作业；  
- 整备质量30 kg、额定载荷3 kg、满载33 kg（方案质量预算，不是称重）；  
- 机械臂和轮组/开放计算板/黑铝+橙关节是主视觉，不使用门架、丝杠滑台、伸缩杆或链条。

## 参照的真实产品与设计取向

| 参照 | 公开信息 | 借鉴 | 不照搬 |
|---|---|---|---|
| **Yahboom ROSMASTER X3 PLUS**（[公开仓库](https://github.com/YahboomTechnology/ROSMASTERX3-PLUS)） | 官方仓库：ROS全向移动机器人，6自由度总线舵机机械臂，支持Jetson/树莓派 | 全向底盘+多关节臂+开放控制器；黑色铝件+关节模块的科技感 | 不复制其外形/舵机/ROS软件；本方案额定3 kg，关节尺寸放大 |
| **寻迹智行 AMR伸缩叉（前出式）**（[产品页](https://www.imrobotic.com/agv/detail/12090.html)） | 前出式伸缩叉、差速、SLAM、360°激光雷达、1.2 m/s、最大负载160 kg、升降50 mm | 工业AGV的LiDAR/E-stop/状态灯/维护接口意识；“先定载荷用途再选机构” | 不照搬其白色钣金外壳、前出伸缩叉或160 kg指标 |
| **HaiPick A42T**（[产品页](https://www.hairobotics.com/robots/haipick-a42t)） | 伸缩升降ACR，最高取放12 m、30 kg、多托盘、CE/NRTL | 证明伸缩门架是成熟工业路线；反向说明它服务高密度货架，不是本任务想要的“机械臂感” | 本任务不复制高门架和12 m取箱 |

## 交付目录

```text
A_Cainiao_AGV/
├── README.md
├── requirements.txt
├── parameters.json                 ← 场景/地图/AGV-A03/关节臂/目标点参数源
├── modules/
│   ├── map_model.py                ← 纯标准库；冻结接口 map_inflate(map, R)
│   ├── draw_map.py                 ← 地图/敏感性图
│   └── draw_layers.py              ← 六层货架平面/层位示意
├── scripts/
│   ├── run_map.py                  ← 地图/校验/机器可读掩码
│   ├── calc_mechanical.py          ← 质量质心/四轮驱动/关节静载/夹爪/能耗
│   ├── build_solidworks_model.py   ← SW2022 COM 生成10类零件、13组件、4组转动配合
│   ├── build_motion_and_media.py   ← 创建3个旋转马达、求解、导出帧/GIF
│   ├── build_report_figures.py     ← 总览、机构索引、动作序列图
│   └── build_docx_report.py        ← Markdown→DOCX（PDF由Office转换）
├── tests/test_map.py               ← 19项unittest
├── outputs/
│   ├── map_raw.png / map_inflated.png / map_connectivity_check.png / six_layer_shelves.png
│   ├── sensitivity_R.png / sensitivity.csv / sensitivity.json
│   ├── map_raw.json / map_inflated.json / map_display.json / map_raw.csv / map_inflated.csv
│   ├── metrics.json / validation_targets.json / check_report.txt / map_ascii.txt
│   ├── mechanical_design.json / mechanical_design.txt
│   ├── A_structure_overview.png / A_arm_detail.png / A_motion_sequence.png
│   └── solidworks/
│       ├── AGV_Cainiao_Station.SLDASM      ← 总装（先打开这个）
│       ├── AGV_Cainiao_Station.step        ← 中性交换格式
│       ├── AGV_Motion_Demo.gif             ← 4 s 展开演示
│       ├── parts/                          ← 10类 .SLDPRT
│       ├── previews/                       ← 实拍折叠/展开、侧视
│       ├── motion_frames/                  ← 41张求解姿态帧
│       ├── parts_inventory.json / part_centers.json / assembly_inventory.json / mate_summary.json
│       └── motion_report.json              ← 关节角/末端/包围盒/重开证据
├── docs/
│   ├── A_结构与机构设计说明.md
│   ├── 项目B_成员A_结构与机构设计说明.docx / .pdf
│   ├── 参数依据表.csv
│   ├── 给老师的讲稿.md
│   └── legacy_schemeB/                     ← 旧方案B历史对比（不参与当前复现）
```

## 核心结果（均已实际运行）

### 1) 地图（沿用原A基线）

- 场景：**10.0 m×8.0 m校园菜鸟驿站首层**，50×40格，0.20 m/格；南侧1.6 m主入口。
- 货架：由9组减为**6组（2排×3列）**，每组**6层（L1–L6）**；层板0.30/0.60/0.90/1.20/1.50/1.80 m，层距0.30 m，净层高0.27 m，架体2.00 m，共36层位。
- 原始障碍415格（墙体168+设施247）→R=2格后不可通行1116格，剩余**884格（44.20%）**。
- 起点`(14,35)`入库暂存/装车位，终点`(37,6)`自提柜投递位；BFS 4邻域最短**52步=10.4 m**；6/6登记目标可达。
- 单因素敏感性：R=1/2/3格均可连通；**R=4格（0.80 m）起失效**。
- **19项单元测试全部通过**。六层是竖向存储层位；当前Motion最高点约853 mm，不宣称覆盖1.80 m第六层。

### 2) SolidWorks结构与Joint Motion

- 真机环境：**SOLIDWORKS 2022 SP05（30.5.0）**，Windows COM参数化生成。  
- **10类参数化零件**：`MobilityFrame / PowerPack / ComputeBoard / LiDAR / ArmTurret / UpperArm / Forearm / WristGripper / MecanumWheel / Accent`。  
- **13个顶层组件**：上述10类中4个MecanumWheel，其余各1个；全部自定义零件，无Toolbox或外链。  
- **轮组已连到底盘**：MobilityFrame内含4组“甲板立臂 + 轮毂电机舱 + 上端枢轴法兰”（共12个新增实体）；轮毂电机舱端面与轮组内侧相接，轮组不再是悬空零件。
- **前后防撞挡板已连接到车架**：挡板顶部加高到y=238 mm，与主甲板下表面之间的FrontCarrierBeam/RearCarrierBeam两根承托横梁及4根斜向BumperStay支撑实体相接；MobilityFrame现为34个实体，不再是两端悬浮的外观块。
- **4组真实同轴转动配合（8个Mate）**：
  - J1回转台绕Y：r60座位↔r55转台；
  - J2肩绕Z：r22轴↔r38轮毂；
  - J3肘绕Z：r20轴↔r33轮毂；
  - J4腕绕Z：r16轴↔r27轮毂；
  - 每组同心+轴端重合，保留绕轴转动，`AddMate5`全部成功。
- **Motion**：`01_关节臂展开取放`，4.0 s，**3个`AEMRotationalMotor`**，不是直线等效马达。
  - 肩组件总转动 **−58.0°**、前臂组件累计 **+72.0°**、腕组件累计 **−125.0°**；
  - 末端中心 (53.74,668.11)→**(660.24,740.54) mm**，与解析FK误差 **0.005 mm**（<0.01 mm）；
  - 折叠/展开实测包围盒分别为640×418×776 mm、997×418×853 mm；41帧@10 fps；
  - 保存回折叠姿态后重开，仍读到3个`AEMRotationalMotor`；证据见`motion_report.json`。
  - **边界**：仅J2/J3/J4三个俯仰关节被驱动；J1回转台保留自由度但不驱动，夹爪固定开口，四轮不滚动，无载荷/接触/柔性/舵机动力学。

### 3) 结构初算

- 满载33 kg：四轮驱动、每轮坡道需求转矩约 **0.631 N·m**，初选4×24 V 50 W轮毂电机（每台≥0.8 N·m）；尚未做效率/温升/堵转验证。
- 肩/肘/腕水平最不利静载 **42.08 / 21.03 / 6.20 N·m**；×1.5为 **63.11 / 31.55 / 9.30 N·m**——这也是为什么不能用照片里20 kg·cm级小舵机直接承载3 kg。
- 夹爪开口118 mm；按μ=0.5、SF=1.5，每指法向力约 **44.1 N**，夹持驱动未设计。
- 满载展开质心x=+0.097 m、前轮线余量约 **82.6 mm**；质心/质量均为预算，未赋真实密度或称重。

## 复现

环境：Windows 10/11；地图与文档：Python 3.10+、Pillow、numpy、python-docx；SolidWorks脚本另需`pywin32`、本机SolidWorks 2022已激活。

```powershell
# 在交付根目录 A_Cainiao_AGV 内
python scripts/run_map.py
python -m unittest discover -s tests -v
python scripts/calc_mechanical.py

# 关闭SolidWorks里已有同名输出文档后运行
python scripts/build_solidworks_model.py          # 10类零件 + 4组转动配合 + 13组件总装
python scripts/build_motion_and_media.py         # 3个旋转马达、计算、41帧、GIF、验证JSON
python scripts/build_report_figures.py
python scripts/build_docx_report.py              # DOCX；PDF用Office转换
```

注意：`build_motion_and_media.py`会拒绝在已有马达的算例上重复添加；重跑前请先重跑`build_solidworks_model.py`或恢复干净总装。脚本不自动关闭你手工打开的其他SolidWorks文档。

## 与旧版A基线的区别 / 接口提示

- 地图基线与6组六层货架不变，`map_inflate(map,R)`名称/语义未变；50×40/R=2/0.20 m仍为扩展型基线，若B/C/D尚按旧20×20/R=1冻结，需全组评审统一。
- **机器人从AGV-A02两轮差速+脚轮改为AGV-A03四轮麦克纳姆全向**；轮距0.35 m、轴距0.37 m、轮径约0.122 m、轮宽约0.068 m，控制/里程计/底盘接口需要B/C/D同步更新。
- 机械臂取代升降/伸缩：臂段300/270/160 mm，4个转动关节；夹爪开口118 mm；不再有lift_stroke/forward_reach/telescopic_stages等旧字段。旧方案B完整归档在`D:\zuoye\_archive_A_Cainiao_AGV_SchemeB_Classic`，对比用PDF在`docs/legacy_schemeB/`。
- Git：用Git跟踪整个交付目录即可（总大小约29 MB，含主模型、历史对比PDF和41张Motion帧）。移动目录时保留`outputs/solidworks/parts/`与总装的相对位置；异机引用丢失先看`AGV_Cainiao_Station.step`。

## 诚实边界

> **阶段判定**：当前是A03方案与“空臂展开”运动学验证，**不是加工定型包**。报告§7.1列出R1–R8：关节扭矩/保持未选型、臂/铰座缺FEA与刚度、夹爪抓取/力控未做、四轮麦轮滑移/转向未仿真、质量质心为预算、无机械锁止/硬限位、轮子/关节/PCB为概念几何、Motion只驱动3个俯仰关节。完成前不得宣称“已解决/可直接制造”。

1. 这是概念机构/运动学模型，不是可投产加工图；无强度、刚度、模态、热、疲劳、寿命、轴承/减速器/关节模组选型详细校核，也无实体样机。  
2. **几何与Motion边界要分开**：零件和配合为SW2022真实建模；但Motion只验证肩/肘/腕空臂俯仰，没有J1回转、夹爪开合、四轮滚动、3 kg载荷、接触/摩擦/柔性或舵机动力学。GIF只能证明展开运动学。  
3. 颜色/灯/急停/计算板用于结构和人机界面概念；未做真实材料密度属性、PCB/电气设计、线束、轴承、润滑、密封、公差或DFM。  
4. 地图只对“臂折叠的行驶包络”膨胀；展开后机械臂进入目标前安全带属于定点作业包络，不得带臂行驶。当前没有硬件机械互锁，目标位前需无人/无移动障碍并由C侧状态机约束；不能把测试动画当作安全认证。  
5. **3 kg载荷与照片风格的冲突**：本版保留3 kg额定目标，因此关节静载估算（肩42.08 N·m、×1.5=63.11 N·m）远高于20 kg·cm小舵机约2 N·m的能力。若你更想要照片那种小型总线舵机平台，必须把载荷降到亚公斤级并重做质量/性能声明；不能一边用微型舵机外观，一边宣称3 kg。  
6. 旧方案B的结论（滚珠丝杠通常不自锁、需失电制动、侧向由导轨承担、同步轴未建模）只保留在历史对照中，不用于A03关节臂的承载/制动证明。

---

### 工程图片说明

所有3D预览与Motion帧均由本包`SolidWorks 2022 SP05`实际求得/导出；`A_arm_detail.png`中的编号与文字为报告版式标注，不改变模型几何。参照产品名称与链接仅用于说明形态和技术路线的公开来源；没有使用商用品牌标识。
