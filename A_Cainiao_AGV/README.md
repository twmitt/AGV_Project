# 项目B｜成员A（结构与机构）—— AGV-A03 伸缩夹爪抓取式 + A03-R 重载关节臂 + A03-R2 概念落地 + AGV-A04 变体

> **当前主方案（2026-12-31）：AGV-A04 货架分层存取车（Rev.2）** —— 670×418 mm 收拢外廓、Fork_X 670 mm 两级同步（390+280）、500 mm 层板+贯通叉槽、Lift_Y −200..+1340 mm、三相机与六层 1.80 m 货架；权威参数以 `parameters_tote.json` 为准，模型/运动学证据在 `outputs/solidworks_tote_v2/`，改造说明见 `docs/AGV-A04_高料箱存取车说明.md` 与 `docs/AGV-A04L_货架分层存取改造说明.md`。
> **历史版本说明**：下方 A03 / A03-R / A03-R2 章节为改型过程留档，其旧模型目录（`outputs/solidworks*`、`outputs/solidworks_ref`、`outputs/solidworks_r2`）与旧代码已清理，相关图片链接仅作历史记录、可能失效；答辩与交付请以 AGV-A04 Rev.2 为准。

> **范围**：只完成A｜结构与机构：场景抽象、机器人外形/质量/载荷约束、二维栅格地图与安全膨胀、SolidWorks结构、伸缩/夹爪抓取与升降展开Motion。  
> **不包含**：B的传感/扰动/驱动执行器、C的跟踪控制/状态机、D的A*/视觉识别。  
> **交付状态**：概念方案与运动学验证，**不是加工定型包**；只包含A结构与机构，未改B/C/D文件。  
> **改型说明**：按你提供的关节臂小车照片与“这种现代化，而不是那种杆子锁链”的反馈，主方案已从门架/双丝杠/两级伸缩叉彻底切换为**四轮全向底盘+回转台+多关节臂+夹爪**。现代化不是把外壳改为白色；旧的白色门架尝试已撤销。

## 当前主方案：AGV-A03 伸缩夹爪抓取式（2026-12-29 升级）

在保留黑色阳极氧化铝/黑橙关节/开放计算板/四轮麦克纳姆底盘的基础上，A03从“折叠关节臂+固定开口夹爪”升级为**抓取式**：腕部改为水平朝前，后接**两节方形伸缩臂（各60 mm，合计120 mm行程）**；滑架顶端Z向圆导轨上装**独立开合的左右两指夹爪（各32 mm行程，开口164→100 mm）**；外筒上方新增**腕部近距双目相机（2镜头+IR+状态灯）**。另加入一个140×90×100 mm的可夹持货箱件和固定低位取货台。

- **抓取动作（5.0 s SolidWorks Motion，1次求解，51帧@10 fps）**：0.15–0.80 s闭爪夹住货箱；0.85–3.00 s三级升降各+300 mm、肩肘展开且腕反向调平保持工具水平，货箱随臂举高离台；2.95–3.85 s两节伸缩各伸出60 mm，合计+120 mm；4.10–4.80 s缩回；之后高位保持夹持。
- **10个真实马达**：3个`AEMRotationalMotor`（J2肩、J3肘、J4腕反向调平）+7个`AEMLinearMotor`（三级升降3、左右指2、两节伸缩2）。升降/关节/夹爪用限时`DistanceMotor`；伸缩用单马达位移样条实现伸出后同程缩回。保存重开后仍读到10个马达。
- **实测结果**：左右指各闭合32 mm（+32/−32 mm），闭合后两胶垫到货箱两侧间隙均0 mm；两节伸缩各60.0 mm、合计120.0 mm；货箱中心由低位(337.7, 590.1) mm随臂到高位缩回**(498.0, 1845.5) mm**、伸缩全伸**(618.0, 1845.5) mm**（bbox中心，含顶面标签1 mm；货箱体中心y=1845.0 mm）。缩回时箱底y=1800 mm，对齐A包顶层货架面。
- **几何规模**：22类参数化零件、25个顶层组件、24个配合（2个Lock：滑架刚性固定在第二级伸缩臂前端、货箱运动学随动固定在滑架上）；机器人本体（不含货物/取货台）折叠收拢实测**643.7×418×836 mm**，折叠最远角半径约0.385 m <0.40 m，仍用R=2格行驶膨胀。
- **相机**：保留车头固定前向相机+LiDAR；新增腕部相机固定在`WristBoomBase`（伸缩臂根座）上方，随J4/肩肘/三级升降运动，但不随伸出段平移。镜头中心从(226.9, 667.5) mm随腕到高位(387.2, 1923.0) mm；名义光轴为工具+X水平，FOV/俯仰/分辨率未标定，本包不实现识别算法。
- **边界**：这是**运动学抓取演示**。货箱从t=0起以Lock配合与`GripperCarriage`刚性连接，代表“已经可靠夹持”；夹爪闭合是真实滑块运动并贴到货箱两侧，但没有接触/摩擦/夹持力/重力/柔性/碰撞动力学，也没有松爪/放箱/货架放置或完整取放闭环。3 kg只是额定目标，夹持力、腕部伸缩驱动、关节保持/制动和结构强度均未校核；不能据此宣称可制造或实机安全。

**A03当前证据入口**：

- [A03伸缩夹爪抓取式结构总览](outputs/A_structure_overview.png)
- [A03抓取细节图（两节伸缩/夹爪/腕部相机）](outputs/A_arm_detail.png)
- [A03 5秒Motion动作序列](outputs/A_motion_sequence.png)
- [A03双相机分工与接口边界](outputs/A_vision_qr_workflow.png)
- [A03闭爪近景实拍](outputs/solidworks/previews/agv_grasp_closeup_closed.png) · [A03伸缩全伸近景实拍](outputs/solidworks/previews/agv_grasp_closeup_extended.png)
- [A03 SolidWorks总装](outputs/solidworks/AGV_Cainiao_Station.SLDASM) · [A03 Motion GIF](outputs/solidworks/AGV_Motion_Demo.gif) · [A03 Motion报告](outputs/solidworks/motion_report.json)
- [A03抓取式升级说明（当前权威口径）](docs/AGV-A03_伸缩夹爪抓取式说明.md)

## 重载关节臂抓取式：AGV-A03-R（2026-12-29，按用户蓝图重做；替代不合格的旧A03-H）

按参考蓝图重做，**不是保留A03的小轮细柱那套**：大直径深花纹宽胎四轮、宽低底盘、粗壮圆筒关节的两段臂、腕部方形相机头、下挂细长两指长爪；**关节臂真实展开把腕轴举到 y=2250 mm，整机最高2363.8 mm**。旧A03-H（固定高架、小麦轮、细立柱、块状爪）已从交付中删除。

- **关节臂能伸展超过1.8 m**：上臂 **950 mm** + 前臂 **850 mm**（臂长合计1800 mm）；肩轴(100,650) mm；Motion把腕轴从收拢位 **(-26.7, 1861.7) mm** 真实转到 **(600.0, 2250.0) mm**（误差0.0 mm）；整机最高 **2363.8 mm**，大货箱底面 **1840.0 mm**（均高于1.8 m）。
- **像蓝图的外观**：RuggedWheel约 **Ø460 mm** 深花纹宽胎、10辐轮辋+橙色轮毂盖；HeavyChassis约1040×710 mm宽低船形底盘、侧装甲、前后防撞梁、双前照灯；肩/肘/腕大圆筒关节（r150/r130/r95）、臂厚150/125 mm、银色箍+橙色关节环；腕部方形相机头+255 mm收尖细长两指爪。
- **大货与长爪**：货箱 **260×220×160 mm**；每指255 mm长、单指行程 **80 mm**；开口 **380→220 mm**；闭爪后两侧间隙均0 mm。大货终态底面y=1840 mm（>1.8 m基准40 mm）。
- **摄像头没少**：前甲板前向双目/RGB-D（2镜头+IR）+LiDAR+开放式PCB/MCU/散热片；腕部方形相机头（2镜头+IR+LED）；腕部终态镜头中心约(757,2105,±48) mm；FOV/俯仰/识别未验证。
- **Motion**：4.0 s、41帧、**5个真实马达**（肩J2/肘J3/腕J4三个旋转+左右长指两个线性），1次求解，重开读到5个；J2−47.202°、J3相对+52.201°、J4−4.999°；长指先闭合，再展开关节臂。
- **边界**：大货箱从t=0起Lock随WristCameraHead，表示已夹持；无接触/摩擦/夹持力/重力求解，无松爪/放箱/完整取放；底盘/四轮/回转台固定，不验证行驶/转向；高架姿态不是折叠/行驶包络；大货与长指/关节承载、质量质心、抗倾覆未校核；相机识别未实现。

**A03-R入口**：

- [A03-R重载关节臂总览](outputs/A03R_overview.png) · [臂/相机头/长指细节](outputs/A03R_arm_detail.png) · [4秒Motion序列](outputs/A03R_motion_sequence.png)
- [收拢闭爪近景](outputs/solidworks_ref/previews/a03r_closeup_mid.png) · [展开高位近景](outputs/solidworks_ref/previews/a03r_closeup_final.png)
- [A03-R SolidWorks总装](outputs/solidworks_ref/AGV_Cainiao_A03R.SLDASM) · [STEP](outputs/solidworks_ref/AGV_Cainiao_A03R.step) · [Motion GIF](outputs/solidworks_ref/AGV_A03R_Motion_Demo.gif) · [Motion报告](outputs/solidworks_ref/motion_report.json)
- [A03-R说明文档](docs/AGV-A03R_重载关节臂抓取式说明.md)

## AGV-A03-R2 已按概念图建模并臂后移90 mm（2026-12-29，当前最新概念落地）

按用户确认的概念图完成SolidWorks R2建模：**货箱落机器人自己的前甲板货台**（带低挡边橙色围挡）、**新做掌座+直指平行两指**（圆角指尖+橙色胶垫、保持开启）、**取消前向相机改成车头下视相机**。高花纹宽胎四轮、宽低底盘、粗圆筒关节臂、腕部相机头光学件保留。随后按用户追加确认：**转台/两段臂/腕部相机头/两指整体后移90 mm，货台扩大到400×320 mm，现有包裹随夹爪中心后移，前端留出更多包裹空间**。本轮完成结构干涉修正：下视相机前移出前防撞梁、后甲板盖板裁短并抬高计算板、两指改沿Z滑动配合。旧A03-R继续保留；R2目录为`outputs/solidworks_r2/`。

- **几何实测**：12类零件/15顶层组件/14配合；臂后移90 mm后腕轴**(305,2250,0) mm**，夹爪中心x=355 mm正对货箱中心；整机最高**2368.08 mm**；货箱底面**y=505 mm**坐在自己货台上，不再吊在爪下；货箱仍260×220×160 mm，bbox x=225..485、y=505..666。
- **货台与预留空间**：新货台x=210..610、z=±160，平面**400×320 mm**；货箱后移到x=225..485，前端留约115×300 mm空余区（货台围挡内单箱最大约380×300 mm）。因转台后移，原左后开放计算板移到右后侧并抬到y=490..496坐在裁短的后甲板盖板(x=−382..−200)上；LiDAR底座抬到y=485；下视相机前移到x=+595 mm。
- **夹爪**：新掌座440×52 mm圆角横梁（橙色长槽+绿色状态灯）；两指各255 mm、直指收尖、圆角指尖、内侧橙色胶垫，开口保持380 mm；两指与掌座用X/Y两个distance配合保留沿Z滑动，单指行程80 mm，收拢后胶垫内侧z=±110 mm正好贴合货箱。
- **相机**：锁死2个相机模块——腕部`WristCameraHead`（R2主镜头(462,2105,48) mm，读AGV-BIN-/RACK-）+ `DownCamera`（x=595 mm,z=0，光轴竖直向下，光学参考高0.32 m，读LMK-，前移到前防撞梁前方避免遮挡）；原前向相机删除；LiDAR保留、不计入相机。
- **动作链与层位**：R2主模型保留概念姿态（高位展开、货上车、夹爪开启）；另建 `AGV_Cainiao_A03R2_ActionChain.SLDASM`，4.0 s / 41帧 / **3个真实旋转马达**（J2 −36.585°、J3 +44.259°、J4 −7.674°相对STOW），STOW(140/45/−90°)→展开(103.415/52.674/−90°)，腕轴到(305,2250) mm误差0；反向播放即回STOW。L1–L6 层位关节角表见 `docs/AGV-A03R2_动作链与层位关节角.md` 与 `outputs/solidworks_r2/r2_layer_angles.json`。**取放闭环**已补为运动学规划层：9 相位 / 8.0 s / 81 帧，货台抓取→举升→转运→L1–L6 放箱→松爪→回收，夹爪 380→220→380 mm、货箱四态状态机，见 `docs/AGV-A03R2_取放闭环动作链.md` 与 `outputs/solidworks_r2/r2_pickplace_plan.json`；本轮同时统一了世界肩 `(10,650)` 与工具 TCP `(+50,−497)` 口径，L6 臂长余量收紧为 **33.02 mm**。
- **力学与包络**：工程折算质量约 **302.85 kg**（未挖空实心质量上界1283.03 kg），展开/STOW 质心均在四轮支撑多边形内，横向倾覆加速度下限 **4.56 m/s²**；3 kg 指尖载荷下肘/肩静矩 132.33/98.11 N·m，掌座导轨安全系数约15.8。STOW实测最大外廓 `x=−857.7..625, y=0..1966.7, z=±501 mm`，半对角线 **894.78 mm**——**R=0.40 m（R=2格@0.20 m）对R2不保守**，需 R=5格（1.00 m @0.20 m）或 R=9格（0.90 m @0.10 m）；详见 `docs/AGV-A03R2_力学与包络校核.md`。
- **边界**：SolidWorks Motion 只验证 STOW↔展开关节运动学，货箱全程 Lock 在货台（运输态）；取放闭环是**解析运动学规划层**（FK/IK + 相位/状态机），不驱动 Motion，无接触/摩擦/重力/力控/碰撞/FEA，也未建模夹取力与货架实体避让；相机FOV/内参为设计标称，不是实测标定，实机标定规程见 `docs/AGV-A03R2_相机标定规程.md`；下视相机前伸约69 mm，接近障碍需留安全余量。

**R2模型与图入口**：

- [R2总览实拍](outputs/A03R2_overview.png) · [R2细节实拍](outputs/A03R2_detail.png) · [R2说明文档](docs/AGV-A03R2_概念落地说明.md)
- [R2 SolidWorks总装](outputs/solidworks_r2/AGV_Cainiao_A03R2.SLDASM) · [STEP](outputs/solidworks_r2/AGV_Cainiao_A03R2.step)
- [R2动作链装配](outputs/solidworks_r2/AGV_Cainiao_A03R2_ActionChain.SLDASM) · [Motion报告](outputs/solidworks_r2/motion_report.json) · [动画](outputs/solidworks_r2/AGV_A03R2_Motion_Demo.gif) · [L1–L6层位角表](outputs/solidworks_r2/r2_layer_angles.json) · [力学与包络校核](outputs/solidworks_r2/mechanical_check.json)
- [取放闭环说明](docs/AGV-A03R2_取放闭环动作链.md) · [闭环规划JSON](outputs/solidworks_r2/r2_pickplace_plan.json) · [81帧时间轴CSV](outputs/solidworks_r2/r2_pickplace_timeline.csv) · [时序图](outputs/solidworks_r2/r2_pickplace_sequence.png) · [侧视轨迹图](outputs/solidworks_r2/r2_pickplace_trajectory.png)
- [R2相机标称参数JSON](parameters_A03R2_cameras.json) · [腕部/下视两套参数对照](docs/AGV-A03R2_相机标称参数_腕部与下视.md) · [相机标定规程](docs/AGV-A03R2_相机标定规程.md)

**相机口径锁死为2个模块**：

- **腕部相机 WristCameraHead（随臂，不动）**：读货物 `AGV-BIN-` 与货架 `RACK-`；主镜头按 `z=+48 mm` 侧镜头，640×480/BGR8，HFOV 80°。
- **车头下视相机 `DownCamera`（原车头前向相机删除）**：装车头前防撞梁前方、`z=0`，模型光轴垂直向下（允许前倾0–10°），光学参考点高0.32 m（前玻璃0.30 m），读地面 `LMK-`；640×480/BGR8，HFOV 70°。
- **LiDAR保留但不算相机**，不占这2个模块名额。
- 参数为**设计标称基线，不是实测标定**：内参由名义FOV+分辨率按理想针孔计算，畸变系数为零基线；实物模组到位后按 [相机标定规程](docs/AGV-A03R2_相机标定规程.md) 做棋盘格内参/畸变与外参标定。R2模型下视位置已定为x=+595 mm、z=0、y=320 mm，前倾0°；实物标定后更新外参。

**R2概念与相机参数入口**：

- [R2概念合成图（确认稿）](outputs/A03R2_概念合成草稿.png) · [参考图直接合成版](outputs/A03R2_概念参考图修改版.png)
- [R2相机标称参数JSON](parameters_A03R2_cameras.json) · [腕部/下视两套参数对照说明](docs/AGV-A03R2_相机标称参数_腕部与下视.md)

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
| 抓取式AGV-A03总览（低位取货台/高位伸缩） | [outputs/A_structure_overview.png](outputs/A_structure_overview.png) |
| 抓取细节图（伸缩｜夹爪｜腕部相机） | [outputs/A_arm_detail.png](outputs/A_arm_detail.png) |
| 5秒顺序抓取与伸缩Motion序列 | [outputs/A_motion_sequence.png](outputs/A_motion_sequence.png) |
| 抓取与伸缩动画（由求解姿态逐帧导出） | [outputs/solidworks/AGV_Motion_Demo.gif](outputs/solidworks/AGV_Motion_Demo.gif) |
| 原始驿站地图（50×40，0.20 m/格） | [outputs/map_raw.png](outputs/map_raw.png) |
| 安全膨胀地图（R=2格=0.40 m） | [outputs/map_inflated.png](outputs/map_inflated.png) |
| 六层货架平面布置 | [outputs/six_layer_shelves.png](outputs/six_layer_shelves.png) |
| 连通性校验示意（BFS，不是A*） | [outputs/map_connectivity_check.png](outputs/map_connectivity_check.png) |

## 方案一句话

**AGV-A03（抓取式升级）**：四轮麦克纳姆全向移动底盘 + 三级电动升降躯干 + 四自由度关节臂（回转台+肩/肘/腕俯仰）+ 两节腕部伸缩臂 + 独立开合两指夹爪 + 腕部近距相机，面向校园菜鸟驿站末端投递。

- 折叠行驶：机器人本体（不含货物/取货台）实测 **643.7×418×836 mm**；折叠最远角半径约0.385 m <0.40 m → 地图R=2格；货物在抓取前放在取货台上，行驶运输时随夹爪固定；
- 5 s Motion：闭爪开口164→100 mm → 三级升降+900 mm、关节臂举高并使工具保持水平 → 两节伸缩伸出120 mm → 同程缩回；货箱中心从低位(337.7,590.1) mm到高位缩回(498,1845.5) mm、全伸(618,1845.5) mm；
- 整备质量33.3 kg、额定载荷3 kg、满载36.3 kg（沿用升级前质量预算，不是升级后称重）；夹爪每指闭合32 mm；腕部相机随腕/臂/升降，不随伸出段平移；
- 关节臂/轮组/开放计算板/黑铝+橙关节是主视觉；旧的A02门架链条/丝杠方案只保留历史对照，A04货叉高料箱是独立变体。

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
│   ├── build_solidworks_model.py   ← SW2022 COM 生成22类零件、25组件、24配合
│   ├── build_motion_and_media.py   ← 创建10个马达、5 s求解、导出51帧/GIF与校验JSON
│   ├── build_grasp_figures.py      ← 新版抓取式四张图卡
│   ├── build_report_figures.py     ← 总览、机构索引、动作序列图
│   └── build_docx_report.py        ← Markdown→DOCX（PDF由Office转换）
├── tests/test_map.py               ← 19项unittest
├── outputs/
│   ├── map_raw.png / map_inflated.png / map_connectivity_check.png / six_layer_shelves.png
│   ├── sensitivity_R.png / sensitivity.csv / sensitivity.json
│   ├── map_raw.json / map_inflated.json / map_display.json / map_raw.csv / map_inflated.csv
│   ├── metrics.json / validation_targets.json / check_report.txt / map_ascii.txt
│   ├── mechanical_design.json / mechanical_design.txt
│   ├── A_structure_overview.png / A_arm_detail.png / A_motion_sequence.png / A_vision_qr_workflow.png
│   └── solidworks/
│       ├── AGV_Cainiao_Station.SLDASM      ← 总装（先打开这个；当前为A03抓取式升级版）
│       ├── AGV_Cainiao_Station.step        ← 中性交换格式（与当前总装同版本）
│       ├── AGV_Motion_Demo.gif             ← 5 s 闭爪+举升+伸缩演示
│       ├── parts/                          ← 22类 .SLDPRT
│       ├── previews/                       ← 低位/高位等轴测实拍、闭爪近景、伸缩全伸近景
│       ├── motion_frames/                  ← 51张求解姿态帧
│       ├── motion_profiles/                ← 伸缩60mm位移样条CSV
│       ├── parts_inventory.json / part_centers.json / assembly_inventory.json / mate_summary.json
│       └── motion_report.json              ← 10马达/角度/夹爪/伸缩/相机/包围盒/重开证据
├── docs/
│   ├── AGV-A03_伸缩夹爪抓取式说明.md        ← 当前权威说明
│   ├── 项目B_成员A_AGV-A03伸缩夹爪抓取式说明.docx / .pdf
│   ├── A_结构与机构设计说明.md              ← 历史基础版（顶部有历史说明）
│   ├── 项目B_成员A_结构与机构设计说明_基础版历史.docx / .pdf
│   ├── 参数依据表.csv
│   ├── 给老师的讲稿.md
│   └── legacy_schemeB/                     ← 旧方案B历史对比（不参与当前复现）
```

## 核心结果（均已实际运行）

> **口径提示（答辩前必读）**：下方 §1/§2/§3 是 **AGV-A03 伸缩夹爪方案**的历史实跑结果，数值有效但**不代表当前主方案**；当前主方案是本文 §「AGV-A03-R2 已按概念图建模并臂后移90 mm」一节，答辩请以 R2 数据与 `docs/给老师的讲稿.md` 为准。关键差异：
>
> | 项 | §1–§3 历史 A03 | 当前 A03-R2 |
> |---|---|---|
> | 设计包络 / 半对角 | 640×440 mm / 388.3 mm | STOW 1482.70×1002.00 mm / **894.78 mm** |
> | 质量口径 | 满载 33 kg 预算 | **工程折算 302.85 kg**（静载手算，非 FEA） |
> | 臂与夹爪 | 上臂300+前臂270+腕160、伸缩夹爪 164→100 mm | 世界肩(10,650)、950/850 两段臂、掌座440×52+255 双指、开口 **380 mm** |
> | 相机 | 前向 VisionCamera | 腕部(462,2105,48) 读 BIN/RACK + 下视(595,320,0) 读 LMK |
> | 动作证据 | 5.0 s / 10 马达 / 51 帧伸缩抓取 | 4.0 s / 3 旋转马达 / 41 帧 + **9 相位 8.0 s 81 帧取放闭环** |
> | 膨胀半径 | R=2 格（0.40 m）可用 | **不保守**：@0.20 m/格 5 格(1.00 m)、@0.10 m/格 9 格(0.90 m)，官方地图 R=5 不可达 |
>
> R2 权威数据见 `outputs/solidworks_r2/` 下的 `design_checks.json`、`mechanical_check.json`、`motion_report.json`、`r2_layer_angles.json`、`r2_pickplace_plan.json` 与 `docs/AGV-A03R2_力学与包络校核.md`、`docs/AGV-A03R2_取放闭环动作链.md`。答辩统一边界表述：软件门控≠安全认证、相机标称≠实测标定、R=2 主线≠R2 实车半径、取放闭环为解析运动学规划层。

### 1) 地图（沿用原A基线）

- 场景：**10.0 m×8.0 m校园菜鸟驿站首层**，50×40格，0.20 m/格；南侧1.6 m主入口。
- 货架：由9组减为**6组（2排×3列）**，每组**6层（L1–L6）**；层板0.30/0.60/0.90/1.20/1.50/1.80 m，层距0.30 m，净层高0.27 m，架体2.00 m，共36层位。
- 原始障碍415格（墙体168+设施247）→R=2格后不可通行1116格，剩余**884格（44.20%）**。
- 起点`(14,35)`入库暂存/装车位，终点`(37,6)`自提柜投递位；BFS 4邻域最短**52步=10.4 m**；6/6登记目标可达。
- 单因素敏感性：R=1/2/3格均可连通；**R=4格（0.80 m）起失效**。
- **19项单元测试全部通过**。六层是竖向存储层位；当前Motion最高点实测y=1937 mm（含腕部相机上缘），缩回时货箱底面y=1800 mm与顶层货架面几何对齐；但没有在1.80 m层口做识别/放置验证，不能把几何对齐等同于成功存取。

### 2) SolidWorks结构与Joint Motion

- 真机环境：**SOLIDWORKS 2022 SP05（30.5.0）**，Windows COM参数化生成。  
- **22类参数化零件、25个顶层组件**：`MobilityFrame / PowerPack / ComputeBoard / LiDAR / VisionCamera / LiftColumn / LiftStage1-3 / Accent / ArmTurret / UpperArm / Forearm / WristBoomBase / TelescopeStage1 / TelescopeStage2 / GripperCarriage / GripperJaw_R / GripperJaw_L / PayloadParcel / PickupStand / MecanumWheel`；4个MecanumWheel，其余各1个。全部自定义零件，无Toolbox或外链。  
- **轮组已连到底盘**：MobilityFrame内含4组“甲板立臂 + 轮毂电机舱 + 上端枢轴法兰”（共12个新增实体）；轮毂电机舱端面与轮组内侧相接，轮组不再是悬空零件。
- **前后防撞挡板已连接到车架**：挡板顶部加高到y=238 mm，与主甲板下表面之间的FrontCarrierBeam/RearCarrierBeam两根承托横梁及4根斜向BumperStay支撑实体相接；MobilityFrame现为34个实体，不再是两端悬浮的外观块。
- **4组真实同轴转动配合（8个Mate）**：
  - J1回转台绕Y：r60座位↔r55转台；
  - J2肩绕Z：r22轴↔r38轮毂；
  - J3肘绕Z：r20轴↔r33轮毂；
  - J4腕绕Z：r16轴↔r27轮毂；
  - 每组同心+轴端重合，保留绕轴转动，`AddMate5`全部成功。
- **新增伸缩/夹爪/货物连接（24个配合）**：
  - 两节伸缩臂各用两块互相垂直的平面重合导向，只留下沿+X的平动；各由一条位移样条线性马达驱动，单节60 mm；滑架用Lock配合固定在Stage2前端；
  - 左右指用滑块与滑架顶部圆导轨同心+掌梁前平面平行防转，只留下沿Z滑动；圆柱导轨半径4 mm、滑块半径9 mm，各指行程32 mm；
  - 货箱用Lock配合锁定在`GripperCarriage`上，代表“已可靠夹持”的运动学随动；它不是接触/摩擦求解结果；
  - 低位取货台固定在台面y=544.55 mm，托住货箱底面；折叠时夹爪底部与台面约3 mm间隙。
- **Motion**：`01_伸缩夹爪抓取与高位搬运`，5.0 s，**10个马达**（3个`AEMRotationalMotor`+7个`AEMLinearMotor`），51帧@10 fps。
  - 闭爪：0.15–0.80 s左右指各闭合32 mm，开口164→100 mm，两胶垫到货箱两侧间隙0 mm；
  - 举升/展开：0.85–3.00 s三级各+300 mm；肩组件−17.94°、前臂组件累计+82.27°、腕组件累计0°（J4相对−82.27°反向调平）；全伸时肩轴y=1410 mm、腕轴(294,1845) mm；
  - 伸缩：2.95–3.85 s两节各+60 mm（相对腕座合计+120 mm），4.10–4.80 s缩回；终点货箱中心(498.0,1845.5) mm、伸缩全伸峰值(618.0,1845.5) mm；
  - 总装保存后重开，仍读到10个马达（3旋转+7线性），GIF 51帧；证据见`motion_report.json`、`motion_frames/`、`previews/`；
  - **边界**：J1回转台和四轮不驱动；货物从t=0起随滑架运动（Lock），夹爪闭合是真实滑块运动但无接触/摩擦/夹持力/重力/柔性/碰撞动力学，没有松爪/放箱或完整取放闭环。

### 3) 结构初算

- 满载33 kg：四轮驱动、每轮坡道需求转矩约 **0.631 N·m**，初选4×24 V 50 W轮毂电机（每台≥0.8 N·m）；尚未做效率/温升/堵转验证。
- 肩/肘/腕在“臂水平+腕部伸缩全伸0.324 m”的最不利静载约 **47.65 / 26.61 / 11.77 N·m**；×1.5为 **71.47 / 39.91 / 17.66 N·m**——仍不能用照片里20 kg·cm级小舵机直接承载3 kg。
- 夹爪开口164→100 mm，每指行程32 mm；按μ=0.5、SF=1.5，夹持3 kg所需每指法向力约 **44.1 N**，夹爪驱动/接触/滑移未验证；腕部伸缩全伸时夹持中心半径约0.894 m。
- 满载展开质心x=+0.097 m、前轮线余量约 **82.6 mm**；质心/质量均为预算，未赋真实密度或称重。

## 复现

环境：Windows 10/11；地图与文档：Python 3.10+、Pillow、numpy、python-docx；SolidWorks脚本另需`pywin32`、本机SolidWorks 2022已激活。

```powershell
# 在交付根目录 A_Cainiao_AGV 内
python scripts/run_map.py
python -m unittest discover -s tests -v
python scripts/calc_mechanical.py

# 关闭SolidWorks里已有同名输出文档后运行
python scripts/build_solidworks_model.py          # 22类零件 + 24配合 + 25组件总装（首次约10分钟+）
python scripts/build_motion_and_media.py         # 10个马达、5 s/51帧、GIF、验证JSON
python scripts/build_grasp_figures.py            # 新版结构/抓取/动作序列/双相机图卡
python scripts/render_a03_closeups.py            # 重开总装取0.82/3.97 s姿态，导出夹爪/伸缩近景（不保存模型）
python scripts/build_docx_report.py              # DOCX；PDF用Office转换
```

注意：`build_motion_and_media.py`会拒绝在已有马达的算例上重复添加；重跑前请先重跑`build_solidworks_model.py`或恢复干净总装。脚本不自动关闭你手工打开的其他SolidWorks文档。

## 与旧版A基线的区别 / 接口提示

- 地图基线与6组六层货架不变，`map_inflate(map,R)`名称/语义未变；50×40/R=2/0.20 m仍为扩展型基线，若B/C/D尚按旧20×20/R=1冻结，需全组评审统一。
- **机器人从AGV-A02两轮差速+脚轮改为AGV-A03四轮麦克纳姆全向**；轮距0.35 m、轴距0.37 m、轮径约0.122 m、轮宽约0.068 m，控制/里程计/底盘接口需要B/C/D同步更新。
- A03当前为：三级升降0.9 m + 关节臂0.3/0.27 m + 腕部两节伸缩120 mm + 独立夹爪（开口164→100 mm）+ 腕部相机；货物140×90×100 mm。旧`WristGripper`固定夹爪已撤销，拆为`WristBoomBase/TelescopeStage1/TelescopeStage2/GripperCarriage/GripperJaw_R/GripperJaw_L`等运动件；旧`lift_stroke/forward_reach/telescopic_stages`等字段只保留历史语义，新伸缩字段以`wrist_to_grasp_center_*`、`telescope_stroke`、`jaw_stroke_m`为准。旧方案B完整归档在`D:\zuoye\_archive_A_Cainiao_AGV_SchemeB_Classic`，对比用PDF在`docs/legacy_schemeB/`。
- Git：用Git跟踪整个交付目录即可（当前约94 MB、351个文件，含A03抓取式主模型、A03-R重载关节臂、A03-R2概念落地、A04变体、Motion帧与图、说明文档和历史基础版）。移动目录时保留各版本`parts/`与对应总装的相对位置；异机引用丢失先看对应版本的STEP。

## 诚实边界

> **阶段判定**：当前是A03伸缩夹爪抓取式的运动学验证，**不是加工定型包，也不是完整取放闭环**。关节/夹爪/伸缩驱动与保持制动未选型；臂/铰座/导轨缺FEA与刚度；夹爪没有接触/摩擦/力控；货物以Lock随动表示已夹持，没有松爪/放箱；四轮麦轮滑移/转向未仿真；质量质心为预算；无机械锁止/硬限位；轮子/关节/PCB为概念几何。

1. 这是概念机构/运动学模型，不是可投产加工图；无强度、刚度、模态、热、疲劳、寿命、轴承/减速器/关节模组选型详细校核，也无实体样机。  
2. **几何与Motion边界要分开**：零件和配合为SW2022真实建模；Motion验证三级升降、肩/肘/腕转动、两指真实闭合和两节伸缩顺序运动学。但货物从t=0起以Lock随GripperCarriage运动，不是由接触/摩擦夹起来的；没有J1回转、四轮滚动、接触力/重力/柔性/碰撞动力学，也没有松爪或放箱。GIF只能证明运动学，不是夹持力或完整抓取证据。  
3. 颜色/灯/急停/计算板用于结构和人机界面概念；未做真实材料密度属性、PCB/电气设计、线束、轴承、润滑、密封、公差或DFM。  
4. 地图只对“臂折叠的行驶包络”膨胀；展开后机械臂进入目标前安全带属于定点作业包络，不得带臂行驶。当前没有硬件机械互锁，目标位前需无人/无移动障碍并由C侧状态机约束；不能把测试动画当作安全认证。  
5. **3 kg载荷与照片风格的冲突**：本版保留3 kg额定目标，腕部伸缩全伸时肩静载估算约47.65 N·m、×1.5约71.47 N·m，远高于20 kg·cm小舵机约2 N·m的能力；夹爪每指至少约44.1 N法向力的假设也尚未由真实驱动验证。若用照片那种小型总线舵机平台，必须把载荷降到亚公斤级并重做质量/性能声明；不能一边用微型舵机外观，一边宣称3 kg。  
6. 旧方案B的结论（滚珠丝杠通常不自锁、需失电制动、侧向由导轨承担、同步轴未建模）只保留在历史对照中，不用于A03关节臂的承载/制动证明。

---

### 工程图片说明

所有3D预览与Motion帧均由本包`SolidWorks 2022 SP05`实际求得/导出；`A_arm_detail.png`中的编号与文字为报告版式标注，不改变模型几何。参照产品名称与链接仅用于说明形态和技术路线的公开来源；没有使用商用品牌标识。
