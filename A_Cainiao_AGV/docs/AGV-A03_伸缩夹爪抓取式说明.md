# AGV-A03 伸缩夹爪抓取式移动操作机器人（当前权威口径）

> 项目B｜成员A · 结构与机构  
> 环境：Windows + SOLIDWORKS 2022 SP05（30.5.0）实际建模/求解；`parameters.json`、`outputs/solidworks/motion_report.json`、`outputs/mechanical_design.json` 与本说明由同一轮脚本生成。  
> 本说明覆盖A03的现状。旧文件 `A_结构与机构设计说明.md`（及其DOCX/PDF）保留为“基础关节臂版”历史说明；其中“固定开口、3个旋转马达、4 s”的旧结论已不适用于当前模型。

## 1. 这次改了什么

按“改一下A03抓取式，有伸缩形态，能抓取货物，还有记得加摄像头”的要求，在A03原来“四轮麦克纳姆底盘 + 三级升降躯干 + 四自由度关节臂 + 固定开口夹爪”的基础上：

1. 把腕部工具从向上折起改为**水平朝前**，腕轴后接**两节方形伸缩臂**：两节各行程60 mm，总伸出行程120 mm。  
2. 把原来的一体式固定开口夹爪拆为**独立开合的左右两指**：每指由真实滑动副支撑和驱动32 mm，开口由164 mm闭合到100 mm，正好夹住100 mm宽的货箱两侧。  
3. 在伸缩臂根座外筒上方新增**腕部近距双目相机**（2个镜头 + 中央IR + 状态灯），随J4/肩肘/三级升降运动，但不随伸缩段平移；原车头固定前视相机和LiDAR保留。  
4. 新增一个独立的**可夹持货箱**（140×90×100 mm）和固定**低位取货台**；Motion按“先闭爪、再举高展开、然后伸缩伸出、最后缩回”的顺序演示。  
5. 保留A04高料箱货叉变体不动；本次只改A03相关内容，没有改B/C/D代码或根目录公共入口/参数。

## 2. 关键结果（均由当前总装/Motion报告给出）

| 项目 | 当前结果 | 证据/口径 |
|---|---|---|
| 零件/组件/配合 | 22类参数化零件、25个顶层组件、24个配合 | `parts_inventory.json`、`assembly_inventory.json`、`mate_summary.json` |
| 腕部伸缩 | 2节×60 mm = 120 mm；缩回/全伸两态 | `motion_report.json → telescope_checks`、`retract_checks` |
| 夹爪 | 开口164→100 mm；右指−32 mm、左指+32 mm；闭合后两胶垫到货箱两侧间隙均0.0 mm | `grip_checks` |
| 货箱 | 140×90×100 mm，标称载荷目标3 kg | `parameters.json → robot.arm.parcel_size_m` |
| 升降 | 三级各相对母级+300 mm；绝对上移+300/+600/+900 mm | `lift_checks` |
| 关节 | 肩−17.937°、肘相对+100.210°、腕相对−82.273°（反向调平）；最终工具绝对角0°水平 | `angle_checks`、`motors` |
| 末端/货箱位置 | 货箱bbox中心由低位(337.74, 590.05, 0) mm → 高位缩回(498.0, 1845.5, 0) mm → 伸缩全伸峰值(618.0, 1845.5, 0) mm | `samples`、`telescope_checks`、`retract_checks` |
| 货箱底面 | 低位取货台面 y≈544.55 mm；高位缩回终点 y=1800.0 mm，对齐A包顶层货架面 | `parts_inventory.json`、`retract_checks`、`telescope_checks` |
| Motion | 1个算例、5.0 s、51帧@10 fps、10个马达、1次求解；保存重开读到10个马达 | `motion_report.json`、`reopen_check` |
| 机器人折叠本体 | 643.7×418×836 mm（不含货箱/取货台）；折叠最远角半径约0.385 m <0.40 m | `stowed_robot_box_mm`、`part_boxes` |
| 机器人高位缩回 | X向−320..484 mm、Y向最高1937 mm；伸缩全伸时X向最大604 mm | `final_robot_box_mm`、`extended_robot_box_mm` |
| 高位含货箱包络 | 缩回X向最大568 mm；全伸X向最大688 mm；Y向最高1937 mm | `final_carried_box_mm`、`extended_carried_box_mm` |
| 腕部相机 | 镜头中心(226.94, 667.55) → (387.20, 1923.00) mm；位置复核误差0.0 mm | `wrist_camera_lens_*`、`wrist_camera_lens_error_mm` |

> 货箱bbox中心y=1845.5 mm是因为顶面标签/胶带比货箱体高1 mm；货箱体中心y=1845.0 mm。缩回时货箱体底面y=1800.0 mm。

## 3. 机构组成

### 3.1 运动链

```text
MobilityFrame（固定车身）
 └─ LiftColumn（固定外筒）
     └─ LiftStage1（+Y 300 mm）
         └─ LiftStage2（相对Stage1 +Y 300 mm）
             └─ LiftStage3（相对Stage2 +Y 300 mm）
                 └─ ArmTurret（J1绕Y，保留自由度，本次不驱动）
                     └─ UpperArm（J2绕Z，相对−17.937°）
                         └─ Forearm（J3绕Z，相对+100.210°）
                             └─ WristBoomBase（J4绕Z，相对−82.273°）
                                 └─ TelescopeStage1（沿工具+X，+60 mm）
                                     └─ TelescopeStage2（沿+X，再+60 mm）
                                         └─ GripperCarriage（Lock固定在Stage2）
                                             ├─ GripperJaw_R（沿Z，−32 mm）
                                             ├─ GripperJaw_L（沿Z，+32 mm）
                                             └─ PayloadParcel（Lock，运动学“已夹持”随动）
```

- `ArmTurret`、`UpperArm`、`Forearm`、`WristBoomBase` 依次用“同心+轴端重合”保留各自绕Z转动；J1用同心+轴向重合保留绕Y转动。
- 两节伸缩臂分别用两块互相垂直的平面重合导向：`Y向贴合 + Z向贴合`，只留下沿+X的平动。`TelescopeStage1`相对`WristBoomBase`伸60 mm，`TelescopeStage2`相对`TelescopeStage1`再伸60 mm；Stage1后端全程留在外筒内、Stage2后端全程留在Stage1内。
- 滑架`GripperCarriage`用Lock配合刚性固定在`TelescopeStage2`前端，所以伸缩时滑架、两指、货箱一起前伸120 mm。
- 两指各自用滑块与滑架顶部的圆导轨同心，并用掌梁前平面做平行防转，只留下沿Z滑动；导轨长224 mm、半径4 mm，滑块半径9 mm。两指的中心坐标在闭合时到达货箱z=±50 mm的侧面。
- J4必须在前臂上仰时反向旋转−82.273°：这是因为前臂绝对角由−52°变到30.273°（+82.273°），若腕不反转，工具会仰起82.273°；J4用等量反向转动把工具绝对角保持在0°水平。Motion中由`腕关节_顶层展开_反向调平`实现。

### 3.2 零件表（22类）

| 零件 | 数量 | 说明 |
|---|---:|---|
| `MobilityFrame` / `PowerPack` / `ComputeBoard` / `LiDAR` / `VisionCamera` / `Accent` | 各1 | 沿用A03基础版：四轮麦克纳姆底盘、左右电池舱、开放计算板、LiDAR、固定车头相机、灯/急停/装饰条 |
| `MecanumWheel` | 4个顶层组件 | 四轮独立驱动概念；轮组经甲板立臂/轮毂电机舱/上端法兰连接车架 |
| `LiftColumn` / `LiftStage1` / `LiftStage2` / `LiftStage3` | 各1 | 一体式三级电动升降躯干，封闭套筒，总行程900 mm |
| `ArmTurret` / `UpperArm` / `Forearm` | 各1 | J1回转台、上臂300 mm、前臂270 mm，黑色连杆+橙色关节+银色轴/螺栓 |
| `WristBoomBase` | 1 | 腕毂r27、方形外筒、橙色前箍、**腕部近距双目相机**（双镜头+IR+LED+安装座），共30实体 |
| `TelescopeStage1` | 1 | 第一节中空方管（外层橙箍），8实体；相对外筒沿+X滑移60 mm |
| `TelescopeStage2` | 1 | 第二节中空方管（银色前箍），8实体；相对Stage1沿+X再滑移60 mm |
| `GripperCarriage` | 1 | 伸缩臂末端适配块、圆角掌梁、顶部Z向导轨、支座/端盖，7实体；用Lock固定在Stage2前端 |
| `GripperJaw_R` / `GripperJaw_L` | 各1 | 独立右/左夹爪指：指体、滑座、内侧橙色胶垫，各3实体；分别沿Z向中心滑移32 mm |
| `PayloadParcel` | 1 | 独立货物箱：纸箱体+胶带+标签，3实体，140×90×100 mm；用Lock随滑架，表示“已可靠夹持” |
| `PickupStand` | 1 | 固定环境件：低位取货台（顶板/立柱/底座/橙色边条），4实体，台面y=544.55 mm |

总装顶层组件25个：上面22类中4个`MecanumWheel`，其余各1个；共24个配合（22个几何配合 + `Carriage_On_Stage2_Fixed`和`Payload_Held_Kinematic`两个Lock）。装配整体用实体级配色：黑色/石墨铝件、橙色关节/箍/指垫、绿色状态灯、银色轴/导轨/紧固件、棕色货箱。

## 4. 抓取与摄像头

### 4.1 抓取方式与边界

- 夹爪指垫张开时内侧面z=±82 mm（开口164 mm）；每指向中心移动32 mm后，胶垫内侧面到达z=±50 mm，正好贴住100 mm宽货箱的两侧。Motion实测右指−32.0 mm、左指+32.0 mm，两胶垫到箱体间隙均0.0 mm；初始胶垫与货箱每侧有32 mm间隙，因此闭爪过程在几何上不会穿过货箱。
- 两指沿顶部导轨滑动，导轨/滑块把两指向外约束在掌梁前方；闭爪后箱体被左右胶垫夹住，同时底部坐在低位取货台上；随后三级升降和关节臂把整个夹爪总成托起，货箱随滑架离开台面。
- **关键限制**：为了让Motion在有限时间轴内展示“抓取→举高→伸缩→缩回”，货箱`PayloadParcel`从t=0起用Lock配合与`GripperCarriage`刚性连接，代表“已经可靠夹持”的运动学随动；不是由接触/摩擦/重力求解得到的。夹爪闭合本身是真实滑块运动并达到几何贴合，但没有接触力、摩擦、夹持力、软硬碰撞、柔性、线缆或驱动动力学；**没有松爪/放箱/货架放置，也没有完整取放闭环**。不能把本演示当作“已证明夹得住3 kg”或“已证明可安全制造”。

### 4.2 相机

| 相机 | 安装 | 运动 | 镜头/模型位置 | 用途与限制 |
|---|---|---|---|---|
| 车头固定相机 | 前挡板内侧、LiDAR上方 | 固定，不随臂/升降 | 机身x=282..320、y=221..347、z=±48 mm；镜头中心y≈331 mm（旧有结构） | 保留给低位停靠点/格口扫码的团队现有`IDENTIFY`接口；不随臂，看不到高处各层码 |
| **腕部近距双目相机（新增）** | `WristBoomBase`外筒上方，黑色圆角外壳+双镜头+中央IR+绿色状态灯 | 随J4/肩肘/三级升降运动；**不随两节伸缩段平移**（伸缩段在它前方滑动） | 镜头中心(226.943, 667.548, 0) mm（初态）→(387.2, 1923.0, 0) mm（高位）；安装座/外壳与镜头均属于`WristBoomBase`实体 | 目标：高位层口/货箱标签/夹取区域近距观察预留；FOV、俯仰、分辨率、工作距离和标定未设计/验证；本A包不实现`decode_qr`或识别成功证据 |

腕部相机镜头中心到货箱体的几何关系（缩回高位）：镜头(387.2,1923.0)，货箱体中心(498.0,1845.0)，水平前方110.8 mm、下方78.0 mm，直线距离约135.5 mm；要把光轴正对货箱中心需要约35°下俯，而当前模型光轴名义上是工具+X水平。因此**不能宣称货箱已经位于视场中心或可识别**；这是下一步C/D现场标定/调整相机支架俯仰后的工作。相机FOV与俯仰的改变属于后续设计，不在本次已验证成果内。

建议流程（A侧建议，需C/D同步实现，当前团队状态机没有对应枚举）：`DRIVE/PARK → 如需高位则RAISE/ARM升到目标层 → 腕部相机IDENTIFY（success且content==目标码）→ 允许伸缩+闭爪/抓取 → 后续交付`。识别失败按团队`qr_max_retries=3`累计重试，超限`SAFE_STOP`；腕部相机时序与团队当前“固定前视→DROP”流程不同，不能直接声称团队代码已支持。

## 5. Motion算例与证据

算例名：`01_伸缩夹爪抓取与高位搬运`；SolidWorks Motion算例类型为Assembly Motion（本机默认类型）。10个马达的真实特征（保存重开后读取）：

| 序号 | 马达 | 类型 | 时间/s | 运动 |
|---:|---|---|---|---|
| 1 | 右指_闭合32mm_贴紧货物 | AEMLinearMotor | 0.15–0.80 | 相对滑架沿−Z 32 mm |
| 2 | 左指_闭合32mm_贴紧货物 | AEMLinearMotor | 0.15–0.80 | 相对滑架沿+Z 32 mm |
| 3–5 | 一/二/三级升降_定时300mm | AEMLinearMotor | 0.85–3.00 | 各相对母级+300 mm |
| 6 | 肩关节_顶层展开_顺时针 | AEMRotationalMotor | 0.85–3.00 | −0.313064 rad（−17.937°） |
| 7 | 肘关节_顶层展开_逆时针屈曲 | AEMRotationalMotor | 0.85–3.00 | +1.749001 rad（+100.210°相对） |
| 8 | 腕关节_顶层展开_反向调平 | AEMRotationalMotor | 0.85–3.00 | −1.435937 rad（−82.273°相对） |
| 9–10 | 一级/二级伸缩_伸出60_保持_缩回 | AEMLinearMotor | 2.95–3.85伸出；3.85–4.10保持；4.10–4.80缩回 | 各+60 mm，位移样条；缩回0 |

- 线性`DistanceMotor`位移单位为米；旋转`DistanceMotor`位移实测为弧度（不是度）。  
- 伸缩两节使用`InterpolatedMotor(drive_type=0位移, interpolation_scheme=0)` + `LoadSplineData`的时间-位移曲线；CSV在`outputs/solidworks/motion_profiles/telescope_each_60mm_extend_hold_return.csv`。  
- 本机测试还表明：同一自由度上叠加方向相反的第二段马达会冲突而不动，所以伸出后缩回必须用单个带时间曲线的马达实现。  
- 由于SolidWorks在10 fps下保存51帧，所有指标通过`IComponent2.Transform2/GetBox`读取求解姿态，而不是看截图。`motion_report.json`记录了每个马达的读回值/曲线、初始与最终包围盒/变换、闭爪/伸缩/缩回/升降/角度检查和重新打开后的10个特征。

### 5.1 时间轴

| 时段/s | 动作 | 验证要点 |
|---|---|---|
| 0.00–0.15 | 初始张开、货箱在取货台 | 左右指开口164 mm；台面y=544.55 mm托住货箱；夹爪底部与台面约3 mm间隙 |
| 0.15–0.80 | 两指同时向中心闭合32 mm | 开口164→100 mm；两胶垫到货箱间隙0 mm；货箱仍在低位取货台上 |
| 0.85–3.00 | 三级升降各+300 mm；肩/肘/腕按上表定时转动 | 肩±0、肘±0误差；腕轮毂最终绝对角0°；货箱bbox中心到y=1845.5 mm |
| 2.95–3.85 | 两节伸缩各伸出60 mm | 相对腕座Stage1 +60 mm、Stage2 +120 mm；滑架/货箱随Stage2前伸120 mm；货箱中心到x=618.0 mm |
| 3.85–4.10 | 保持伸出 | 货箱仍随滑架夹持，未松爪 |
| 4.10–4.80 | 两节缩回0 | 相对腕座位移回到0；货箱随滑架回到高位缩回位置 |
| 4.80–5.00 | 高位保持 | 货箱中心(498.0,1845.5,0) mm；箱底y=1800 mm |

### 5.2 预览图（SolidWorks 2022实拍）

![AGV-A03伸缩夹爪抓取式结构总览：低位取货台与高位伸缩](<../outputs/A_structure_overview.png>)

![AGV-A03抓取细节：两节伸缩腕、独立左右指和腕部近距相机](<../outputs/A_arm_detail.png>)

![AGV-A03 5秒Motion动作序列：闭爪、举升展开、伸缩伸出和缩回](<../outputs/A_motion_sequence.png>)

![AGV-A03双相机分工与接口边界](<../outputs/A_vision_qr_workflow.png>)

![AGV-A03闭爪近景：两指胶垫夹住货箱，腕部相机随根座](<../outputs/solidworks/previews/agv_grasp_closeup_closed.png>)

![AGV-A03两节伸缩全伸近景](<../outputs/solidworks/previews/agv_grasp_closeup_extended.png>)

- [总览：低位取货台 / 高位伸缩](<../outputs/A_structure_overview.png>)
- [抓取细节：两节伸缩、独立夹爪、腕部相机](<../outputs/A_arm_detail.png>)
- [5秒Motion动作序列](<../outputs/A_motion_sequence.png>)
- [双相机分工与接口边界](<../outputs/A_vision_qr_workflow.png>)
- [闭爪近景](<../outputs/solidworks/previews/agv_grasp_closeup_closed.png>) · [伸缩全伸近景](<../outputs/solidworks/previews/agv_grasp_closeup_extended.png>)
- [总装初始姿态](<../outputs/solidworks/previews/agv_stowed.png>) · [闭爪低位](<../outputs/solidworks/previews/agv_grasp_closed.png>) · [高位全伸](<../outputs/solidworks/previews/agv_deployed.png>) · [高位缩回](<../outputs/solidworks/previews/agv_carried_retracted.png>)
- [Motion GIF](<../outputs/solidworks/AGV_Motion_Demo.gif>)（51帧@10 fps）
- [SolidWorks总装](<../outputs/solidworks/AGV_Cainiao_Station.SLDASM>) · [STEP](<../outputs/solidworks/AGV_Cainiao_Station.step>) · [Motion报告](<../outputs/solidworks/motion_report.json>)

## 6. 尺寸、质量与工程初算（不要误读为验证）

- 折叠机器人本体（不含货物/取货台）：**643.7×418×836 mm**；折叠状态最远角半径约0.385 m，小于0.40 m行驶圆，因此地图R=2格仍可用（但属扩展型A包基线，需全组统一）。
- 高位缩回机器人本体X向最大484 mm、全伸最大604 mm，整体高度最高1937 mm（含腕部相机上缘）；高位含货箱全伸时X向最大688 mm。这已经超出折叠行驶包络，只能作为停靠目标位定点作业包络，不能带臂行驶。
- 质量预算沿用旧版：整备33.3 kg、额定载荷3 kg、满载36.3 kg；**升级后未重新称重、未做材料密度积分**。腕/伸缩/夹爪质心取近似位置。
- 关节静载初算（臂水平、腕部伸缩全伸0.324 m、载荷3 kg，静载×1.5安全系数）：肩**47.65 N·m→71.47 N·m**，肘**26.61→39.91 N·m**，腕**11.77→17.66 N·m**；均未选型/未做动载、刚度、保持制动、冲击和疲劳校核。
- 夹爪：μ=0.5、SF=1.5时每指至少约44.1 N法向力（假设），两指独立驱动与腕部伸缩驱动均未选型；3 kg额定载荷、夹持力、防滑、跌落均未验证。
- 升降：三级各300 mm、本算例2.15 s完成（每级平均139.5 mm/s）；等效运动质量12.0 kg、理想机械功率约16.4 W、按η=0.55估算输入约29.9 W；直线副传动形式（电动推杆/丝杠等）、保持制动、背隙、温升和自锁均未选型验证。
- 相机的FOV/俯仰/分辨率/安装标定与识别算法未验证；手势/二维码识别成功率、错码/重试、SAFE_STOP属于C/D代码范围。

## 7. 复现

在`A_Cainiao_AGV`目录下（SolidWorks 2022已激活、先关闭同名文档）：

```powershell
python scripts/build_solidworks_model.py          # 生成22类零件 + 25顶层组件 + 24配合
python scripts/build_motion_and_media.py         # 10个马达、5 s、51帧、GIF、验证报告
python scripts/calc_mechanical.py                # 质量/驱动/关节/升降/夹持初算
python scripts/build_grasp_figures.py            # 四张新版报告图卡
python scripts/render_a03_closeups.py            # 重开总装取0.82/3.97 s姿态导出近景（不保存模型）
python scripts/build_docx_report.py              # 当前说明DOCX（PDF用Office转换）
python -m unittest discover -s tests -v          # 19项地图/场景单元测试
```

说明：

- `build_solidworks_model.py`在添加零件时采用分段装文档方式：先建立旧升降/肩肘配合并关闭不再需要的旧零件文档，再添加腕部伸缩/夹爪/货物并建立新配合；这样避免25个组件时同时打开过多零件文档造成选面失效。`--assembly-only`可只重建总装；`--only-part`支持指定零件局部重建（如`TelescopeStage1`、`GripperCarriage`、`GripperJaw_R`、`WristBoomBase`等）。
- `build_motion_and_media.py`会拒绝在已有马达的算例上重复添加；重跑前需重跑`build_solidworks_model.py`或恢复干净总装。  
- 预览近景`agv_grasp_closeup_*.png`是由保存后的总装重新打开、激活已有5 s算例并在0.82 s/3.97 s取姿态、对腕部总成执行`ViewZoomToSelection`后保存的实拍；不是额外几何或后期合成。

## 8. 诚实结论

当前A03已经具备**能看出、能驱动验证的伸缩抓取形态**：两节腕部伸缩臂在Motion中真实各走60 mm并缩回；左右夹爪各32 mm真实闭合到货箱两侧；三级升降和肩/肘/腕把闭爪状态下的货箱从低位台面带到1.80 m货架面对应的位置；腕部近距相机已作为实体随腕运动并有位置实测。

但它是**运动学概念验证**：

- 不是接触动力学抓取，货箱不是由摩擦力夹起来后求解的；从t=0起由Lock随滑架运动，代表已夹持；  
- 没有松爪、放箱、货架承托、脱手或完整取放闭环；  
- 没有J1回转、四轮滚动、真实夹持力/摩擦、3 kg载荷动力学、柔性/间隙/碰撞、伺服/电机动力学；  
- 相机只有安装结构与位置，FOV/俯仰/分辨率/标定/识别算法未验证；  
- 质量预算、关节/升降/夹爪/伸缩驱动、保持制动、结构强度/刚度/寿命都需下一步工程设计和样机试验；不能据此宣称可直接制造或实机安全。
