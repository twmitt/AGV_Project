# AGV-A03-H 高架长爪抓取式移动机器人（基于A03，参考用户蓝图）

> 项目B｜成员A · 结构与机构  
> 来源：在现有A03（伸缩夹爪抓取式）基础上，按用户提供的蓝图 `D:\作业\111`（真实格式JPEG，1200×1181）做的高架长爪变体。参考图的整体语言是“四轮移动底盘 + 高位关节臂 + 末端相机 + 长夹爪”；图中的尺寸标注是蓝图式装饰、字迹模糊，未作为精确毫米值照抄。  
> 用户明确要求：**高度要合货架，超过 1.8 m；爪子加长，方便拿大货；摄像头不能少。** 本变体以这三点为硬约束。

## 1. 结果摘要

| 项目 | 当前实测/设计值 |
|---|---|
| 机器人本体最高点 | **y=2015 mm（>1800 mm，高215 mm）**，实测包围盒x=-320..560、y=0..2015、z=±209 mm（不含大货箱与货架） |
| 高位货架台面 | **y=1830 mm**（高于1.8 m基准30 mm）；前缘装饰条最高1834 mm，不承托货箱 |
| 大货箱 | **240×180×160 mm**（长×宽×高，Z向为夹持宽度；顶面胶带/标签使bbox高度+1 mm） |
| 货箱位置 | 底面y=1830 mm坐在货架台面上；初始/终点bbox中心(514.0,1910.5,0) mm；伸缩全伸峰值(634.0,1910.5,0) mm |
| 长指长度 | 每指从滑架前面伸出 **166 mm**（x+134..300）；胶垫120 mm长×124 mm高 |
| 夹爪开口 | **300→180 mm**；右指−60 mm、左指+60 mm；闭爪后两胶垫到180 mm宽货箱两侧间隙均0.0 mm |
| 腕部伸缩 | 两节方形铝管各60 mm，合计 **120 mm**；伸出后保持再缩回0 |
| 腕轴/腕部相机 | 腕轴世界坐标(260,1910,0) mm；腕部相机镜头世界坐标(353.2,1988.0,0) mm，位置复核误差0.0 mm |
| Motion | 1个算例、3.6 s、37帧@10 fps、4个真实`AEMLinearMotor`、1次求解；保存重开读到4个马达 |
| 零件/组件/配合 | **22类参数化零件、25个顶层组件、10个配合**（含2个Lock） |
| 基础几何来源 | A03的四轮麦克纳姆底盘、PowerPack、ComputeBoard、LiDAR、VisionCamera、Accent、LiftColumn/LiftStage1-3、WristBoomBase、TelescopeStage1/2等 |

![A03-H高架长爪总览](<../outputs/A03H_overview.png>)

![A03-H长指与大货细节](<../outputs/A03H_longjaw_detail.png>)

![A03-H 3.6秒Motion序列](<../outputs/A03H_motion_sequence.png>)

## 2. 相对A03改了什么

1. **整机改为高架固定工作姿态**：  
   - 三级升降零件预置在+300/+600/+900 mm（总升程900 mm的完全展开位置），在本变体总装中作为固定件；  
   - 关节臂在零件中按高架角 **肩80.7999°、前臂49.0284°、腕0°**（相对+X，绝对姿态角）建模，总装整体再上移900 mm；  
   - 肩轴y=1410 mm、肘约y=1706 mm、腕轴(260,1910) mm，工具水平+X；  
   - 这样整机最高点达到2015 mm，满足“超过1.8 m”；高位货架台面1830 mm，大货箱底1830 mm。
2. **夹爪加长、加大**：  
   - 新做`LongGripperCarriage`：掌梁380×144 mm，顶部Z向导轨加长到392 mm并抬高到by+96（by为腕轴局部y=1010），支座/端盖也加高加宽；  
   - 新做`LongJaw_R/L`：指体166 mm长（A03原指体约56 mm）、单指行程60 mm（A03为32 mm）、胶垫120×124 mm；  
   - 开口由A03的164→100 mm扩大到 **300→180 mm**，对应大货箱宽180 mm；张开时每侧留60 mm间隙，闭合后胶垫贴到z=±90 mm。
3. **大货与高货架**：新做`BigParcel`（240×180×160 mm）和`HighShelf`（台面1830 mm，含顶板/立柱/底座/前缘橙色条）；大货箱从t=0起用Lock固定在新滑架上（运动学“已可靠夹持”），随滑架伸缩。
4. **摄像头一个不少**：  
   - 车头固定RGB-D相机（机身x=282..320、y=221..347、z=±48 mm，镜头中心y≈331 mm）和LiDAR全部保留；  
   - `WristBoomBase`上的腕部近距相机（2镜头+中央IR+绿色状态LED）保留，随腕固定在高架位置；  
   - 本变体没有删除任何A03已有的相机/雷达实体。
5. **未删除A03**：原`outputs/solidworks/`中的A03水平夹爪版保持不变；本变体在独立目录`outputs/solidworks_highreach/`，避免破坏已验证的A03模型和参数。

## 3. 机构/装配说明

- **固定件（不参与Motion）**：MobilityFrame、PowerPack、ComputeBoard、LiDAR、VisionCamera、LiftColumn、Accent、4×MecanumWheel、LiftStage1/2/3（+300/+600/+900 mm）、ArmTurret、UpperArm、Forearm、WristBoomBase（后四者+900 mm）、HighShelf。它们由位置/固定约束固定在总装中。
- **运动件（Motion）**：`TelescopeStage1`（相对WristBoomBase +X 60 mm）、`TelescopeStage2`（相对Stage1 +X 60 mm）；`LongGripperCarriage`用Lock固定在Stage2前端（因此随伸缩前伸/缩回）；`LongJaw_R/L`在滑架顶部圆导轨上沿Z滑动。
- **伸缩导向**：与A03相同，用两块互相垂直的平面重合配合约束，只留下沿+X平动；`LongGripperCarriage`与`LongJaw`的导轨配合为“滑块r9与圆导轨r4同心 + 掌梁前面平行防转”，只留下Z滑动。
- **两个Lock**：`Carriage_On_Stage2_Fixed`（滑架固定在第二级伸缩臂前端，结构连接）；`BigParcel_Held_Kinematic`（大货箱固定在滑架，运动学表示已夹持）。后者不是接触/摩擦结果。
- 10个配合 = 4个伸缩导向 + 4个长指导向/防转 + 2个Lock。

## 4. Motion证据（SolidWorks 2022 SP05，30.5.0）

- 算例：`01_高架长爪夹持与大货伸缩`，3.6 s，10 fps，37帧，4个`AEMLinearMotor`；保存重开后读到4个且名称/类型一致：  
  `长指_右_闭合60mm_贴紧大货`、`长指_左_闭合60mm_贴紧大货`、`一级伸缩_伸出60_保持_缩回`、`二级伸缩_伸出60_保持_缩回`。

| 时段/s | 动作 | 实测 |
|---|---|---|
| 0.00–0.25 | 高位张开；大货在1830 mm货架面上 | 开口300 mm；货箱底面1830 mm；货架台面1830 mm；长指底部1838 mm（与台面约8 mm间隙） |
| 0.25–1.05 | 左右长指各向中心闭合60 mm | 右指−60.0 mm、左指+60.0 mm；闭合开口180 mm；两胶垫到180 mm宽货箱两侧间隙均0.0 mm |
| 1.20–2.00 | 两节腕部伸缩各伸出60 mm | 相对腕座Stage1+60 mm、Stage2+120 mm；滑架/货箱随动+120 mm；箱中心(514.0,1910.5,0)→(634.0,1910.5,0) mm |
| 2.00–2.20 | 保持伸出 | 货箱仍随滑架 |
| 2.20–3.00 | 两节缩回0 | 滑架/货箱回到x=514.0 mm；两级位移回0 |
| 3.00–3.60 | 高位保持夹持 | 货箱底面仍1830 mm；机器人本体最高2015 mm |

- 求解方法：`DistanceMotor`（线性位移单位m）与位移-时间样条（`InterpolatedMotor(drive_type=0)`+`LoadSplineData`）；伸缩每节60 mm曲线CSV位于`outputs/solidworks_highreach/motion_profiles/`。
- 夹爪/伸缩检查、报告文件：`outputs/solidworks_highreach/motion_report.json`；37帧和GIF在`motion_frames/`、`AGV_HighReach_Motion_Demo.gif`。
- 近景实拍：`previews/a03h_closeup_closed.png`（闭爪）、`a03h_closeup_extended.png`（伸缩全伸）。其余实拍：`a03h_initial_open.png`、`a03h_closed.png`、`a03h_extended.png`、`a03h_retracted.png`。

## 5. 相机与“1.8 m高度”口径

- **机器人最高点**：2015 mm（长指滑座上缘，实测包围盒max_y）；腕部相机外壳上缘约2002 mm；均大于1800 mm。  
- **货架**：HighShelf承托顶板顶面 y=1830 mm；高于1.8 m基准30 mm，货箱底面y=1830 mm落在该面上。前缘橙色装饰条最高1834 mm（位于x660..690，不承托货箱）。  
- **车头相机/LiDAR**：仍是A03的前挡板内侧相机与LiDAR；不随臂/升降运动。  
- **腕部相机**：随WristBoomBase固定在高架腕部，镜头世界坐标(353.2,1988.0,0) mm；名义光轴仍是工具+X水平。它在大货箱上方（箱顶1990/含标签1991 mm，镜头y=1988，位于箱顶附近前上方），但FOV、俯仰、分辨率、工作距离没有标定/验证；**不能宣称已能识别大货上的标签**。  
- 参考图中的尺寸标注不清晰且非规范，真正的“高度>1.8 m”是按用户明确要求落实为机器人最高2015 mm、货架台面1830 mm，而不是从模糊标注猜数。

## 6. 能力边界（必须同时读）

1. **高架固定姿态**：本变体的三级升降和关节臂是固定件，Motion只驱动长指与腕部伸缩；不体验证A03的升降/关节臂运动，也不验证折叠运输、行驶、转弯或四轮滑移。  
2. **高架姿态不是行驶/折叠包络**：高架机器人本体x=-320..560 mm、z=±209 mm、最高2015 mm；A03的0.40 m行驶圆/R=2格不适用于高架姿态，不能带这种姿态行驶；本变体没有重新做地图/路径验证。  
3. **运动学夹持，不是物理抓取**：大货箱从t=0起以Lock配合固定在LongGripperCarriage上，代表“已经可靠夹持”；长指闭合是真实滑块运动并到达货箱两侧，但没有接触力、摩擦、夹持力、重力、柔性、碰撞或驱动动力学；没有松爪/放箱/货架放置的完整取放闭环。  
4. **大货载荷未校核**：大货箱尺寸放大到240×180×160 mm，但长指截面、导轨、伸缩臂、腕/臂关节的承载和保持制动没有重新选型/FEA/称重；不能把A03的“3 kg额定目标”直接说成A03-H已验证能夹3 kg大货。  
5. **相机只有安装结构与位置**：FOV、俯仰、分辨率、标定、识别算法和时序仍是后续C/D工作；腕部相机名义水平，不能保证大货标签/层口码在视场中心。  
6. 本变体没有做新的质量预算、关节扭矩、升降功率、侧翻/制动或疲劳/寿命校核；高架重心更高，整机稳定性风险比A03更大，需重新做工程计算和样机试验。

## 7. 复现命令与文件

在`A_Cainiao_AGV`目录下（SolidWorks 2022、pywin32、Pillow）：

```powershell
python scripts/build_highreach_agv.py            # 22类零件 + 25组件 + 10配合 + STEP（首次约10分钟）
python scripts/build_highreach_motion.py         # 4马达、3.6 s、37帧、GIF、校验报告
python scripts/render_highreach_closeups.py      # 重开总装取1.10/2.10 s姿态导出近景（不保存模型）
python scripts/build_highreach_figures.py        # A03H总览/长指细节/Motion序列图
```

- 总装：`outputs/solidworks_highreach/AGV_Cainiao_HighReach.SLDASM`  
- STEP：`outputs/solidworks_highreach/AGV_Cainiao_HighReach.step`  
- GIF：`outputs/solidworks_highreach/AGV_HighReach_Motion_Demo.gif`  
- Motion报告：`outputs/solidworks_highreach/motion_report.json`  
- 图：`outputs/A03H_overview.png`、`A03H_longjaw_detail.png`、`A03H_motion_sequence.png`  
- 参数参考：A03-H关键数值写入其`parts_inventory.json`/`assembly_inventory.json`/`motion_report.json`；当前通用`parameters.json`仍以A03主变体为准，A03-H作为独立参考图变体（不直接并入团队主工程）。  
- 如要在SolidWorks里手动打开：先启动SolidWorks 2022 → 文件→打开→`AGV_Cainiao_HighReach.SLDASM`，并保留同级`parts/`目录。
