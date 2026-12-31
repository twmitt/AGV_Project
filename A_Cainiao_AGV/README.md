# 项目B｜成员A（结构与机构）—— AGV-A04-L 货架分层存取改造（Rev.2）

> **范围**：只完成 A｜结构与机构：场景与 50×40 栅格地图、安全膨胀、AGV-A04-L 结构/机构建模（固定门架 + 升降托台 + 两级伸缩货叉）、分层存取几何与 Motion 验证。
> **不包含**：B 的传感/扰动/执行器、C 的跟踪控制/状态机/交接时序、D 的 A*/视觉/对接格枚举与订单。
> **交付边界**：结构/接口方案与 SolidWorks 运动学证据，不是加工定型包；不安排实物加工，不引入 ROS/Gazebo/实体车。
> **本轮清理**：旧 AGV-A03 / A03-R / A03-R2 关节臂方案文档、旧 300 mm 单级模型输出、旧地图产物与旧测试日志已移除，只保留 AGV-A04-L Rev.2、六组六层货架地图与取放流程相关内容。

## 当前主线口径

| 项目 | 取值 |
|---|---|
| 地图 | 50×40 格、0.20 m/格（10.0×8.0 m），原点不改；`config/a03_map_raw.json` 与 `parameters.json` 同步 |
| 行驶膨胀 | 各向同性圆 R=2 格 = 0.40 m；收拢外廓 670×418 mm，半对角 394.85 mm < 400 mm |
| 货架 | 六组六层（2 排×3 列，L1–L6 = 300/600/900/1200/1500/1800 mm），每组 3 格/600 mm 占位（A 排图像 y=9..11，B 排 y=19..21），总占位 204 格 |
| 原始障碍 | 483 格（墙体 168 + 设施 315）；R=2 后不可通行 1192 格，安全可走 808 格（40.4%） |
| 起点→终点 | 图像 (14,35)→(14,16)（B1 货架前对接位，主线演示与 30 单的 B1 目标格），世界 (14,4)→(14,23)；BFS 最短 27 步 = 5.4 m |
| 敏感性 | R=1/2 格连通（0.20/0.40 m）；R=3 格（0.60 m）时 B1 前对接位（面距 0.50 m）被膨胀带覆盖而失效，R=4 格（0.80 m）亦失效 |
| AGV-A04-L | 无关节臂；Lift_Y −210..+1340 mm（含叉唇让位位，L1 落箱 −190 / 让位 −204）；两级伸缩叉 Fork_X 0..670 mm（一级 +390、二级 +280，同时动作 3.0 s，峰值 335 mm/s） |
| 层板/叉槽 | 层板深 500、宽 340、厚 20 mm；贯通槽全长 500、槽中心 z=±80、槽宽 34 mm |
| 料箱 | 独立 Tote 276×184×210 mm，底 y=490，局部 x=−68..208 mm；全伸 x=602..878，叉尖 x=890 mm |
| 停靠容差 | 面距 ±80 mm、航向 ≤3°；后溜 80 料箱后壁仍进层口 22 mm，前冲 80 叉尖/横梁余 30 mm、载货相机余 13 mm |
| 方向 | `center_out`：A1–A3 前立面朝南（D 接近 theta=+π/2），B1–B3 前立面朝北（−π/2），两排面向中央 1.40 m 主通道；只认前立面，背面/端面不作对接面 |

## 先看这些（Rev.2 证据入口）

- [AGV-A04-L 货架分层存取改造说明（Rev.2）](docs/AGV-A04L_货架分层存取改造说明.md) · [同内容 DOCX](docs/AGV-A04L_货架分层存取改造说明.docx)
- [AGV-A04 高料箱升降与前伸定位移动机器人说明](docs/AGV-A04_高料箱存取车说明.md)
- [交付状态说明](outputs/solidworks_tote_v2/README_交付状态.md)
- 方案图：[总览](outputs/solidworks_tote_v2/A04L_overview.png) · [±80 mm 容差包络](outputs/solidworks_tote_v2/A04L_tolerance_envelope.png) · [L3 动作序列](outputs/solidworks_tote_v2/A04L_motion_sequence.png) · [SolidWorks 实机证据](outputs/solidworks_tote_v2/A04L_SW_evidence.png)
- 模型：[Rev.2 总装 SLDASM](outputs/solidworks_tote_v2/AGV_Cainiao_Tote_A04L.SLDASM) · [STEP](outputs/solidworks_tote_v2/AGV_Cainiao_Tote_A04L.step) · [L3 Motion GIF](outputs/solidworks_tote_v2/AGV_Tote_A04L_Motion_L3.gif)
- 数据：[交接 JSON](outputs/solidworks_tote_v2/a04_handoff.json) · [几何校核](outputs/solidworks_tote_v2/a04_geometry_checks.json) · [Motion 报告](outputs/solidworks_tote_v2/motion_report.json) · [层位表 CSV](outputs/solidworks_tote_v2/a04_layer_table.csv) · [时序 CSV](outputs/solidworks_tote_v2/a04_motion_schedule.csv)
- 地图：[原始地图](outputs/map_raw.png) · [安全膨胀图（R=2）](outputs/map_inflated.png) · [连通性校验](outputs/map_connectivity_check.png) · [六层货架平面布置](outputs/six_layer_shelves.png) · [半径敏感性](outputs/sensitivity_R.png)

## 实机求解结果（SolidWorks 2022 SP05，L3，H=900 mm）

Rev.2 总装 13 类零件、16 个顶层组件、9 个配合；L3 顺序放箱 Motion 14.0 s、10 fps、141 帧，保存重开后读到 5 个 `AEMLinearMotor`。

| 时刻 | 托台 Y | 一级叉 X | 二级叉绝对 X | Tote X / Y |
|---|---:|---:|---:|---:|
| 0.0 s | 0 | 0 | 0 | 0 / 0 |
| 3.2 s 升到扫码位 | +430 | 0 | 0 | 0 / +430 |
| 7.0 s 伸叉到位 | +430 | +390 | +670 | +670 / +430 |
| 7.6 s 降20（首轮实机；设计 +396） | +410 | +390 | +670 | +670 / +410 |
| 10.6 s 空叉收回 | +410 | 0 | 0 | +670 / +410 |
| 14.0 s 复位 | 0 | 0 | 0 | +670 / +410 |

仅 L3 层位在 SolidWorks 实际求解；L1/L2/L4–L6 行程由 `a04_layer_table.csv` 参数表给出，未逐层重解。**上表为首轮实机结果（LOWER 仅降 20 mm 落箱，未含叉唇让位 14 mm 段）**；让位修正后设计曲线（`a04_motion_schedule.csv`）为 7.0–7.6 s 托台 430→396（降 34 = 20 落箱 + 14 让位）、7.6–10.6 s 保持 396，需在 SolidWorks 机器上重跑 `build_tote_motion.py` 重解留档。Motion 为运动学时间重放，Tote 的 X/Y 为独立位移曲线，不是接触/重力/力控求解；无 QR 算法、防坠制动或 FEA。

## 目录

```text
A_Cainiao_AGV/
├── README.md
├── requirements.txt
├── parameters.json                  ← 官方地图/货架/起点终点参数源（已同步 3 格占位）
├── parameters_tote.json             ← AGV-A04-L Rev.2 结构与接口参数
├── parameters_A03R2_cameras.json    ← 相机标称内参（B 的 D6 位姿引导数据集仍引用，保留）
├── modules/
│   ├── map_model.py                 ← 纯标准库；map_inflate(map, R) 等冻结接口
│   ├── draw_map.py                  ← 地图 / 敏感性图
│   └── draw_layers.py               ← 六层货架平面布置
├── scripts/
│   ├── run_map.py                   ← 地图 / 膨胀 / 连通性 / 敏感性 / 机器可读掩码
│   ├── a04_layer_design.py          ← A04-L 唯一设计参数源与几何校核
│   ├── validate_a04_layer_access.py ← 几何门限、层位行程、时序与初步结构校核
│   ├── build_tote_agv.py            ← SolidWorks COM 生成 Rev.2 总装
│   ├── build_tote_motion.py         ← L3 顺序放箱 Motion 求解
│   ├── build_tote_figures.py        ← A04-L 方案图（离线可复现）
│   ├── build_a04_rev2_docx.py       ← 生成 Rev.2 Word 说明
│   ├── build_solidworks_model.py    ← 仅作 A04 构建脚本的 SW COM 公共函数库保留（A03 入口已停用）
│   └── build_report_figures.py      ← 仅作绘图公共函数库保留（旧入口已停用）
├── assets/a04_reused_modules/       ← 4 个 A04 复用概念件种子（PowerPack/ComputeBoard/LiDAR/Accent）
├── tests/
│   ├── test_map.py                  ← 地图/膨胀/连通性单元测试
│   └── test_a04_layer_design.py     ← A04-L 层位、±80、槽/料箱几何单元测试
├── docs/                            ← 仅保留 AGV-A04 / AGV-A04L Rev.2 说明
└── outputs/
    ├── map_raw.* / map_inflated.* / map_display.json / sensitivity.* / six_layer_shelves.png 等
    └── solidworks_tote_v2/          ← Rev.2 总装、STEP、GIF、Motion 帧与证据 JSON/CSV
```

## 复现

```powershell
# 在 A_Cainiao_AGV 目录内
python scripts/run_map.py                 # 刷新地图/膨胀/连通性/敏感性产物
python -m unittest discover -s tests -v   # 地图 + A04-L 几何测试
python scripts/a04_layer_design.py        # A04-L 参数表
python scripts/validate_a04_layer_access.py  # 几何/行程/时序校核（写 solidworks_tote_v2）
python scripts/build_tote_figures.py      # 离线方案图
python scripts/build_a04_rev2_docx.py     # Rev.2 Word 说明

# 以下需本机 SolidWorks 2022 已激活 + pywin32，且先关闭同名输出文档
python scripts/build_tote_agv.py          # Rev.2 总装（13 类零件 / 16 组件 / 9 配合）
python scripts/build_tote_motion.py       # L3 顺序放箱 Motion（14.0 s / 141 帧）
```

## 诚实边界

1. 结构/机构为概念几何与运动学验证，不是可投产加工图；无强度、刚度、疲劳、轴承/减速器选型校核，无实体样机。
2. 几何与 Motion 边界要分开：零件与配合为 SolidWorks 2022 真实建模；Motion 验证托台升降、两级叉伸缩与 Tote 随动顺序运动学，但 Tote 由位移曲线重放，不是接触/摩擦/夹持力/重力求解；无 QR 识别算法、防坠抱闸或 LiDAR 实物验证。
3. 仅 L3 在 SolidWorks 实机求解，其他层位为参数表结果；Motion 为运动学重放。
4. 颜色/灯/急停/计算板为结构与人机界面概念，未做真实材料密度、PCB/电气、线束、公差或 DFM。
5. 地图只对收拢行驶包络按 R=2 格膨胀；伸叉作业包络由 C 侧七相位状态机与 D 侧到位门控在仿真中约束，不能等同于实机安全认证。
6. 4 个复用件（PowerPack、ComputeBoard、LiDAR、Accent）与 `parameters_A03R2_cameras.json` 为历史保留资产，只服务于 A04 重建与 B 的位姿引导数据集，不再代表旧 A03 方案。
