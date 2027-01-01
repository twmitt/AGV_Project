# 视觉引导 AGV 包裹投递机器人

纯 Python + OpenCV 二维栅格仿真。任务书 L1 为必做，L2/L3 为选做。当前主线为 **AGV-A04-L 货架分层存取**：六组六层货架（2 排×3 列，每组 3 格/600 mm 占位）、50×40 格、0.20 m/格、膨胀 R=2 格=0.40 m；地图与参数源为 `parameters.json` 与 `config/a03_map_raw.json`（A 官方 50×40 原始图，经 `d_a03_planning.load_world_map()` 统一翻转）。旧 AGV-A03/A03-R/A03-R2 小车、历史 D4 菜鸟驿站 20×20 场景（`station_*`、`legacy_main.py` 等）已从仓库移除。

## 任务书分级与本项目对应

| 任务书层级 | 本项目落实 | 主线入口 / 证据 |
|---|---|---|
| L1 必做（2D 栅格地图、障碍膨胀、A*、差速/位姿跟踪、二维码解码、端到端状态机） | 按任务书 2.1 条“可自定义扩展”取 50×40 格、0.20 m/格、R=2 格；A04-L 六组六层货架存取主线 + 七相位状态机 | `python main.py`、`python -m unittest discover -s tests`（见下文验收对照） |
| L2 选做（动态行人障碍 + 局部重规划/安全停等） | 行人横穿 + 局部 A* 重规划 + 安全停等 + 虚拟 LiDAR 近距门控 | `python -m modules.controller_a04_mission`、`tests/test_dynamic_avoidance.py` |
| L3 挑战（投递口相对位姿估计） | 车头下视定位码 `LMK-` + `cv2.solvePnP` 位姿估计（未用 AprilTag，标称内参） | `modules/d_pose_guidance.py`、`python tools/validate_d_pose_guidance.py` |

随附文档：`docs/A04货架分层存取_分工改动清单.md`（A/B/C/D 分工改动与冻结红线，同内容有 `_更新版.docx`）、`A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md`（A 结构依据）、`docs/B_AGV-A04_传感与驱动标定说明.md`、`docs/D6_三类二维码编码规范.md`、`docs/D6_位姿引导_B传感参数与位姿误差评估.md`、`docs/D7_车身膨胀半径敏感性分析.md`。

> 与任务书基线的差异说明：任务书 2.1 以“20×20、0.10 m/格、R=1、两轮差速”为起始模板；本项目按 A 的 AGV-A04-L 实际结构扩展为 50×40 格、0.20 m/格、R=2（任务书允许自定义扩展），底盘为四轮麦克纳姆轮全向（`modules/controller_a03.py` 轮速分配），`track_step` 冻结的差速模型保留并用于 `modules/simulation.py` 参考闭环。冻结接口签名、坐标系与日志格式不变，参数依据均登记在 `parameters.json` 与 `A_Cainiao_AGV/parameters_tote.json`。

## 快速开始

使用 Python 3.10+，在项目根目录运行

```powershell
python -m pip install -r requirements.txt
python main.py
python -m unittest discover -s tests -v
python evaluate_vision.py --frames 120 --seed 42
```

`python main.py` 运行 **A04-L 统一教学演示**（默认 `--channel a04`，七相位主控 + 分层对接门控），自动在 `outputs/unified_delivery/` 写出彩色路线图、轨迹图、逐点障碍掩码、汇总指标与 `report.md`。旧 `arm` 通道仅用于回归，可显式传 `--channel arm`。A04-L 取箱/放箱专项入口：

```powershell
python -m modules.controller_a04                      # C 控制模块自检（670 行程、门控、放/取七相位）
python -m modules.controller_a04_mission          # A04 端到端：收拢行驶 + 分层放箱 + 动态避障
python tools/run_a04_layer_delivery.py --orders config/d_orders_30.json --mode both   # 30 单取/放往返
```

D 侧专项回归入口：

```powershell
python tools/validate_d_multi_order.py
python tools/validate_d_visual_error.py
python tools/validate_d_radius_sensitivity.py
python tools/validate_integration.py
```

需指定订单配置与二维码图像时使用 `python main.py --config <json> --cargo-image <png> --arrival-image <png>`；`python main.py --demo` 等价默认 A04 教学演示。

## 主线任务：起点、终点与取放流程

主线 = `python main.py`（默认 `--channel a04`；`--demo` 即无参数默认行为），由 `modules/d_delivery_task.py:run_delivery_task(channel="a04")` 调 `run_mission(a04_enabled=True, a04_controller=A04TaskController(...))`，示例订单为 `config/d_delivery_example.json` 的 `AGV-BIN-001`：

- **起点**：西南装车起点，A03 图像格 `(14,35)` = 世界格 `(14,4)`（`d_a03_planning.START_A03_IMAGE` / `START`）。
- **终点**：B1 货架前对接位，图像格 `(14,16)` = 世界格 `(14,23)`（`GOAL_A03_IMAGE` / `GOAL`）；对接航向 `−π/2`（朝南正对 B 排货架前立面），面距 0.50 m（±80 mm）、航向容差 ±3°、横向余差 ≤3 mm。
- **路径**：50×40 格、0.20 m/格、膨胀 R=2 格（0.40 m）下 A* 与 BFS 均为 **27 步 / 5.40 m**，零碰撞；R≥3 格（0.60 m）时 B1 对接位本身落入 B 排货架膨胀带不可达（见 D7）。
- **放箱七相位**（`A04_PHASES`）：`RAISE`（升至扫码位 lift=H−470）→ `IDENTIFY`（朝内货物相机校验货物码 `AGV-BIN-*`，cargo）→ `ALIGN`（麦轮横移精对准叉槽 ≤±3 mm）→ `FORK`（伸叉前下层相机校验层口牌 `RACK-<排><组>-L<层>`，shelf；两级前伸 670=390+280）→ `LOWER`（降 20 mm 落箱，托台到 H−490，料箱底落在层板 H）→ `RETRACT`（**先再降 14 mm 至叉唇让位位 H−504**，使叉唇顶 H−2 低于层板顶 2 mm，再空叉收回 670）→ `RESET`（回行驶位）→ `DONE`。
- **取箱七相位**（`A04_RETRIEVE_PHASES`）：`RAISE`（同停扫码位 H−470，含内容+位置校验）→ `IDENTIFY` → `ALIGN` → `FORK`（先降 34 mm 至**叉唇让位位 H−504**，空叉前伸 670，叉齿顶 H−14、叉唇顶 H−2 从箱底下方通过）→ `PICKUP`（升 34 mm：14 mm 让位间隙 + 20 mm 托起料箱至 H−470）→ `RETRACT`（带箱收回）→ `RESET` → `DONE`。
- **叉唇让位规则**：叉唇高出叉齿顶 12 mm（叉唇顶初始 502，料箱底 490）。落箱位 `lift_release = H−490` 时叉唇顶 = H+12，仍高出层板顶、会钩住层板上的料箱；凡料箱在层板上且货叉要水平动（放箱空叉收回 / 取箱空叉伸入）必须先到让位位 `lift_clear = H−504`（再降 12+2=14 mm，叉唇顶 H−2）。`Lift_Y` 行程相应为 **−210..+1340 mm**（L1 落箱 −190、让位 −204，余量 6 mm）。
- **行人/LiDAR 归属**：主线 `run_delivery_task` 不启行人、不接 C 的 LiDAR 近距门控；行人与 LiDAR 扇区门控只存在于 C 独立演示 `python -m modules.controller_a04_mission` 与 `tests/test_dynamic_avoidance.py`（默认行人 P1 走世界 y=10、P2 走 A/B 排之间通道 y=25，避开 B1 对接通道；LiDAR 近距遮挡阈值 0.10 m，与对接面净空 0.10~0.18 m 对齐）。

> 主线与"仅分析验证"的区分：真正跑完整状态机放箱/取箱流程的入口是 3 个——`python main.py`（单任务放箱）、`python tools/run_a04_layer_delivery.py`（30 单取/放回归，同一 `d_delivery_task` 链路）与 C 独立演示 `python -m modules.controller_a04_mission`（含 L2 动态避障）。其余 `evaluate_vision.py`（二维码识别评测）、`tools/validate_d_visual_error.py`（图像层视觉误差）、`tools/validate_d_pose_guidance.py`（D6 位姿引导）、`tools/validate_d_radius_sensitivity.py`（D7 敏感性）、`tools/validate_d_qr_routes.py`、`tools/validate_d_a03_planning.py`、`tools/benchmark_astar.py`、`tools/validate_d_multi_order.py`、`tools/validate_integration.py`、`tools/validate_b_camera_route.py` 只做分析/验收，不进入主线运行路径。

## 全流程运行总结（2027-01-01 回归）

先说明口径：下面这张表的 **6 行是 6 个可独立运行的入口（命令/回归项）**，不是流程步数。每个入口内部跑的都是同一条状态机流程（`modules/state_machine.py`），完整为 **3 个导航态 + 7 个作业相位 + 终态**：

- 放箱：`START → PLAN → DRIVE → RAISE → IDENTIFY → ALIGN → FORK → LOWER → RETRACT → RESET → DONE`
- 取箱：`START → PLAN → DRIVE → RAISE → IDENTIFY → ALIGN → FORK → PICKUP → RETRACT → RESET → DONE`
- 任一相位门控失败或超时：`→ SAFE_STOP`（不会带病继续）。
  其中 `START/PLAN/DRIVE` 是导航三态（读任务/规划/跟踪），`RAISE/IDENTIFY/ALIGN/FORK/LOWER(取箱 PICKUP)/RETRACT/RESET` 是 `A04_PHASES`/`A04_RETRIEVE_PHASES` 七相位。旧差速参考闭环 `modules.simulation` 的六状态流（`START→PLAN→DRIVE→IDENTIFY→DROP→DONE`）是冻结基线，A04 通道在其上增加七相位。

叉唇让位修正后从干净库状态重跑全部流程，记录如下（数值为一次回归结果，重跑因随机种子/环境可能略有差异）：

| 回归项（入口） | 命令 | 内部流程概要 | 结果 |
|---|---|---|---|
| 主线单任务（放箱） | `python main.py`（=`--demo`） | 读 `config/d_delivery_example.json` → `START → PLAN`（50×40 地图 + R=2 膨胀，A* 世界 (14,4) → B1 前对接位 (14,23)，27 步）→ `DRIVE`（跟踪到站）→ 放箱七相位 `RAISE→IDENTIFY→ALIGN→FORK→LOWER→RETRACT→RESET` → `DONE` → 写 `outputs/unified_delivery/` | **PASS**：5.40 m / 28.10 s / 0 碰撞 / 终点 0.037123 m、2.5196° / 七相位 ALLOW |
| 主线批量取放（30 单） | `python tools/run_a04_layer_delivery.py --orders config/d_orders_30.json --mode both` | 30 单逐单走同一条 `d_delivery_task` 链路：`START→PLAN→DRIVE` 后放箱 1 次（七相位含 LOWER）+ 取箱 1 次（七相位含 PICKUP：RAISE 停 H−470 → FORK 先降 34 mm 到让位位 H−504 → 伸叉 → PICKUP 升 34 mm → RETRACT 带箱收回）→ `DONE` | `all_passed: true`，放 30 + 取 30 = **60/60**，0 碰撞，最大位置误差 0.037252 m / 航向 2.951° / 横向 32.4 mm / 叉尖余量 83.5 mm |
| C 独立端到端（含 L2） | `python -m modules.controller_a04_mission` | `START→PLAN→DRIVE`（含动态行人 P1 y=10、P2 y=25 + 虚拟 LiDAR 近距门控 0.10 m + 局部重规划 + 安全停等）→ 七相位主控 → `DONE` | `DONE`：578 步 / 28.90 s / 0 碰撞 / 行人最小 0.5855 m / 重规划 4 次 / 终点 0.0329 m、2.770° / **PASS** |
| C 控制器自检 | `python -m modules.controller_a04` | 逐层核对扫码位 H−470 / 落箱位 H−490 / 叉唇让位位 H−504、Lift −210..+1340、Fork 670=390+280、停靠 ±80 mm / ±3°、横移 ≤3 mm 与放/取七相位门控 | 全 **PASS** |
| C 参考闭环基线 | `python -m modules.simulation` | 差速参考模型闭环：规划→跟踪→识别（失败重试 3 次）→投放 → 可选 LiDAR/行人 | `DONE`：547 步 / 27.30 s / 0 碰撞 / 0.0329 m、2.661°；空白码 → `SAFE_STOP`（重试 3 次） |
| 单元测试 | `python -m unittest discover -s tests`；A 包同命令 | 地图、规划、控制、执行器、传感、视觉、D6 类别/位姿、A04 几何门控、参数四方一致、30 单回归等 | 根 **226 项 OK**；`A_Cainiao_AGV` **30 项 OK** |

**相位门控（流程安全性）**：每个相位在 `modules/controller_a04.py` 内有进入门控与拒绝原因：停靠位姿超 ±80 mm / ±3° 拒绝举升伸叉；`IDENTIFY` 校验货物码 `AGV-BIN-*`（cargo）内容；`FORK` 前用下层相机校验层口牌 `RACK-<排><组>-L<层>`（shelf）；放箱 `LOWER` 到落箱位 H−490 落箱、`RETRACT` 必须先降到让位位 H−504 才允许空叉收回；取箱 `FORK` 必须先降到让位位 H−504 才允许空叉前伸、`PICKUP` 从让位位升 34 mm 回到 H−470 才允许带箱收回。任一条件不满足即停在当前相位并记录原因，不会带病伸叉/落箱/行驶；错码、落箱失败、叉未复位时车辆不进入行驶。

## D 侧专项验收与回归

| 入口 | 作用 | 产物 / 结论 |
|---|---|---|
| `python main.py` | A04-L 教学演示统一入口（默认 `a04` 通道） | `outputs/unified_delivery/`：`route_map.png`、`trajectory.png`、`path.csv`、`track.csv`（逐点障碍掩码与车身包络）、`state_log.csv`、`summary.json`、`report.md` |
| `python tools/validate_d_multi_order.py` | 30 个教学假设订单回归（随机的是测试订单，不代表真实货物目的地）+ 5 类异常注入 | `outputs/d_multi_order/`，30/30 与 5/5 通过 |
| `python tools/validate_d_visual_error.py` | 36 个图像层偏差用例（左右/上下偏移、旋转、遮挡、错误码），不含物理距离与方向估计 | `outputs/d_visual_error/`，安全不变量 0 违规 |
| `python tools/validate_d_radius_sensitivity.py` | 车身膨胀半径 0.20 / 0.40 / 0.60 / 0.80 / 1.00 m 单因素敏感性 | [D7 车身膨胀半径敏感性分析](docs/D7_车身膨胀半径敏感性分析.md)：3 格货架图下起点 (14,4) → B1 前对接位 (14,23)，R=0.20/0.40 m 可达（25/27 步，5.00/5.40 m），R≥0.60 m 目标格被 B 排货架膨胀带覆盖不可达（对接位距前立面仅 0.50 m）；30 单可达率 R≤0.40 m 为 30/30、R≥0.60 m 为 0/30；R=0.40 m 为主线冻结基线（A04-L 半对角 395.70 mm） |
| `python tools/validate_integration.py` | 地图/A*/控制/视觉集成验证（正式 1 次 + 30 个随机目标 + 空白二维码） | `outputs/integration_review.json`，`formal=DONE, samples=30, passed=30, blank=SAFE_STOP` |
| `python tools/validate_d_qr_routes.py`、`python tools/validate_d_a03_planning.py`、`python tools/benchmark_astar.py` | 二维码路由、A03 规划与 A* 重复搜索计时 / BFS 核算 | `outputs/d_a03_planning/`、`outputs/astar_benchmark/` |
| `python tools/validate_d_pose_guidance.py` | D6 位姿引导：`modules/d_pose_guidance.estimate_pose()` 对 B 100 帧带真值位姿集回归 | `outputs/d_pose_guidance/`；默认跑当前 h=0.30 集 `data/qr_dataset_pose_h030`（按镜头高亚像素角点重建真值，模块 7.254 px、总边长 210 px、深度 0.3005 m）：99/100 解码与位姿有效、最大位置误差 0.0032 m、最大角度误差 2.861°、与 B 标签逐帧一致；`--dataset data/qr_dataset_pose` 回归历史 h≈0.32 集（整数 box=7）：98/100、0.0022 m / 3.522° |
| `python evaluate_vision.py --frames 120 --seed 42` | ≥100 帧二维码扰动评测（B 侧单因素梯度：亮度/旋转/模糊/遮挡，默认 `--source sensor` 走 `modules/image_disturbance`） | `outputs/vision_sensor/`：120 帧逐帧图 + `qr_decode.json` + `gradient_summary.csv`，正确率 98.3%（118/120） |
| `python tools/scan_qr_brightness.py` | 二维码亮度单因素敏感性扫描（29 个亮度点） | `outputs/qr_brightness_scan/`：29 点 21 正确，`亮度敏感性分析.md`（分析项，非回归门槛） |
| `python tools/generate_b_a04_dataset.py` / `generate_b_pose_dataset.py` / `generate_b_three_codes.py` | A04 二维码数据集生成（货物码/位姿真值/三类码）；位姿集默认 `--lens-height 0.30` | `data/qr_dataset_a04/`（173 文件）、`data/qr_dataset_pose_h030/`（102，h=0.30 补测：解码 99/100、位姿有效 99/100）、`data/qr_dataset_pose/`（102，h≈0.32 历史对照）、`data/qr_dataset_three/`（174） |
| `python tools/validate_b_camera_route.py` | 三类码相机路由验证（A04 三相机分工：下层 `lower_layer_camera`→`RACK-*`、载货 `inward_cargo_camera`→`AGV-BIN-*`、下视 `front_down_camera`→`LMK-*`，`top_camera` 预留无读码，越过错误相机不识别） | 162/162，三相机各 54 帧，跨相机误识 0（`data/qr_dataset_three/camera_route_validation.json`） |
| A 包：`A_Cainiao_AGV` 下 `python scripts/run_map.py`、`python scripts/validate_a04_layer_access.py`、`python -m unittest discover -s tests` | 地图/膨胀/敏感性图、六层分层存取几何验收与测试（运行前设 `PYTHONPATH="D:/AGV_Project/A_Cainiao_AGV;D:/AGV_Project"`） | `A_Cainiao_AGV/outputs/`（map_raw/map_inflated、`metrics.json`、`sensitivity_R.png`、`a04_geometry_checks.json`、`a04_layer_table.csv` 等）；A 测试 30 项 OK |

以上入口与全量 `python -m unittest discover -s tests` 均可在干净库状态下直接运行（除 A 包需切到 `A_Cainiao_AGV` 目录并设置 `PYTHONPATH` 外，均在仓库根目录运行）。

## 任务书验收对照（T1–T5 与量化指标）

任务书 6.1 最低验收用例对应关系与最近一次回归结果：

| 用例 | 任务书要求 | 本项目对应入口 / 测试 | 结果 |
|---|---|---|---|
| T1 地图合法性与障碍膨胀 | 起终点不在膨胀区；路径与轨迹零碰撞、无对角切角 | A 包 `scripts/run_map.py`、`tests/test_map.py`、`scripts/validate_a04_layer_access.py`；根 `tools/benchmark_astar.py`、`tools/validate_d_a03_planning.py`、`tests/test_map.py`；主线与 30 单逐点障碍掩码 | 50×40 格、原始障碍 483 格、R=2 膨胀后 1192 障碍（膨胀带 709 格）、4 邻域展开（无对角切角）；A* 27 步路径与全部 60 次取放轨迹 0 碰撞 |
| T2 随机目标导航（≥5 点×2 次） | 全部抵达，位置误差 ≤±10 cm、航向误差 ≤±5° | `tools/validate_integration.py`（30 随机目标）、`tools/validate_d_multi_order.py`（30 单）、`tests/test_astar.py`、`tests/test_controller_a04.py`、`tests/test_d_delivery_task.py` | 30/30 抵达；最大位置误差 0.0373 m、航向 2.95°（均满足） |
| T3 ≥100 帧二维码扰动集 | 识别率 ≥90%，保存失败样本并分析失效边界 | `evaluate_vision.py --frames 120 --seed 42`（亮度/旋转/模糊/遮挡单因素） | 120 帧 98.3%（118/120）；`outputs/vision_sensor/` 保存全部逐帧图与 `qr_decode.json`（含逐帧失败记录）；亮度单因素失效边界见 `outputs/qr_brightness_scan/亮度敏感性分析.md` |
| T4 故障注入 | 不可达目标/连续识别失败/（L2）动态行人 → 安全停车报警、无死循环；L2 零碰撞 | `tools/validate_d_multi_order.py`（5 类异常）、`tools/validate_integration.py`（空白码 3 次重试→`SAFE_STOP`）、`tests/test_dynamic_avoidance.py`、`tests/test_d_delivery_task.py` | 异常注入 5/5 通过；空白码 `SAFE_STOP`（重试 3 次，无死循环）；动态行人演示 0 碰撞（最小行人距 0.5855 m） |
| T5 ≥5 次完整端到端 | 成功率 ≥80%，单次折算 ≤3 min | `python main.py`（1 次）、`tools/run_a04_layer_delivery.py --mode both`（30 单取/放往返）、`python -m modules.controller_a04_mission` | 1/1 + 60/60 + 1/1 通过；单次仿真约 28–29 s（< 3 min） |

任务书 2.3 量化指标：路径安全性（零碰撞）达标；到位精度 ≤±10 cm / ≤±5°（主线 0.037 m / 2.52°）达标；视觉识别率 ≥90%（120 帧 98.3%）达标；端到端成功率 ≥80%（≥5 次）达标；异常恢复（不可达/连续识别失败/空白码 → `SAFE_STOP`）达标。

三项铁律落实：
- **① 手算对标**：`tools/benchmark_astar.py` 的 `manual_detour`（5×5 单障碍，手算最短路 8 步）与 `unreachable` 案例，A* 路径长度与 BFS 最短步数逐案一致（`tests/test_astar_benchmark.py`）；A 包 `outputs/metrics.json` / `connectivity_bfs_check.json` 给出原始/膨胀障碍格数（483 / 1192）与 BFS 连通性核对；跟踪由 `modules/controller.py:track_step` 与 `modules/kinematics.py`、`modules/vehicle_model.py` 的解析模型实现，到位误差用 `tools/validate_integration.py` / `tools/validate_d_multi_order.py` 统计并与任务书 ≤±10 cm / ≤±5° 对表。
- **② 敏感性分析**：D7 膨胀半径单因素（0.20–1.00 m，`tools/validate_d_radius_sensitivity.py`，失效边界 R≥0.60 m）；二维码亮度单因素（`tools/scan_qr_brightness.py`，29 点，含失效边界说明）；A 包地图侧 R 敏感性 `A_Cainiao_AGV/outputs/sensitivity_R.png`。
- **③ 模型可复现**：依赖仅 `requirements.txt`（opencv-python / numpy / qrcode）；随机种子固定（评测 `--seed 42`、订单集 `d_orders_30.json`）；所有入口一条命令可复跑并落盘 CSV/JSON/PNG；单元测试使用仓库内相对路径、不修改仓库文件（个别可视化回归用例会在系统临时目录写中间产物）。

## 冻结接口与口径出处

- **四项冻结接口（以代码签名为准）**：`modules/map_model.py:12` 的 `map_inflate(grid: Grid, radius: int = 1) -> Grid`；`modules/astar.py:67` 的 `astar_plan(grid, start, goal, output_csv=None)`；`modules/controller.py:51` 的 `track_step(pose, path, waypoint_index, resolution_m, dt_s, max_v, max_omega, goal_theta_rad=0.0) -> TrackResult`；`modules/vision.py:34` 的 `decode_qr(image) -> {"success", "content", "reason"}`。配套数据结构在 `modules/contracts.py`（`Pose` / `Velocity` / `TrackResult` / `QRResult`）。
- **数据格式**：`path.csv` 列名 `step,x,y`；`mission.json` 字段 `state/path/track/logs`。
- **冻结红线**：`docs/A04货架分层存取_分工改动清单.md` 第 5 节「不可改项与冻结红线（四人共同遵守）」——四项接口不得改签名/字段、各向同性圆形膨胀口径、50×40 / 0.20 m / 原点不变、不混用旧驿站基线、公共参数与公共文件修改需组内确认。
- **历史公示文档**：原 2026-12-24《D4 接口冻结公示》（旧 20×20 驿站口径）已在清理提交 `131955b` 中删除，需要查原文用 `git show 6f4efbf:docs/D4_接口冻结公示.md`；其中数值/路径为历史留档，当前一律以清单第 5 节与上列代码签名为准。
- **参数源**：根 `parameters.json` 是主线唯一参数源；A04 结构参数以 `A_Cainiao_AGV/parameters_tote.json` 为准，`tests/test_a04_param_consistency.py` 断言其与 B `data/b_sensor_spec.json`、C `A04Structure`、D `modules/d_a04_docking.py:A04_SPEC` 四方一致（Lift −210..+1340、Fork_X 670=390+280、层板/槽 500、叉唇高 12 / 让位余量 2、停靠 ±80 mm / ±3°）。

## 分工与文件

本项目由 **李舒娴（组长，D 软件算法）、李梦鑫（A 结构与机构）、蔡欣妍（B 传感与驱动）、陈席熠（C 控制系统）** 四人分工协作完成，各人负责自己相应的模块；详见 [四人分工与上传指南](四人分工与上传指南.md)。

|成员|主要文件|当前状态|
|---|---|---|
|A 结构与机构 · 李梦鑫|`A_Cainiao_AGV/`（`modules/map_model.py`、`scripts/a04_layer_design.py`、`parameters.json`、`config/a03_map_raw.json`、`outputs/solidworks_tote_v2/`）|六组六层 3 格货架地图（483 障碍、R=2、至 B1 前对接位 27 步）与 AGV-A04-L Rev.2 结构/两级伸缩叉模型（Fork 670、层板/槽 500、±80 门控、Lift −210..+1340）已落盘|
|B 传感与驱动 · 蔡欣妍|`modules/sensor_model.py`、`modules/image_disturbance.py`、`modules/actuator.py`、`data/b_sensor_spec.json`、`data/qr_dataset_a04/`、`data/qr_dataset_pose_h030/`、`docs/D6_*`|虚拟激光、图像扰动、限幅与 D6 三类/位姿口径已实现；A04 三相机安装位与贴码位按 A Rev.2 标称完成（层口码 171 帧 94.7%、货物码 100%、下视 h=0.30 补测 100 帧 99%）；实物标定未做|
|C 控制系统 · 陈席熠|`modules/controller.py`、`controller_a03.py`、`controller_a04.py`、`controller_a04_mission.py`、`state_machine.py`、`simulation.py`、`pedestrian_avoidance.py`|跟踪、状态机、闭环仿真与 A04-L 七相位交接（RAISE→IDENTIFY→ALIGN→FORK→PICKUP/LOWER→RETRACT→RESET）已实现，A04 动态避障已接入|
|D 软件算法（组长） · 李舒娴|`modules/astar.py`、`vision.py`、`evaluate_vision.py`、`d_*.py`、`tools/validate_*.py`、`tools/run_a04_layer_delivery.py`、`tests/test_*.py`|A*、二维码识别、统一报告、30 单回归、视觉误差、半径敏感性、类别校验、坐标统一与 D6 `estimate_pose()` 位姿引导；A04 正面 60 对接格枚举/重映射、实际到位几何门控（±80 mm / ±3° / 横向 ≤3 mm）已接入 C 七相位并回归通过|

四项冻结接口均已实现并通过测试，`main.py` 是当前 A04-L 统一教学入口（默认走 `a04` 通道），`modules/controller_a04_mission.py` / `tools/run_a04_layer_delivery.py` 是 A04-L 取放入口，`parameters.json` 是公共参数源。 参数口径：A 整车 `A_Cainiao_AGV/parameters_tote.json`、B `data/b_sensor_spec.json`、C `A04Structure`、D `modules/d_a04_docking.py:A04_SPEC` 四处一致性由 `tests/test_a04_param_consistency.py` 断言（Lift −210..+1340、Fork_X 670=390+280、层板/槽 500、叉唇高 12 / 让位余量 2、停靠 ±80 mm / ±3°）。不要互相覆盖负责文件，接口变更先在组内确认。

## 调用约定

统一类型与转换见 modules/contracts.py。网格使用 grid[y][x]，0 通行、1 障碍。网格坐标为整数 (x,y)，世界原点取地图左下角，行索引沿世界 +y 增长，屏幕显示时需翻转行。cell_to_pose 将格点转换为格中心米坐标。航向以 +x 为零，逆时针为正，单位弧度。图像行方向与世界坐标方向不同。

**坐标系（全组共用一套）**：规划、仿真、控制与报告接口统一用上述世界坐标。A 交付的 `config/a03_map_raw.json` 和订单配置里的 `goal_cell` 是 A03 图像坐标（左上原点 (列,行)），仅作为输入格式；换算只在 `modules/d_a03_planning.py` 的 `load_world_map()` / `a03_image_cell_to_world()` 处做一次，`a03_world_cell_to_image()` 用于回写配置与展示，其余代码不再手工翻转。

**二维码类别**：按 B 的 [D6 三类码规范](docs/D6_三类二维码编码规范.md)，到站目标只用货物码 `AGV-BIN-*`（cargo），`RACK-<排><组>-L<层>` 为货架层口牌（shelf，伸叉前由下层相机校验），`LMK-` 为车头下视定位码（landmark）。`decode_qr` 是 D4 冻结接口，类别校验由 `d_visual_gate.verify_delivery_target` 独立包装，经 `config["expected_category"]="cargo"` 启用；30 单与演示链路均已启用 cargo 类别门控，旧 `STN-` 码随驿站方案移除。C 侧链路接入时用 `d_visual_gate.make_delivery_validator(expected_payload)` 生成 `run_mission(identify_validator=...)` 回调，默认即启用 cargo 门控（显式传 `expected_category=None` 可关闭）；D 统一报告在结果含 `cargo_stow_check` / `avoidance` / `a03_r2` 时自动补充历史兼容章节（A03-R2 已从仓库移除，仅兼容旧结果字段名；`a03_r2.arm_pickplace` 存在时另补取放摘要，摘要化、不整块写入 summary），A04-L 主线报告不变。

**D6 位姿引导**：`modules/d_pose_guidance.estimate_pose()` 按 B 的 `data/b_sensor_spec.json:pose_guidance`（A04 车头下视相机标称内参 640×480 / fx=457.0074、镜头高 0.30 m、读 `LMK-`，与 `a04.cameras.front_down_camera` 同口径）独立取四角点并调用 `cv2.solvePnP`，不改 `decode_qr` 冻结结构；`ideal_pose()` / `pose_error()` / `is_pose_valid()` 供带真值回归与视觉对准伺服对接，参数为设计标称、非实物标定。

- map_inflate(grid, radius=1) 返回新二维地图，膨胀区为 1。需约定膨胀核及边界处理，并验证机器人半径。
- astar_plan(grid, start, goal, output_csv=None) 返回含起终点的格点列表，无路返回空列表。采用四邻域与曼哈顿距离。
- track_step(pose, path, waypoint_index, resolution_m, dt_s, max_v, max_omega, goal_theta_rad=0) 返回 TrackResult，包含速度、路点索引和到达标志。到达时位置误差不超过 0.10 m，航向误差不超过 5°。
- decode_qr(image) 接受 OpenCV 图像或图片路径，返回 success、content、reason。
- limit_velocity(command, max_v, max_omega) 返回限幅后的 Velocity。图像扰动由 B 在 `modules/image_disturbance.py` 实现为 `disturb_image(image, *, seed, brightness=1.0, angle_deg=0.0, blur_kernel=1, occlusion_px=0)`；`modules/sensor_model.py` 的 `perturb_image` 为保留兼容包装。
- next_state 接受当前 State 和事件，返回下一 State。识别失败累计达到重试上限或超时进入 SAFE_STOP。

调用示例

```python
from modules.astar import astar_plan
from modules.contracts import cell_to_pose
from modules.vision import decode_qr

grid = [[0] * 5 for _ in range(5)]
path = astar_plan(grid, (0, 0), (4, 4))
pose = cell_to_pose(path[0], 0.1)
result = decode_qr("qr.png")
```

C 联调时参考 `modules/simulation.py`，D 侧 A04 统一任务编排参考 `modules/d_delivery_task.py`（`channel="a04"`）。参数变化需同步记录依据。测试已覆盖任务书 T1–T5 的规划、跟踪、视觉与闭环，并补充随机目标导航、失败注入、手算对标与单因素敏感性分析（根 226 项 + A 包 30 项 unittest 全部通过）。物理距离/方向估计由 D6 位姿引导给出（标称内参、非实物标定），目标高度与机构包络已由 A Rev.2 定稿（Lift −210..+1340、Fork 670、672×418×2136 mm）；接触/重力/力控求解与实物标定不在纯仿真范围内。

## Gitee 协作

仓库 https://gitee.com/AsdxQ/agv_-project 。仓库负责人在网页的管理页面邀请组员为有写入权限的成员。每人使用自己的账号和本地目录。以下假设默认分支为 main，先用 git branch -a 查看，若实际是 master 则替换命令中的 main。

首次获取

```powershell
git clone https://gitee.com/AsdxQ/agv_-project.git
cd agv_-project
git branch -a
```

每人建立自己的分支，例如 A 使用 feature/map，B 使用 feature/sensor，C 使用 feature/control，D 使用 feature/algorithm。以下以 A 为例

```powershell
git switch -c feature/map
git add modules/map_model.py
git commit -m "实现地图膨胀"
git push -u origin feature/map
```

新增测试文件也需要单独 git add。随后在 Gitee 创建 Pull Request，目标为主分支，由其他组员检查后合并。下次继续工作

```powershell
git switch feature/map
git status
git add modules/map_model.py
git commit -m "补充地图处理"
git push
```

D 要获取已合并的代码

```powershell
git switch main
git pull --ff-only origin main
```

开发分支要同步主分支时，先提交本地修改，再执行 git fetch origin 和 git merge origin/main。出现冲突时查看冲突文件，与对应成员确认保留内容，解决后 git add 对应文件并 git commit，再 git push。不要强制推送主分支。提交前运行测试。个人日志与验收原始数据按组内约定另行归档。


## 文件分工

详见 [四人分工与上传指南](四人分工与上传指南.md)。公共接口修改前请组内确认。

## 参数来源

当前主线运动与地图参数统一读取根目录 `parameters.json`（AGV-A04-L 口径：50×40 格、0.20 m/格、膨胀 2 格=0.40 m、轴距 0.37 m、轮距 0.35 m、线速度上限 0.50 m/s、角速度上限 1.0 rad/s、设计加速度 0.30 m/s²、周期 0.05 s、二维码重试 3 次、目标识别率 0.90），依据成员 A 的 AGV-A04-L Rev.2 改造说明（`A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md`）与 `A_Cainiao_AGV/parameters_tote.json`；虚拟激光沿用成员 B 的扰动与传感口径（0.60 m、9 射线、±60°、安全距离 0.20 m），相机规格与 B 侧单因素扰动梯度位于 `data/b_sensor_spec.json`。

运行彩色路径演示使用 `python demo_astar.py`。视觉评测默认调用 B 的扰动函数，使用 B 侧单因素扰动范围。可用 `python evaluate_vision.py --source reference` 运行保留的历史参考实现。

## 交互式仿真系统（浏览器直接运行）

双击 `simulator/agv_a04_simulator.html`（无需服务器与第三方依赖）即可操作完整项目流程：30 个真实订单与 50×40 世界地图来自 `config/d_orders_30.json`、`config/a03_map_raw.json`，由 `python simulator/build_simulator.py` 注入生成。

支持放箱/取箱切换、启动/暂停/单步/倍速、膨胀半径 R 单因素切换、LiDAR 19 射线与巡逻行人、C3 故障注入（面距/航向/横偏/二维码/行人侵入），并联动显示 A* 路径、实际轨迹、七相位 FSM、H−470/H−490/H−504 侧视机构动画与实时指标、原因码日志。

新增「三维结构」视图：正交斜投影 + 画家算法绘制 AGV-A04-L 车体（672×418）、四个麦克纳姆轮、升降门架与托台、两级伸缩货叉（390+280）、料箱二维码面、车头 LiDAR 19 射线扇区、0.30 m 镜高相机及目标层货架；可拖拽旋转、滚轮缩放、调俯仰、切爆炸视图与部件标注。机构相对位移按项目实际 mm 口径 1:1 显示（H−470 扫码 / H−490 落箱 / H−504 让位），车轮纹路随行驶时间旋转、行动段显示速度矢量与三段流程徽标。

「当前操作指令」面板按相位给出具体操作、执行机构、目标值与门控原因码；「全流程作业时间轴」把作业拆为 ① 取箱/装载 → ② 行动/转运 → ③ 放箱/交接，点击「全流程闭环演示」可自动串联三段（取箱单完成后载箱转运至下一单放箱），完成态逐段打勾。

## 故障分级应急处置与恢复（C5）

`modules/controller_fault_recovery.py` 按原因码自动选择处置策略，不放松门控、不改写实际到位几何证据：

| 原因码 | 应急处置 | 重试上限 / 升级 |
|---|---|---|
| `E_FACE_DIST` / `E_HEADING` / `E_DOCK_ACTUAL` | `RE_DOCK`：计算面距/航向修正量，重新微调停靠并复核对接门控 | 2 次 → 人工介入 |
| `E_LATERAL` | `RE_ALIGN`：重算 `err×0.05^n` 麦轮横移迭代 | 3 次 → 安全停机 |
| `E_QR` / `E_SCAN_POS` / `E_LAYER_CODE` | `RE_SCAN`：托台回扫码位 H−470 重扫货物码/层口码 | 3 次 → 安全停机 |
| `E_LIDAR` / `E_OBSTACLE_TIMEOUT` | `CLEAR_WAIT`：停等清障并复测 LiDAR 19 射线扇区 | 3 / 2 次 → 安全停机 |
| `E_ACTUATOR` / `E_HANDOFF` / `E_SLOT_GEOM` / `E_COLLISION` | `CLEAR_FORK`：降至 H−504 让位位、受控收叉回 STOW；**放箱落箱失败时料箱仍在叉上，严禁带箱收叉**，仅退避至让位位请求人工 | 1 次 → 人工介入 |
| `E_LIFT_RANGE` / `E_MAST_HEIGHT` / `E_STOW` / 超限 | `MANUAL_INTERVENTION` / `STOW_AND_STOP`：禁止自动动轴，需人工改派或确认 | 不自动恢复 |

- `can_resume()` 核验恢复条件：fork=0、lift=0、上电、无急停、防坠未抱闸、LiDAR 净空，未回 STOW 不得恢复行驶（急停须先回 STOW 再 `reset_estop()`）。
- `run_mission(..., fault_recovery=False)` 默认仅记录处置规划证据、保持冻结流不变；`fault_recovery=True` 启用自动应急处置与有限次当前相位重试，超时或超限仍 `SAFE_STOP` 并输出完整处置记录。
- 单元测试：`python -m unittest tests.test_controller_fault_recovery`（含载箱不收叉、急停锁定、瞬时遮挡自动恢复等用例）。
