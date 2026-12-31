# 视觉引导 AGV 包裹投递机器人

纯 Python + OpenCV 二维栅格仿真。任务书 L1 为必做，L2/L3 为选做。当前主线为 **AGV-A04-L 货架分层存取**：六组六层货架（2 排×3 列，每组 3 格/600 mm 占位）、50×40 格、0.20 m/格、膨胀 R=2 格=0.40 m；地图与参数源为 `parameters.json` 与 `config/a03_map_raw.json`（A 官方 50×40 原始图，经 `d_a03_planning.load_world_map()` 统一翻转）。旧 AGV-A03/A03-R/A03-R2 小车、历史 D4 菜鸟驿站 20×20 场景（`station_*`、`legacy_main.py` 等）已从仓库移除。

## 快速开始

使用 Python 3.10+，在项目根目录运行

```powershell
python -m pip install -r requirements.txt
python main.py
python -m unittest discover -s tests -v
python evaluate_vision.py --frames 120 --seed 42
```

`python main.py` 运行 **A04-L 统一教学演示**（默认 `--channel a04`，七相位主控 + 分层对接门控），自动在 `outputs/unified_delivery/` 写出彩色路线图、轨迹图、逐点障碍掩码、汇总指标与 `report.md`。旧 `arm` 通道仅用于回归，可显式传 `--channel arm`。A04-L 取货/放箱专项入口：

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
- **取货七相位**（`A04_RETRIEVE_PHASES`）：`RAISE`（同停扫码位 H−470，含内容+位置校验）→ `IDENTIFY` → `ALIGN` → `FORK`（先降 34 mm 至**叉唇让位位 H−504**，空叉前伸 670，叉齿顶 H−14、叉唇顶 H−2 从箱底下方通过）→ `PICKUP`（升 34 mm：14 mm 让位间隙 + 20 mm 托起料箱至 H−470）→ `RETRACT`（带箱收回）→ `RESET` → `DONE`。
- **叉唇让位规则**：叉唇高出叉齿顶 12 mm（叉唇顶初始 502，料箱底 490）。落箱位 `lift_release = H−490` 时叉唇顶 = H+12，仍高出层板顶、会钩住层板上的料箱；凡料箱在层板上且货叉要水平动（放箱空叉收回 / 取货空叉伸入）必须先到让位位 `lift_clear = H−504`（再降 12+2=14 mm，叉唇顶 H−2）。`Lift_Y` 行程相应为 **−210..+1340 mm**（L1 落箱 −190、让位 −204，余量 6 mm）。
- **行人/LiDAR 归属**：主线 `run_delivery_task` 不启行人、不接 C 的 LiDAR 近距门控；行人与 LiDAR 扇区门控只存在于 C 独立演示 `python -m modules.controller_a04_mission` 与 `tests/test_dynamic_avoidance.py`（默认行人 P1 走世界 y=10、P2 走 A/B 排之间通道 y=25，避开 B1 对接通道；LiDAR 近距遮挡阈值 0.10 m，与对接面净空 0.10~0.18 m 对齐）。

> 主线与"仅分析验证"的区分：真正构成运行链路的是 `python main.py`（单任务）、`python tools/run_a04_layer_delivery.py`（30 单取/放回归，同一 `d_delivery_task` 链路）与 C 独立演示 `python -m modules.controller_a04_mission`。其余 `evaluate_vision.py`（二维码识别评测）、`tools/validate_d_visual_error.py`（图像层视觉误差）、`tools/validate_d_pose_guidance.py`（D6 位姿引导）、`tools/validate_d_radius_sensitivity.py`（D7 敏感性）、`tools/validate_d_qr_routes.py`、`tools/validate_d_a03_planning.py`、`tools/benchmark_astar.py`、`tools/validate_d_multi_order.py`、`tools/validate_integration.py`、`tools/validate_b_camera_route.py` 只做分析/验收，不进入主线运行路径。

## D 侧专项验收与回归

| 入口 | 作用 | 产物 / 结论 |
|---|---|---|
| `python main.py` | A04-L 教学演示统一入口（默认 `a04` 通道） | `outputs/unified_delivery/`：`route_map.png`、`trajectory.png`、`path.csv`、`track.csv`（逐点障碍掩码与车身包络）、`state_log.csv`、`summary.json`、`report.md` |
| `python tools/validate_d_multi_order.py` | 30 个教学假设订单回归（随机的是测试订单，不代表真实货物目的地）+ 5 类异常注入 | `outputs/d_multi_order/`，30/30 与 5/5 通过 |
| `python tools/validate_d_visual_error.py` | 36 个图像层偏差用例（左右/上下偏移、旋转、遮挡、错误码），不含物理距离与方向估计 | `outputs/d_visual_error/`，安全不变量 0 违规 |
| `python tools/validate_d_radius_sensitivity.py` | 车身膨胀半径 0.20 / 0.40 / 0.60 / 0.80 / 1.00 m 单因素敏感性 | [D7 车身膨胀半径敏感性分析](docs/D7_车身膨胀半径敏感性分析.md)：3 格货架图下起点 (14,4) → B1 前对接位 (14,23)，R=0.20/0.40 m 可达（25/27 步，5.00/5.40 m），R≥0.60 m 目标格被 B 排货架膨胀带覆盖不可达（对接位距前立面仅 0.50 m）；30 单可达率 R≤0.40 m 为 30/30、R≥0.60 m 为 0/30；R=0.40 m 为主线冻结基线（A04-L 半对角 394.85 mm） |
| `python tools/validate_integration.py` | 地图/A*/控制/视觉集成验证（正式 1 次 + 30 个随机目标 + 空白二维码） | `outputs/integration_review.json`，`formal=DONE, samples=30, passed=30, blank=SAFE_STOP` |
| `python tools/validate_d_qr_routes.py`、`python tools/validate_d_a03_planning.py`、`python tools/benchmark_astar.py` | 二维码路由、A03 规划与 A* 重复搜索计时 / BFS 核算 | `outputs/d_a03_planning/`、`outputs/astar_benchmark/` |
| `python tools/validate_d_pose_guidance.py` | D6 位姿引导：`modules/d_pose_guidance.estimate_pose()` 对 B 100 帧带真值位姿集回归 | `outputs/d_pose_guidance/`，98/100 解码与位姿有效、最大位置误差 0.0022 m、最大角度误差 3.522°、与 B 标签逐帧一致 |

以上入口与全量 `python -m unittest discover -s tests` 均可在干净库状态下直接运行。

## 分工与文件

|成员|主要文件|当前状态|
|---|---|---|
|A 结构与机构|`A_Cainiao_AGV/`（`modules/map_model.py`、`scripts/a04_layer_design.py`、`parameters.json`、`config/a03_map_raw.json`、`outputs/solidworks_tote_v2/`）|六组六层 3 格货架地图（483 障碍、R=2、至 B1 前对接位 27 步）与 AGV-A04-L Rev.2 结构/两级伸缩叉模型（Fork 670、层板/槽 500、±80 门控、Lift −200..+1340）已落盘|
|B 传感与驱动|`modules/sensor_model.py`、`modules/image_disturbance.py`、`modules/actuator.py`、`data/b_sensor_spec.json`、`docs/D2_*`、`docs/D6_*`|虚拟激光、图像扰动、限幅与 D6 三类二维码规范已实现；相机安装位置与贴码位置待确认|
|C 控制系统|`modules/controller.py`、`controller_a03.py`、`controller_a04.py`、`controller_a04_mission.py`、`state_machine.py`、`simulation.py`、`pedestrian_avoidance.py`|跟踪、状态机、闭环仿真与 A04-L 七相位交接（RAISE→IDENTIFY→ALIGN→FORK→PICKUP/LOWER→RETRACT→RESET）已实现，A04 动态避障已接入|
|D 软件算法|`modules/astar.py`、`vision.py`、`evaluate_vision.py`、`d_*.py`、`tools/validate_*.py`、`tools/run_a04_layer_delivery.py`、`tests/test_*.py`|A*、二维码识别、统一报告、30 单回归、视觉误差、半径敏感性、类别校验、坐标统一与 D6 `estimate_pose()` 位姿引导；A04 正面 60 对接格枚举/重映射、实际到位几何门控（±80 mm / ±3° / 横向 ≤3 mm）已接入 C 七相位并回归通过|

四项冻结接口均已实现并通过测试，`main.py` 是当前 A04-L 统一教学入口（默认走 `a04` 通道），`modules/controller_a04_mission.py` / `tools/run_a04_layer_delivery.py` 是 A04-L 取放入口，`parameters.json` 是公共参数源。 参数口径：A 整车 `A_Cainiao_AGV/parameters_tote.json`、B `data/b_sensor_spec.json`、C `A04Structure` 三处需同步（`tests/test_controller_a04.py` 已断言 C 侧 670 / 0.335 / 500 / 126 / 3°）。不要互相覆盖负责文件，接口变更先在组内确认。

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

C 联调时参考 `modules/simulation.py`，D 侧 A04 统一任务编排参考 `modules/d_delivery_task.py`（`channel="a04"`）。参数变化需同步记录依据。测试已覆盖任务书 T1–T5 的规划、跟踪、视觉与闭环，并补充随机目标导航、失败注入、手算对标与单因素敏感性分析（全量 unittest 全部通过）。物理距离与方向估计、目标高度范围与机构展开包络等仍待 A/B 最终设计后联调。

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

当前主线运动与地图参数统一读取根目录 `parameters.json`（AGV-A04-L 口径：50×40 格、0.20 m/格、膨胀 2 格=0.40 m、轴距 0.37 m、轮距 0.35 m、线速度上限 0.50 m/s、角速度上限 1.0 rad/s、设计加速度 0.30 m/s²、周期 0.05 s、二维码重试 3 次、目标识别率 0.90），依据成员 A 的 AGV-A04-L Rev.2 改造说明（`A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md`）与 `A_Cainiao_AGV/parameters_tote.json`；虚拟激光沿用成员 B 的 [D2 方案](docs/D2_成员B_参数与扰动方案.md)（0.60 m、9 射线、±60°、安全距离 0.20 m），相机规格和 D2 评测范围位于 `data/b_sensor_spec.json`。

运行彩色路径演示使用 `python demo_astar.py`。视觉评测默认调用 B 的扰动函数，使用 D2 范围。可用 `python evaluate_vision.py --source reference` 运行保留的历史参考实现。
