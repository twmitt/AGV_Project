# 视觉引导 AGV 包裹投递机器人

纯 Python + OpenCV 二维栅格仿真。任务书 L1 为必做，L2/L3 为选做。当前主线为 **AGV-A04 货架分层存取车**（50×40 格、0.20 m/格、R=2 格=0.40 m；Rev.2：670×418 mm、Fork_X 670 两级 390+280、层板/叉槽 500 mm、Lift_Y −200..+1340 mm）；A04 整车参数源为 `A_Cainiao_AGV/parameters_tote.json`，B 传感器/执行器参数源为 `data/b_sensor_spec.json`，`parameters.json` 为公共 A03 口径参数源；历史 D4 菜鸟驿站 20×20 场景参数冻结在 `config/station_params.json`。

## 快速开始

使用 Python 3.10+，在项目根目录运行

```powershell
python -m pip install -r requirements.txt
python main.py                       # A03 教学演示（保留的基线演示入口）
python tools/run_a04_layer_delivery.py   # A04 六层货架 30 单放箱（--mode retrieve 取货 / --channel arm 旧通道）
python -m modules.controller_a04         # C 控制模块自检（670 行程、门控、放箱/取货七相位）
python -m modules.controller_a04_mission # A04 单任务端到端并出图
python -m unittest discover -s tests -v
python evaluate_vision.py --frames 120 --seed 42
```

`python main.py` 运行 A03 教学演示，自动在 `outputs/unified_delivery/` 写出彩色路线图、轨迹图、逐点障碍掩码、汇总指标与 `report.md`。A04 分层存取主线回归与 D 侧专项入口：

```powershell
python tools/run_a04_layer_delivery.py --mode deposit    # 30/30 放箱
python tools/run_a04_layer_delivery.py --mode retrieve   # 30/30 取货
python tools/validate_integration.py
python tools/validate_d_multi_order.py
python tools/validate_d_visual_error.py
python tools/validate_d_radius_sensitivity.py
```

需指定订单配置与二维码图像时使用 `python main.py --config <json> --cargo-image <png> --arrival-image <png>`；`python main.py --demo` 等价默认教学演示。

## D 侧专项验收与回归

| 入口 | 作用 | 产物 / 结论 |
|---|---|---|
| `python main.py` | A03 教学演示统一入口 | `outputs/unified_delivery/`：`route_map.png`、`trajectory.png`、`path.csv`、`track.csv`（逐点障碍掩码与车身包络）、`state_log.csv`、`summary.json`、`report.md` |
| `python tools/run_a04_layer_delivery.py` | A04 六层货架分层存取 30 单（`--mode deposit/retrieve/both`、`--channel a04/arm`） | `outputs/a04_layer_delivery/`，30/30 放箱与取货通过，0 碰撞，最小叉尖余量 83.5 mm |
| `python -m modules.controller_a04`、`python -m modules.controller_a04_mission` | C 控制模块自检 / A04 端到端与可视化 | `outputs/controller_a04_result.png`、`outputs/a04_mission.json` |
| `python tools/validate_integration.py` | 室内地图 + A* + 控制 + 二维码识别 30 个随机目标 | `outputs/integration_review.json`，30/30 |
| `python tools/validate_d_multi_order.py` | 30 个教学假设订单回归（随机的是测试订单，不代表真实货物目的地）+ 5 类异常注入 | `outputs/d_multi_order/`，30/30 与 5/5 通过 |
| `python tools/validate_d_visual_error.py` | 36 个图像层偏差用例（左右/上下偏移、旋转、遮挡、错误码），不含物理距离与方向估计 | `outputs/d_visual_error/`，安全不变量 0 违规 |
| `python tools/validate_d_radius_sensitivity.py` | 车身膨胀半径 0.20 / 0.40 / 0.60 / 0.80 / 1.00 m 单因素敏感性 | [D7 车身膨胀半径敏感性分析](docs/D7_车身膨胀半径敏感性分析.md)，0.20~0.60 m 可达、0.80/1.00 m 不可达；注明 R=0.40 m 为主线冻结基线 |
| `python tools/validate_d_qr_routes.py`、`python tools/validate_d_a03_planning.py`、`python tools/benchmark_astar.py` | 二维码路由、A03 规划与 A* 重复搜索计时 / BFS 核算 | `outputs/d_a03_planning/`、`outputs/astar_benchmark/` |
| `python tools/validate_d_pose_guidance.py` | D6 位姿引导：`modules/d_pose_guidance.estimate_pose()` 对 B 100 帧带真值位姿集回归 | `outputs/d_pose_guidance/`，98/100 解码与位姿有效、最大位置误差 0.0022 m、最大角度误差 3.522°、与 B 标签逐帧一致 |
| `python tools/validate_b_camera_route.py`、`python tools/validate_station_delivery.py` | B 三类码相机路由 / 驿站 8 点投递（cargo 门控） | 162/162 路由正确、8/8 PASS |

以上入口与全量 `python -m unittest discover -s tests` 均可在干净库状态下直接运行。

## 分工与文件

|成员|主要文件|当前状态|
|---|---|---|
|A 结构与机构|`modules/map_model.py`、`config/a03_map_raw.json`、`config/station_map.json`、`config/station_3d.json`、`A_Cainiao_AGV/`|A04 Rev.2 模型、670 两级货叉、500 层板/贯通叉槽与六层货架已落地；质量/门架屈曲/货叉挠度/防坠与倾覆校核待补|
|B 传感与驱动|`modules/sensor_model.py`、`modules/image_disturbance.py`、`modules/actuator.py`、`data/b_sensor_spec.json`、`docs/D2_*`、`docs/D6_*`|虚拟激光、图像扰动、限幅与 D6 三类二维码规范已实现；A04 执行器已同步 670 mm / 0.335 m/s / ±3°|
|C 控制系统|`modules/controller_a04.py`、`controller_a04_mission.py`、`controller_visualization.py`、`controller.py`、`controller_a03.py`、`state_machine.py`、`simulation.py`、`pedestrian_avoidance.py`|A04 放箱/取货七相位门控、麦轮横移迭代对准、动态行人避障与可视化已实现；A03 旧控制代码仅保留底盘运动学/安全门控兼容层|
|D 软件算法|`modules/astar.py`、`vision.py`、`evaluate_vision.py`、`d_*.py`、`tools/validate_d_*.py`、`tests/test_d_*.py`|A*、二维码识别、统一报告、多订单回归、视觉误差、半径敏感性、类别校验、坐标统一、D6 `estimate_pose()` 与 A04 30 单分层存取回归已通过|

四项冻结接口均已实现并通过测试；A04 分层存取主线入口为 `tools/run_a04_layer_delivery.py` 与 `modules.controller_a04_mission`，`main.py` 保留为 A03 教学演示入口。参数口径：A 整车 `parameters_tote.json`、B `data/b_sensor_spec.json`、C `A04Structure` 三处需同步（`tests/test_controller_a04.py` 已断言 C 侧 670/0.335/500/126/3°）。不要互相覆盖负责文件，接口变更先在组内确认。

## 调用约定

统一类型与转换见 modules/contracts.py。网格使用 grid[y][x]，0 通行、1 障碍。网格坐标为整数 (x,y)，世界原点取地图左下角，行索引沿世界 +y 增长，屏幕显示时需翻转行。cell_to_pose 将格点转换为格中心米坐标。航向以 +x 为零，逆时针为正，单位弧度。图像行方向与世界坐标方向不同。

**坐标系（全组共用一套）**：规划、仿真、控制与报告接口统一用上述世界坐标。A 交付的 `config/a03_map_raw.json` 和订单配置里的 `goal_cell` 是 A03 图像坐标（左上原点 (列,行)），仅作为输入格式；换算只在 `modules/d_a03_planning.py` 的 `load_world_map()` / `a03_image_cell_to_world()` 处做一次，`a03_world_cell_to_image()` 用于回写配置与展示，其余代码不再手工翻转。

**二维码类别**：按 B 的 [D6 三类码规范](docs/D6_三类二维码编码规范.md)，投递目标只用货物码 `AGV-BIN-`（cargo），`LMK-` 为定位、`RACK-` 为货架对准。`decode_qr` 是 D4 冻结接口，类别校验由 `d_visual_gate.verify_delivery_target` 独立包装，经 `config["expected_category"]="cargo"` 启用；A 已将 `config/station_3d.json` 8 点投递码统一为 `AGV-BIN-001`～`AGV-BIN-008`（旧 `STN-` 码保留在 `legacy_stn` 字段供追溯），D 侧 8 点验证、30 单与演示链路均已启用 cargo 类别门控。C 侧链路接入时用 `d_visual_gate.make_delivery_validator(expected_payload)` 生成 `run_mission(identify_validator=...)` 回调，默认即启用 cargo 门控（显式传 `expected_category=None` 可关闭）；D 统一报告在结果含 `cargo_stow_check` / `avoidance` / `a03_r2` 时自动补充 A03-R2 载货姿态与行人避障章节，`a03_r2.arm_pickplace` 存在时另补取放闭环动作链摘要与状态切换门控核对项（摘要化，不整块写入 summary），主线报告不变。

**D6 位姿引导**：`modules/d_pose_guidance.estimate_pose()` 按 B 的 `data/b_sensor_spec.json:pose_guidance`（A03-R2 下视相机标称内参 640×480 / fx=457.0074、读 `LMK-`）独立取四角点并调用 `cv2.solvePnP`，不改 `decode_qr` 冻结结构；`ideal_pose()` / `pose_error()` / `is_pose_valid()` 供带真值回归与视觉对准伺服对接，参数为设计标称、非实物标定。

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

C 联调时参考 `modules/simulation.py`，D 侧 A03 统一任务编排参考 `modules/d_delivery_task.py`。参数变化需同步记录依据。测试已覆盖任务书 T1–T5 的规划、跟踪、视觉与闭环，并补充随机目标导航、失败注入、手算对标与单因素敏感性分析（全量 unittest 全部通过）。物理距离与方向估计、目标高度范围与机构展开包络等仍待 A/B 最终设计后联调。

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

当前主线运动与地图参数统一读取根目录 `parameters.json`（A03 口径：50×40 格、0.20 m/格、膨胀 2 格=0.40 m、轴距 0.37 m、轮距 0.35 m、线速度上限 0.50 m/s、角速度上限 1.0 rad/s、设计加速度 0.30 m/s²、周期 0.05 s、二维码重试 3 次、目标识别率 0.90），依据成员 A 的 AGV-A03 结构与机构设计说明；虚拟激光沿用成员 B 的 [D2 方案](docs/D2_成员B_参数与扰动方案.md)（0.60 m、9 射线、±60°、安全距离 0.20 m），相机规格和 D2 评测范围位于 `data/b_sensor_spec.json`。

历史 D4 菜鸟驿站 20×20 场景（0.10 m/格、R=1、轮距 0.16 m、线速度上限 0.20 m/s）的参数冻结在 `config/station_params.json`，仅供 `modules/station_map.py` 及其配套回归使用，不再作为新场景参数源。

运行彩色路径演示使用 `python demo_astar.py`。视觉评测默认调用 B 的扰动函数，使用 D2 范围。可用 `python evaluate_vision.py --source reference` 运行保留的历史参考实现。详见 [D 模块与 B 方案对齐说明](D模块与B方案对齐说明.md)。

## 历史 D4 室内地图（仅留档）

历史菜鸟驿站场景的旧入口 `legacy_main.py` 已随清理删除；旧场景参数仍冻结在 `config/station_params.json`，相关回归测试由 `station_map.py` 与 `tests/test_map.py` 覆盖。图片沿用室内地表配色（蓝灰=四层存储货架、青绿=取件格口交付柜、橙=入库分拣打包台），橙线为 A* 规划路线，浅红区域为障碍膨胀区。

室内布局与四层投递点分别由 `config/station_map.json`、`config/station_3d.json` 定义；主入口为南侧正中 3 格门洞。多点巡回投递运行 `python tools/run_delivery_mission.py`。
