# 视觉引导 AGV 包裹投递机器人

纯 Python + OpenCV 二维栅格仿真。任务书 L1 为必做，L2/L3 为选做。当前主线为成员 A 的 AGV-A03 场景（50×40 格、0.20 m/格、R=2 格=0.40 m），`parameters.json` 为全组 A03 参数源；历史 D4 菜鸟驿站 20×20 场景参数冻结在 `config/station_params.json`。

## 快速开始

使用 Python 3.10+，在项目根目录运行

```powershell
python -m pip install -r requirements.txt
python main.py
python -m unittest discover -s tests -v
python evaluate_vision.py --frames 120 --seed 42
```

`python main.py` 运行 A03 教学演示，自动在 `outputs/unified_delivery/` 写出彩色路线图、轨迹图、逐点障碍掩码、汇总指标与 `report.md`。D 侧专项回归入口：

```powershell
python tools/validate_d_multi_order.py
python tools/validate_d_visual_error.py
python tools/validate_d_radius_sensitivity.py
```

需指定订单配置与二维码图像时使用 `python main.py --config <json> --cargo-image <png> --arrival-image <png>`；`python main.py --demo` 等价默认教学演示。

## 分工与文件

|成员|负责文件|工作|
|---|---|---|
|A 结构|modules/map_model.py|实现地图膨胀，补充窄通道与死胡同测试|
|B 传感与驱动|modules/sensor_model.py|实现图像扰动，核对限幅和参数依据|
|C 控制|modules/controller.py、state_machine.py、simulation.py|实现跟踪、核对状态机并完成闭环联调|
|D 软件算法|modules/astar.py、vision.py、evaluate_vision.py、tests/|维护 A*、二维码识别、视觉评测和敏感性分析|

现有状态机、运动学和限幅提供参考实现，负责成员需自行核对、测试并提交。main.py 是入口，parameters.json 是公共参数。不要互相覆盖负责文件。接口变更先在组内确认。

## 调用约定

统一类型与转换见 modules/contracts.py。网格使用 grid[y][x]，0 通行、1 障碍。网格坐标为整数 (x,y)，世界原点取地图左下角，行索引沿世界 +y 增长，屏幕显示时需翻转行。cell_to_pose 将格点转换为格中心米坐标。航向以 +x 为零，逆时针为正，单位弧度。图像行方向与世界坐标方向不同。

**坐标系（全组共用一套）**：规划、仿真、控制与报告接口统一用上述世界坐标。A 交付的 `config/a03_map_raw.json` 和订单配置里的 `goal_cell` 是 A03 图像坐标（左上原点 (列,行)），仅作为输入格式；换算只在 `modules/d_a03_planning.py` 的 `load_world_map()` / `a03_image_cell_to_world()` 处做一次，`a03_world_cell_to_image()` 用于回写配置与展示，其余代码不再手工翻转。

**二维码类别**：按 B 的 [D6 三类码规范](docs/D6_三类二维码编码规范.md)，投递目标只用货物码 `AGV-BIN-`（cargo），`LMK-` 为定位、`RACK-` 为货架对准。`decode_qr` 是 D4 冻结接口，类别校验由 `d_visual_gate.verify_delivery_target` 独立包装，经 `config["expected_category"]="cargo"` 启用；库内 8 点投递的 `STN-` 码待 A 统一后再接，暂不启用以免误拒。

- map_inflate(grid, radius=1) 返回新二维地图，膨胀区为 1。需约定膨胀核及边界处理，并验证机器人半径。
- astar_plan(grid, start, goal, output_csv=None) 返回含起终点的格点列表，无路返回空列表。采用四邻域与曼哈顿距离。
- track_step(pose, path, waypoint_index, resolution_m, dt_s, max_v, max_omega, goal_theta_rad=0) 返回 TrackResult，包含速度、路点索引和到达标志。到达时位置误差不超过 0.10 m，航向误差不超过 5°。
- decode_qr(image) 接受 OpenCV 图像或图片路径，返回 success、content、reason。
- limit_velocity(command, max_v, max_omega) 返回限幅后的 Velocity。perturb_image(image, seed=..., brightness=..., angle_deg=...) 由 B 实现。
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

C 联调时参考 modules/simulation.py。未完成的函数会抛出 NotImplementedError，请在保留签名的情况下实现函数体。参数变化同步记录依据。测试至少覆盖任务书 T1–T5，补充随机目标导航、失败注入、手算对标和单因素敏感性分析。当前评测脚本仅覆盖视觉扰动，其他验收数据仍需组员补齐。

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

历史菜鸟驿站入口为 `python legacy_main.py`（支持 `--map station`、`--map baseline`、`--mission --image`），输出位于 `outputs/astar_path.png` 和 `outputs/path.csv`。图片沿用室内地表配色（蓝灰=四层存储货架、青绿=取件格口交付柜、橙=入库分拣打包台），橙线为 A* 规划路线，浅红区域为障碍膨胀区。

室内布局与四层投递点分别由 `config/station_map.json`、`config/station_3d.json` 定义；主入口为南侧正中 3 格门洞。多点巡回投递运行 `python tools/run_delivery_mission.py`。
