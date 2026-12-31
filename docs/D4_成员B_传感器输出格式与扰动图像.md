# D4 成员 B：传感器输出格式冻结与第一批扰动图像

> **历史留档提示（2027-01-01）**：本文记录的是旧基线（历史 D4 菜鸟驿站/校园地图场景：20×20 或 30×30、0.10 m/格、R=1 格、轮距 0.16 m、v_max 0.20 m/s 等），该场景及对应配置已从仓库移除。当前主线为 AGV-A04-L 货架分层存取 Rev.2（50×40 格、0.20 m/格、R=2 格=0.40 m、轴距 0.37 m、v_max 0.50 m/s、a 0.30 m/s²、Lift_Y −210..+1340 mm、Fork_X 0..670 mm、停靠门控 ±80 mm / ≤3°）。下文数值仅作历史追溯，不得套用到当前主线；当前口径见根 `README.md`、`parameters.json` 与 `docs/A04货架分层存取_分工改动清单.md`。

> 阶段：D4 模块初步整合、接口冻结（13:00 前）
> 成员：B（传感与驱动）

## 一、差速参数（正式参数文件）

`parameters.json` 已统一为 B 的 D2 方案，D4 冻结：

| 参数 | 取值 | 单位 |
|---|---|---|
| 轮距 L | 0.16 | m |
| 最大线速度 v_max | 0.20 | m/s |
| 最大角速度 ω_max | 1.0 | rad/s |
| 采样周期 Δt | 0.05 | s |
| 地图分辨率 res | 0.10 | m/格 |
| 膨胀半径 R | 1 | 格 |

## 二、传感器输出格式（D4 冻结）

### 2.1 虚拟障碍检测

`modules/sensor_model.py`：

```python
detect_obstacles(grid, position, heading_rad, range_m, resolution_m, laser_params=None) -> dict
# 返回：
# {
#   "rays": [d0, ..., d8],   各射线障碍距离(m)，未命中为 range_m
#   "min_dist_m": float,     最近障碍距离(m)
#   "bearing_rad": float,    最近障碍相对航向方位角(rad)
#   "hit": bool,             范围内是否存在任意障碍
#   "danger": bool,          最近障碍 < safe_distance_m(0.20m)
# }
obstacle_detected(...) -> bool   # 兼容旧接口，等价于 hit
```

- 坐标约定：`position` 可为格坐标 `(x, y)` 或 `Pose`（米坐标），统一换算为世界米坐标（格中心）后采样，结果一致。
- 激光参数从 `parameters.json` 的 `virtual_laser` 读取（视场 ±60°、9 射线、步长 0.05m、安全距离 0.20m），改配置自动生效。

### 2.2 图像扰动

`modules/image_disturbance.py`：

```python
disturb_image(image, *, seed, brightness=1.0,
              angle_deg=0.0, blur_kernel=1, occlusion_px=0) -> ndarray
```

- 输入 OpenCV BGR/灰度图，输出同尺寸新图，不修改原图。
- `seed` 保证可复现；四类扰动口径与 D 的 `perturb_with_sensor` 一致。

### 2.3 执行器限幅

`modules/actuator.py`：`limit_velocity`、`velocity_to_wheels`、`wheels_to_velocity`，均为模块 C/仿真直接调用。

## 三、第一批扰动图像（D4 产出）

生成脚本：`tools/generate_b_dataset.py`（固定 seed=42，可复现）

产出目录：`data/qr_dataset/`，共 19 张（1 张标准图 + 18 张扰动图）：

| 扰动 | 参数梯度 | 张数 |
|---|---|---|
| 标准图 base.png | 300×300 BGR，二维码居中，4 模块静区 | 1 |
| P1 亮度 | 0.55 / 0.75 / 1.0 / 1.15 / 1.35 | 5 |
| P2 旋转 | −35 / −25 / −15 / 0 / 15 / 25 / 35° | 7 |
| P5 模糊 | 核 1 / 3 / 5 | 3 |
| 中心遮挡 | 0 / 8 / 16 px | 3 |

附 `labels.csv`（逐图扰动类型/参数/种子）与 `manifest.json`（梯度与口径说明）。

> 说明：120 帧完整评测集由 D 的 `evaluate_vision.py` 调用 B 的 `disturb_image` 生成（outputs/vision_sensor，120 帧识别率 98.3%）；本目录为纳入版本库的第一批单因素梯度样本图，供联调与复现核对。

## 四、D4 自检

- [x] 差速参数正式文件冻结
- [x] 传感器输入输出格式冻结（障碍检测、图像扰动、执行器限幅）
- [x] 第一批扰动图像 + 标签表 + 生成脚本
- [x] 64 项单元测试全过，视觉评测 120 帧识别率 98.3%

---

*文档完*
