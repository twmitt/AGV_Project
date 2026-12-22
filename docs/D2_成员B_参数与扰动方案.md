# D2 成员 B：参数确定与摄像头扰动处理方案

> 依据：《项目 B 学生任务书 V2.0》（官方，最高优先级）+ 四人分工与九天进度计划（协作参考）
> 成员：B（传感与驱动）  |  阶段：D2 参数确定、接口设计
> 当日产出：参数依据表、扰动处理方案、B 模块接口字段确认

---

## 一、参数确定与依据（留痕）

老师任务书 2.2 起始参数表未规定轮距、线速度、角速度、采样周期，属团队自定值，须在此留痕并同步 `parameters.json`。以下与 A 在 `feature/map` 分支对齐后的取值一致。

| 参数 | 符号 | 取值 | 单位 | 来源与依据 |
|---|---|---|---|---|
| 地图分辨率 | res | 0.10 | m/格 | 任务书 2.2 基准（模板基线） |
| 膨胀半径 | R | 1（0.10 m） | 格 | 任务书 2.2 基准（障碍膨胀核半径） |
| 轮距 | L | 0.16 | m | 自定：底盘直径约 0.20 m，轮距略小于直径 |
| 最大线速度 | v_max | 0.20 | m/s | 自定：末端低速投递，保证精对准与安全 |
| 最大角速度 | ω_max | 1.0 | rad/s | 自定：约 57°/s，满足原地转向 |
| 采样周期 | Δt | 0.05 | s | 自定：20 Hz 控制周期 |
| 视觉测试集规模 | — | ≥100 | 帧 | 任务书 2.2（固定随机种子，可复现） |
| 目标识别率 | — | ≥90% | — | 任务书 2.3 |
| 到位位置/航向容差 | — | ≤±0.10 m / ≤±5° | — | 任务书 2.2（课件核心指标） |

差速关系（B 提供，C 用于限幅与运动学）：
```
v = (v_R + v_L) / 2      ω = (v_R − v_L) / L
v_L = v − ωL/2           v_R = v + ωL/2
```

> **参数统一提醒**：当前 `main` 分支 `parameters.json` 为框架初值（L=0.30、v_max=0.40、ω_max=1.20、Δt=0.10），A 在 `feature/map` 分支已按上表调整并注明依据。D2 需在组内确认采用哪套并冻结，避免不同成员使用不同版本参数。

---

## 二、摄像头扰动处理方案

采用纯软件仿真：由 `qrcode`/OpenCV 生成投递口二维码标准图，施加扰动模拟相机成像退化，供 D 的 `decode_qr()` 做鲁棒性测试。所有随机扰动由 `seed` 控制，满足老师"模型可复现"铁律。

### 2.1 扰动维度与实现（对齐 `modules/image_disturbance.py`）

| 扰动 | 参数 | 实现方式 | 参数区间 |
|---|---|---|---|
| 亮度 | `brightness` (α) | `cv2.convertScaleAbs(img, alpha=α)` | 0.55 ~ 1.35 |
| 旋转/倾角 | `angle_deg` (θ) | `getRotationMatrix2D` + `warpAffine`，白边填充 | −35° ~ +35° |
| 模糊 | `blur_kernel` (k) | `cv2.GaussianBlur(img, (k,k), 0)` | k ∈ {1, 3, 5} |
| 局部遮挡 | `occlusion_px` | 中心矩形填充白色 | 0 / 8 / 16 px |
| 噪声（扩展） | `sigma` | 高斯噪声，固定 seed | 待 D3/D5 与 D 协商 |

### 2.2 与现有接口的对齐

- 保留 `disturb_image(image, *, seed, brightness=1.0, angle_deg=0.0, blur_kernel=1)` 签名不变；
- 保留 `perturb_image(...)` 兼容旧调用（转发到 `disturb_image`）；
- `evaluate_vision.py` 当前自带扰动实现，联调阶段由 D 与 B 协商切换为调用 B 的 `disturb_image`，统一扰动口径；
- 输出图像尺寸与 D 的评测脚本一致（300×300，二维码白边 4 模块）。

### 2.3 失效边界假设（供 D6 单因素敏感性扫描）

亮度 α < 0.5 或 > 1.5、|θ| > 25°、模糊核 k ≥ 5、遮挡覆盖定位角时识别率下降；具体阈值由 D5/D6 实测确定。

---

## 三、B 模块接口字段确认（D2 统一接口）

坐标系与单位遵循 `modules/contracts.py`：x 为列、y 为行，θ 逆时针为正（弧度），距离米、时间秒，图像为 OpenCV BGR。

| 函数 | 所属文件 | 输入 | 输出 | 状态 |
|---|---|---|---|---|
| `limit_velocity` | `actuator.py` | `command: Velocity`, `max_v`, `max_omega` | `Velocity`（限幅后） | 已实现，需核对 |
| `disturb_image` | `image_disturbance.py` | `image`, `seed`, `brightness`, `angle_deg`, `blur_kernel` | 扰动后图像 ndarray | D3 实现 |
| `perturb_image` | `sensor_model.py` | `image`, `seed`, `brightness`, `angle_deg` | 转发 `disturb_image` | 保留兼容 |
| `obstacle_detected` | `sensor_model.py` | `grid`, `position`, `heading_rad`, `range_m`, `resolution_m` | `bool`（前方是否有障碍） | D3 实现 |

传感模块参数（轮距、速度上限、采样周期、障碍检测范围）统一从 `parameters.json` 读取，不写死在代码里。

---

## 四、D2 自检

- [x] 差速执行器参数与依据留痕（第一节）
- [x] 摄像头扰动处理方案（第二节）
- [x] B 模块接口字段确认，供 D4 冻结（第三节）
- [ ] 扰动函数与障碍检测代码实现 → D3
- [ ] 100 帧扰动测试集生成 → D5

---

*文档完*
