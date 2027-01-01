# D6 位姿引导｜B（传感与驱动）传感参数与位姿误差评估

> **口径更新（AGV-A04-L 主线，2027-01-01）**：主线为 AGV-A04-L（A03/A03-R/A03-R2 模型已删除）。车头下视相机按
> `data/b_sensor_spec.json:a04.cameras.front_down_camera`（lens=(338,300,0)、**镜高 h=0.30 m**；内参 640×480 / fx=fy=457.0074、HFOV 70° 与 A03-R2 相同；
> 工作距离 0.30 m 见 `A_Cainiao_AGV/parameters_tote.json:cameras.ground_camera`），`pose_guidance.lens_height_above_ground_m` 已为 0.30 m。
> **h=0.30 m 的 100 帧带真值位姿补测集已生成入库：`data/qr_dataset_pose_h030/`，§3 为当前口径**；旧集 `data/qr_dataset_pose/`
> 以整数 box_size=7 px 渲染（隐含深度 0.3109 m）保留作历史对照。下文 A03-R2 安装位（x=545 mm, y=320 mm）与
> `wrist_camera_for_reference`（A03-R2 腕部相机，A04 无此相机）为历史留档，A04 相机分工以 `a04.cameras` 与
> `modules/sensor_model.a04_camera_roles()` 为准。

> 依据：阶段审核老师要求「加二维码地标 + 做视觉位姿引导」（对应任务书 L3，纯软件仿真，
> 严禁 ROS/Gazebo/深度学习）。相机参数已按成员 A 的 **AGV-A04-L Rev.2 落盘模型标称相机**对齐
> （`A_Cainiao_AGV/parameters_tote.json:cameras.ground_camera` 与 `data/b_sensor_spec.json:a04.cameras.front_down_camera`，
> 内参 fx=457.0074 / 640×480 与旧 A03-R2 相同），替代已作废的 `fx=700 / 300×300` 旧假设。
> 所有相机参数为**设计标称基线，非实物标定**；实物模组到位后须棋盘格标定并更新外参。
> 分工：B 负责相机内参/二维码物理边长（`b_sensor_spec.json:pose_guidance`）、带真值位姿的
> 扰动测试集、位姿误差评估与失效边界重定；D 负责 `estimate_pose()`（solvePnP）主函数与视觉对准伺服对接；
> C 负责视觉对准控制；A 已锁定三相机安装与标称内参。

## 1. 相机内参与二维码物理边长（AGV-A04-L 车头下视）

位姿引导 = 下视相机读地面地标码 `LMK-` 解相对位姿。`vision.py` 的 `detectAndDecode`
已返回 `points`（二维码数据区四角像素坐标），D 只需 `points + 相机内参 K + 二维码数据区物理边长
→ cv2.solvePnP` 即解相对位姿，无需换 AprilTag 库。B 补齐 solvePnP 所需全部参数：

| 参数 | 取值 | 来源/说明 |
|---|---|---|
| 相机角色 | `front_down_camera`（车头下视，垂直向下读 `LMK-`） | A `a04.cameras.front_down_camera` + B `sensor_model.a04_camera_roles()` |
| 分辨率 | 640×480，4:3，BGR8 | A 标称 |
| `camera_matrix` fx/fy/cx/cy | 457.0074 / 457.0074 / 320.0 / 240.0 | HFOV 70° 按理想针孔计算（与 A03-R2 相同） |
| `distortion_coeffs` | 全 0 | 设计零基线，非实测畸变 |
| 镜头高 `lens_height_above_ground_m` | **0.30 m**（A Rev.2，lens=(338,300,0)） | `a04.cameras.front_down_camera`；历史允许带 0.30–0.35 m、旧标称 0.32 m 作废 |
| QR 生成（h=0.30 补测集） | version 1、静区 4 模块、**模块 7.254 px**（32× 超采样后最近邻缩放） | 数据区 21 模块 = 152.3 px；整码 29 模块 = 210 px |
| QR 生成（历史 h≈0.32 集） | version 1、box_size 7 px、静区 4 模块 | 数据区 21×7=147 px，隐含深度 0.3109 m |
| `qr_data_side_m` | 0.10 m | 数据区 21 模块物理边长（仿真假设，待实物尺寸确认） |
| `qr_total_side_m` | 0.1381 m | 含 4 模块静区（29/21 × 0.10） |
| `object_points_m` | TL,TR,BR,BL = (±0.05, ±0.05, 0) | 与 `detectAndDecode` 四角顺序一致 |
| `reference_pose` | rvec=0, tvec=(0,0,**0.3109**) | `b_sensor_spec` 保留的**历史参考值**（Z0=fx·0.10/147≈0.311 m，整数 7 px 口径）；h=0.30 补测集真值深度为 **0.3005 m**（见 §3） |

**腕部相机（作业相机，非地面定位主相机，历史留档）**：`WristCameraHead`，640×480、
fx=fy=381.3611、cx=320、cy=240（HFOV 80°），随臂读 `AGV-BIN-` 与 `RACK-`；A04-L 已无此相机（改为下层/载货/下视三相机），
`b_sensor_spec.json:pose_guidance.wrist_camera_for_reference` 仅作历史兼容保留，不适用固定高度位姿基准。

**与旧假设的差异**：旧 `fx=700 / 300×300 / AGV-BIN-` 是 D5 评测图假设，与实车相机不符，已作废；
本轮统一为 640×480 / fx=457.0074 / 下视读 `LMK-`。

## 2. 带真值位姿的扰动测试集

- **当前口径（h=0.30 m）**：`tools/generate_b_pose_dataset.py`（默认 `--lens-height 0.30`、`--output-dir data/qr_dataset_pose_h030`）
  → `data/qr_dataset_pose_h030/`：100 帧 PNG + `labels_pose.csv` + `manifest.json`。
- **历史对照（h≈0.32 m，整数 7 px）**：`data/qr_dataset_pose/`（同样 100 帧，由旧版脚本 box_size=7 生成；保留供 `validate_d_pose_guidance.py` 历史回归）。

复用 D5 的 100 帧扰动配额（亮度 30 / 倾角 35 / 模糊 20 / 遮挡 15）与固定 `seed=42`，
码内容为合法地标码 `LMK-A01`…`LMK-D25`（对应 `classify_qr` 的 `landmark` 类）。
h=0.30 集逐帧写入 `labels_pose.csv`（含 `gt_z_m`、`est_z_m`、`pos_err_m`、`ang_err_deg`、`pose_valid`）与 `manifest.json`：

- **渲染**：模块像素 = fx·(qr_data_side_m/21)/h = 7.254 px（非整数），QR 以 32 px/模块超采样后最近邻缩到 210 px 整码居中贴入 640×480 白底，保持黑白硬边；
- **真值位姿**：无扰动理想几何四角点（旋转扰动按同角度绕 640×480 图像中心旋转）经 solvePnP 求得（h=0.30 集 `gt_z_m=0.3005`）；
- **估计位姿**：扰动图经 `detectAndDecode` 取 `points` 后 solvePnP 求得；
- **位姿误差**：位置误差 = ‖t_est − t_gt‖（m）；角度误差 = 两旋转矩阵夹角（°）；
- **有效性阈值**（沿用任务书到位精度）：位置 ≤ 0.10 m 且 角度 ≤ 5°。

## 3. 评估结果

**h=0.30 m 补测集（`data/qr_dataset_pose_h030/manifest.json`，当前口径）**

| 指标 | 结果 |
|---|---|
| 样本数 | 100 帧（640×480，h=0.30 m，模块 7.254 px） |
| 解码成功率 | 99.0%（99/100） |
| 位姿有效率 | 99.0%（99/100） |
| 最大位置误差 | 0.0032 m（≤0.10 m） |
| 最大角度误差 | 2.861°（≤5°） |
| 解码成功但位姿超阈值 | 0 帧 |
| 真值深度 `gt_z_m` | 0.3005 m（名义 0.30 m，取整前 0.3000） |

分扰动类型（h=0.30）：

| 扰动 | 解码成功率 | 位姿有效率 |
|---|---|---|
| 亮度 P1 | 100.0% | 100.0% |
| 倾角 P2 | 97.1% | 97.1% |
| 模糊 P5 | 100.0% | 100.0% |
| 中心遮挡 | 100.0% | 100.0% |

历史对照（`data/qr_dataset_pose`，整数 7 px / h≈0.32 m）：解码 98.0%、位姿有效 98.0%、最大位置误差 0.0022 m、最大角度误差 3.522°、真值深度 0.3109 m。

## 4. 重定扰动失效边界（识别率 → 位姿有效性）

位姿引导下，失效不再只看「能否解码」，而是「位姿是否在容差内」。按 h=0.30 补测集：

1. **位置维度余量充足**：最大 0.0032 m（3.2 mm），远低于 0.10 m，不是瓶颈。
2. **角度维度有余量**：最大 2.861°（模糊 5 梯度帧），距 5° 阈值余量约 2.1°；角点像素抖动经 solvePnP 放大，仍是位姿引导最敏感指标，
   建议 D/C 对准伺服以此为安全裕度参考。
3. **失效主因仍是解码失败**：h=0.30 集唯一失败为倾角 25° 的 1 帧（1/5）`not_detected`；遮挡 0/8/16 px、亮度 0.55–1.35、模糊 1/3/5 全部解码成功；
   位姿超阈值未独立触发失效（解码成功帧位姿 100% 有效）。
4. **与历史集对比**：h=0.30 像元更大（7.254 vs 7 px），最大位置误差 0.0032 m（历史 0.0022 m），最大角度误差 2.861°（历史 3.522°），
   量级一致，均远优于阈值；两集均为合成渲染＋标称内参，非实拍。

## 5. 工作距离与前倾上限边界

B 侧 D2 规格原 `distance_min/max = 0.15–0.50 m` 为通用识别粗口径；按 `allowed_forward_tilt_from_vertical_down_deg = [0°, 10°]`
定稿边界，已同步写入 `b_sensor_spec.json:pose_guidance.r2_working_distance_boundary`（该表 `nominal_0deg` 为 A03-R2 0.32 m 历史口径；
A04-L 标称改 0.30 m，见下表首行）。

**下视相机（读 `LMK-`）地面覆盖与最远角点斜距**：

| 镜头高 h | 前倾 | 中心工作距离 | 地面覆盖 z×x | 最远角点斜距 | ≤0.50 m |
|---|---|---|---|---|---|
| **0.30 m（A04-L 标称）** | **0°** | **0.3000 m** | **0.4201×0.3151 m** | **0.3987 m** | ✓ |
| 0.32 m（历史 A03-R2 标称） | 0° | 0.3200 m | 0.4481×0.3361 m | 0.4253 m | ✓ |
| 0.35 m | 0° | 0.3500 m | 0.4901×0.3676 m | 0.4651 m | ✓ |
| 0.32 m | 10° | 0.3249 m（中心前移 0.0564 m） | — | 0.4759 m | ✓ |
| 0.35 m | 10° | — | — | **0.5205 m** | ✗ 超限 |

- **前倾上限**：相对竖直向下允许 `0°–10°`（正前倾朝车头 +X 偏转）。
- **边界警示**：`h=0.35 m` 且前倾 `10°` 时最远角点约 **0.5205 m**，超过 `0.50 m` 工作距离上限；
  要全视场保持 ≤0.50 m，前倾 10° 时镜头高须限制在约 **0.336 m** 以下。
- **结论**：下视标称 `h=0.30 m / 前倾 0°` 全视场最远角点 0.3987 m，满足 ≤0.50 m，与 h=0.30 补测集真值深度 0.3005 m 对应；启用前倾须保证 `h ≤ 0.336 m`。
- **腕部相机（读 `AGV-BIN-`/`RACK-`）**：A04-L 无此相机（历史 A03-R2 腕部相机随臂运动、高度非恒定，不适用下视固定高度边界）。

## 6. 组内对接与边界

- **A（结构与机构）**：三相机安装位与标称内参已按 A Rev.2 落地（`a04.cameras`），臂举升/腕部相机不再适用；`STN-` 投递点码已随驿站方案移除，不再要求统一；
  本评估所用的 0.10 m 二维码物理边长仍为仿真假设，实物贴标后需按实尺寸更新。
- **D（软件算法）**：主责 `estimate_pose()`（solvePnP）与视觉对准伺服；直接复用
  `b_sensor_spec.json:pose_guidance` 的 `camera_matrix`/`object_points_m`/`qr_data_side_m` 与
  `classify_qr` 的 `landmark` 分类口径。`modules/d_pose_guidance.ideal_corners()`/`ideal_pose()` 已支持按镜头高 h 的亚像素角点
  重建真值（默认取 `lens_height_above_ground_m`=0.30 m：模块 7.254 px、总边长 210 px、真值深度 0.3005 m；传 `box_size_px=7`
  回退历史整数近似），`tools/validate_d_pose_guidance.py` 默认回归 h=0.30 集（99/100、0.0032 m / 2.861°），
  `--dataset data/qr_dataset_pose` 回归历史 h≈0.32 集（98/100、0.0022 m / 3.522°），两集均逐帧与 B 标签一致。
- **C（控制系统）**：视觉对准控制，以 h=0.30 补测集角度误差最大 2.861° 逼近 5° 阈值作安全裕度参考。
- **B（本文件）**：参数、带真值位姿测试集（h=0.30 补测集 + 历史对照集）、位姿误差评估与失效边界，统一入库可复现。
