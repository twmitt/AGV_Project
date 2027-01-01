# B 传感与驱动｜AGV-A04 货架分层存取标定与接口说明（B1–B5）

> 依据：《A04 货架分层存取_分工改动清单.docx》§0.3/§0.4 与 B1–B5；
> **A Rev.2（2026-12-31，`A_Cainiao_AGV/outputs/solidworks_tote_v2/a04_handoff.json` schema
> `A04-LAYER-REV2-2026.12.31`、`a04_motion_schedule.csv`、`docs/AGV-A04L_货架分层存取改造说明.md`）**；
> `modules/controller_a04.py` 的 `A04Structure`。
>
> 本文件是 B 侧对 B1–B5 的落地说明；全部数值登记在 `data/b_sensor_spec.json:a04`，
> 代码在 `modules/sensor_model.py`（B1–B4）、`modules/actuator.py`（B5），
> 识别率数据集由 `tools/generate_b_a04_dataset.py` 生成到 `data/qr_dataset_a04/`。
>
> **边界**：相机内参、景深与安装位置均为**设计标称基线**，不是实物标定；识别率是
> 标称几何透视投影 + D2 扰动模型经 OpenCV `QRCodeDetector` 的仿真实测，不是实物相机实测。
> 本文件不修改 D4 冻结的 `decode_qr` 返回结构、不改公共参数与 A/C/D 文件。

---

## 0. 坐标与基线（与 A/C 统一）

- 车体坐标（mm）：x 前向、y 向上、z 侧向，原点为车体中心地面投影；停靠时车中心到货架前立面 **x=+500 mm**，层口牌/层口码中心 **x=+480 mm**（凸出层口 20 mm）。
- 场景沿用 A 包：50×40 格、0.20 m/格、R=2 格（0.40 m）、六层 L1–L6、层高 0.30/0.60/0.90/1.20/1.50/1.80 m、层净高 270 mm。
- **A Rev.2 变更（已同步本文件/规格/代码）**：**层深 500 mm**（旧 400 作废；叉槽贯通 500、中心 z=±80、宽 34）、**Fork_X 0…670 mm 两级同步 390+280**（旧 600 作废）、lift 行程 **−210…+1340 mm**（清单 −180、首版 −200 作废；含 L1 落箱 −190 / 叉唇让位位 −204，下限留 6 mm 余量）、车体含地面相机收拢外廓 **672×418 mm**（半对角线 395.7 mm < 400 mm）、停靠门控容差 **80 mm / 3°**（与 D 侧 `dock_face_tol_m=0.08`、`heading_tol_deg=3.0` 统一）。
- 落箱余量 δ=20 mm，料箱底初始高 490 mm：**扫码/伸叉位 lift_scan = H + 20 − 490 = H − 470 mm**，落箱位再降 20 mm = H − 490 mm。
- 下层相机初始镜头 (210, 486, −147) mm，随托台升降：到位时 **镜头 y = 486 + lift = H + 16 mm**。

---

## 1. B1 下层相机扫层口码标定（`lower_layer_camera`）

### 1.1 逐层扫码位几何（L1–L6）

所有层满足同一几何关系：码心在镜头下方 16 mm、前距 270 mm，所以**六层完全同构**，
一组内参/景深标定即可覆盖 L1–L6（固定下俯 3.39° 时码心正落图像中心；若相机保持 A04 实体的
水平 +X 光轴，则码心落在图像中心上方约 32.8 px 处，仍在视场内）。

| 层 | 层高 H/mm | 扫码位 lift_scan/mm | 落箱位 lift_release/mm | 镜头 y/mm | 层口码中心/mm | 水平距/mm | 垂直偏置/mm | 斜距/mm | 下俯角/° | 模块像素/px |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|
| L1 | 300 | −170 | −190 | 316 | (480, 300, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |
| L2 | 600 | +130 | +110 | 616 | (480, 600, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |
| L3 | 900 | +430 | +410 | 916 | (480, 900, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |
| L4 | 1200 | +730 | +710 | 1216 | (480, 1200, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |
| L5 | 1500 | +1030 | +1010 | 1516 | (480, 1500, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |
| L6 | 1800 | +1330 | +1310 | 1816 | (480, 1800, −147) | 270 | 16 | 270.47 | 3.39 | 6.34 |

- 斜距 `sqrt(270²+16²)=270.47 mm` 落在 0.15–0.50 m 工作距离内；下俯 `atan(16/270)=3.3913°`（清单写"约 3.4°"）。
- 逐层取值由 `modules/sensor_model.layer_scan_geometry(layer)` 按公式实时计算，`b_sensor_spec.json` 的表只作登记并有一致性单测。

### 1.2 FOV、景深与二维码像素（设计标称）

| 项 | 取值 | 依据 |
|---|---|---|
| 分辨率 / 色彩 | 640×480 BGR | 沿团队相机口径 |
| 内参 | fx=fy=554.2563，cx=320，cy=240 | HFOV=60° 理想针孔（`320/tan30°`） |
| 视场 | HFOV 60.0°、VFOV 46.83° | 4:3 |
| 扫码距处覆盖 | 312.3 mm（横）× 234.2 mm（竖） | 可完整覆盖 ≥100×100 mm 层口牌 |
| 镜头模型 | 像元 3.0 µm、f=1.6628 mm、F/2.0、弥散圈 1.5 px（4.5 µm）、对焦 270.47 mm | 设计假设 |
| 景深 | **0.144–2.164 m** | 薄透镜公式，覆盖 0.15–0.50 m 工作距离与 270.5 mm 对焦 |
| 层口码 | QR v1、纠错 M、静区 4 模块、**数据区 65 mm**（总边 89.76 mm，模块 3.095 mm） | 模块 6.34 px ≥ 4 px 下限，100×100 mm 牌可容纳 |
| 码面四角像素 | 约 (227.9,180.7)…(412.1,365.0) | 六层相同，均在 640×480 内 |

### 1.3 识别率实测（`data/qr_dataset_a04/`）

按 1.1/1.2 的真实 3D→像素透视投影渲染层口码（不是平面贴图），再调用
`modules.image_disturbance.disturb_image` 施加 D2 四类扰动（亮度 0.55–1.35、平面旋转 ±35°、
高斯模糊 k=1/3/5、中心遮挡 0/8/16 px），固定 seed=42；6 层 ×（清晰 1 + 扰动 18）= **114 帧**。

| 层（码内容） | 内容匹配 | 识别率 |
|---|---:|---:|
| L1 `RACK-A1-L1` | 18/19 | 94.7% |
| L2 `RACK-A2-L2` | 18/19 | 94.7% |
| L3 `RACK-A3-L3` | 18/19 | 94.7% |
| L4 `RACK-B1-L4` | 18/19 | 94.7% |
| L5 `RACK-B2-L5` | 18/19 | 94.7% |
| L6 `RACK-B3-L6` | 18/19 | 94.7% |
| **合计** | **108/114** | **94.7%（≥90% 目标）** |

按扰动类型：清晰 6/6、亮度 30/30、旋转 42/42、模糊 18/18、**中心遮挡 12/18（66.7%）**。
失效边界：6 帧失败全部是 **16 px 中心遮挡**（每层 1 帧，`decode_failed`），即遮挡覆盖到
定位图形/数据区时失效；其余梯度全部通过。经 `verify_fork_code` 复核，108 帧通过帧与内容匹配帧完全一致。
失败帧逐条记录在 `summary.json:layer_camera.failed_frames`。

---

## 2. B2 新增相机与安装包络（`inward_cargo_camera`、`front_down_camera`）

### 2.1 四相机分工总表

| 相机 | 状态 | 安装（车体 mm） | 光轴 | 目标/距离 | 读码类别 | 视场/覆盖 | 工作距离 |
|---|---|---|---|---|---|---|---|
| `lower_layer_camera` | A04 既有 | 随托台升降，镜头初始 (210, 486, −147)；到位 y=H+16 | 水平 +X，相对码心下俯 3.39° | 层口牌中心 (480, H, −147)，斜距 270.47 | 仅 `shelf`（RACK-*） | HFOV 60°/VFOV 46.8°，312×234 | 0.144–2.164 m 景深 |
| `inward_cargo_camera` | **新增（Rev.2 载货相机，随二级叉）** | TransferFork 二级滑架：center (−280, 537, 0)、**镜头 (−263, 537, 0)**，随叉平移 0…670（`lens_x = fork_x − 263`，全伸 +407） | 水平 **+X**（yaw 0°、pitch 0°），正对料箱后向码面 | 料箱后壁 **x=−68、码心 (−68, 537, 0)**，斜距恒 **195 mm**；料箱在叉上任意叉位 0…670 可见，落箱后不可见 | 仅 `cargo`（AGV-BIN-*） | HFOV 60°/VFOV 46.8°，覆盖 225×169；可见 y 452.6…621.4；**模块 6.77 px**（旧斜视 5.07） | 景深 0.120–0.526 m；全伸镜头距层板前缘名义 93 mm、前冲 75 后 18 mm |
| `front_down_camera` | **新增（Rev.2 车头下视）** | ToteFrame 前部固定：center (338, 317, 0)、**镜头 (338, 300, 0)**，不随托台/叉移动 | 竖直向下，俯角 90° | 地面 LMK-*，**镜头高 0.30 m** | 仅 `landmark`（LMK-*） | HFOV 70°/VFOV 55.4°，地面覆盖 **0.420×0.315 m**（A 标称约 0.42×0.32）；足迹 x 180.45…495.55、z ±210.06 | 0.15–0.50 m，最远角斜距 0.399 m；模块 7.25 px |
| `top_camera` | A 既有预留 | 托台顶部 (210, 776+lift, −147) | +X 无俯仰 | 更高层预留（L6 需下压 48.58°） | 无（B 不分配读码） | — | — |

### 2.2 载货相机（B2①，A Rev.2）识别率

货物码 `AGV-BIN-001/002/003` 贴在**料箱后向码面**（Tote 后壁平面 x=−68，法向 −X，Tote 后壁 y 490..700、z −92..92），
叉 0 时码心 **(−68, 537, 0)**，数据区 50 mm（总边 69.05 mm）。码心取光轴高度 537 而不是料箱面几何中心 595：
195 mm 处竖直半视场 84.4 mm（可见 y 452.6…621.4），码心放 595 会偏轴 +58 mm 使码顶超出视场上沿；放 537 时
码面 y 502.5…571.5、z ±34.5 全部在 Tote 后壁内且在 640×480 视场中央（四角约 (221.9,141.9)…(418.1,338.1)）。

按正对 195 mm 几何透视投影渲染，3 码 × 19 帧 = **57 帧**，同样施加 D2 四类扰动：
**解码 57/57、内容匹配 57/57（100%）**，含遮挡 16 px 9/9；模块 6.77 px（≥4 px）。
相机装在二级叉随叉平移（镜头 x = fork_x − 263、料箱后壁 x = fork_x − 68，相对距离恒 195 mm）：
料箱在叉上时任意叉位 0…670 均可读（`verify_cargo_identity(..., fork_x_mm=…)`）；落箱后料箱留在层板
（`tote_on_fork=False`）或叉位越界时返回 `cargo_not_in_view`。

### 2.3 车头下视相机（B2②，A Rev.2）

内参沿用 D6 位姿引导口径（fx=fy=457.0074、HFOV 70°、俯角 90°、QR 数据区 0.10 m、静区 4 模块），
A Rev.2 安装位改为 **镜头 (338, 300, 0)、h=0.30 m**，并在车体总装中外伸到 x≤352（含相机外廓 672×418）。
地面覆盖精确值 **0.420×0.315 m**，车体坐标足迹纵向 x∈[180.45, 495.55] mm、横向 z∈[−210.06, +210.06] mm；
最远角斜距 0.399 m ≤ 0.50 m。**静区复核**：数据区 100 mm（21 模块）+ 两侧各 4 模块静区 = 总边 138.1 mm，
地面成像 210.4 px（中心距 0.30 m 时模块 7.25 px），在 640×480 视场与 420×315 mm 覆盖内均有余量，静区不被裁切。
识别率已按 h=0.30 m 补测：`data/qr_dataset_pose_h030` 100 帧（`tools/generate_b_pose_dataset.py --lens-height 0.30`，模块 7.254 px、数据区 152.3 px、真值深度 0.3005 m）
**解码 99/100、位姿有效 99/100**（最大位置误差 0.0032 m、最大角度误差 2.861°；唯一失败为旋转 25° 的 1 帧未检出 `not_detected`）。
历史 h≈0.32 m 近似集 `data/qr_dataset_pose`（整数 7 px 渲染，98/100、0.0022 m / 3.522°）保留作对照，规格 `a04.cameras.front_down_camera.recognition` 已指向新集。

### 2.4 安装包络审计（`a04_camera_envelope_audit()`，A Rev.2）

货叉+料箱运动包络：**x −310…890、y 458…700、z −100…100 mm**（两级叉 0…670 与料箱随动）；
收拢外廓：**x −320…352、y 0…2136、z ±209 mm**（672×418）。托台/车架相机要求包络外净距 ≥20 mm；
**载货相机装在二级叉属运动包络本体**，改为校核收拢在包络内、全伸镜头 x=407 距层板前缘名义 93 mm / 前冲 75 后 18 mm（>0 不碰）：

| 相机 | 镜头 (mm) | 到运动包络净距/mm | 判定 |
|---|---|---:|---|
| `lower_layer_camera` | (210, 486, −147) | 47（z 向） | 通过（包络外） |
| `inward_cargo_camera` | (−263, 537, 0) | 0（装在二级叉运动体上） | 通过（收拢在包络内；全伸距层板前缘 93/18 mm >0） |
| `front_down_camera` | (338, 300, 0) | 158（托台下沿 y=458 以下） | 通过（且 x=338 ≤ 收拢前缘 352） |
| `top_camera` | (210, 776, −147) | 89.4 | 通过 |

---

## 3. B3 三类码贴码位置（与 D6 口径一致，A04 增补）

| 类别 | 前缀 / 格式 | 贴附位置（车体 mm） | 尺寸 | 读取相机 | 作用 | 是否投递目标 |
|---|---|---|---|---|---|---|
| 地标码 | `LMK-<区域字母><2位序号>`，如 `LMK-A01` | 地面 y=0，停靠通道/对接点附近（下视相机地面视场：车体系 x 180.5…495.5、z ±210.1；相对镜头 x ±157.5、z ±210.1） | 数据区 100 mm（总边 138.1 mm） | `front_down_camera` | 定位/位姿解算 | 否 |
| 货架/层口码 | `RACK-<排 A/B><组 1–3>-L<层 1–6>`，如 `RACK-A1-L6` | 各层口朝 AGV 前立面层口牌（法向 −X），中心 **(480, H, −147)**，H=300…1800，每层一块；牌面 ≥100×100 | 数据区 65 mm（总边 89.76 mm） | `lower_layer_camera` | 层位对准 + 伸叉前目标格口码校验 | 否 |
| 货物码 | `AGV-BIN-NNN`，如 `AGV-BIN-001` | **料箱后向码面（法向 −X）**，叉 0 时码心 **(−68, 537, 0)**（随叉平移 +fork_x，相对镜头恒 195 mm）；Tote 后壁 y 490..700、z −92..92，面宽 184、高 210 | 数据区 50 mm（总边 69.05 mm） | `inward_cargo_camera` | 确认包裹身份 | **是（唯一投递目标）** |

**不串码规则**：`camera_for_payload(content)` 用 `vision.classify_qr` 分类后只路由到允许该类别的相机；
`verify_code` 若传入的 `expected_category` 不在该相机 `allowed_categories` 中直接判
`camera_role_mismatch`。层口相机只认 `shelf`，若读到 `AGV-BIN-*` 判 `category_mismatch`，不因内容非空放行。

---

## 4. B4 伸叉前目标格口码内容校验接口

入口（`modules/sensor_model.py`，不改 `decode_qr` 返回结构）：

| 函数 | 用途 | 关键参数 | 返回要点 |
|---|---|---|---|
| `verify_fork_code(image, expected_code, *, expected_category="shelf", camera="lower_layer_camera", layer=None, lift_mm=None, at_scan_position=None)` | **伸叉前总入口**：先判在扫码位，再判码内容 | `layer`+`lift_mm`（按 `lift=H−470`、容差 ±5 mm 判扫码位）或 `at_scan_position` | `ok`、`reason`、`content`、`category`、`qr_success`、`decoded`、`in_scan_position`、`position_checked`、`required_lift_mm`、`lift_mm`、`wrong_code`、`not_detected`、`not_at_scan_position`、`category_mismatch`、`camera_role_mismatch`、`flags`（上述 5 个布尔标志汇总） |
| `ForkContentGate(expected_code, *, expected_category="shelf", camera="lower_layer_camera", max_failures=3)` | 校验门 + 连续失败计数（对接 C 的重试/SAFE_STOP） | `.evaluate(image, layer=, lift_mm=)` | 在 `verify_fork_code` 结果上追加 `allow_fork`、`failures`、`max_failures`、`safe_stop_required`（连续失败 ≥3 时为 True；通过即清零） |
| `verify_cargo_identity(image, expected_code, *, fork_x_mm=0.0, tote_on_fork=True)` | 载货相机读货物码 `AGV-BIN-*` | 货叉位置（0…670）/料箱是否在叉上 | 同 `verify_code`，并含 `cargo_in_view`、`tote_on_fork`；料箱不在叉上或叉位越界时 `reason="cargo_not_in_view"` |
| `verify_landmark_code(image, expected_code=None)` | 下视相机读 `LMK-*` | 目标可省略 | 同 `verify_code`，`expected_code=None` 时只要求读到合法 `landmark` |
| `verify_code(image, expected_code, *, expected_category, camera)` | 单帧通用内容/类别/相机分工核对 | — | 同上（无位置字段） |

**验收语义**：仅当 `success && content == expected_code && category == expected_category`
时 `ok=True`；否则 `ok=False` 且对应标志置位：

| 情形 | reason | 标志 |
|---|---|---|
| 内容正确且类别/相机匹配 | `ok` | 全 False |
| 扫到别的码（如相邻层 `RACK-A1-L5` 期望 `RACK-A1-L6`） | `wrong_code` | `wrong_code=True` |
| 未检测/无法解码（空白、遮挡失效） | `not_detected` / `decode_failed` | `not_detected=True` |
| 未升到扫码位（`|lift − (H−470)| > 5 mm`） | `not_at_scan_position` | `not_at_scan_position=True`（且不进入解码） |
| 层口相机读到货物码等跨类码 | `category_mismatch` | `category_mismatch=True` |
| 期望类别不属于该相机 | `camera_role_mismatch` | `camera_role_mismatch=True` |
| 期望码为空 | `empty_expected` | 全 False |

**推荐调用时序**（与清单 §0.4 一致）：`RAISE` 到扫码位 → `ForkContentGate.evaluate(image, layer=目标层, lift_mm=当前 lift)` →
`allow_fork=True` 才允许 `FORK` 伸叉；`False` 时本次计 1 次失败且禁止伸叉，连续 3 次 `safe_stop_required=True` 进 `SAFE_STOP`；
成功一次清零。C 侧如用 `A04TaskController` 对接，层口码内容应按 D6 用 **`RACK-<排><组>-L<层>`、
`expected_category="shelf"`、`camera="lower_layer_camera"`**（当前 C 的 `A04TaskController` 默认
`expected_qr="AGV-BIN-001"`、policy 写 `expected_category='cargo'`，与清单 B3"层口码只作对准、不串码"
不一致，需 C 侧确认后改传 `RACK-*`；B 接口对 `expected_category` 开放，不阻塞联调）。

---

## 5. B5 执行器与限位（`modules/actuator.py:A04Actuator`）

### 5.1 行程、速度与加速度限幅（`data/b_sensor_spec.json:a04.actuator`）

| 轴 | 口径（A Rev.2） | 实现行程 | 速度上限 | 加速度上限 | 限位开关 | 依据 |
|---|---|---|---|---|---|---|
| `Lift_Y` | −210…+1340 mm | **−210…+1340 mm** | 0.3305 m/s | 0.50 m/s² | 下限 −210、上限 +1340（容差 ±2 mm） | `a04_handoff.json:lift` 明确 −210..1340，含 `clear_targets_mm`（L1 落箱 −190 / 让位 −204 … L6 落箱 1310 / 让位 1296）；速度沿用旧 Motion 330.5 mm/s（Rev.2 RAISE 3.2 s/430 mm 峰值约 201.5 mm/s，保守保留未复标）；加速度为设计假设 |
| `Fork_X` | **0…670 mm（两级 390+280）** | **0…670 mm** | **0.335 m/s** | **0.335 m/s²** | 缩回 0、伸出 +670（容差 ±2 mm）；两级到位 Stage1=390、Stage2 相对=280 | A Rev.2 Motion FORK 4.0–7.0 s 走完 670 mm（3.0 s，反算峰值 Fork 334.9 / Stage1 194.9 / Stage2 140 / 139.9 mm/s）；梯形 v=0.335、a=0.335 时 0→670 恰为 d/v+v/a=3.0 s |

> **行程冲突已随 Rev.2 关闭（2027-01-01 叉唇让位修正后下限改 −210）**：A Rev.2 `a04_handoff.json` 明确 `lift.min_mm=−210 / max_mm=1340`，
> 清单旧值 −180、首版 −200 作废；`doc_travel_mm` 与 `travel_mm` 统一为 [−210, +1340]。L1 落箱位 −190、叉唇让位位 −204（落箱位再降 14 mm = 叉唇高 12 + 余量 2，叉唇顶低于层板顶 2 mm），下限 −210 给让位位留 6 mm 余量。
> 单测 `test_l1_release_position_reachable` 固化了「落箱位 −190 与让位位 −204 均可达、不钳位、不触发下限位」。
>
> **两级叉分配口径（与 C 对齐）**：`Fork_X` 为总行程轴，按行程比例同步：`Stage1_X = 390/670 × Fork_X`（相对托台）、
> `Stage2_X_relative = 280/670 × Fork_X`（相对一级）、`Stage2_X_absolute = Fork_X`（A Motion“一级 +390、二级绝对 +670”）。
> `command_fork()` / `status()` 返回 `fork_stage_positions_mm` 与 `fork_stage_limit_switches`；C 侧 `A04Structure`
> 只需回填 `fork_stroke_mm=670、shelf_depth_mm=500、slot_length_mm=500、docking_heading_tol_deg=3.0`，无需改 B。

### 5.2 速度/加速度限幅与限位行为

- 梯形/制动曲线：接近目标按 `v ≤ sqrt(2a|e|)` 减速；每步 `|Δv| ≤ a·dt`；目标越界先钳位并记录
  `clamped=True`、`faults` 增加 `limit_lift_lower/upper`、`limit_fork_extended/retracted`。
- 限位开关状态 `status()["limit_switches"]`：`lift_lower`、`lift_upper`、`fork_retracted`、`fork_extended`；
  到达对应极限时命令返回 `limit_hit="lower"/"upper"`。
- `command_fork(..., gate_open=False)` 时**禁止前伸**（返回 `rejected_reason="fork_gate_closed"`），但允许收回；
  可将 B4 的 `allow_fork` 直接传入 `gate_open`，与 C 的 `FORK` 门控一致。
- 防坠制动 `anti_fall_brake`：急停或断电即抱闸（默认 `True`）；正常上电且未急停释放。
  B 只输出状态，制动力/制动距离校核属 A 力学范围。
- 急停 `set_estop(True)`：两轴速度与指令清零、防坠抱闸、`command_*` 一律拒绝（`estop_active`），
  `status()["allow_drive"]`/`allow_fork_extend` 为 False；`reset_estop()` **要求先回 STOW（货叉 0、托台 0）**
  且已上电，否则返回 `(False, "not_stowed")`——对应 C5「复位回 STOW 后才允许恢复运行」。
- `status()` 还提供 `stowed`、`allow_drive`、`allow_fork_extend`、`in_travel`、`axis_positions_mm`、`faults`，
  供 C 的 C3/C4 门控与 D 的证据帧直接引用。

### 5.3 调用示例

```python
from modules.actuator import A04Actuator
from modules.sensor_model import ForkContentGate, verify_fork_code

act = A04Actuator()
gate = ForkContentGate("RACK-A1-L6", expected_category="shelf")
# C: RAISE 到 L6 扫码位（lift = 1800 - 470 = 1330）
for _ in range(200):
    if abs(act.lift_mm - 1330.0) < 1e-6:
        break
    act.command_lift(1330.0, 0.05)
# C: 伸叉前内容校验（位置 + 内容 + 类别 + 相机分工）
check = gate.evaluate(image, layer="L6", lift_mm=act.lift_mm)
# check["allow_fork"] 为 True 才允许伸叉；连续 3 次失败 gate 给出 safe_stop_required=True
res = act.command_fork(670.0, 0.05, gate_open=check["allow_fork"])
print(act.status()["limit_switches"], act.status()["fork_stage_positions_mm"],
      act.status()["anti_fall_brake"])
```

---

## 6. 交付给 C/D 的接口与复现

**B → C/D 交付物**

| 交付内容 | 位置 |
|---|---|
| 三相机标定参数、FOV/景深/俯仰/覆盖、贴码坐标 | `data/b_sensor_spec.json:a04`（`cameras` / `code_placement` / `camera_envelope`） |
| 标定计算与几何查询 | `modules/sensor_model.py`：`lower_camera_calibration()`、`layer_scan_geometry(layer)`、`cargo_camera_geometry()`、`down_camera_geometry()`、`a04_camera_roles()`、`camera_for_payload()`、`a04_camera_envelope_audit()` |
| 码内容校验接口 | `verify_code`、`verify_fork_code`、`verify_layer_code`、`verify_cargo_identity`、`verify_landmark_code`、`ForkContentGate` |
| 执行器限幅/限位/状态 | `modules/actuator.py`：`A04Actuator`、`a04_actuator_spec()`、`load_a04_actuator_spec()` |
| 虚拟相机帧源与订单层口码映射 | `modules/a04_camera_feed.py`：`SyntheticA04CameraFeed`、`default_plate_code`、`layer_from_height_m`、`plate_code_for_order` |
| 识别率实测与数据 | `data/qr_dataset_a04/`（171 帧 + `labels.csv` + `summary.json`）、`tools/generate_b_a04_dataset.py` |
| 任务流接线（B4/B5 → C 七相位） | `modules/controller_a04.py`（`A04TaskController(layer_code=, camera_feed=, actuator=)`）、`modules/controller_a04_mission.py`（`run_a04_mission(rack=, layer_code=, camera_feed=)`）、字段 `data/b_sensor_spec.json:a04.mission_wiring` |
| 单元测试 | `tests/test_sensor.py`（57 项：A04 标定/相机几何/包络/内容校验/执行器 670 两级/数据集一致性）+ `tests/test_a04_flow_wiring.py`（15 项：门控接线/订单映射/C 发 670 验收/端到端任务） |

**复现**

```powershell
python tools/generate_b_a04_dataset.py       # 重新生成 171 帧、labels.csv、summary.json
python -m unittest tests.test_sensor -v      # B 侧标定/校验/执行器测试
python -m unittest discover -s tests         # 全量回归
```

**已关闭（原「仍需组内确认」项，2027-01-01 按最新 main 复核）**

- **A**：① 对接格重枚举 —— D 已完成：30 单 30 个不同 `goal_cell`/`shelf_cell`，覆盖六组货架 L1–L6（`config/d_orders_30.json`，候选 60 格）；② 载货相机码面 y=537 —— A 的 `a04_handoff.json:cameras.cargo_camera` 已确认 `code_at_y537_fits_tote_rear_wall=true`、`fork_obstruction=false`；③ 三相机安装 / 括号与外伸 x=352 的 672×418 外廓 —— A 已入总装并重绘 A 侧图（`560c142`）；④ 叉唇让位 14 mm —— A `motion.phases.LOWER` 已注明“降 34 mm：20 落箱 + 14 让位”，Motion 14.0 s / 141 帧已重解留档。
- **C**：`A04Structure` 已回填 `fork_stroke_mm=670`、`shelf_depth_mm=500`、`slot_length_mm=500`、`docking_distance_tol_mm=80`、`docking_heading_tol_deg=3.0`、收拢 672×418；`retrieve` 的 `RAISE` 已停 `H−470` 扫码，`FORK` 先降到让位位 `H−504` 再入槽。
- **B**：A04 三相机与贴码位、D6 位姿参数已按 A Rev.2 标称对齐，`data/b_sensor_spec.json:a04.rev2_sync.open_with_C` 已置“已关闭”。

**仍未验证 / 边界**

1. **D**：本数据集沿用 `disturb_image` 四类扰动与 `decode_qr`，未新增扰动类型；如需斜视/透视扰动进入 `evaluate_vision.py` 默认集，需 D 侧在评测映射中扩展键。`modules/d_pose_guidance.ideal_corners()`/`ideal_pose()` 已改为按镜头高 h 的亚像素角点（A04 默认 h=0.30 m：模块 7.254 px、总边长 210 px、真值深度 0.3005 m；传 `box_size_px=7` 回退历史整数近似），`tools/validate_d_pose_guidance.py` 默认回归 h=0.30 集（99/100、最大位置误差 0.0032 m、最大角度误差 2.861°）并保留 `--dataset data/qr_dataset_pose` 历史集回归（98/100、0.0022 m / 3.522°）；两集重建真值深度与 B 标签差均 ≤0.0002 m。
2. **全部为设计标称/仿真**：相机内参、景深、安装位、执行器加速度均非实物标定；实机到位后须棋盘格标定并按实测更新 `b_sensor_spec.json`。执行器只做运动学限幅与状态输出，不含电机动力学、防坠制动力与结构强度校核（属 A）。下视 h=0.30 已补 100 帧合成集并重测，但帧源仍为投影渲染，非真实相机实拍。

---

## 7. 联调接线：B4/B5 接进 A04 七相位与 `run_a04_mission`（B → C 实际流程）

此前 `verify_fork_code` / `ForkContentGate` / `verify_cargo_identity` / `A04Actuator` 只在测试与数据集脚本里调用，没有进入实际任务流；本节记录接线后的真实口径与代码位置。

### 7.1 两组门控：两台作业相机、两个码、两个相位（三相机中的两台，不再混用）

> 注：A04 共三台作业相机（见 §2 / `a04.cameras`）；本节只涉及 IDENTIFY/FORK 两相位门控所用的 `inward_cargo_camera` 与 `lower_layer_camera`，第三台 `front_down_camera`（车头下视，h=0.30 m）读 `LMK-*` 用于定位与相对位姿解算，不参与此处码内容门控。

| 相位 | 相机 | 码内容 / 类别 | 来源 | 接口 | 失败原因码 |
|---|---|---|---|---|---|
| `IDENTIFY`（货叉 0 mm） | `inward_cargo_camera` 朝内货物相机 | `AGV-BIN-*` / `cargo`（**到站目标货物码**） | D 订单 `target_qr`（`config/d_orders_30.json` 30 单全是 `AGV-BIN-NNN`，`expected_category=cargo`） | `verify_cargo_identity(frame, expected_qr, fork_x_mm=0)` | `E_QR` |
| `FORK` 前（RAISE 到扫码位 `lift=H−470`） | `lower_layer_camera` 下层相机 | `RACK-<排 A/B><组 1–3>-L<层>` / `shelf`（**层口牌，不是投递目标**） | 由订单 `height_m`（0.30×n→Ln）与 `rack` 推出：`plate_code_for_order(order)` | `ForkContentGate(expected_code, expected_category="shelf").evaluate(frame, layer=, lift_mm=)` | `E_LAYER_CODE` |

结论：**D 的 30 单 `target_qr=AGV-BIN-NNN` 不用改**——它对应 `IDENTIFY` 的 cargo 校验；`RACK-*` 层口码不占订单 `target_qr`，只由货架/层位决定（默认 `rack=A1`，可被订单 `rack`/`layer_code` 或 `run_a04_mission(rack=...)` 覆盖）。

### 7.2 接线后各相位的执行器与门控

- `RAISE` / `LOWER` / `PICKUP` / `RESET`：`A04Actuator.command_lift(target, dt=0.05)` 按 0.3305 m/s、0.5 m/s² 限幅走到目标位；`FORK` / `RETRACT` 用 `command_fork(target, dt, gate_open=...)`（A Rev.2：0.335 m/s、0.335 m/s²，0→670 理论 3.0 s（自检输出 3.000 s）；`detail.actuator` 含 `fork_stage_positions_mm`/`fork_stage_limit_switches`）。
- `FORK`：先判层口码（`allow_fork`），仅当层口码 ok 且横移/LiDAR/包络/对接门控都通过才伸叉；否则 `command_fork(..., gate_open=False)`，货叉保持 0 mm，`allow_fork_extend=False`。
- 连续 3 次层口码失败：`ForkContentGate.safe_stop_required=True` → `A04Actuator.set_estop(True)`（防坠抱闸），`reset_estop()` 须先回 STOW。
- 每个相位 `detail.actuator` 记录 `target_mm / reached / steps / duration_s / peak_speed_mps / limit_switches / faults`；`audit()` 新增 `code_gate` 与 `actuator` 两块证据（`cargo_check`、`layer_plate_code`、`layer_check`、`safe_stop_required`、`actuator.status()`）。
- 旧调用方式（`A04TaskController(...)` 不传 `layer_code`/`camera_feed`、`run_mission(a04_enabled=True, a04_controller=ctrl)`）保持原行为，`audit().code_gate.gate_enabled=False`，不伪称已做码校验。

### 7.3 虚拟相机帧源（`modules/a04_camera_feed.py`）

- `SyntheticA04CameraFeed(cargo_code, plate_code, layer)`：按 `b_sensor_spec.json:a04` 的码面四角像素（`cargo_camera_geometry()["code_corners_px"]`、`layer_scan_geometry(L)["code_corners_px"]`）做透视投影渲染 clean 帧，与 `tools/generate_b_a04_dataset.py` 同一套标定；`disturb={...}` 可注入 D2 扰动。`front_down_camera` 返回 `None`（沿用 D6 位姿集）。
- `layer_from_height_m(0.3..1.8)`、`default_plate_code(layer, rack="A1")`、`plate_code_for_order(order)`：订单 → 层口牌码；`target_qr` 若传进层口码会被 `category_mismatch` 拒绝（有测试）。
- `run_a04_mission()` 默认自动创建该帧源并传入 `layer_code`，`result["a04_mission"]["code_gate"]` 记录 `camera_calls`（IDENTIFY 一次货物码、FORK 前一次层口码）。

### 7.4 已验证 / 已知边界

- 端到端 `run_a04_mission(draw=False)`（放箱）：`DONE`，七相位全过，`IDENTIFY.cargo_check = {content: AGV-BIN-001, category: cargo, ok: True}`，`FORK.layer_code_check = {content: RACK-A1-L6, category: shelf, ok: True, in_scan_position: True}`，末态执行器 `stowed=True`、`faults=[]`。
- 注入错层口码（`camera_feed=SyntheticA04CameraFeed(..., plate_code="RACK-A1-L5")`）：`FORK` 拒绝 → `SAFE_STOP`、原因码 `E_LAYER_CODE`、`Fork_X=0`。
- **取箱 `retrieve` 边界（让位修正后已闭环）**：C 侧 `RAISE` 停在扫码位 `H−470` 并在该位完成层口码内容校验；`FORK` 先由 `H−470` 降 34 mm 到叉唇让位位 `H−504`（叉齿顶 `H−14`、叉唇顶 `H−2`）再空叉伸入，`PICKUP` 从让位位升 34 mm（14 让位间隙 + 20 托起）回 `H−470`，`RETRACT` 空叉收回。B 对层口码的距离/位置校验在 `H−470` 扫码位完成，`FORK` 段为 `slot_clear_insert` 仅记录唇顶高度。
- 仍为仿真口径：帧为投影渲染，非真实相机；执行器为运动学限幅模型；`retrieve` 扫码位已与 C 对齐（RAISE 停 H−470、FORK 降至让位位 H−504、PICKUP 升 34 回 H−470）。测试：`tests/test_a04_flow_wiring.py` 15 项、`tests/test_sensor.py` 57 项，全量 `python -m unittest discover -s tests` 226 项通过。

---

## 8. A Rev.2 同步记录（2026-12-31）

| 项 | 旧（清单/上一版） | Rev.2（已同步） | 落点 |
|---|---|---|---|
| Fork_X 行程 | 0…600 mm 单级 | **0…670 mm 两级 390+280 同步** | `a04.actuator.fork`、`_FALLBACK_A04_ACTUATOR`、`A04Actuator` |
| Fork 限速/加速 | 0.075 m/s / 0.15 m/s²（旧 600 mm Motion） | **0.335 m/s / 0.335 m/s²**（0→670 梯形 3.0 s = Rev.2 FORK 4.0–7.0 s；Stage1 峰值 195、Stage2 140 mm/s 与 A 反算 194.9/139.9 一致） | `a04.actuator.fork.speed_basis` |
| 层板深 | 400 mm | **500 mm**（槽贯通 500、z=±80、宽 34） | `a04.baseline.layer_depth_mm` |
| Lift doc 行程 | −180…+1340 | **−210…+1340**（A JSON 明确；含叉唇让位位 −204） | `a04.actuator.lift.doc_travel_mm`、fallback |
| 停靠容差 | 100 mm / 5° | **80 mm / 3°**（与 D `dock_face_tol_m=0.08`、`heading_tol_deg=3.0` 统一） | `a04.baseline.docking_distance_tol_mm / docking_heading_tol_deg` |
| 载货相机 | 托台侧 (300,600,130)，46.35° 斜视 179.7 mm，仅叉 0 可见 | **二级叉 center (−280,537,0)/lens (−263,537,0)，+X 正对料箱后向码面 x=−68 恒 195 mm；y=537 光轴高度；模块 6.77 px；料箱在叉上 0…670 全可见** | `a04.cameras.inward_cargo_camera`、`cargo_camera_geometry()`、`verify_cargo_identity(tote_on_fork=)` |
| 地面下视相机 | (300,320,0)、h=0.32、覆盖 0.448×0.336、足迹 x 132…468 | **(338,300,0)、h=0.30、覆盖 0.420×0.315、足迹 x 180.45…495.55、z ±210.06，最远角斜距 0.399 m；静区 4 模块复核不受影响** | `a04.cameras.front_down_camera`、`down_camera_geometry()` |
| 包络 | 运动 x −145…820、收拢 x ±320、外廓 640×418 | **运动 x −310…890；收拢 x −320…352、672×418（半对角 395.7 < 400）** | `a04.camera_envelope`、`a04_camera_envelope_audit()` |
| 不变量 | — | 层口牌中心 (480,H,−147)、扫码位 H−470、下层相机标定、`ForkContentGate` 与 retrieve 位置校验逻辑不变 | 测试断言 |

验收：`python -m unittest tests.test_sensor tests.test_a04_flow_wiring` **72 项通过**；全量 **226 项通过**（2027-01-01 让位修正后重跑；含 C 新增仪表盘航向用例）；`A04Actuator` 收到 670 指令不钳位、不记 `limit_fork_extended`，到 670 时 `fork_extended=True`、`faults=[]`；按 Rev.2 回填 spec（670/500/3°）后 `A04TaskController` 七相位走通，FORK 670 理论用时 3.0 s（自检 3.000 s）、峰值 0.335 m/s、两级位置 390/280/670。
