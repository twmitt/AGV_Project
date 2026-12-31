# AGV-A04-L Rev.2 输出目录说明

状态时间：2026-12-31 20:16（SolidWorks 2022 SP05 实机生成/求解）；2026-12-31 晚 D 侧按 Rev.2 完成对接格重枚举与 30 单重映射后回填本说明；2027-01-01 叉唇让位修正：Lift 下限改 −210、新增让位位 `lift_clear = H−504`（本目录 CAD 未重生成、Motion 未重解，见下）。

## 已生成并验证

- `AGV_Cainiao_Tote_A04L.SLDASM`：Rev.2 总装（13类零件、16个顶层组件、9个配合）。
- `AGV_Cainiao_Tote_A04L.step`：Rev.2 中性STEP。
- `parts/*.SLDPRT`：9类新/改零件 + 4类复用A03概念件。
- `motion_report.json`：L3顺序放箱实例，14.0 s、10 fps、141帧；保存重开读到5个AEMLinearMotor。
- `AGV_Tote_A04L_Motion_L3.gif`：141帧Motion动画。
- `previews/A04L_*.png`：实际SolidWorks求解姿态截图。
- `A04L_SW_evidence.png`：实机重生成与Motion结果汇总图。
- `A04L_overview.png`、`A04L_tolerance_envelope.png`、`A04L_motion_sequence.png`：A侧二维方案图。

## 实机求解结果（L3，H=900 mm；首轮：LOWER 仅降 20 落箱，未含叉唇让位 14 mm 段）

| 时刻 | 托台Y | 一级叉X | 二级叉绝对X | Tote X / Y |
|---|---:|---:|---:|---:|
| 0.0 s | 0 | 0 | 0 | 0 / 0 |
| 3.2 s 升到扫码位 | +430 | 0 | 0 | 0 / +430 |
| 7.0 s 伸叉到位 | +430 | +390 | +670 | +670 / +430 |
| 7.6 s 降20（首轮） | +410 | +390 | +670 | +670 / +410 |
| 10.6 s 空叉收回 | +410 | 0 | 0 | +670 / +410 |
| 14.0 s 复位 | 0 | 0 | 0 | +670 / +410 |

单位mm。保存并重开后有5个`AEMLinearMotor`、算例时长14.0 s；只求解一次。Motion为运动学时间重放，Tote的X/Y是独立位移曲线，不是接触/重力/力控求解；无QR算法、防坠制动或FEA。

> **叉唇让位修正（2027-01-01，设计已更新、SolidWorks 未重解）**：叉唇 y=490..502，叉唇顶比叉齿顶高 12 mm；落箱位 `H−490` 时叉唇顶 `H+12` 高于层板顶，空叉收回/伸入会钩撞层板上料箱。新增让位位 `lift_clear = H−504`（落箱位再降 14 = 唇高 12 + 余量 2，叉唇顶 `H−2`）。`a04_layer_design.py`、`a04_handoff.json`（`clear_targets_mm`）、`a04_layer_table.csv`、`a04_motion_schedule.csv`、`parameters_tote.json`、`A04L_overview.png`、`A04L_motion_sequence.png` 已按让位修正更新；L3 设计曲线 `lift_y = [(0,0),(3.2,430),(7.0,430),(7.6,396),(10.6,396),(14,0)]`（LOWER 0→−34）。上表仍为首轮 SolidWorks 实机留档，`motion_report.json` / GIF / `A04L_SW_evidence.png` 待 A 在 SolidWorks 2022 重跑 `scripts/build_tote_motion.py` 后更新。

## 范围和限制

- 本次只实际运行了 **L3** 层位Motion；L1/L2/L4–L6的行程由参数表给出，未逐层在SolidWorks重新求解。
- 官方`A_Cainiao_AGV/parameters.json`和主线`config/a03_map_raw.json`的6组shelf障碍均已同步A Rev.2最终3格/600占位（A y=9..11、B y=19..21；原136格+新增68格=204格），R仍为2格，主路径（至 B1 前对接位 (14,16)，主线演示与 B1 目标格）27步（5.4 m）；R=3 格（0.60 m）时该对接位（面距 0.50 m）会被膨胀带覆盖而失效。D的`load_world_map_rev2`实测幂等（新增0格）；C/B的`load_world_map`直接得到3格图。**D 已回填完成**：按指定前立面重枚举得 60 个合规对接格（13/11/6/13/11/6），30 单全部落在 60 格内（6 组各 5 单、L1–L6 覆盖），`tools/run_a04_layer_delivery.py` 放箱 30/30、取放往返 60/60、零碰撞（软件门控结果，非实物取放验证）。
- 旧 300 mm 单级方案的 `outputs/solidworks_tote/` 已在清理提交中移除，仅 `docs/AGV-A04_高料箱存取车说明.md` 保留历史说明，不要与 Rev.2 混用。

## D接口回填（Rev.2，不改本目录CAD/Motion实物）

- **停靠容差：±80 mm**（与C/D当前`dock_face_tol_m=0.08`一致）。后溜80时料箱后壁仍进层口22 mm；前冲80时叉尖离后板30 mm、横梁余30 mm、载货相机余13 mm。
- **方向：center_out**。A1–A3前立面朝南，B1–B3前立面朝北，两排都朝中央1.40 m主通道；A层板向背侧北扩至图像`y=9..11`，B层板向背侧南扩至`y=19..21`。只允许指定前立面作为层口对接面，W/E端面不计。
- **6组最终坐标**见`a04_handoff.json → shelf.rack_layout`；A预检单前立面候选60（13/11/6/13/11/6），D 已在 3 格最终地图上重枚举并回填 30 单，结果与 A 预检一致。
- **Lift下限：-210 mm**（L1落箱-190、叉唇让位-204；A04清单A3/B5、JSON、代码统一；旧-180、首版-200作废）。
- **Fork段：两级同时伸出、同时收回，各3.0 s，非串行**。一级相对+390、二级相对+280，总+670；总峰值335 mm/s（一级195、二级140 mm/s），总行程平均223.33 mm/s。B/C按总值335 mm/s限速，或按两级分别195/140 mm/s同步控制。
- **载货码y=537确认**：Tote后壁x=-68平面y=500..700、z=±92；镜头(-263,537,0)与码心同高、距后壁195 mm。B货物码总边69.05 mm居中(-69,537,0)时y=502.5..571.5、z=±34.5，距下缘2.5 mm；y=537处可居中码高上限74 mm。叉齿顶490、叉唇顶502、横梁顶477、二级滑套最高486，均在码下，不遮挡。当前白色示意块中心600，只是贴码占位，B定稿y=537时需下移到y≈502.5..571.5。
