# AGV-A04-L Rev.2 输出目录说明

状态时间：2026-12-31 20:16（SolidWorks 2022 SP05 实机生成/求解）。

## 已生成并验证

- `AGV_Cainiao_Tote_A04L.SLDASM`：Rev.2 总装（13类零件、16个顶层组件、9个配合）。
- `AGV_Cainiao_Tote_A04L.step`：Rev.2 中性STEP。
- `parts/*.SLDPRT`：9类新/改零件 + 4类复用A03概念件。
- `motion_report.json`：L3顺序放箱实例，14.0 s、10 fps、141帧；保存重开读到5个AEMLinearMotor。
- `AGV_Tote_A04L_Motion_L3.gif`：141帧Motion动画。
- `previews/A04L_*.png`：实际SolidWorks求解姿态截图。
- `A04L_SW_evidence.png`：实机重生成与Motion结果汇总图。
- `A04L_overview.png`、`A04L_tolerance_envelope.png`、`A04L_motion_sequence.png`：A侧二维方案图。

## 实机求解结果（L3，H=900 mm）

| 时刻 | 托台Y | 一级叉X | 二级叉绝对X | Tote X / Y |
|---|---:|---:|---:|---:|
| 0.0 s | 0 | 0 | 0 | 0 / 0 |
| 3.2 s 升到扫码位 | +430 | 0 | 0 | 0 / +430 |
| 7.0 s 伸叉到位 | +430 | +390 | +670 | +670 / +430 |
| 7.6 s 降20 | +410 | +390 | +670 | +670 / +410 |
| 10.6 s 空叉收回 | +410 | 0 | 0 | +670 / +410 |
| 14.0 s 复位 | 0 | 0 | 0 | +670 / +410 |

单位mm。保存并重开后有5个`AEMLinearMotor`、算例时长14.0 s；只求解一次。Motion为运动学时间重放，Tote的X/Y是独立位移曲线，不是接触/重力/力控求解；无QR算法、防坠制动或FEA。

## 范围和限制

- 本次只实际运行了 **L3** 层位Motion；L1/L2/L4–L6的行程由参数表给出，未逐层在SolidWorks重新求解。
- 地图货架障碍仍为旧2格/400 mm投影；实体层板深500 mm，D必须按3格/600 mm或等效实体包络复核并重枚举对接格。
- 旧 `../solidworks_tote/` 中的300 mm单级旧方案保留作历史，不要与Rev.2混用。
