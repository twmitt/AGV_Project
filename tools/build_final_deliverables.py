"""终期验收成文交付物生成（D10，基于库内真实汇总数据，全组视角）。

按任务书 6.2 生成：
  deliverables/test_plan.csv                  测试计划与原始数据索引
  deliverables/指标达成对照表.md / .pdf        T1-T5 与四单元指标达成对照
  deliverables/项目设计报告.md / .pdf          《项目设计报告》
  deliverables/设计说明书与选型计算书.md/.pdf  手算推导、参数来源、校核与敏感性
  deliverables/答辩汇报.pptx                   终期答辩 PPTX（概览，含指标与演示）
  deliverables/技术交底书初稿.md               专利/软著技术交底书初稿

不生成个人日志与组内贡献度说明（由组内自行填报）。所有数值取自 outputs/ 与 data/ 真实汇总。
"""
import csv
import html
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "deliverables"
OUT.mkdir(exist_ok=True)


def w(name, text):
    p = OUT / name
    with open(p, "w", encoding="utf-8") as f:
        f.write(text.strip() + "\n")
    return p


# ----------------------------------------------------------------------------
# 1. 测试计划 test_plan.csv
# ----------------------------------------------------------------------------
TEST_PLAN = [
    ["用例", "测试项", "测试方法与输入工况", "量化通过标准", "实测结果", "原始数据来源", "判定"],
    ["T1", "地图合法性与障碍膨胀",
     "50x40 栅格(0.20m/格)，R=2格(0.40m)膨胀；含窄通道与死胡同，检查起终点与碰撞",
     "起终点不在膨胀区内；路径与轨迹零碰撞、无对角切角",
     "障碍232格→膨胀禁行1116格/自由884格；路径/轨迹掩码/车身包络违规=0，碰撞=0",
     "outputs/unified_delivery/summary.json; outputs/d_a03_planning/summary.json", "PASS"],
    ["T2", "到位精度(≥10次)",
     "随机可达目标点重复导航(A03 30订单 + 站内8投递点 + 统一演示)",
     "全部抵达；位置误差≤±0.10m、航向误差≤±5°",
     "30/30抵达，最大位置误差0.0427m、最大航向2.9583°；站内8点~0.046m/2.69°；统一演示0.0748m/0.0°",
     "outputs/d_multi_order/summary.json; outputs/station_validation/summary.json", "PASS"],
    ["T3", "二维码扰动识别(≥100帧)",
     "100帧亮度/旋转/模糊/中心遮挡扰动集(seed=42) + 三类码162帧 + 位姿集100帧",
     "识别率≥90%，保存失败样本并分析失效边界",
     "100帧97.0%；三类码162帧100%识别与前缀路由；位姿集98.0%解码、最大位置误差0.0022m/角度3.522°",
     "data/qr_dataset_100/manifest.json; data/qr_dataset_three/manifest.json; data/qr_dataset_pose/manifest.json", "PASS"],
    ["T4", "故障注入",
     "不可达目标、连续识别失败(全黑空白图,重试3次)、错误到站码、高度越界、目的码缺失",
     "安全停车并输出报警码/状态，无死循环",
     "5/5异常注入SAFE_STOP；不可达与连续识别失败经T4日志验证SAFE_STOP，无死循环",
     "outputs/T4/fault_log.json; outputs/d_multi_order/summary.json", "PASS"],
    ["T5", "端到端投递(≥5次)",
     "起点→规划→跟踪→识别→投放全链路(A03 30订单 + 站内8点 + 统一演示)",
     "端到端成功率≥80%，单次折算耗时≤3min",
     "30/30=100%、8/8=100%、统一演示PASS；单次行驶13–32.1s(≤180s)",
     "outputs/d_multi_order/summary.json; outputs/station_validation/summary.json; outputs/unified_delivery/summary.json", "PASS"],
    ["A1", "A*最优性与计时",
     "A*与BFS步数对标；重复搜索计时",
     "A*步数=BFS最短步数",
     "A*=52步=BFS 52步(最优一致True)，展开53节点，规划耗时0.428–1.312ms",
     "outputs/d_a03_planning/summary.json; README", "PASS"],
    ["A2", "视觉误差门控",
     "36用例：左右/上下偏移、旋转、遮挡、错误码",
     "无误放行与安全违规",
     "安全违规=0，偏移门控违规=0，错误码泄漏=0",
     "outputs/d_visual_error/summary.json", "PASS"],
    ["A3", "车身半径单因素敏感性",
     "R=0.20/0.40/0.60/0.80m 单因素扫描(30订单可达率)",
     "明确失效边界",
     "R=0.20/0.40可达(100%/100%)，0.60为60%，0.80不可达(0%)",
     "outputs/d_radius_sensitivity/summary.json; docs/D7_车身膨胀半径敏感性分析.md", "PASS"],
    ["A4", "可复现与单元测试",
     "固定seed；全量unittest；README独立入口",
     "全部通过、原始数据完整",
     "154项unittest全过；seed=42/20261229固定；README含完整入口",
     "tests/; README.md", "PASS"],
]

with open(OUT / "test_plan.csv", "w", encoding="utf-8-sig", newline="") as f:
    csv.writer(f).writerows(TEST_PLAN)


# ----------------------------------------------------------------------------
# 2. 指标达成对照表
# ----------------------------------------------------------------------------
KPI_MD = """# 指标达成对照表

> 纯 Python + OpenCV 二维栅格仿真；数据全部取自 `outputs/` 与 `data/` 真实汇总，固定随机种子可复现。

## 一、任务书最低验收用例（T1–T5，DR2 现场抽测 2 项）

| 用例 | 通过标准 | 实测 | 判定 | 原始数据 |
|---|---|---|---|---|
| T1 地图与膨胀 | 起终点不在膨胀区；零碰撞、无对角切角 | 50x40格/0.20m，R=0.40m；膨胀禁行1116格；碰撞/掩码/包络违规=0 | PASS | `unified_delivery/summary.json` |
| T2 到位精度 | 全部抵达；位置≤±10cm、航向≤±5° | 30/30抵达，最大0.0427m / 2.9583°；8点投递~0.046m / 2.69° | PASS | `d_multi_order/summary.json` |
| T3 视觉扰动 | ≥100帧，识别率≥90% | 100帧97.0%；三类码162帧100%；位姿集98.0% | PASS | `data/qr_dataset_*/manifest.json` |
| T4 故障注入 | 安全停车并报警码，无死循环 | 5/5异常注入SAFE_STOP；连续识别失败3次后SAFE_STOP | PASS | `T4/fault_log.json` |
| T5 端到端 | 成功率≥80%，单次≤3min | 30/30=100%、8/8=100%；单次13–32.1s | PASS | `d_multi_order/summary.json` |

## 二、四单元核心指标

| 单元 | 指标 | 数值 | 对标/说明 |
|---|---|---|---|
| 地图与膨胀 | 栅格 / 分辨率 / 车身半径 | 50×40 / 0.20m / 0.40m(2格) | 原始障碍232格→膨胀禁行1116格 |
| 路径规划 | A*步数 / 规划距离 / 耗时 | 52步 / 10.40m / 1.312ms | BFS最短52步，最优一致；展开53节点 |
| 运动控制 | 采样点 / 行驶耗时 / 终点误差 | 643 / 32.10s / 0.0748m、0.0° | 限幅 v≤0.50m/s、ω≤1.0rad/s、a≤0.30m/s² |
| 视觉识别 | 100帧识别率 / 三类码 / 位姿有效率 | 97.0% / 100% / 98.0% | 位姿最大误差0.0022m、3.522°(<5°) |
| 状态机与异常 | 多订单 / 异常注入 / 视觉门控 | 30/30 / 5/5 / 安全违规0 | 36偏差用例0误放行 |
| 敏感性 | 膨胀半径失效边界 | 0.20–0.60m可达，0.80m失效 | 30订单可达率100%/100%/60%/0% |
| 可复现 | unittest / 演示视频 | 154项全过 / 19.67s MP4 | 视频≤3min；seed固定 |

## 三、视觉扰动与位姿细分

| 扰动类型 | 100帧识别率 | 位姿集有效率 |
|---|---|---|
| 亮度 P1 | 96.7% | 96.7% |
| 倾角 P2 | 100.0% | 100.0% |
| 模糊 P5 | 100.0% | 100.0% |
| 中心遮挡 | 93.3% | 93.3% |

**失效边界**：中心遮挡 16px 与低亮度梯度是主要失效源；位姿引导下角度误差最大 3.522° 逼近 5° 阈值，为最敏感指标；下视相机 h=0.35m 且前倾 10° 时最远角点 0.5205m 超过 0.50m 工作距离上限，推荐标称 h=0.32m/前倾0°。
"""

w("指标达成对照表.md", KPI_MD)


# ----------------------------------------------------------------------------
# 3. 项目设计报告
# ----------------------------------------------------------------------------
REPORT_MD = """# 视觉引导 AGV 包裹投递机器人 — 项目设计报告

> 纯软件分级仿真（Python + OpenCV），对标 GB/T 20721《自动导引车 通用技术条件》。
> 以 L1 为必做保底，扩展 L2 动态避障与 L3 视觉位姿引导。订单、机构高度与视觉阈值均为教学假设，未连接真实相机或实体机械臂。

## 1. 背景与痛点
邮政末端"最后 100 米"包裹投递存在人工成本高、路径重复、错投漏投等问题。自主引导车需在已知/半已知室内栅格环境中，完成避障导航、包裹身份视觉核验与定点投放，并要求在光照、倾角、模糊、遮挡等成像扰动下保持稳定识别与安全停机。

## 2. 现有技术缺口
- 单一二维码识别难以同时承担货物身份、地面定位与货架层位三类语义，需统一编码与分类口径。
- 固定俯仰单相机无法同时读取地面低位码与高层货架码，高层仰视需 ≈37° 超出倾角边界 ±35°。
- 仿真系统普遍缺少「手算对标 + 单因素敏感性 + 可复现」的闭环验收证据链。

## 3. 四单元方案

### 3.1 地图与障碍膨胀
50×40 栅格（0.20 m/格，10.0 m×8.0 m），机器人行驶半径 R=2 格=0.40 m。膨胀核将障碍扩为禁行区（232 格→1116 格），起终点合法性、路径掩码、轨迹掩码与车身包络四重校验保证零碰撞、无对角切角。

### 3.2 A* 路径规划
四邻域 + 曼哈顿启发。与 BFS 最短步数对标证明最优性（A*=52 步 = BFS 52 步），记录展开节点 53、队列峰值 105、规划耗时 1.312 ms。世界坐标全链路统一（左下原点、+y 向上、grid[y][x]），A03 图像坐标仅在装载入口换算一次。

### 3.3 差速/全向跟踪与执行器限幅
运动学 v=(v_R+v_L)/2、ω=(v_R−v_L)/L；虚拟激光 ±60°、9 射线、0.05 m 步进、安全距 0.20 m 提供障碍检测边界；执行器限幅 v≤0.50 m/s、ω≤1.0 rad/s、a≤0.30 m/s²、dt=0.05 s。终点位置误差 0.0748 m(≤0.10)、航向 0.0°(≤5°)。

### 3.4 扰动二维码视觉识别与位姿引导
- **三类码规范**：`AGV-BIN-`（货物/cargo）、`LMK-`（地标/landmark）、`RACK-`（货架/shelf），统一由 `classify_qr` 按前缀路由；三类码全贴低位，高层靠层号调用关节角，不靠相机仰视。
- **双相机分工**（A03-R2 标称）：腕部 `WristCameraHead` 读 BIN/RACK（fx=381.3611），车头下视 `DownCamera` 竖直向下读 LMK-（fx=457.0074、镜头高 0.32 m）；LiDAR 不计入相机。
- **扰动模型**：亮度 0.55–1.35、倾角 ±35°、高斯模糊核 1/3/5、中心遮挡 0/8/16 px，固定 seed=42 可复现。100 帧识别率 97.0%，三类码 162 帧识别与分相机路由 100%（串码 0），位姿集 100 帧 98.0% 有效。
- **位姿解算**：`detectAndDecode` 四角点 + 内参 + 二维码数据区物理边长 0.10 m → `cv2.solvePnP`，真值深度 Z0≈0.3109 m 与下视镜头高 0.32 m 自洽，最大位置误差 0.0022 m、最大角度 3.522°(<5°)。

### 3.5 状态机与安全恢复
调度-规划-跟踪-识别-投放状态机，识别失败累计达重试上限（3 次）或不可达目标进入 SAFE_STOP。5 类故障注入全部安全停车、无死循环；视觉门控 36 偏差用例 0 误放行。

## 4. 仿真手算对标与可行性
| 项目 | 手算/解析解 | 仿真实测 | 一致性 |
|---|---|---|---|
| A* 最优性 | BFS 最短 52 步 | A* 52 步 | 一致 |
| 膨胀半径 | 2 格×0.20 m=0.40 m | 禁行 1116 格，0 碰撞 | 一致 |
| 到位精度 | 任务书 ≤0.10 m / ≤5° | ≤0.0748 m / 0.0° | 满足 |
| 识别率 | 任务书 ≥90% | 97.0%（100 帧） | 满足 |
| QR 位姿深度 | Z0=fx·0.10/147≈0.3109 m | 镜头高 0.32 m | 自洽 |
| 端到端 | 成功率≥80%、≤3 min | 100%、13–32 s | 满足 |
| 单因素敏感性 | R 增大禁行区单调增 | 0.20–0.60 m 可达、0.80 m 失效 | 合理 |

结论：核心物理/数学指标完成解析对标，误差在允许范围且有合理解释，方案在纯仿真条件下可行。

## 5. 模型局限与设计变更留痕
- 纯软件仿真，未安排实体机械臂、3D 打印及 ROS/Gazebo；举升/伸缩投递以高度维调度抽象。
- 相机内参、二维码物理边长、层高、订单均为设计标称/教学假设，非实物标定，实物模组到位后须棋盘格标定并更新外参。
- 视觉对准为图像层偏差门控（不推算物理距离与方向）；位姿估计仅在仿真位姿集内验证。
- 设计变更：旧 `fx=700 / 300×300` 假设已作废，统一为 A03-R2 下视 640×480 / fx=457.0074 / 读 LMK-；三类码统一接入 `classify_qr`；下视工作距离边界按 R2 定稿（h=0.35 m 前倾 10°→0.5205 m 超 0.50 m，推荐 h=0.32 m）。
- `config/station_3d.json` 8 个投递点码已统一为 D6 货物码 `AGV-BIN-001`~`008`（`cargo` 类），`classify_qr` 不再返回 `unknown`；D 侧可对 8 点启用 `expected_category="cargo"` 类别校验，旧 `STN-` 码仅在 `legacy_stn` 字段留痕追溯。位姿解算 `modules/d_pose_guidance.py:estimate_pose()` 已直接复用 B 的 `data/b_sensor_spec.json:pose_guidance` 参数。

## 6. 复现与自检
全部脚本固定随机种子；`python main.py` 与 D 侧 `tools/validate_d_*.py` 可在干净库状态直接运行；154 项 unittest 全过；演示视频 `outputs/demo.mp4`（19.67 s，≤3 min）。交付物详见 `deliverables/指标达成对照表.md` 与 `test_plan.csv`。

## 参考文献
[1] 国家标准 GB/T 20721《自动导引车 通用技术条件》.
[2] Hart P E, Nilsson N J, Raphael B. A Formal Basis for the Heuristic Determination of Minimum Cost Paths[J]. IEEE Transactions on Systems Science and Cybernetics, 1968, 4(2): 100-107.
[3] OpenCV: QR Code Detector and Decoder[EB/OL]. https://docs.opencv.org/.
[4] 课程教材第 3、7、8 章：栅格地图与路径规划、运动学建模、视觉测量.
"""

w("项目设计报告.md", REPORT_MD)


# ----------------------------------------------------------------------------
# 4. 设计说明书与选型计算书
# ----------------------------------------------------------------------------
CALC_MD = """# 设计说明书与选型计算书

> 全部手算公式推导、参数来源表、精度校核与单因素敏感性分析。数值与 `parameters.json`、`data/b_sensor_spec.json` 及 `outputs/` 一致。

## 1. 参数来源表
| 参数 | 取值 | 来源/依据 |
|---|---|---|
| 栅格 / 分辨率 | 50×40 / 0.20 m | A03 结构设计与机构说明 |
| 车身半径 R | 0.40 m（2 格） | A03 设计半径，膨胀核半径 |
| 轴距 L / 轮距 | 0.37 m / 0.35 m | A03 机构标称 |
| 最大线速 / 角速 / 加速度 | 0.50 m/s / 1.0 rad/s / 0.30 m/s² | 服务速度与运动学护栏 |
| 控制周期 dt | 0.05 s | 仿真步长 |
| 虚拟激光 | ±60°、9 射线、0.05 m 步进、安全距 0.20 m、max_range 0.60 m | D2 传感方案 |
| QR 重试上限 / 目标识别率 | 3 次 / ≥90% | 任务书 |
| 下视相机内参 | 640×480，fx=fy=457.0074，cx=320，cy=240 | A03-R2 标称（HFOV 70°） |
| 腕部相机内参 | 640×480，fx=fy=381.3611，cx=320，cy=240 | A03-R2 标称（HFOV 80°） |
| 下视镜头高 | 0.32 m（允许 0.30–0.35 m） | A03-R2 总装 CAD |
| QR 数据区物理边长 | 0.10 m（version1、7 px 模块、静区 4） | 仿真假设，待实物确认 |

## 2. 手算公式推导

### 2.1 障碍膨胀
膨胀半径格数 n=ceil(R/res)=ceil(0.40/0.20)=2 格。膨胀后障碍格由 232 增至 1116，自由格 884，保证车身包络与障碍保持 ≥R 净空。

### 2.2 A* 最优性与启发函数
启发 h(n)=|Δx|+|Δy|（曼哈顿距离），四邻域每步代价 1，h 可采纳且一致 ⇒ A* 最优。实测 A* 52 步 = BFS 52 步，规划距离 52×0.20=10.40 m。

### 2.3 差速运动学
v=(v_R+v_L)/2，ω=(v_R−v_L)/L，反解 v_L=v−ωL/2、v_R=v+ωL/2；执行器限幅 |v|≤0.50 m/s、|ω|≤1.0 rad/s、|a|≤0.30 m/s²，逐拍按 dt=0.05 s 限幅，保证轨迹跟踪平滑不超速。

### 2.4 到位精度校核
任务书要求位置 ≤±0.10 m、航向 ≤±5°。实测：30 订单最大位置误差 0.0427 m、最大航向误差 2.9583°；统一演示 0.0748 m、0.0°；站内 8 点约 0.046 m、2.69°，均满足。

### 2.5 二维码位姿深度（solvePnP 几何）
QR version 1 数据区 21 模块×7 px=147 px，数据区物理边长 s=0.10 m。理想正对时深度 Z0=fx·s/147=457.0074×0.10/147≈0.3109 m，落在下视镜头高允许带 0.30–0.35 m 内，与 A03-R2 安装自洽。位姿有效率 98.0%，最大位置误差 0.0022 m、最大角度误差 3.522°(<5°)。

### 2.6 下视相机工作距离与前倾边界
视场四角最远斜距随镜头高 h 与前倾角 θ 增大：
| h | 前倾 | 中心距离 | 最远角点斜距 | ≤0.50 m |
|---|---|---|---|---|
| 0.30 m | 0° | 0.3000 m | 0.3987 m | 是 |
| 0.32 m（标称） | 0° | 0.3200 m | 0.4253 m | 是 |
| 0.35 m | 0° | 0.3500 m | 0.4651 m | 是 |
| 0.32 m | 10° | 0.3249 m | 0.4759 m | 是 |
| 0.35 m | 10° | — | 0.5205 m | **否（超限）** |

结论：前倾 10° 时需 h≤0.336 m 才能全视场 ≤0.50 m，推荐标称 h=0.32 m / 前倾 0°。

## 3. 精度与安全系数校核
- 定位精度：0.0748 m < 0.10 m（裕度 25.2%）；航向 0.0° < 5°。
- 识别鲁棒性：97.0% > 90%（裕度 7 个百分点）；失效主因中心遮挡 16 px 与低亮度。
- 安全裕度：角度位姿误差最大 3.522° 逼近 5° 阈值（裕度约 1.5°），作视觉对准伺服安全裕度参考。
- 故障安全：5/5 异常注入 SAFE_STOP，视觉门控 36 用例 0 误放行。

## 4. 单因素敏感性分析
车身膨胀半径 R 单因素扫描（30 订单可达率）：
| R | 1格 0.20 m | 2格 0.40 m | 3格 0.60 m | 4格 0.80 m |
|---|---|---|---|---|
| 禁行格 | 768 | 1116 | 1456 | 1688 |
| 30订单可达率 | 100% | 100% | 60% | 0% |
| 车身包络无碰 | 是 | 是 | 是 | 否 |

失效边界：R≥0.80 m 时主通道被封死、全部订单不可达；设计取 R=0.40 m 兼顾安全净空与可达性，位于可达区中段。亮度敏感性另见 `outputs/qr_brightness_scan/亮度敏感性分析.md`。
"""

w("设计说明书与选型计算书.md", CALC_MD)


# ----------------------------------------------------------------------------
# 5. 技术交底书初稿
# ----------------------------------------------------------------------------
DISCLOSURE_MD = """# 技术交底书初稿（专利/软著，保密提交教师）

## 1. 发明/软件名称
视觉引导 AGV 包裹投递机器人仿真系统及三类二维码分相机识别与位姿引导方法

## 2. 技术领域
本发明涉及自动导引车（AGV）末端投递与机器视觉技术领域，具体涉及纯软件栅格仿真下的避障导航、扰动二维码识别、分相机类别路由与地标位姿估计方法。

## 3. 背景技术
邮政末端投递场景中，AGV 需在成像扰动下稳定识别包裹身份并精确定位投放。现有方案存在三类二维码语义混用、单相机难以兼顾低位与高层码、缺乏手算对标与失效边界量化的问题。

## 4. 发明目的与技术方案
提供一种纯软件可复现的视觉引导投递方案，包括：
1. **三类二维码编码与分相机路由**：以 `AGV-BIN-`/`LMK-`/`RACK-` 固定前缀区分货物、地标、货架三类；统一分类入口按前缀路由；腕部作业相机读货物码与货架码，车头下视相机读地面地标码，LiDAR 不计入相机模块，实现不串码的分相机职责划分。
2. **全低位贴码与层号调用**：三类码全部贴于低处，目标层位写入货架码内容，由关节臂按层号调用对应关节角，避免相机大仰角识别高层码带来的透视畸变与失效。
3. **成像扰动集与位姿有效性评估**：固定随机种子生成亮度、倾角、模糊、中心遮挡四类扰动集，以「解码正确 + 类别归属相机 + 位姿误差在容差内」作为有效性判据，量化失效边界。
4. **地标位姿解算**：下视相机读地面地标码四角点，结合标称内参与二维码物理边长，经 solvePnP 求解相对位姿，以位置≤0.10 m、航向≤5° 为到位判据。
5. **状态机安全恢复**：识别失败累计达重试上限或目标不可达时进入 SAFE_STOP，避免死循环与误投放。

## 5. 有益效果
- 100 帧扰动识别率 97.0%，三类码 162 帧识别与分相机路由 100%（串码 0），位姿有效率 98.0%；
- A* 与 BFS 对标最优，30 订单 30/30、异常注入 5/5 通过，端到端成功率 100%；
- 全部参数集中留痕、固定种子可复现，154 项单元测试全过，便于独立复现与教学验证。

## 6. 附图与数据清单
路线图、轨迹图、扰动样例图见 `outputs/`；指标与原始数据见 `deliverables/test_plan.csv`、`deliverables/指标达成对照表.md`。

## 7. 创新点与待补充
创新点为「三类码分相机不串码路由 + 全低位贴码/层号调用 + 位姿有效性边界量化」。本交底书为初稿，权利要求书、说明书附图正式版与申请人信息待组内/指导教师确认后补充。
"""

w("技术交底书初稿.md", DISCLOSURE_MD)


# ----------------------------------------------------------------------------
# 6. PDF 渲染（reportlab + 中文字体，简单 Markdown 子集）
# ----------------------------------------------------------------------------
def render_pdf(md_path):
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.units import mm
    from reportlab.lib import colors
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import (SimpleDocTemplate, Paragraph, Spacer, Table,
                                    TableStyle, ListFlowable, ListItem)

    font_file = "C:/Windows/Fonts/simhei.ttf"
    pdfmetrics.registerFont(TTFont("CN", font_file))
    pdfmetrics.registerFont(TTFont("CNB", "C:/Windows/Fonts/simhei.ttf"))

    st_title = ParagraphStyle("t", fontName="CN", fontSize=18, leading=26,
                              textColor=colors.HexColor("#1F2937"), spaceAfter=8)
    st_h2 = ParagraphStyle("h2", fontName="CN", fontSize=13, leading=20,
                           textColor=colors.HexColor("#111827"), spaceBefore=10, spaceAfter=5)
    st_h3 = ParagraphStyle("h3", fontName="CN", fontSize=11, leading=17,
                           textColor=colors.HexColor("#1F2937"), spaceBefore=7, spaceAfter=3)
    st_p = ParagraphStyle("p", fontName="CN", fontSize=9.5, leading=15,
                          textColor=colors.HexColor("#374151"), spaceAfter=4)
    st_q = ParagraphStyle("q", fontName="CN", fontSize=8.5, leading=13,
                          textColor=colors.HexColor("#6B7280"), spaceAfter=4)
    st_th = ParagraphStyle("th", fontName="CN", fontSize=8, leading=11,
                           textColor=colors.white)
    st_td = ParagraphStyle("td", fontName="CN", fontSize=8, leading=11,
                           textColor=colors.HexColor("#374151"))

    def clean(s):
        s = html.escape(s)
        s = s.replace("**", "")
        return s

    story = []
    lines = md_path.read_text(encoding="utf-8").splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].rstrip()
        if not line.strip():
            i += 1
            continue
        if line.startswith("|") and i + 1 < len(lines) and lines[i + 1].startswith("|") and set(lines[i + 1].replace("|", "").replace("-", "").strip()) == set():
            header = [c.strip() for c in line.strip("|").split("|")]
            i += 2
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                rows.append([c.strip() for c in lines[i].strip("|").split("|")])
                i += 1
            data = [[Paragraph(clean(c), st_th) for c in header]]
            for r in rows:
                data.append([Paragraph(clean(c), st_td) for c in r])
            ncols = len(header)
            avail = 170 * mm
            col_w = [avail / ncols] * ncols
            tbl = Table(data, colWidths=col_w, repeatRows=1)
            tbl.setStyle(TableStyle([
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#2563EB")),
                ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F3F4F6")]),
                ("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#D1D5DB")),
                ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                ("LEFTPADDING", (0, 0), (-1, -1), 4),
                ("RIGHTPADDING", (0, 0), (-1, -1), 4),
                ("TOPPADDING", (0, 0), (-1, -1), 3),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
            ]))
            story.append(tbl)
            story.append(Spacer(1, 4))
            continue
        if line.startswith("# "):
            story.append(Paragraph(clean(line[2:]), st_title))
        elif line.startswith("## "):
            story.append(Paragraph(clean(line[3:]), st_h2))
        elif line.startswith("### "):
            story.append(Paragraph(clean(line[4:]), st_h3))
        elif line.startswith("> "):
            story.append(Paragraph(clean(line[2:]), st_q))
        elif line.startswith("- ") or line.startswith("* "):
            txt = clean(line[2:])
            story.append(Paragraph("• " + txt, st_p))
        else:
            story.append(Paragraph(clean(line), st_p))
        i += 1

    pdf_path = md_path.with_suffix(".pdf")
    doc = SimpleDocTemplate(str(pdf_path), pagesize=A4,
                            leftMargin=20 * mm, rightMargin=20 * mm,
                            topMargin=16 * mm, bottomMargin=16 * mm,
                            title=md_path.stem)
    doc.build(story)
    return pdf_path


for md_name in ["指标达成对照表.md", "项目设计报告.md", "设计说明书与选型计算书.md"]:
    p = render_pdf(OUT / md_name)
    print("PDF:", p.name, os.path.getsize(p), "bytes")


# ----------------------------------------------------------------------------
# 7. 答辩 PPTX（概览，干净配色，无虚线）
# ----------------------------------------------------------------------------
def build_pptx():
    from pptx import Presentation
    from pptx.util import Inches, Pt
    from pptx.dml.color import RGBColor
    from pptx.enum.text import PP_ALIGN

    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)
    BLUE = RGBColor(0x1D, 0x4E, 0xD8)
    DARK = RGBColor(0x11, 0x18, 0x27)
    GRAY = RGBColor(0x4B, 0x55, 0x63)
    LIGHT = RGBColor(0xF3, 0xF4, 0xF6)
    WHITE = RGBColor(0xFF, 0xFF, 0xFF)
    FONT = "Microsoft YaHei"

    def add_slide(title, subtitle=None):
        s = prs.slides.add_slide(prs.slide_layouts[6])
        bg = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height)
        bg.fill.solid(); bg.fill.fore_color.rgb = WHITE
        bg.line.fill.background()
        bar = s.shapes.add_shape(1, 0, 0, prs.slide_width, Inches(0.12))
        bar.fill.solid(); bar.fill.fore_color.rgb = BLUE
        bar.line.fill.background()
        tb = s.shapes.add_textbox(Inches(0.6), Inches(0.35), Inches(12), Inches(0.8))
        tf = tb.text_frame; tf.word_wrap = True
        p = tf.paragraphs[0]; p.text = title
        p.font.name = FONT; p.font.size = Pt(28); p.font.bold = True; p.font.color.rgb = DARK
        if subtitle:
            sb = s.shapes.add_textbox(Inches(0.6), Inches(1.12), Inches(12), Inches(0.4))
            stf = sb.text_frame; stf.word_wrap = True
            sp = stf.paragraphs[0]; sp.text = subtitle
            sp.font.name = FONT; sp.font.size = Pt(13); sp.font.color.rgb = GRAY
        return s

    def add_bullets(slide, items, top=1.75, left=0.7, width=11.9, height=5.2, size=16):
        tb = slide.shapes.add_textbox(Inches(left), Inches(top), Inches(width), Inches(height))
        tf = tb.text_frame; tf.word_wrap = True
        for idx, it in enumerate(items):
            p = tf.paragraphs[0] if idx == 0 else tf.add_paragraph()
            p.text = "• " + it
            p.font.name = FONT; p.font.size = Pt(size); p.font.color.rgb = DARK
            p.space_after = Pt(9)
        return tb

    def add_table(slide, header, rows, top=1.8, left=0.7, width=11.9, size=12):
        nrows = len(rows) + 1
        ncols = len(header)
        gf = slide.shapes.add_table(nrows, ncols, Inches(left), Inches(top),
                                    Inches(width), Inches(0.55 * nrows))
        tbl = gf.table
        for j, h in enumerate(header):
            c = tbl.cell(0, j); c.text = h
            c.fill.solid(); c.fill.fore_color.rgb = BLUE
            for p in c.text_frame.paragraphs:
                p.font.name = FONT; p.font.size = Pt(size); p.font.bold = True; p.font.color.rgb = WHITE
        for i, r in enumerate(rows, start=1):
            for j, val in enumerate(r):
                c = tbl.cell(i, j); c.text = str(val)
                c.fill.solid(); c.fill.fore_color.rgb = LIGHT if i % 2 == 0 else WHITE
                for p in c.text_frame.paragraphs:
                    p.font.name = FONT; p.font.size = Pt(size); p.font.color.rgb = DARK

    # 1 封面
    s = prs.slides.add_slide(prs.slide_layouts[6])
    bg = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height)
    bg.fill.solid(); bg.fill.fore_color.rgb = BLUE; bg.line.fill.background()
    tb = s.shapes.add_textbox(Inches(1), Inches(2.2), Inches(11.3), Inches(2))
    tf = tb.text_frame; tf.word_wrap = True
    p = tf.paragraphs[0]; p.text = "视觉引导 AGV 包裹投递机器人"
    p.font.name = FONT; p.font.size = Pt(40); p.font.bold = True; p.font.color.rgb = WHITE
    p2 = tf.add_paragraph(); p2.text = "纯 Python + OpenCV 栅格仿真 · 终期答辩汇报"
    p2.font.name = FONT; p2.font.size = Pt(20); p2.font.color.rgb = RGBColor(0xDB, 0xEA, 0xFE)
    sb = s.shapes.add_textbox(Inches(1), Inches(5.6), Inches(11), Inches(0.8))
    sp = sb.text_frame.paragraphs[0]; sp.text = "L1 保底 + L2/L3 扩展  |  手算对标 · 单因素敏感性 · 模型可复现"
    sp.font.name = FONT; sp.font.size = Pt(14); sp.font.color.rgb = WHITE

    # 2 背景与方案总览
    s = add_slide("背景与方案总览", "面向邮政末端“最后 100 米”自主投递")
    add_bullets(s, [
        "痛点：人工成本高、路径重复、错投漏投；需避障导航 + 视觉核验 + 定点投放",
        "路线：纯软件分级仿真 — L1 必做（2D栅格+A*+差速跟踪+二维码+状态机），L2/L3 选做",
        "四单元：地图膨胀 → A*规划 → 跟踪与执行器限幅 → 扰动视觉识别与位姿引导 + 状态机",
        "验收铁律：手算对标、单因素敏感性、模型可复现（固定种子 + 154项单测）",
    ])

    # 3 规划与运动
    s = add_slide("规划与运动控制", "50×40 栅格 / 0.20 m 每格 / 车身半径 0.40 m")
    add_table(s, ["单元", "关键指标", "实测", "对标"], [
        ["地图膨胀", "障碍 232→禁行 1116 格", "0 碰撞 / 0 包络违规", "R=2格=0.40m"],
        ["A* 规划", "52 步 / 10.40 m / 1.312 ms", "展开 53 节点", "BFS 最短 52 步(最优)"],
        ["运动跟踪", "643 采样 / 32.10 s", "0.0748 m / 0.0°", "≤0.10 m / ≤5°"],
        ["执行器限幅", "v≤0.50 m/s, ω≤1.0 rad/s", "a≤0.30 m/s², dt=0.05 s", "逐拍限幅"],
    ], size=12)

    # 4 视觉与位姿
    s = add_slide("三类二维码视觉识别与位姿引导", "双相机分工 + 全低位贴码 + 成像扰动鲁棒性")
    add_bullets(s, [
        "三类码：AGV-BIN- 货物 / LMK- 地标 / RACK- 货架，统一 classify_qr 前缀路由",
        "双相机：腕部读 BIN/RACK（fx381），车头下视竖直读 LMK-（fx457，高0.32m）；LiDAR 不计相机",
        "扰动集(seed=42)：亮度0.55–1.35、倾角±35°、模糊1/3/5、遮挡0/8/16px",
        "100帧识别率 97.0%（≥90%）；三类码162帧识别+分相机路由 100%，串码 0",
        "位姿集100帧有效率 98.0%，最大位置误差 0.0022 m、角度 3.522°(<5°)，Z0≈0.3109m 与镜头高自洽",
    ], size=15)

    # 5 验收达成
    s = add_slide("验收指标达成（T1–T5）", "全部通过，原始数据见 test_plan.csv")
    add_table(s, ["用例", "标准", "实测", "判定"], [
        ["T1 地图膨胀", "零碰撞无切角", "掩码/包络违规 0", "PASS"],
        ["T2 到位精度", "≤±10cm / ≤±5°", "30/30，最大 0.0427m / 2.9583°", "PASS"],
        ["T3 视觉扰动", "≥100帧，≥90%", "100帧 97.0%；三类码 100%", "PASS"],
        ["T4 故障注入", "安全停车无死循环", "5/5 SAFE_STOP", "PASS"],
        ["T5 端到端", "≥80%，≤3min", "30/30、8/8；13–32.1s", "PASS"],
    ], size=12)

    # 6 敏感性与边界
    s = add_slide("单因素敏感性与失效边界", "明确方案安全裕度")
    add_bullets(s, [
        "车身半径 R：0.20/0.40m 可达率 100%，0.60m 为 60%，0.80m 不可达(0%)；设计取 R=0.40m",
        "视觉失效主因：中心遮挡 16px 与低亮度梯度；位姿角度误差 3.522° 逼近 5° 为最敏感指标",
        "下视工作距离：标称 h=0.32m/0° 最远角点 0.4253m≤0.50m；h=0.35m/前倾10° 达 0.5205m 超限",
        "高层贴码：全贴低位、层号写入码内容由关节臂调用，避免 ≈37°仰角超 ±35° 边界",
    ], size=15)

    # 7 交付与自检
    s = add_slide("交付物与自检", "D10 13:00 前归档")
    add_bullets(s, [
        "原生工程 + Git 仓库：parameters.json、README、154项 unittest 全过、固定种子可复现",
        "设计报告 / 选型计算书 / 指标达成对照表 / test_plan.csv + 各用例原始数据",
        "演示视频 outputs/demo.mp4（19.67s，≤3min）+ 答辩 PPTX + 技术交底书初稿",
        "自检：手算对标 ✓ 敏感性 ✓ 参数留痕 ✓ 独立复现入口 ✓（个人日志与贡献度组内填报）",
    ], size=15)

    p = OUT / "答辩汇报.pptx"
    prs.save(str(p))
    return p


p = build_pptx()
print("PPTX:", p.name, os.path.getsize(p), "bytes")
print("DONE ->", OUT)
