# D 模块与 B 方案对齐

## 当前依据

采用 [B 的 D2 方案](docs/D2_成员B_参数与扰动方案.md)。轮距 0.16 m、最大线速度 0.20 m/s、最大角速度 1.0 rad/s、时间步长 0.05 s 均为团队仿真假设值。地图分辨率 0.10 m/格、膨胀半径 1 格沿用任务书基准。

公共运动参数和虚拟激光参数位于 parameters.json。相机规格与 D2 评测参数位于 data/b_sensor_spec.json。main.py 加载这两份配置。轮速换算采用 B 提供的差速公式，仿真轨迹记录左右轮线速度。

## 视觉评测

D2 评测输出 300×300 BGR 图，亮度范围 0.55–1.35，旋转范围 −35° 至 35°，高斯模糊核为 1、3、5，中心白色遮挡边长为 0、8、16 px。当前按每帧单因素扫描，采用固定种子和不同投递口编号。

早期方案的透视、椒盐噪声、运动模糊和面积遮挡保留在 vision_evaluation.py 供扩展测试，默认评测采用 D2 范围。相机物理识别距离尚未标定到像素尺寸。

评测默认调用 B 的 disturb_image()。D 的 perturb() 保留作历史参考，可用 --source reference 运行。默认结果保存到 outputs/vision_sensor，参考结果保存到 outputs/vision_reference。A 的校园地图已接入 main.py，完整任务仍需 C 完成控制器后联调。

## 运行

```powershell
python -m pip install -r requirements.txt
python demo_astar.py
python evaluate_vision.py --frames 120 --seed 42
python -m unittest discover -s tests -v
```

彩色路线图位于 outputs/d_astar/astar_path.png。当前示例使用点机器人地图，正式联调时用 A 的膨胀地图复测。视觉统计位于 outputs/vision/qr_decode.json 和 gradient_summary.csv，识别率以实测为准。
