# D 模块与 B 方案对齐

## 已对齐

- 标准图由 qrcode 生成，内容 AGV-BIN-001，版本 1，静区 4 模块，居中放在 640×480 BGR 图中。
- 评测覆盖 B 文档的 P1 亮度、P2 旋转、P3 透视倾斜、P4 高斯与椒盐噪声、P5 高斯与运动模糊、P6 局部遮挡梯度。
- 每帧只施加一种扰动。固定种子，保存图片、逐帧结果和各梯度识别率。
- data/b_sensor_spec.json 记录相机和虚拟激光参数。激光为前方 -60° 至 +60°、9 条射线、0.60 m 量程、0.05 m 采样步长、0.20 m 安全阈值。

## 假设与待交接

P3 用透视变换模拟倾斜。P6 的遮挡面积占比以包含静区的二维码方形区域为基准，采用随机白色方块。请与 B 确认这两项实现细节。

当前图像扰动由 D 的评测参考函数生成。B 完成 image_disturbance.py 后应将其接入评测并复核输出。距离 0.15–0.50 m 已登记，当前静态图像没有建立距离与像素尺寸的标定模型。

虚拟激光参数已登记，sensor_model.py 的射线检测仍需 B 实现并与控制模块联调。A 的地图实现位于远程 feature/map 分支，合并后需用膨胀地图复测路径。

## 运行

~~~powershell
python -m pip install -r requirements.txt
python demo_astar.py
python evaluate_vision.py --frames 120 --seed 42
python -m unittest discover -s tests -v
~~~

彩色路线图位于 outputs/d_astar/astar_path.png。蓝色为规划路线，绿色为起点，红色为终点，深色为障碍。绘图函数支持传入膨胀地图，以浅橙色显示膨胀区。当前示例仍为点机器人地图。

视觉结果位于 outputs/vision/qr_decode.json 和 gradient_summary.csv。极端扰动可能使识别率低于 90%，应记录失败梯度并与 B 讨论改进。
