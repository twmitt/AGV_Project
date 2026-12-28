# 驿站路线与二维码验证

## 运行方法

在项目根目录执行

```powershell
py -3.12 main.py --delivery D03 --mission
py -3.12 tools/run_delivery_mission.py
py -3.12 tools/validate_station_delivery.py
py -3.12 tools/record_path_safety.py --target D01
py -3.12 tools/record_t4_faults.py
py -3.12 tools/scan_qr_brightness.py
```

`run_delivery_mission.py` 从取货位按 D01 至 D08 巡回，保留每段结束时的实际位置与航向。`validate_station_delivery.py` 复核每段路线、采样掩码、误差和二维码，另注入错误投递口二维码验证安全停车。

## 结果位置

- `outputs/station_validation/summary.json` 保存逐段验证结果。
- `outputs/station_validation/path_mask.csv` 与 `track_mask.csv` 保存逐点障碍掩码。
- `outputs/delivery_report.txt`、`delivery_waypoints.csv`、`delivery_track.csv` 保存巡回结果。
- `outputs/T4/` 保存不可达和识别失败的状态记录。
- `outputs/qr_brightness_scan/` 保存固定 D01 二维码的亮度扫描。

## 仿真范围

当前巡回使用地图坐标跟踪，二维码用于到位编号核对。二维码辅助定位、摄像头标定、视觉偏差闭环控制及实际举升机构待方案确定后接入。高度维投放采用配置中的时间模型。安全日志检查离散采样点。
