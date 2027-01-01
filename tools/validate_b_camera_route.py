"""D6 产出：按 AGV-A04-L 三相机分工的分相机类别路由验证（B 侧三类码数据集）。

依据 AGV-A04-L Rev.2 三相机分工（modules.sensor_model.a04_camera_roles() /
data/b_sensor_spec.json:a04.cameras）：
  lower_layer_camera   随托台升降，读 RACK-*（shelf）
  inward_cargo_camera  装二级叉随叉平移，读 AGV-BIN-*（cargo）
  front_down_camera    车头下视，读 LMK-*（landmark）
  top_camera           A 侧预留，无读码任务
每台相机只允许一类码（硬件级防串读）。LiDAR 不计入相机模块。

基于已有 data/qr_dataset_three/labels.csv（162 帧三类码扰动集，seed=42），
逐帧用统一分类入口 modules.vision.classify_qr 核对：
  1) 解码内容分类是否等于标称类别（category / route 一致）；
  2) 该类别是否落在「应读它的相机」允许类别集合内，且 camera_for_payload
     （A04 前缀路由）返回同一相机（不串码）；
输出按相机 × 类别的路由统计到 data/qr_dataset_three/camera_route_validation.json。
"""
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.sensor_model import a04_camera_roles, camera_for_payload
from modules.vision import classify_qr

LABELS = ROOT / "data" / "qr_dataset_three" / "labels.csv"
OUT = ROOT / "data" / "qr_dataset_three" / "camera_route_validation.json"


def build_camera_to_categories():
    """A04 三相机 -> 允许类别集合；top_camera 预留（允许类别为空）不参与路由。"""
    return {name: set(cats) for name, cats in a04_camera_roles().items() if cats}


def build_category_to_camera():
    """类别 -> 应读它的相机（按 a04.cameras 声明顺序，每类唯一归属）。"""
    cat_to_cam = {}
    for name, cats in build_camera_to_categories().items():
        for cat in sorted(cats):
            cat_to_cam.setdefault(cat, name)
    return cat_to_cam


def validate(write_output=True):
    """分相机路由验证。write_output=False 时只返回统计、不写盘（单元测试用）。"""
    cam_cats = build_camera_to_categories()
    cat_to_cam = build_category_to_camera()
    with open(LABELS, encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))

    stats = defaultdict(lambda: {"frames": 0, "decode_ok": 0, "class_ok": 0,
                                 "route_ok": 0, "cross_camera": 0})
    total = len(rows)
    all_decode_ok = all_class_ok = all_route_ok = all_cross = 0

    for r in rows:
        cat = r["category"]
        cam = cat_to_cam[cat]
        s = stats[cam]
        s["frames"] += 1
        decoded = r["decoded"]
        success = r["success"] == "True" and bool(decoded)
        predicted = classify_qr(decoded) if decoded else "unknown"
        class_ok = success and (predicted == cat)
        in_camera = (predicted in cam_cats[cam]
                     and camera_for_payload(decoded) == cam)
        route_ok = class_ok and in_camera
        cross = success and (predicted in cat_to_cam) and (cat_to_cam[predicted] != cam)

        s["decode_ok"] += int(success)
        s["class_ok"] += int(class_ok)
        s["route_ok"] += int(route_ok)
        s["cross_camera"] += int(cross)
        all_decode_ok += int(success)
        all_class_ok += int(class_ok)
        all_route_ok += int(route_ok)
        all_cross += int(cross)

    result = {
        "basis": ("modules.sensor_model.a04_camera_roles()（AGV-A04-L Rev.2 三相机："
                  "lower_layer_camera / inward_cargo_camera / front_down_camera，"
                  "top_camera 预留无读码）+ modules.sensor_model.camera_for_payload "
                  "+ modules.vision.classify_qr"),
        "source": "data/qr_dataset_three/labels.csv",
        "seed": 42,
        "total_frames": total,
        "camera_allowed_categories": {k: sorted(v) for k, v in cam_cats.items()},
        "category_to_camera": cat_to_cam,
        "overall": {
            "decode_ok": all_decode_ok,
            "class_ok": all_class_ok,
            "route_ok": all_route_ok,
            "route_ok_rate": round(all_route_ok / total, 4) if total else 0.0,
            "cross_camera_frames": all_cross,
        },
        "by_camera": {
            cam: {
                **v,
                "route_ok_rate": round(v["route_ok"] / v["frames"], 4) if v["frames"] else 0.0,
            }
            for cam, v in sorted(stats.items())
        },
    }
    if write_output:
        with open(OUT, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    return result


if __name__ == "__main__":
    res = validate()
    print("相机允许类别:", res["camera_allowed_categories"])
    print("类别归属相机:", res["category_to_camera"])
    print("总体:", res["overall"])
    for cam, st in res["by_camera"].items():
        print(f"  {cam}: {st}")
