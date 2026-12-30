"""验证 D 的八点路线、二维码匹配和逐点安全性。"""
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules import station_map, station_3d
from modules.contracts import cell_to_pose, Pose
from modules.d_visual_gate import DELIVERY_TARGET_CATEGORY, make_delivery_validator
from modules.simulation import run_mission
from modules.vision import classify_qr, decode_qr
from modules.vision_evaluation import standard_image


def write_csv(path, rows):
    if not rows:
        return
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def main():
    cfg_check = station_3d.check_all()
    if not cfg_check['all_pass']:
        raise RuntimeError('三维投递配置自检失败')
    params = station_map.load_parameters()
    grid = station_map.load_map()
    mask = station_map.inflate_map(params['inflation_radius_cells'])
    res = params['resolution_m']
    out = ROOT / 'outputs' / 'station_validation'
    out.mkdir(parents=True, exist_ok=True)
    start, _ = station_map.start_goal()
    start_pose = None
    reports, all_path_masks, all_track_masks = [], [], []

    def cell_mask(x, y):
        return mask[y][x] if 0 <= y < len(mask) and 0 <= x < len(mask[y]) else None

    for point in station_3d.delivery_points():
        image, _ = standard_image(point['qr'])
        decoded = decode_qr(image)
        goal = point['dock_cell']
        theta = point['goal_theta_rad']
        validator = make_delivery_validator(
            point['qr'], expected_category=DELIVERY_TARGET_CATEGORY)
        result = run_mission(grid, start, goal, image, params, theta,
                             expected_payload=point['qr'], start_pose=start_pose,
                             identify_validator=validator)
        path = result['path']
        track = result['track']
        path_masks = [{'id': point['id'], 'step': i, 'x': x, 'y': y, 'mask': cell_mask(x, y)}
                      for i, (x, y) in enumerate(path)]
        track_masks = []
        for i, row in enumerate(track):
            x, y = int(row['x_m'] // res), int(row['y_m'] // res)
            track_masks.append({'id': point['id'], 'sample': i, 'time_s': row['time_s'],
                                'x_m': row['x_m'], 'y_m': row['y_m'], 'x_cell': x,
                                'y_cell': y, 'mask': cell_mask(x, y)})
        all_path_masks.extend(path_masks)
        all_track_masks.extend(track_masks)
        pos_error = heading_error = None
        if track:
            target = cell_to_pose(goal, res, theta)
            last = track[-1]
            pos_error = math.hypot(last['x_m'] - target.x_m, last['y_m'] - target.y_m)
            heading_error = abs(math.degrees((last['theta_rad'] - theta + math.pi) % (2*math.pi) - math.pi))
        category_ok = classify_qr(decoded.get('content')) == DELIVERY_TARGET_CATEGORY
        qr_ok = (decoded['success'] and decoded['content'] == point['qr']
                 and category_ok
                 and result.get('visual_check', {}).get('category') == DELIVERY_TARGET_CATEGORY)
        masks_ok = bool(path_masks and track_masks) and all(r['mask'] == 0 for r in path_masks + track_masks)
        adjacent = all(abs(a[0]-b[0]) + abs(a[1]-b[1]) == 1 for a, b in zip(path, path[1:]))
        passed = (result['state'] == 'DONE' and qr_ok and masks_ok and adjacent
                  and pos_error is not None and pos_error <= 0.10 and heading_error <= 5
                  and not any(r['collision'] for r in track))
        reports.append({'id': point['id'], 'qr': point['qr'],
                        'category': classify_qr(point['qr']), 'layer': point['layer'],
                        'z_m': point['z_m'], 'start': start, 'dock_cell': goal,
                        'state': result['state'], 'qr_ok': bool(qr_ok), 'path_points': len(path),
                        'track_samples': len(track), 'mask_ok': masks_ok, 'adjacent': adjacent,
                        'position_error_m': pos_error, 'heading_error_deg': heading_error,
                        'drive_time_s': track[-1]['time_s'] if track else None, 'passed': bool(passed)})
        start = goal
        if track:
            last = track[-1]
            start_pose = Pose(last['x_m'], last['y_m'], last['theta_rad'])

    points = station_3d.delivery_points()
    first_validator = make_delivery_validator(points[0]['qr'],
                                              expected_category=DELIVERY_TARGET_CATEGORY)
    # 用另一投递口的有效二维码验证编号不匹配时不会进入 DROP。
    wrong_image, _ = standard_image(points[1]['qr'])
    wrong = run_mission(grid, station_map.start_goal()[0], points[0]['dock_cell'], wrong_image,
                        params, points[0]['goal_theta_rad'], expected_payload=points[0]['qr'],
                        identify_validator=first_validator)
    wrong_pass = wrong['state'] == 'SAFE_STOP' and all(r['state'] != 'DROP' for r in wrong['logs'])
    # 模拟把投递目标误配成非货物码（定位码），验证 D6 类别门控显式拒绝。
    landmark_image, _ = standard_image('LMK-A01')
    cat_validator = make_delivery_validator('LMK-A01',
                                            expected_category=DELIVERY_TARGET_CATEGORY)
    cat_wrong = run_mission(grid, station_map.start_goal()[0], points[0]['dock_cell'],
                            landmark_image, params, points[0]['goal_theta_rad'],
                            expected_payload='LMK-A01',
                            identify_validator=cat_validator)
    cat_wrong_pass = (cat_wrong['state'] == 'SAFE_STOP'
                      and cat_wrong.get('visual_check', {}).get('reason') == 'category_mismatch'
                      and all(r['state'] != 'DROP' for r in cat_wrong['logs']))
    summary = {'delivery_count': len(reports), 'passed': sum(r['passed'] for r in reports),
               'expected_category': DELIVERY_TARGET_CATEGORY,
               'wrong_qr_safe_stop': wrong_pass,
               'category_mismatch_safe_stop': cat_wrong_pass,
               'path_mask_points': len(all_path_masks),
               'track_mask_samples': len(all_track_masks), 'deliveries': reports,
               'scope': ('逐段导航与二维码编号/类别（cargo）核对；'
                         '高度使用配置校验，未模拟机械机构或视觉位姿闭环。')}
    write_csv(out / 'path_mask.csv', all_path_masks)
    write_csv(out / 'track_mask.csv', all_track_masks)
    (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f"投递点 {summary['passed']}/{len(reports)} PASS（cargo 类别门控），"
          f"错码停车 {wrong_pass}，非货物码拒收 {cat_wrong_pass}，输出 {out}")
    if summary['passed'] != len(reports) or not wrong_pass or not cat_wrong_pass:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
