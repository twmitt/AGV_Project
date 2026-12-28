"""记录规划路径与仿真轨迹采样点在膨胀地图上的障碍掩码。"""
import argparse
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from modules import station_map, station_3d


def read_csv(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def write_csv(path, fields, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--target', default=None)
    parser.add_argument('--path', type=Path)
    parser.add_argument('--track', type=Path)
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/path_safety')
    args = parser.parse_args()
    points = station_3d.delivery_points()
    target = args.target or points[0]['id']
    ids = [p['id'] for p in points]
    if target not in ids:
        parser.error('未知投递口编号')
    source = ROOT / 'outputs' / 'delivery_mission.json'
    if bool(args.path) != bool(args.track):
        parser.error('--path 和 --track 必须同时提供')
    args.output = args.output / target
    params = station_map.load_parameters()
    res = params['resolution_m']
    if res <= 0:
        raise ValueError('地图分辨率必须为正')
    mask = station_map.inflate_map(params['inflation_radius_cells'])

    def check(x, y):
        inside = 0 <= y < len(mask) and 0 <= x < len(mask[y])
        value = mask[y][x] if inside else None
        return {'mask': value, 'result': 'OUT_OF_BOUNDS' if not inside else
                ('PASS' if value == 0 else 'BLOCKED')}

    paths = []
    if args.path:
        path_rows = read_csv(args.path)
        track_rows = read_csv(args.track)
    else:
        mission = json.loads(source.read_text(encoding='utf-8-sig'))
        delivery = next(d for d in mission['deliveries'] if d['id'] == target)
        path_rows = [{'step': i, 'x': x, 'y': y} for i, (x, y) in enumerate(delivery['path'])]
        segment = ids.index(target) + 1
        track_rows = [r for r in mission['track'] if r['segment'] == segment and r['phase'] == 'DRIVE']
    for row in path_rows:
        x, y = int(row['x']), int(row['y'])
        paths.append({'step': int(row['step']), 'x_cell': x, 'y_cell': y, **check(x, y)})
    tracks = []
    for i, row in enumerate(track_rows):
        xm, ym = float(row['x_m']), float(row['y_m'])
        # 与 simulation.py 一致，按格宽向下取整。
        x, y = int(xm // res), int(ym // res)
        tracks.append({'sample': i, 'time_s': row['time_s'], 'x_m': xm, 'y_m': ym,
                       'x_cell': x, 'y_cell': y, **check(x, y)})
    if not paths or not tracks:
        raise ValueError('路径和轨迹均须包含采样点')
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / 'path_mask.csv', ['step', 'x_cell', 'y_cell', 'mask', 'result'], paths)
    write_csv(args.output / 'track_mask.csv', ['sample', 'time_s', 'x_m', 'y_m',
              'x_cell', 'y_cell', 'mask', 'result'], tracks)
    summary = {'path_source': str(args.path or source), 'track_source': str(args.track or source),
               'resolution_m': res, 'inflation_radius_cells': params['inflation_radius_cells']}
    for name, rows in [('path', paths), ('track', tracks)]:
        failed = sum(r['result'] != 'PASS' for r in rows)
        summary[name] = {'points': len(rows), 'failed': failed, 'passed': failed == 0}
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if not all(summary[name]['passed'] for name in ('path', 'track')):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
