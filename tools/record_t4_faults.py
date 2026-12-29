"""记录校园仿真中目标不可达和二维码识别失败的状态日志。"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules import station_map
from modules.simulation import run_mission
from modules.vision_evaluation import standard_image


def main():
    params = json.loads((ROOT / 'config' / 'station_params.json').read_text(encoding='utf-8-sig'))
    grid = station_map.load_map()
    start, goal = station_map.start_goal()
    normal, _ = standard_image('AGV-BIN-001')
    cases = [
        ('目标不可达', (3, 3), normal, '选择货架内禁行目标'),
        ('二维码连续识别失败', goal, np.zeros((300, 300, 3), dtype=np.uint8), '使用全黑空白图'),
    ]
    records = []
    for name, target, image, condition in cases:
        result = run_mission(grid, start, target, image, params)
        attempts = sum(row['state'] == 'IDENTIFY' for row in result['logs'])
        expected_attempts = 0 if name == '目标不可达' else params['qr_max_retries']
        passed = (result['state'] == 'SAFE_STOP' and attempts == expected_attempts
                  and not any(row['collision'] for row in result['track']))
        records.append({'fault': name, 'condition': condition, 'goal': target,
                        'state': result['state'], 'identify_attempts': attempts,
                        'track_points': len(result['track']), 'logs': result['logs'],
                        'passed': passed})
    report = {'start': start, 'time_unit': 'simulation seconds',
              'alarm_note': '当前状态日志记录 SAFE_STOP，未单独验证声光或报警消息输出。',
              'cases': records}
    out = ROOT / 'outputs' / 'T4'
    out.mkdir(parents=True, exist_ok=True)
    (out / 'fault_log.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# T4 故障注入日志', '', '时间为仿真秒数。', '']
    for case in records:
        lines.extend([f"## {case['fault']}", f"触发条件：{case['condition']}，目标 {case['goal']}",
                      f"最终状态：{case['state']}，识别次数：{case['identify_attempts']}，结果：{'PASS' if case['passed'] else 'FAIL'}", '',
                      '| 时间（s） | 状态 | 下一状态 |', '|---:|---|---|'])
        lines.extend(f"| {row['time_s']:.2f} | {row['state']} | {row['next']} |" for row in case['logs'])
        lines.append('')
    lines.append(report['alarm_note'])
    (out / 'T4_故障注入日志.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f"T4: {sum(c['passed'] for c in records)}/{len(records)} PASS，结果：{out}")
    if not all(c['passed'] for c in records):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
