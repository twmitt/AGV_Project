"""固定二维码，仅改变亮度，记录单因素扫描结果。"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.image_disturbance import disturb_image
from modules.vision import decode_qr
from modules.vision_evaluation import standard_image
from modules import station_3d


def main():
    payload = station_3d.delivery_points()[0]['qr']
    base, _ = standard_image(payload)
    values = [0.0001, 0.001, 0.002, 0.003, 0.004, 0.005, 0.01, 0.02, 0.04, 0.06,
              0.08, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0,
              1.1, 1.2, 1.4, 1.6, 1.8, 2.0, 2.5, 3.0]
    rows = []
    for brightness in values:
        image = disturb_image(base, seed=42, brightness=brightness,
                              angle_deg=0, blur_kernel=1, occlusion_px=0)
        result = decode_qr(image)
        rows.append({'brightness': brightness,
                     'correct': bool(result['success'] and result['content'] == payload),
                     'content': result['content'], 'reason': result['reason']})
    out = ROOT / 'outputs' / 'qr_brightness_scan'
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'results.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (out / 'results.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# 二维码亮度单因素扫描', '',
             f'固定内容 {payload}，图像 300×300，旋转 0°，模糊核 1，遮挡 0，种子 42。',
             '每个亮度从同一标准图生成并识别一次。', '',
             '| 亮度 | 正确识别 |', '|---:|:---:|']
    lines.extend(f"| {r['brightness']} | {'PASS' if r['correct'] else 'FAIL'} |" for r in rows)
    lines.extend(['', '工作区间仅依据上述离散采样点。一次识别不能证明统计稳定性，'
                  '相邻成功与失败点之间的边界需加密扫描确认。'])
    transitions = [(a['brightness'], b['brightness']) for a, b in zip(rows, rows[1:])
                   if a['correct'] != b['correct']]
    lines.extend(['', '## 本次结果', '',
                  f"共 {len(rows)} 个采样点，正确 {sum(r['correct'] for r in rows)} 个。",
                  f'相邻采样点识别结果发生变化的区间：{transitions or "未发现"}。',
                  '结果仅适用于本次固定二维码及扰动模型。'])
    (out / '亮度敏感性分析.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f"扫描 {len(rows)} 点，正确 {sum(r['correct'] for r in rows)} 点，结果：{out}")


if __name__ == '__main__':
    main()
