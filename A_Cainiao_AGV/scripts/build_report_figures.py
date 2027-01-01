# -*- coding: utf-8 -*-
"""成员A｜绘图公共函数库（旧 A03 图卡函数已移除，仅供 build_tote_figures.py 导入）。

当前 A04-L 方案图请运行 build_tote_figures.py。不要直接运行本文件。
"""
from __future__ import annotations

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

FONT = r"C:\Windows\Fonts\msyh.ttc"
FONTB = r"C:\Windows\Fonts\msyhbd.ttc"


def font(size, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, size)


def auto_crop(im, pad=24, thresh=205):
    """裁去 SolidWorks 浅灰背景的外围留白，保留模型和投影。"""
    arr = np.asarray(im.convert("RGB")).astype(np.int16)
    mx = arr.max(axis=2)
    mn = arr.min(axis=2)
    sat = mx - mn
    mask = (mx < thresh) | (sat > 38)
    ys, xs = np.where(mask)
    if len(xs) == 0:
        return im
    x0, x1 = max(0, xs.min() - pad), min(im.width, xs.max() + pad + 1)
    y0, y1 = max(0, ys.min() - pad), min(im.height, ys.max() + pad + 1)
    return im.crop((x0, y0, x1, y1))


def fit_paste(canvas, im, box):
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    scale = min(w / im.width, h / im.height)
    new = im.resize((max(1, int(im.width * scale)), max(1, int(im.height * scale))), Image.LANCZOS)
    px = x0 + (w - new.width) // 2
    py = y0 + (h - new.height) // 2
    canvas.paste(new, (px, py))
    return (px, py, px + new.width, py + new.height)


def rounded_card(canvas, box, radius=28, fill="#FFFFFF", outline="#D8E0EA"):
    sh = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
    sd = ImageDraw.Draw(sh)
    x0, y0, x1, y1 = box
    sd.rounded_rectangle((x0 + 5, y0 + 9, x1 + 5, y1 + 9), radius=radius, fill=(30, 45, 63, 34))
    sh = sh.filter(ImageFilter.GaussianBlur(14))
    canvas.alpha_composite(sh)
    d = ImageDraw.Draw(canvas)
    d.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=2)


if __name__ == "__main__":
    raise SystemExit("旧版图卡入口已删除：请运行 python scripts/build_tote_figures.py。本文件仅供绘图公共函数导入。")
