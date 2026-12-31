# -*- coding: utf-8 -*-
"""把 MakerBaby 的 logo.png 转成固件能直接推给屏的 RGB565 数组（logo_mb.h）。

用法：
    py -3.11 gen_logo.py            # 生成 logo_mb.h + _logo_preview.png
    py -3.11 gen_logo.py --h 60     # 换高度（宽度按比例算）

★两个坑（都是这块屏踩过的）：
  ① RGB565 **不要字节交换**。眼睛渲染缓冲也是自然顺序，eyesBlit 直接 memcpy 进
     writePixels 就正确 —— 说明驱动/面板这一条链吃的是"低字节先发"。
     这里若自己再 swap 一次，屏上会出现红蓝互串的"鬼影色"。
  ② 透明背景必须**先合成到黑底**再转 RGB565。直接丢 alpha 会把透明像素的
     杂色 RGB（通常全 0，但也可能是白）当成实色写进去。
"""
import argparse
import math
import os

import numpy as np
from PIL import Image

SRC = r"C:\Users\65105\Desktop\试听课\python-trial-course\logo.png"
SW, SH = 428, 142          # NV3007 rotation=1 后的实际分辨率


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=SRC)
    ap.add_argument("--h", type=int, default=72, help="logo 在屏上的高度（px）")
    ap.add_argument("--out", default="logo_mb.h")
    a = ap.parse_args()

    im = Image.open(a.src).convert("RGBA")
    # ① 先按 alpha 的包围盒裁掉四周空白（原图可能带 padding）
    bbox = im.split()[3].getbbox()
    if bbox:
        im = im.crop(bbox)
    w0, h0 = im.size
    # ② 等比缩放到目标高度（LANCZOS 保边，再合成黑底；不能先合成再缩，会把红边糊暗）
    th = a.h
    tw = max(1, int(round(w0 * th / h0)))
    if tw > SW:                      # 宽度超屏 → 反过来按宽度锁
        tw = SW
        th = max(1, int(round(h0 * tw / w0)))
        im = im.resize((tw, th), Image.LANCZOS)
    else:
        im = im.resize((tw, th), Image.LANCZOS)

    bg = Image.new("RGBA", (tw, th), (0, 0, 0, 255))
    bg.alpha_composite(im)
    rgb = np.asarray(bg.convert("RGB")).astype(np.uint16)

    # ③ 合成 RGB565（自然顺序，**不交换字节**，见文件头注释①）
    r5 = (rgb[:, :, 0] >> 3) & 0x1F
    g6 = (rgb[:, :, 1] >> 2) & 0x3F
    b5 = (rgb[:, :, 2] >> 3) & 0x1F
    px = (r5 << 11) | (g6 << 5) | b5
    flat = px.reshape(-1)

    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        f.write("// ============================================================\n")
        f.write("//  logo_mb.h —— MakerBaby 开机 logo（RGB565，自然字节序）\n")
        f.write("//  【自动生成，不要手改】改图请改 gen_logo.py 的 --src / --h 再重跑。\n")
        f.write("//  来源：%s\n" % os.path.basename(a.src))
        f.write("//  尺寸：%d x %d（屏 %d x %d，居中）\n" % (tw, th, SW, SH))
        f.write("//  ★数组是 const，住 flash；绘制时逐行 memcpy 到内部 RAM 再 writePixels。\n")
        f.write("//  ★若屏上出现红蓝互串的鬼影色 = 有人在这里又做了一次字节交换。\n")
        f.write("// ============================================================\n")
        f.write("#pragma once\n#include <stdint.h>\n\n")
        f.write("#define LOGO_MB_W %d\n#define LOGO_MB_H %d\n\n" % (tw, th))
        f.write("static const uint16_t LOGO_MB_PIX[LOGO_MB_W * LOGO_MB_H] = {\n")
        per = 16
        for i in range(0, len(flat), per):
            chunk = flat[i:i + per]
            f.write("  " + ",".join("0x%04X" % int(v) for v in chunk) + ",\n")
        f.write("};\n")

    # ④ 出 1:1 的屏模拟图（3x NEAREST），肉眼确认"字看不看得清"
    screen = np.zeros((SH, SW, 3), np.uint8)
    x0, y0 = (SW - tw) // 2, (SH - th) // 2
    screen[y0:y0 + th, x0:x0 + tw] = np.asarray(bg.convert("RGB"))
    big = Image.fromarray(screen).resize((SW * 3, SH * 3), Image.NEAREST)
    big.save("_logo_preview.png")

    print("logo_mb.h: %d x %d, %d px, %.1f KB flash" % (tw, th, len(flat), len(flat) * 2 / 1024))
    print("preview -> _logo_preview.png")


if __name__ == "__main__":
    main()
