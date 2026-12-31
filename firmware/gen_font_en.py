# -*- coding: utf-8 -*-
"""生成英文大字号 1bpp 字模（背单词页专用）→ font_en96.h

为什么不用内置 5x7 字体：
    内置字体是 5×7 **点阵**，`setTextSize(14)` 把一个像素放大成 14×14 的方块，
    笔画边缘全是大色块 —— 用户原话：「单词显示的太难看了，就好像一个二维码的图了，
    很难辨认」。放大倍数越大越像二维码，这是点阵字体的本质，不是调参数能救的。

为什么不用 GFXfont / u8g2：
    · 本机 Arduino_GFX 只带 u8g2 的 7~11px 中文字体，放大后同样是块状；
    · GFXfont 需要 Fonts/FreeSans*.h，这个库版本里没有。
    → 自己用 PIL 从系统 TTF 渲染 **96px 原生字模**，画的时候 1:1 贴上去，
      边缘就是字体本身的形状，不再有方块感。

字形规格：
    · 字体：Arial Bold（C:\\Windows\\Fonts\\arialbd.ttf）
    · 画布高 96px，基线在 y=79（留 descender 空间给 g/p/y）
    · 只收 ASCII 32~126（95 个字符）
    · 1bpp，每行按整字节对齐（正好是 Arduino_GFX drawBitmap 的要求）
    · 每字符单独记录宽度 → 比例字体，i/l 不会占一个大格

太长怎么办：固件里按可用宽度做**整数/非整数最近邻缩放**（见 eyesDrawWord），
    所以只需要这一档字模，不用为每个长度各生成一套。

用法：
    python gen_font_en.py
    → 同目录生成 font_en96.h（~60KB 源码），eyes.h 里 #include 它
"""
import os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "font_en96.h")

CELL_H = 96
BASELINE = 79
FONT_PATHS = [
    r"C:\Windows\Fonts\arialbd.ttf",
    r"C:\Windows\Fonts\segoeuib.ttf",
    r"C:\Windows\Fonts\arial.ttf",
]
FIRST, LAST = 32, 126
GAP = 3                       # 字符间固定间距（px），拼进 adv 里


def pick_font():
    for p in FONT_PATHS:
        if os.path.exists(p):
            return p, ImageFont.truetype(p, CELL_H)
    raise SystemExit("找不到可用的 TTF（试过 arialbd/segoeuib/arial）")


def render(ch, font):
    """把一个字符渲染成 1bpp 位图，返回 (w, byteWidth, bytes)。"""
    w = max(1, int(round(font.getlength(ch))))
    img = Image.new("L", (w + 4, CELL_H), 0)
    d = ImageDraw.Draw(img)
    try:
        d.text((0, BASELINE), ch, font=font, fill=255, anchor="ls")
    except ValueError:
        d.text((0, BASELINE - CELL_H), ch, font=font, fill=255)
    # 二值化：>96 算实心（Arial Bold 的边缘灰阶把它压到实心一侧，笔画更饱满）
    bw = img.point(lambda v: 255 if v > 96 else 0).convert("1")
    bx = (w + 7) // 8
    data = bytearray(bx * CELL_H)
    px = bw.load()
    for y in range(CELL_H):
        for x in range(w):
            if px[x, y]:
                data[y * bx + (x >> 3)] |= 0x80 >> (x & 7)
    return w, bx, bytes(data)


def main():
    path, font = pick_font()
    print(f"字体: {path}")

    ws, advs, offs, blob = [], [], [], bytearray()
    for code in range(FIRST, LAST + 1):
        ch = chr(code)
        if code == 32:                     # 空格：无位图，只有前进宽度
            w, bx, data = 0, 0, b""
        else:
            w, bx, data = render(ch, font)
        ws.append(w)
        advs.append(w + GAP if w else CELL_H // 3)
        offs.append(len(blob))
        blob += data

    n = LAST - FIRST + 1
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("#pragma once\n")
        f.write("// ★自动生成，别手改 —— 生成器：gen_font_en.py\n")
        f.write("// Arial Bold 96px / 1bpp / 基线 y=%d / ASCII %d~%d\n"
                % (BASELINE, FIRST, LAST))
        f.write("// 用途：eyes.h 的背单词页（内置 5x7 点阵放大 14 倍像二维码）\n")
        f.write("#include <Arduino.h>\n\n")
        f.write("#define FONT_EN_FIRST %d\n" % FIRST)
        f.write("#define FONT_EN_LAST  %d\n" % LAST)
        f.write("#define FONT_EN_CELL_H %d\n" % CELL_H)
        f.write("#define FONT_EN_BASE_Y %d\n\n" % BASELINE)

        for name, arr in (("fontEnW", ws), ("fontEnAdv", advs),
                          ("fontEnOff", offs)):
            f.write("static const %s %s[%d] PROGMEM = {\n"
                    % ("uint16_t" if name == "fontEnOff" else "uint8_t", name, n))
            for i in range(0, n, 24):
                f.write("  " + ",".join(str(v) for v in arr[i:i + 24]) + ",\n")
            f.write("};\n\n")

        f.write("static const uint8_t fontEnBmp[%d] PROGMEM = {\n" % len(blob))
        for i in range(0, len(blob), 24):
            f.write("  " + ",".join(str(b) for b in blob[i:i + 24]) + ",\n")
        f.write("};\n")

    kb = os.path.getsize(OUT) / 1024.0
    print(f"已生成 {OUT}  ({len(blob)/1024.0:.1f}KB 位图 / 文件 {kb:.0f}KB)")
    print(f"字符数 {n}，最大字宽 {max(ws)}px")


if __name__ == "__main__":
    main()
