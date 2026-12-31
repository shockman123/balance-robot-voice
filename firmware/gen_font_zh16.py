# -*- coding: utf-8 -*-
"""
gen_font_zh16.py — 重新生成 font_zh16.h（宋体 16px / GB2312 点阵）
================================================================================
用法： python gen_font_zh16.py            # 全库（行 A1~F7，7444 字，256KB）
       python gen_font_zh16.py --level1   # 只要一级常用字（行 B0~D7，3755 字，约 120KB）

原理：没有 PIL 也没关系 —— 直接 ctypes 调 Windows GDI（gdi32），
      CreateFontW(-16, GB2312_CHARSET=134, "SimSun") + TextOutW + 32bpp DIB 读回二值化。
      宋体 16px 本身就是一套 16×16 点阵，比任何 u8g2 字库都好用且零依赖。

输出布局：稠密排列，偏移 = ((hi-0xA1)*94 + (lo-0xA1)) * 32，不要索引表。
      每字 32 字节，MSB 在前：byte[2r]=第 r 行左 8 像素，byte[2r+1]=右 8 像素。
"""
import ctypes, ctypes.wintypes as wt, io, os, sys

LEVEL1 = "--level1" in sys.argv
HI0, HI1 = (0xB0, 0xD7) if LEVEL1 else (0xA1, 0xF7)
COLS = 94
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "font_zh16.h")

gdi32 = ctypes.windll.gdi32

class BMIH(ctypes.Structure):
    _fields_ = [("biSize", wt.DWORD), ("biWidth", wt.LONG), ("biHeight", wt.LONG),
                ("biPlanes", wt.WORD), ("biBitCount", wt.WORD), ("biCompression", wt.DWORD),
                ("biSizeImage", wt.DWORD), ("biXPelsPerMeter", wt.LONG),
                ("biYPelsPerMeter", wt.LONG), ("biClrUsed", wt.DWORD), ("biClrImportant", wt.DWORD)]

class BMI(ctypes.Structure):
    _fields_ = [("bmiHeader", BMIH), ("bmiColors", wt.DWORD * 3)]

gdi32.CreateCompatibleDC.restype = wt.HDC
gdi32.CreateCompatibleDC.argtypes = [wt.HDC]
gdi32.CreateDIBSection.restype = wt.HBITMAP
gdi32.CreateDIBSection.argtypes = [wt.HDC, ctypes.POINTER(BMI), wt.UINT,
                                   ctypes.POINTER(ctypes.c_void_p), wt.HANDLE, wt.DWORD]
gdi32.SelectObject.restype = wt.HGDIOBJ
gdi32.SelectObject.argtypes = [wt.HDC, wt.HGDIOBJ]
gdi32.CreateFontW.restype = wt.HFONT
gdi32.CreateFontW.argtypes = [ctypes.c_int]*5 + [wt.DWORD]*8 + [wt.LPCWSTR]
gdi32.SetBkMode.argtypes = [wt.HDC, ctypes.c_int]
gdi32.SetTextColor.argtypes = [wt.HDC, wt.COLORREF]
gdi32.TextOutW.argtypes = [wt.HDC, ctypes.c_int, ctypes.c_int, wt.LPCWSTR, ctypes.c_int]

W = H = 16
hdc = gdi32.CreateCompatibleDC(0)
bmi = BMI()
bmi.bmiHeader.biSize = ctypes.sizeof(BMIH)
bmi.bmiHeader.biWidth = W
bmi.bmiHeader.biHeight = -H          # 负 = 自上而下
bmi.bmiHeader.biPlanes = 1
bmi.bmiHeader.biBitCount = 32
ppv = ctypes.c_void_p()
hbmp = gdi32.CreateDIBSection(hdc, ctypes.byref(bmi), 0, ctypes.byref(ppv), None, 0)
gdi32.SelectObject(hdc, hbmp)
gdi32.SelectObject(hdc, gdi32.CreateFontW(-16, 0, 0, 0, 400, 0, 0, 0, 134, 3, 5, 6, 0, "SimSun"))
gdi32.SetBkMode(hdc, 1)
gdi32.SetTextColor(hdc, 0x00FFFFFF)
buf = (ctypes.c_ubyte * (W * H * 4)).from_address(ppv.value)

def blank16():
    ctypes.memset(ppv.value, 0, W * H * 4)
    gdi32.TextOutW(hdc, 0, 0, ctypes.c_wchar_p(" "), 1)

def glyph32(ch):
    ctypes.memset(ppv.value, 0, W * H * 4)
    gdi32.TextOutW(hdc, 0, 0, ctypes.c_wchar_p(ch), 1)
    out = bytearray(32)
    for y in range(16):
        b0 = b1 = 0
        for x in range(16):
            o = (y * W + x) * 4
            if (buf[o] or buf[o+1] or buf[o+2]) > 96:
                if x < 8: b0 |= 0x80 >> x
                else:     b1 |= 0x80 >> (x - 8)
        out[y*2] = b0; out[y*2+1] = b1
    return bytes(out)

data, filled = bytearray(), 0
for hi in range(HI0, HI1 + 1):
    for lo in range(0xA1, 0xA1 + COLS):
        try:
            ch = bytes([hi, lo]).decode("gb2312")
        except Exception:
            data += bytes(32); continue
        g = glyph32(ch)
        if g != bytes(32): filled += 1
        data += g

ascii_data = bytearray()
for code in range(0x20, 0x7F):
    ctypes.memset(ppv.value, 0, W * H * 4)
    gdi32.TextOutW(hdc, 0, 0, ctypes.c_wchar_p(chr(code)), 1)
    for y in range(16):
        b = 0
        for x in range(8):
            o = (y * W + x) * 4
            if (buf[o] or buf[o+1] or buf[o+2]) > 96:
                b |= 0x80 >> x
        ascii_data.append(b)

def emit(name, d, per):
    out = [f"static const uint8_t {name}[{len(d)}] = {{"]
    for i in range(0, len(d), per):
        out.append("  " + ",".join(f"0x{b:02X}" for b in d[i:i+per]) + ",")
    out.append("};")
    return "\n".join(out)

rows = HI1 - HI0 + 1
hdr = f'''#pragma once
/*
 * font_zh16.h — 宋体 16px 点阵字库（GB2312），★由 gen_font_zh16.py 自动生成，不要手改
 * ============================================================================
 * 覆盖：行 0x{HI0:02X}~0x{HI1:02X} × 94 列 = {rows*COLS} 槽位（非空 {filled} 字）
 * 偏移：((hi-0x{HI0:02X})*94 + (lo-0xA1)) * 32，稠密排列，无需索引表
 * 每字 16×16 = 32 字节，MSB 在前：byte[2r]=第 r 行左 8 像素，byte[2r+1]=右 8 像素
 * 体积：{len(data)} 字节（≈{len(data)//1024}KB），只占 flash(app 分区)，不占 RAM
 * ASCII：font_ascii16 为 0x20~0x7E，8×16，每字 16 字节
 */
#include <stdint.h>

#define FONT_ZH_HI0  0x{HI0:02X}
#define FONT_ZH_HI1  0x{HI1:02X}
#define FONT_ZH_COLS 94
#define FONT_ZH_ROWS {rows}
#define FONT_ZH_BYTES 32
#define FONT_ASCII_FIRST 0x20
#define FONT_ASCII_LAST  0x7E

{emit("font_zh16", data, 32)}

{emit("font_ascii16", ascii_data, 16)}

static inline const uint8_t* fontZhGlyph(uint8_t hi, uint8_t lo)
{{
  if (hi < FONT_ZH_HI0 || hi > FONT_ZH_HI1 || lo < 0xA1 || lo > 0xA1 + FONT_ZH_COLS - 1)
    return nullptr;
  const uint32_t idx = (uint32_t)(hi - FONT_ZH_HI0) * FONT_ZH_COLS + (uint32_t)(lo - 0xA1);
  return &font_zh16[idx * FONT_ZH_BYTES];
}}

static inline const uint8_t* fontAsciiGlyph(uint8_t c)
{{
  if (c < FONT_ASCII_FIRST || c > FONT_ASCII_LAST) return nullptr;
  return &font_ascii16[(uint32_t)(c - FONT_ASCII_FIRST) * 16];
}}
'''
io.open(OUT, "w", encoding="utf-8", newline="\n").write(hdr)
print(f"OK: {OUT}  {os.path.getsize(OUT)/1048576:.2f}MB 源码 / 数据 {len(data)} 字节 ({len(data)//1024}KB), 非空 {filled} 字")
