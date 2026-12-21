"""Generate the read-only LT7589 result table and its indexed sprites."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pymupdf
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
SOURCE = HERE / 'real_sources'
INK = '#141414'
PAPER = 'white'
STOP = (600, 8, 785, 66)
COLUMNS = (24, 136, 400, 566, 776)
ROWS = (186, 294, 402)
# 序号图标 13 个（0..12），名称图标 55 个（0 空白 + 1..54），简图图标 55 个。
SERIAL, NAME, SKETCH = 0, 13, 68
COUNT = 55                       # 名称/简图各 55（0 空白 + 54 类）
# 形状顺序（形状索引 0..8 对应形状码 1..9）：
SHAPES = ('长方体', '圆柱', '五棱柱', '球', '圆锥', '三棱柱', '三棱锥', '六棱锥', '六棱柱')
# 颜色顺序（颜色索引 0..5 对应颜色码 1..6，与相机 color_id 一致）：红蓝绿黄黑白
COLORS = ('红色', '蓝色', '绿色', '黄色', '黑色', '白色')
# 索引 0 为灰度未知色；1..6 与颜色码对应。
PALETTE = ('#b9b9b9', '#e63b39', '#236ddb', '#189c68', '#f6c50f', '#27282b', '#ffffff')

# 旧编码（已废弃，勿用）：颜色优先 value=1+shape+3*(color-1)。
# 新编码：类型码 value = 1 + 形状索引*6 + 颜色索引（1..54，形状优先，形状内 6 色）。


def _rgb(h):
    return tuple(int(h[i:i + 2], 16) for i in (1, 3, 5))


def _hex(rgb):
    return '#' + ''.join('%02x' % max(0, min(255, round(v))) for v in rgb)


def _mix(h, target, amount):
    base = _rgb(h)
    return _hex(tuple(base[i] * (1 - amount) + target[i] * amount for i in range(3)))


def face_fills(color):
    """每个形状三个可见面的填充色（索引 0/1/2），黑白色单独处理以保证白底可见。"""
    base = PALETTE[color]
    if color == 5:                      # 黑：描边同为深色，改用偏亮灰分层
        return ['#4a4a4d', '#5b5b60', '#38383b']
    if color == 6:                      # 白：用浅灰分层，避免整块纯白只剩描边
        return ['#d7d7d7', '#efefef', '#bfbfbf']
    return [_mix(base, (0, 0, 0), a) for a in (0.24, 0.02, 0.42)]


def label(canvas, center, value, size, bold=False, latin=False, ink=INK):
    f = ('arialbd.ttf' if bold else 'arial.ttf') if latin else ('msyhbd.ttc' if bold else 'msyh.ttc')
    face = ImageFont.truetype('C:/Windows/Fonts/' + f, size)
    draw = ImageDraw.Draw(canvas)
    x0, y0, x1, y1 = draw.textbbox((0, 0), value, font=face)
    x, y = center
    draw.text((round(x - (x0 + x1) / 2), round(y - (y0 + y1) / 2)), value, fill=ink, font=face)


def _legacy_diagram(shape, color):
    """长方体/圆柱/五棱柱：投影已有 SVG 面。"""
    filename, view, size = (
        ('Cuboid_no_label.svg', '15 24 606 324', (134, 72)),
        ('Circular_cylinder_rh.svg', '-4 -4 198 244', (72, 88)),
        ('Blue_pentagonal_prism.svg', '-3 -3 169 171', (86, 88)),
    )[shape]
    paths = list(ET.parse(SOURCE / filename).iter('{http://www.w3.org/2000/svg}path'))
    if shape == 0:
        faces = [paths[0], paths[1], paths[2]]
    elif shape == 1:
        faces = [paths[0], None, ET.Element('ellipse', cx='95', cy='49', rx='93', ry='47')]
    else:
        by_id = {p.get('id'): p for p in paths}
        faces = [by_id['path42'], by_id['path44'], by_id['path40']]
    width, height = size
    svg = ET.Element('svg', xmlns='http://www.w3.org/2000/svg', viewBox=view,
                     width=str(4 * width), height=str(4 * height))
    fills = face_fills(color)
    stroke = str(2.3 * float(view.split()[2]) / width)
    for i, face in enumerate(faces):
        if face is None:
            continue
        attrs = {'d': face.get('d')} if face.get('d') else face.attrib.copy()
        attrs.update({'stroke': '#111111', 'stroke-width': stroke,
                      'stroke-linejoin': 'round', 'fill': fills[i]})
        ET.SubElement(svg, 'path' if 'd' in attrs else 'ellipse', attrs)
    with pymupdf.open(stream=ET.tostring(svg), filetype='svg') as doc:
        pix = doc[0].get_pixmap(alpha=False)
        return Image.frombytes('RGB', (pix.width, pix.height), pix.samples).resize(
            size, Image.Resampling.LANCZOS)


def _proc_diagram(shape, color):
    """球/圆锥/三棱柱/三棱锥/六棱锥/六棱柱：在 150×96 坐标系内用多边形绘制，再超采样。"""
    S = 3
    W, H = 150 * S, 96 * S
    im = Image.new('RGB', (W, H), PAPER)
    d = ImageDraw.Draw(im)
    f = face_fills(color)
    lw = 2 * S

    def P(pts):
        return [(x * S, y * S) for x, y in pts]

    def poly(pts, fill):
        d.polygon(P(pts), fill=fill, outline='#111111', width=lw)

    def ell(cx, cy, rx, ry, fill, outline=True):
        box = (int((cx - rx) * S), int((cy - ry) * S), int((cx + rx) * S), int((cy + ry) * S))
        d.ellipse(box, fill=fill, outline='#111111' if outline else None, width=lw if outline else 1)

    if shape == 3:                      # 球
        ell(75, 48, 41, 34, f[0])
        hl = _mix(PALETTE[color], (255, 255, 255), 0.55 if color != 6 else 0.0)
        ell(64, 38, 16, 12, hl, outline=False)
        ell(75, 48, 41, 34, None, outline=True)
    elif shape == 4:                    # 圆锥
        ell(75, 74, 34, 10, f[2])
        poly([(75, 15), (41, 74), (109, 74)], f[1])
        poly([(75, 15), (41, 74), (75, 26)], f[0])
        d.arc((int(41 * S), int(64 * S), int(109 * S), int(84 * S)), 0, 180,
              fill='#111111', width=lw)
    elif shape == 5:                    # 三棱柱
        A, B, C = (52, 80), (104, 80), (78, 34)
        dx, dy = 18, -20
        A2, B2, C2 = (A[0] + dx, A[1] + dy), (B[0] + dx, B[1] + dy), (C[0] + dx, C[1] + dy)
        poly([A2, B2, C2], f[2])
        poly([C, C2, B2, B], f[2])
        poly([A, B, B2, A2], f[2])
        poly([A, B, C], f[1])
        poly([C, C2, B2, B], f[0])
    elif shape == 6:                    # 三棱锥
        L, F, R, K = (40, 72), (75, 86), (110, 72), (75, 60)
        px, py = 75, 14
        poly([L, K, R, F], f[2])
        poly([(px, py), L, F], f[0])
        poly([(px, py), F, R], f[1])
    elif shape == 7:                    # 六棱锥
        cx, cy, rx, ry = 75, 72, 38, 15
        base = [(cx + rx * math.cos(math.radians(a)), cy + ry * math.sin(math.radians(a)))
                for a in range(0, 360, 60)]
        px, py = 75, 12
        poly(base, f[2])
        for i in range(6):
            x1, y1 = base[i]
            x2, y2 = base[(i + 1) % 6]
            if (y1 + y2) / 2 >= cy:     # 只画前半圈可见面
                poly([(px, py), (x1, y1), (x2, y2)], f[i % 2])
    else:                               # 六棱柱（shape==8）
        cx, rx, ry, ty, by = 75, 34, 13, 34, 66
        top = [(cx + rx * math.cos(math.radians(a)), ty + ry * math.sin(math.radians(a)))
               for a in range(0, 360, 60)]
        bot = [(x, y + (by - ty)) for x, y in top]
        poly(bot, f[2])
        for i in range(6):
            x1, y1 = top[i]
            x2, y2 = top[(i + 1) % 6]
            b1 = (x1, y1 + (by - ty))
            b2 = (x2, y2 + (by - ty))
            if (y1 + y2) / 2 >= ty:     # 前半圈侧壁
                poly([(x1, y1), (x2, y2), b2, b1], f[0] if i % 2 else f[1])
        poly(top, f[2])
    return im.resize((150, 96), Image.Resampling.LANCZOS)


def diagram(shape, color):
    if shape <= 2:
        return _legacy_diagram(shape, color)
    return _proc_diagram(shape, color)


def table():
    im = Image.new('RGB', (800, 480), PAPER)
    d = ImageDraw.Draw(im)
    label(im, (98, 37), '分拣记录', 35, True)
    d.line((192, 24, 192, 51), fill=INK, width=2)
    label(im, (243, 38), 'REAL', 21, True, True)
    d.rounded_rectangle(STOP, 10, fill='#cf1727')
    d.rectangle((620, 27, 639, 46), fill=PAPER)
    label(im, (710, 37), 'STOP', 32, True, True, PAPER)
    d.rectangle((24, 74, 776, 456), outline=INK, width=3)
    for x in COLUMNS[1:-1]:
        d.line((x, 74, x, 456), fill=INK, width=2)
    for y in (132, 240, 348):
        d.line((24, y, 776, y), fill=INK, width=3 if y == 132 else 2)
    for i, word in enumerate(('序号', '货物名称', '图片', '分拣成功总数量')):
        label(im, ((COLUMNS[i] + COLUMNS[i + 1]) // 2, 103), word, 25, True)
    return im


def widgets():
    for row, y in enumerate(ROWS):
        for col, (start, count, w, h) in enumerate(((SERIAL, 13, 80, 62), (NAME, COUNT, 244, 72),
                                                    (SKETCH, COUNT, 150, 96), (SERIAL, 13, 80, 62))):
            idx = 4 * row + col
            x = (COLUMNS[col] + COLUMNS[col + 1] - w) // 2
            yield idx, start, count, x, y - h // 2, w, h


def config():
    result = ''
    for idx, start, count, x, y, w, h in widgets():
        result += (f'icon_{idx}:0xFFFF,2,0x{0x0140 + idx:04X},2,{x},{y},{w},{h},'
                   f'{start:04d}.png,{start + count - 1:04d}.png,,,0,{count - 1},'
                   f'icon_{idx},Disable,0xFFFF,1;\n')
    return result


def generate(pictures, icons):
    bg = table()
    bg.save(pictures / '0000.bmp')
    for n in range(13):
        glyph = Image.new('RGBA', (80, 62), PAPER)
        if n:
            label(glyph, (40, 31), str(n), 40, True, True)
        glyph.save(icons / f'{SERIAL + n:04d}.png')
    for value in range(COUNT):
        title = Image.new('RGBA', (244, 72), PAPER)
        drawing = Image.new('RGBA', (150, 96), PAPER)
        if value:
            si, ci = divmod(value - 1, 6)     # si 0..8 形状；ci 0..5 颜色
            label(title, (122, 36), COLORS[ci] + SHAPES[si], 31, True)
            sketch = diagram(si, ci + 1)
            drawing.paste(sketch, ((150 - sketch.width) // 2, (96 - sketch.height) // 2))
        title.save(icons / f'{NAME + value:04d}.png')
        drawing.save(icons / f'{SKETCH + value:04d}.png')
    preview = bg.copy()
    examples = ((0, 1), (4, 6), (8, 5))       # (形状索引, 颜色码)，仅用于人工核对
    for idx, start, count, x, y, w, h in widgets():
        row, col = divmod(idx, 4)
        si, cc = examples[row]
        value = row + 1 if col in (0, 3) else 1 + si * 6 + (cc - 1)
        with Image.open(icons / f'{start + value:04d}.png') as sprite:
            preview.paste(sprite, (x, y))
    preview.save(HERE / 'preview.png')


if __name__ == "__main__":
    for name in ("Picture", "Icon", "Plugin", "FontBin", "Gif", "Info", "MultiLanguage",
                 "Music", "Needle", "Variablecontrol", "Video", "WavBin"):
        (HERE / name).mkdir(exist_ok=True)
    generate(HERE / "Picture", HERE / "Icon")
    x, y, right, bottom = STOP
    body = ("Page:,0x0000,,0x0000,,0x0000,,0x0000,0000.bmp;RGBColor(255,255,255);REAL;Disable;0;0;Disable;\n"
            f"button_0:{x},{y},{right - x},{bottom - y},0x000D,,,,button_0,Enable,Disable,0x0000,0xFFFF,1;\n")
    (HERE / "Plugin/Page0000.cfg").write_text(body + config(), encoding="utf-8")
    (HERE / "REAL.uiprj").write_text("Page0000:0000.bmp;REAL;RGBColor(255,255,255);\n", encoding="utf-8")
