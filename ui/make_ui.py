"""Generate the read-only LT7589 result table and its indexed sprites."""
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
SERIAL, NAME, SKETCH = 0, 13, 20
# Index 0 means unknown.
COLORS = ('', '红色', '蓝色')
PALETTE = ('#b9b9b9','#e63b39','#236ddb')
SHAPES = ('长方体','圆柱','五棱柱')


def label(canvas, center, value, size, bold=False, latin=False, ink=INK):
    f = ('arialbd.ttf' if bold else 'arial.ttf') if latin else ('msyhbd.ttc' if bold else 'msyh.ttc')
    face = ImageFont.truetype('C:/Windows/Fonts/'+f, size)
    draw = ImageDraw.Draw(canvas)
    x0,y0,x1,y1 = draw.textbbox((0,0), value, font=face)
    x,y = center
    draw.text((round(x-(x0+x1)/2),round(y-(y0+y1)/2)),value,fill=ink,font=face)


def diagram(shape, color):
    # Project the visible SVG faces in source order. See real_sources/README.md.
    filename, view, size = (
        ('Cuboid_no_label.svg', '15 24 606 324', (134,72)),
        ('Circular_cylinder_rh.svg', '-4 -4 198 244', (72,88)),
        ('Blue_pentagonal_prism.svg', '-3 -3 169 171', (86,88)),
    )[shape]
    paths = list(ET.parse(SOURCE / filename).iter('{http://www.w3.org/2000/svg}path'))
    if shape == 0:
        faces = [paths[0], paths[1], paths[2]]
    elif shape == 1:
        faces = [paths[0], None, ET.Element('ellipse',cx='95',cy='49',rx='93',ry='47')]
    else:
        by_id = {p.get('id'):p for p in paths}
        faces = [by_id['path42'], by_id['path44'], by_id['path40']]
    width,height = size
    svg = ET.Element('svg',xmlns='http://www.w3.org/2000/svg',viewBox=view,
                     width=str(4*width),height=str(4*height))
    base = bytes.fromhex(PALETTE[color][1:])
    stroke = str(2.3*float(view.split()[2])/width)
    for i,face in enumerate(faces):
        if face is None:
            continue
        amount = (.68,.94,.23)[i] if color!=5 else (.025,.09,0)[i]
        fill = '#' + ''.join('%02x'%round(255*(1-amount)+v*amount) for v in base)
        attrs = {'d':face.get('d')} if face.get('d') else face.attrib.copy()
        attrs.update({'stroke':'#111111','stroke-width':stroke,'stroke-linejoin':'round','fill':fill})
        ET.SubElement(svg,'path' if 'd' in attrs else 'ellipse', attrs)
    with pymupdf.open(stream=ET.tostring(svg), filetype='svg') as doc:
        pix = doc[0].get_pixmap(alpha=False)
        return Image.frombytes('RGB',(pix.width,pix.height),pix.samples).resize(size,Image.Resampling.LANCZOS)


def table():
    im = Image.new('RGB',(800,480),PAPER)
    d = ImageDraw.Draw(im)
    label(im,(98,37),'分拣记录',35,True)
    d.line((192,24,192,51),fill=INK,width=2)
    label(im,(243,38),'REAL',21,True,True)
    d.rounded_rectangle(STOP,10,fill='#cf1727')
    d.rectangle((620,27,639,46),fill=PAPER)
    label(im,(710,37),'STOP',32,True,True,PAPER)
    d.rectangle((24,74,776,456),outline=INK,width=3)
    for x in COLUMNS[1:-1]:
        d.line((x,74,x,456),fill=INK,width=2)
    for y in (132,240,348):
        d.line((24,y,776,y),fill=INK,width=3 if y==132 else 2)
    for i,word in enumerate(('序号','货物名称','图片','分拣成功总数量')):
        label(im,((COLUMNS[i]+COLUMNS[i+1])//2,103),word,25,True)
    return im


def widgets():
    for row, y in enumerate(ROWS):
        for col, (start,count,w,h) in enumerate(((SERIAL,13,80,62),(NAME,7,244,72),
                                                (SKETCH,7,150,96),(SERIAL,13,80,62))):
            idx = 4*row+col
            x = (COLUMNS[col]+COLUMNS[col+1]-w)//2
            yield idx,start,count,x,y-h//2,w,h


def config():
    result = ''
    for idx,start,count,x,y,w,h in widgets():
        result += (f'icon_{idx}:0xFFFF,2,0x{0x0140+idx:04X},2,{x},{y},{w},{h},'
                   f'{start:04d}.png,{start+count-1:04d}.png,,,0,{count-1},'
                   f'icon_{idx},Disable,0xFFFF,1;\n')
    return result


def generate(pictures, icons):
    bg = table()
    bg.save(pictures/'0000.bmp')
    for n in range(13):
        glyph = Image.new('RGBA',(80,62),PAPER)
        if n:
            label(glyph,(40,31),str(n),40,True,True)
        glyph.save(icons/f'{SERIAL+n:04d}.png')
    for value in range(7):
        title = Image.new('RGBA',(244,72),PAPER)
        drawing = Image.new('RGBA',(150,96),PAPER)
        if value:
            color,shape = divmod(value-1,3)
            color += 1
            label(title,(122,36),COLORS[color]+SHAPES[shape],31,True)
            sketch = diagram(shape,color)
            drawing.paste(sketch,((150-sketch.width)//2,(96-sketch.height)//2))
        title.save(icons/f'{NAME+value:04d}.png')
        drawing.save(icons/f'{SKETCH+value:04d}.png')
    preview = bg.copy()
    examples = ((1,1),(2,2),(0,1))
    for idx,start,count,x,y,w,h in widgets():
        row,col = divmod(idx,4)
        shape,color = examples[row]
        value = row+1 if col in (0,3) else 1+shape+3*(color-1)
        with Image.open(icons/f'{start+value:04d}.png') as sprite:
            preview.paste(sprite,(x,y))
    preview.save(HERE/'preview.png')

if __name__ == "__main__":
    for name in ("Picture", "Icon", "Plugin", "FontBin", "Gif", "Info", "MultiLanguage",
                 "Music", "Needle", "Variablecontrol", "Video", "WavBin"):
        (HERE/name).mkdir(exist_ok=True)
    generate(HERE/"Picture", HERE/"Icon")
    x,y,right,bottom=STOP
    body=("Page:,0x0000,,0x0000,,0x0000,,0x0000,0000.bmp;RGBColor(255,255,255);REAL;Disable;0;0;Disable;\n"
          f"button_0:{x},{y},{right-x},{bottom-y},0x000D,,,,button_0,Enable,Disable,0x0000,0xFFFF,1;\n")
    (HERE/"Plugin/Page0000.cfg").write_text(body+config(), encoding="utf-8")
    (HERE/"REAL.uiprj").write_text("Page0000:0000.bmp;REAL;RGBColor(255,255,255);\n", encoding="utf-8")
