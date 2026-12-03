import sys
from PIL import Image, ImageDraw, ImageFont, ImageSequence
src, out, lang = sys.argv[1:4]
J = '/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf'
B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
fnt = ImageFont.truetype(J if lang=='ja' else B, 30 if lang=='ja' else 26)
sm = ImageFont.truetype(B, 16)
caps = {'ja': ['センサーを持って歩くだけ', '階段を下りて、また上ると…', '3Dの地図ができあがる'],
        'en': ['Just walk with a 3D sensor…', '…down the stairs and back up…', '…and a 3D map builds itself']}[lang]
im = Image.open(src)
frames = [f.convert('RGB').crop((0, 32, 640, 334)) for f in ImageSequence.Iterator(im)]
n = len(frames); W, H = 640, 302 + 56 + 28
outf = []
for i, f in enumerate(frames):
    c = Image.new('RGB', (W, H), (14, 17, 23)); c.paste(f, (0, 56))
    d = ImageDraw.Draw(c)
    t = caps[min(2, i * 3 // n)]
    d.text((W // 2, 30), t, font=fnt, fill='white', anchor='mm')
    d.text((W // 2, H - 14), 'github.com/rsasaki0109/lidar_slam  ·  open source', font=sm, fill=(170, 180, 195), anchor='mm')
    outf.append(c)
dur = [100] * n; dur[-1] = 2500
pal = [f.quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE) for f in outf]
pal[0].save(out, save_all=True, append_images=pal[1:], duration=dur, loop=0, optimize=True)
