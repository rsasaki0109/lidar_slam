"""Join map-building frames and first-person fly-through frames into one captioned GIF.

usage: make_promo_fpv_gif.py BUILD_FRAMES_DIR FPV_FRAMES_DIR OUT.gif ja|en

BUILD_FRAMES_DIR: frames of tools/readme_media/render_lidar_demo.py --mode slam --overview (640x360).
FPV_FRAMES_DIR:   frames of tools/readme_media/render_fpv_flythrough.py (640x360).
"""
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

build_dir, fpv_dir, out, lang = sys.argv[1:5]
JA = '/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
big = ImageFont.truetype(JA if lang == 'ja' else BOLD, 30 if lang == 'ja' else 26)
small = ImageFont.truetype(BOLD, 14)
CAPS = {
    'ja': ['センサーを持って歩くだけで…', '3Dの地図ができていく', '地図の中に入ってみると…'],
    'en': ['Just walk with a 3D sensor…', '…and a 3D map builds itself', 'Now step inside the map…'],
}[lang]
FOOT = 'github.com/rsasaki0109/lidar_slam  ·  data: Koide et al. (CC BY 4.0)'
BG = (14, 17, 23)
W, TOP, BODY, BOT = 640, 56, 304, 26
FRAME_MS = 70

build = sorted(Path(build_dir).glob('frame_*.png'))
fpv = sorted(Path(fpv_dir).glob('frame_*.png'))


def card(img, caption):
    c = Image.new('RGB', (W, TOP + BODY + BOT), BG)
    c.paste(img.resize((W, BODY)) if img.size != (W, BODY) else img, (0, TOP))
    d = ImageDraw.Draw(c)
    d.text((W // 2, TOP // 2), caption, font=big, fill='white', anchor='mm')
    d.text((W // 2, TOP + BODY + BOT // 2), FOOT, font=small, fill=(170, 180, 195), anchor='mm')
    return c


frames, durs = [], []
for i, p in enumerate(build):
    # the overview renderer draws a 30 px title bar and a footer; keep the map only
    img = Image.open(p).convert('RGB').crop((0, 31, 640, 335))
    frames.append(card(img, CAPS[0] if i < len(build) // 2 else CAPS[1]))
    durs.append(FRAME_MS)
durs[-1] = 1500  # hold the finished map
for i, p in enumerate(fpv):
    img = Image.open(p).convert('RGB').crop((0, 28, 640, 332))
    frames.append(card(img, CAPS[2]))
    durs.append(FRAME_MS)
durs[-1] = 1000

pal = [f.quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE) for f in frames]
pal[0].save(out, save_all=True, append_images=pal[1:], duration=durs, loop=0, optimize=True)
print(out, len(frames), 'frames', sum(durs) / 1000, 's')
