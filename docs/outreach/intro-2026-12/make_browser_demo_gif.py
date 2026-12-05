"""Cut a Playwright screen recording of the browser app into a captioned promo GIF.

usage: [PROMO_FPS=30 PROMO_SCALE=1.6] make_browser_demo_gif.py RECORDING.webm OUT.gif|OUT.mp4 ja|en WORKDIR START,FRAMED,DONE,ORBIT

The recording is made by record_browser_demo.js (1280x720). Segment times below are
recording seconds: the four MARK times that script logs (start, framed, done, orbit).
"""
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

video, out, lang, work = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4])
import os
FPS = int(os.environ.get('PROMO_FPS', 12))
K = float(os.environ.get('PROMO_SCALE', 1.0))  # 1.6 gives 1280x720 video
W, H = int(800 * K) // 2 * 2, int(450 * K) // 2 * 2
TOP, BOT = int(52 * K) // 2 * 2, int(24 * K) // 2 * 2
JA = '/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
big = ImageFont.truetype(JA if lang == 'ja' else BOLD, int((28 if lang == 'ja' else 24) * K))
small = ImageFont.truetype(BOLD, int(13 * K))
CAP = {
    'ja': {
        'open': 'インストール不要。ブラウザで開くだけ',
        'run': 'あなたのPCの中で、3D地図ができていく',
        'loop': '一周して戻ると、ずれを自動で補正',
        'save': 'できた地図はそのまま保存できる',
    },
    'en': {
        'open': 'No install. Just open a web page',
        'run': 'A 3D map builds on your own machine',
        'loop': 'Back at the start, the drift is fixed',
        'save': 'Save the map as PCD / PLY / LAS',
    },
}[lang]
FOOT = 'rsasaki0109.github.io/lidar_slam  ·  WebAssembly  ·  data: Zenodo 14841855 (CC BY 4.0)'
start, framed, done, orbit = (float(x) for x in sys.argv[5].split(','))
LOOP_AT = framed + 57.0  # the loop closes at ~234 s of data, played at 4x

# (start, end, speed, caption) in recording seconds
SEGMENTS = [
    (1.0, start + 0.3, 2.0, 'open'),
    (start + 0.3, framed + 0.2, 3.0, 'run'),
    (framed + 0.2, done, 10.0, 'run'),
    (done, done + 2.0, 1.0, 'save'),
    (done + 2.0, orbit, 8.0, 'save'),
]

frames_dir = work / 'frames'
frames_dir.mkdir(parents=True, exist_ok=True)
for f in frames_dir.glob('*.png'):
    f.unlink()
n = 0
bg = (7, 9, 14)
for si, (a, b, speed, key) in enumerate(SEGMENTS):
    seg = work / f'seg{si}'
    seg.mkdir(exist_ok=True)
    for f in seg.glob('*.png'):
        f.unlink()
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-ss', str(a), '-to', str(b), '-i', video,
                    '-vf', f'setpts=PTS/{speed},fps={FPS},scale={W}:{H}:flags=lanczos',
                    str(seg / 'f_%04d.png')], check=True)
    files = sorted(seg.glob('f_*.png'))
    for i, f in enumerate(files):
        src_t = a + i * speed / FPS
        cap = CAP['loop'] if key == 'run' and src_t >= LOOP_AT else CAP[key]
        c = Image.new('RGB', (W, TOP + H + BOT), bg)
        c.paste(Image.open(f).convert('RGB'), (0, TOP))
        d = ImageDraw.Draw(c)
        d.text((W // 2, TOP // 2), cap, font=big, fill='white', anchor='mm')
        d.text((W // 2, TOP + H + BOT // 2), FOOT, font=small, fill=(170, 180, 195), anchor='mm')
        c.save(frames_dir / f'o_{n:05d}.png')
        n += 1
# hold the last frame 1.5 s
last = frames_dir / f'o_{n - 1:05d}.png'
for _ in range(int(1.5 * FPS)):
    Image.open(last).save(frames_dir / f'o_{n:05d}.png')
    n += 1

if out.endswith('.mp4'):
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-framerate', str(FPS), '-i', str(frames_dir / 'o_%05d.png'),
                    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', '-preset', 'slow',
                    '-movflags', '+faststart', out], check=True)
    print(out, n, 'frames', n / FPS, 's')
    sys.exit(0)
subprocess.run(['ffmpeg', '-v', 'error', '-y', '-framerate', str(FPS), '-i', str(frames_dir / 'o_%05d.png'),
                '-vf', 'split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];'
                       '[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle',
                out], check=True)
print(out, n, 'frames', n / FPS, 's')
