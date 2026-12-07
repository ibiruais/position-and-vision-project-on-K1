#!/usr/bin/env python3
"""YOLO 标注浏览器：在浏览器里逐张看仿真图 + 标注框。

不用装 GUI 软件：沙盒里没有 X11 socket，但网络是 host 的，起一个本地 HTTP
服务，浏览器打开 http://127.0.0.1:8770 即可。

用法:
  python3 scripts/label_viewer.py [--port 8770] [--data data/sim]

快捷键: ←/→ 上一张/下一张，r 随机，l 切换标签文字。
"""
import argparse
import io
import random
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']
COLORS = [(255, 60, 60), (255, 210, 0), (80, 140, 255), (0, 255, 255),
          (255, 0, 255), (255, 140, 0), (255, 255, 255), (80, 255, 80),
          (255, 120, 200)]
SCALE = 2
ROOT = Path(__file__).resolve().parent.parent


def font(size=14):
    for name in ('DejaVuSans.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def batches(data_dir: Path):
    return sorted(d for d in data_dir.iterdir() if (d / 'images').is_dir())


def images_of(batch: Path):
    return sorted((batch / 'images').glob('*.jpg'))


def parse_classes(raw: str):
    if not raw or raw == 'all':
        return set(range(9))
    out = set()
    for part in raw.split(','):
        try:
            out.add(int(part))
        except ValueError:
            pass
    return out or set(range(9))


class Handler(BaseHTTPRequestHandler):
    data_dir: Path = ROOT / 'data/sim'

    def log_message(self, *args):
        pass

    def send_html(self, html: str):
        body = html.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(parsed.query)
        if parsed.path == '/':
            return self.index()
        if parsed.path == '/view':
            return self.view(q)
        if parsed.path == '/img':
            return self.image(q, draw=True)
        if parsed.path == '/raw':
            return self.image(q, draw=False)
        self.send_error(404)

    def index(self):
        rows = []
        for b in batches(self.data_dir):
            n = len(images_of(b))
            rows.append(f'<tr><td><a href="/view?batch={b.name}&i=0">{b.name}</a></td>'
                        f'<td>{n}</td></tr>')
        self.send_html(f"""<!doctype html><html><head><meta charset="utf-8">
<title>YOLO 标注浏览器</title>
<style>body{{font-family:sans-serif;margin:24px;background:#f6f6f6}}
table{{border-collapse:collapse}}td,th{{padding:6px 16px;border-bottom:1px solid #ddd}}
a{{color:#06c;text-decoration:none}}</style></head><body>
<h2>仿真数据集批次</h2><table><tr><th>批次</th><th>图片数</th></tr>{''.join(rows)}</table>
<p>数据目录: {self.data_dir.resolve()}</p></body></html>""")

    def view(self, q):
        bs = batches(self.data_dir)
        if not bs:
            return self.send_error(500, 'no batches')
        bname = q.get('batch', [bs[0].name])[0]
        batch = self.data_dir / bname
        if not batch.is_dir():
            return self.send_error(404, 'batch not found')
        imgs = images_of(batch)
        if not imgs:
            return self.send_error(404, 'no images')
        try:
            i = int(q.get('i', ['0'])[0])
        except ValueError:
            i = 0
        i = max(0, min(i, len(imgs) - 1))
        cls = q.get('cls', ['all'])[0]
        labels = q.get('labels', ['1'])[0] != '0'
        img = imgs[i]
        lp = batch / 'labels' / f'{img.stem}.txt'
        lines = [ln for ln in lp.read_text().splitlines() if ln.strip()] if lp.is_file() else []
        counts = {}
        for ln in lines:
            c = int(ln.split()[0])
            counts[c] = counts.get(c, 0) + 1
        chip = ' '.join(
            f'<span style="background:rgb{COLORS[c]};color:#000;padding:2px 6px;'
            f'border-radius:4px;margin-right:4px">{CLASSES[c]}×{counts[c]}</span>'
            for c in sorted(counts))
        nav = []
        for b in bs:
            nav.append(f'<a href="/view?batch={b.name}&i=0&cls={cls}&labels={int(labels)}" '
                       f'style="margin-right:10px;{"font-weight:bold" if b.name == bname else ""}">{b.name}</a>')
        src = f'/img?batch={bname}&i={i}&cls={cls}&labels={int(labels)}'
        self.send_html(f"""<!doctype html><html><head><meta charset="utf-8">
<title>{bname} #{i}</title>
<style>body{{font-family:sans-serif;margin:18px;background:#f6f6f6}}
a{{color:#06c;text-decoration:none}} .bar{{margin-bottom:10px}}
img{{border:1px solid #999;image-rendering:pixelated;max-width:100%}}
code{{background:#eee;padding:2px 4px}}</style></head><body>
<div class="bar">{''.join(nav)}</div>
<div class="bar">
<a href="/view?batch={bname}&i={max(0, i-1)}&cls={cls}&labels={int(labels)}">← 上一张</a>
<b style="margin:0 12px">{bname} [{i+1}/{len(imgs)}] {img.name}</b>
<a href="/view?batch={bname}&i={min(len(imgs)-1, i+1)}&cls={cls}&labels={int(labels)}">下一张 →</a>
<a href="/view?batch={bname}&i={random.randrange(len(imgs))}&cls={cls}&labels={int(labels)}" style="margin-left:18px">随机</a>
<a href="/raw?batch={bname}&i={i}" style="margin-left:18px">原图</a>
</div>
<div class="bar">类别过滤:
<a href="?batch={bname}&i={i}&cls=all&labels={int(labels)}">全部</a> |
<a href="?batch={bname}&i={i}&cls=0&labels={int(labels)}">只看 Ball</a> |
<a href="?batch={bname}&i={i}&cls=3,4,5&labels={int(labels)}">只看 L/T/X</a> |
<a href="?batch={bname}&i={i}&cls={cls}&labels={0 if labels else 1}">{'隐藏' if labels else '显示'}标签文字</a>
</div>
<div class="bar">{chip}</div>
<img src="{src}">
<p><code>{img}</code><br>标注: <code>{lp}</code></p>
<script>
document.addEventListener('keydown', e => {{
  if (e.key === 'ArrowLeft') location.href = '/view?batch={bname}&i={max(0, i-1)}&cls={cls}&labels={int(labels)}';
  if (e.key === 'ArrowRight') location.href = '/view?batch={bname}&i={min(len(imgs)-1, i+1)}&cls={cls}&labels={int(labels)}';
  if (e.key === 'r') location.href = '/view?batch={bname}&i={random.randrange(len(imgs))}&cls={cls}&labels={int(labels)}';
  if (e.key === 'l') location.href = '/view?batch={bname}&i={i}&cls={cls}&labels={0 if labels else 1}';
}});
</script></body></html>""")

    def image(self, q, draw):
        bname = q.get('batch', [''])[0]
        batch = self.data_dir / bname
        imgs = images_of(batch)
        try:
            i = int(q.get('i', ['0'])[0])
        except ValueError:
            i = 0
        i = max(0, min(i, len(imgs) - 1))
        img = Image.open(imgs[i]).convert('RGB')
        if draw:
            selected = parse_classes(q.get('cls', ['all'])[0])
            show_text = q.get('labels', ['1'])[0] != '0'
            img = img.resize((img.width * SCALE, img.height * SCALE), Image.NEAREST)
            d = ImageDraw.Draw(img)
            f = font(14)
            lp = batch / 'labels' / f'{imgs[i].stem}.txt'
            if lp.is_file():
                for ln in lp.read_text().splitlines():
                    p = ln.split()
                    if len(p) != 5:
                        continue
                    c = int(p[0])
                    if c not in selected:
                        continue
                    cx, cy, w, h = (float(v) for v in p[1:])
                    x1 = (cx - w / 2) * img.width
                    y1 = (cy - h / 2) * img.height
                    x2 = (cx + w / 2) * img.width
                    y2 = (cy + h / 2) * img.height
                    col = COLORS[c]
                    d.rectangle([x1, y1, x2, y2], outline=col, width=2)
                    if show_text:
                        txt = CLASSES[c]
                        tb = d.textbbox((0, 0), txt, font=f)
                        tw, th = tb[2] - tb[0], tb[3] - tb[1]
                        ty = max(0, y1 - th - 4)
                        d.rectangle([x1, ty, x1 + tw + 4, ty + th + 4], fill=col)
                        d.text((x1 + 2, ty + 2), txt, fill=(0, 0, 0), font=f)
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=92)
        data = buf.getvalue()
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8770)
    ap.add_argument('--data', type=Path, default=ROOT / 'data/sim')
    args = ap.parse_args()
    Handler.data_dir = args.data.resolve()
    srv = ThreadingHTTPServer(('0.0.0.0', args.port), Handler)
    print(f'http://127.0.0.1:{args.port}  data={Handler.data_dir}', flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
