"""Cover of the main video: the twelve printed parts in a honeycomb, around the cell that holds the play button.
Usage: python3 tools/build-teaser-cover.py   (needs google-chrome and Pillow) -> public/assets/teaser-poster.webp"""
import math, pathlib, subprocess, tempfile
from PIL import Image
ROOT = pathlib.Path(__file__).resolve().parent.parent; G = ROOT / "public/assets/gallery"
W, H, R = 1920, 1080, 190; h = R * math.sqrt(3); CX, CY = W / 2, H / 2
PARTS = {(0, -1): "lamp", (0, 1): "m30", (-1, -.5): "small_valve", (-1, .5): "torque_valve_noFriction", (1, -.5): "button", (1, .5): "key",
         (-2, -1): "switch", (-2, 0): "big_valve", (-2, 1): "m8", (2, -1): "box", (2, 0): "spring", (2, 1): "peg_and_hole"}
hexa = lambda x, y, r: " ".join(f"{x + r * math.cos(math.radians(a)):.1f},{y + r * math.sin(math.radians(a)):.1f}" for a in range(0, 360, 60))
cells, parts = [], []
for q in range(-4, 5):
    for k in range(-3, 4):
        j = k + (.5 if q % 2 else 0); x, y = CX + q * 1.5 * R, CY + j * h; name = PARTS.get((q, j))
        if (q, j) == (0, 0): continue
        cells.append(f'<polygon points="{hexa(x, y, R - 9)}" fill="{"url(#c)" if name else "#fffdf8"}" stroke="{"#ecd9a4" if name else "#efe6cf"}" stroke-width="2.5"/>')
        if name:
            w0, h0 = Image.open(G / f"{name}.webp").size; s = min(R * 1.22 / w0, h * .74 / h0); w, t = w0 * s, h0 * s
            parts.append(f'<image href="{(G / f"{name}.webp").as_uri()}" x="{x - w / 2:.1f}" y="{y - t / 2:.1f}" width="{w:.1f}" height="{t:.1f}" filter="url(#s)"/>')
svg = f'''<!doctype html><style>*{{margin:0}}body{{width:{W}px;height:{H}px;overflow:hidden}}</style><svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}">
<defs><linearGradient id="c" x1="0" y1="0" x2="0" y2="1"><stop stop-color="#fdf4dc"/><stop offset="1" stop-color="#f6e3b0"/></linearGradient>
<filter id="s" x="-20%" y="-20%" width="150%" height="150%"><feDropShadow dx="5" dy="9" stdDeviation="8" flood-color="#6b4a08" flood-opacity=".3"/></filter></defs>
<rect width="{W}" height="{H}" fill="#fbf7ec"/>{"".join(cells)}{"".join(parts)}</svg>'''
with tempfile.TemporaryDirectory() as d:
    d = pathlib.Path(d); (d / "c.html").write_text(svg)
    subprocess.run(["google-chrome", "--headless=new", f"--user-data-dir={d / 'p'}", "--hide-scrollbars", "--allow-file-access-from-files", f"--window-size={W},{H + 200}",
                    "--virtual-time-budget=4000", f"--screenshot={d / 'c.png'}", (d / "c.html").as_uri()], check=True, capture_output=True, timeout=50)
    Image.open(d / "c.png").convert("RGB").crop((0, 0, W, H)).save(ROOT / "public/assets/teaser-poster.webp", quality=88)
