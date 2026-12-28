"""Build the "one board, twelve attachments" figure in index.html from the photos of the printed parts.

Every photo in public/assets/modules/*_setup.webp shows the same seven-cell board from nearly the same angle.
It is split into
  - one empty cell, repeated to form a larger board, and
  - the attachment (its hexagonal plate plus the mechanism), so it can sit in any cell and be lifted out.

tools/gallery_parts.json holds, for every photo, the homography of the plate and the outline of the mechanism in photo
pixels, in one or more layers. Each layer has a map (homography or polynomial) that takes out the perspective of the
photo, so parts that stand tall, and so were closer to the camera, keep their true size: all are drawn at the same
number of pixels per millimetre. The maps were fitted against the printed STL files in public/models; every pixel shown
comes from the photos.

usage: python3 tools/build-gallery.py   (needs numpy, opencv-python, Pillow, scipy)
Writes public/assets/gallery/*.webp and replaces the #gallery figure in index.html.
"""
import json
import os
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOD = os.path.join(ROOT, "public", "assets", "modules")
OUT = os.path.join(ROOT, "public", "assets", "gallery")
S3 = 3 ** 0.5
U = 170.0       # circumradius of a cell in output pixels (shown at about half of it)
TILT = 0.72     # vertical foreshortening of the board plane
REF = "peg_and_hole"
THICK = 20.0    # thickness of the board in mm, for cells of 50 mm circumradius
# top and bottom corners of the front cell's outer walls in the reference photo, from left to right
WALL = [[(344.9, 675.5), (459.2, 844.9), (717.3, 844.7), (838.0, 674.4)], [(350.9, 740.0), (463.2, 909.1), (716.3, 909.0), (834.7, 739.2)]]

# inner top corners of the six empty cells in the reference photo, from the top left, clockwise
CORNERS = {
    (0, -S3): [(512.5, 26), (698.8, 26), (786, 124), (698, 229), (501, 229), (416.7, 124)],
    (-1.5, -S3 / 2): [(198, 144), (378, 141.7), (463, 244.6), (356, 362.5), (159, 363), (84.6, 251)],
    (-1.5, S3 / 2): [(158, 398), (354, 397), (446.7, 522), (332, 658), (125, 657), (35.4, 522)],
    (0, S3): [(487.5, 541), (700.8, 540), (810, 676), (703, 824), (475, 824), (373, 678)],
    (1.5, S3 / 2): [(836, 392.5), (1042.5, 392.5), (1160, 521), (1068, 655), (853, 656), (741.7, 521)],
    (1.5, -S3 / 2): [(821, 139), (1009, 139), (1118, 243), (1035, 360), (836, 360), (735, 244.6)],
}
HEX = np.array([(np.cos(a), np.sin(a)) for a in np.radians([240, 300, 0, 60, 120, 180])])

PARTS = json.load(open(os.path.join(ROOT, "tools", "gallery_parts.json")))
# dust and print defects to paint out (x, y, radius in photo pixels)
SPECKS = {"key": [(567, 265, 6)], "big_valve": [(501, 505, 6), (459, 32, 4)], "peg_and_hole": [(602, 397, 4)], "lamp": [(531, 613, 3)],
          "spring": [(451, 512, 4)]}
SS = 4   # oversampling of the outlines


def load(name):
    return cv2.cvtColor(np.array(Image.open(os.path.join(MOD, f"{name}_setup.webp")).convert("RGBA")), cv2.COLOR_RGBA2BGRA)


def fit_reference():
    """Homography from lattice units to the reference photo, and the inner radius of a cell (outer pitch = 1)."""
    centers = np.repeat(np.array(list(CORNERS)), 6, axis=0)
    dirs = np.tile(HEX, (6, 1))
    px = np.array([p for c in CORNERS.values() for p in c])

    def project(p):
        H = np.append(p[:8], 1).reshape(3, 3)
        q = np.c_[centers + dirs * p[8], np.ones(36)] @ H.T
        return q[:, :2] / q[:, 2:]

    x0 = [240, 0, 598, 0, 170, 378, 0, 0, 0.85]
    r = least_squares(lambda p: (project(p) - px).ravel(), x0, x_scale=[100, 100, 100, 100, 100, 100, .1, .1, 1])
    err = np.abs(project(r.x) - px)
    print(f"reference fit: mean {err.mean():.2f}px, max {err.max():.2f}px, inner radius {r.x[8]:.3f}")
    return np.append(r.x[:8], 1).reshape(3, 3), r.x[8]


# where each attachment sits: (column, row) on the wide board and on the narrow one used on phones
LAYOUT = {
    "torque_valve_noFriction": ((0, 2), (0, 3)), "small_valve": ((2, 0), (2, 0)), "big_valve": ((0, 1), (0, 1)), "switch": ((1, 0), (2, 3)),
    "lamp": ((4, 0), (3, 0)), "m8": ((2, 1), (1, 3)), "m30": ((3, 1), (3, 1)), "peg_and_hole": ((4, 1), (1, 1)),
    "button": ((5, 0), (2, 2)), "key": ((5, 1), (0, 2)), "box": ((6, 0), (1, 0)), "spring": ((6, 1), (3, 2)),
}
BOARDS = {
    "wide": [(c, r) for c in range(7) for r in range(3 - c % 2)],
    "tall": [(c, r) for c in range(4) for r in range(4)],
}
# category, and for every attachment its photo, its id in the attachment library, and its name
GROUPS = [
    ("torque", "Torque", [("torque_valve_noFriction", "ball-valve", "Ball valve"), ("small_valve", "small-valve", "Gate valve (small)"),
                          ("big_valve", "high-valve", "Gate valve (large)"), ("switch", "circuit-breaker", "Circuit breaker")]),
    ("precision", "Precision", [("lamp", "lamp-bulb", "Light bulb"), ("m8", "thread-m8", "Thread (M8)"),
                                ("m30", "thread-m30", "Thread (M30)"), ("peg_and_hole", "peg-insertion", "Peg insertion")]),
    ("assembly", "Composed assembly", [("button", "button-cover", "Button"), ("key", "key-lock", "Lock and key"),
                                       ("box", "drawer", "Drawer"), ("spring", "shock-absorber", "Shock absorber")]),
]
LIFT = 30   # how far a hovered attachment rises, in output pixels

CW, CH, CX, CY = 1000, 900, 420, 560   # working canvas around one cell


def center(cell):
    """Lattice cell to output pixels."""
    c, r = cell
    return np.array([1.5 * U * c, S3 * U * TILT * (r + (c % 2) / 2)])


def hexagon(radius, x=0.0, y=0.0):
    return np.array([(CX + U * (x + radius * a), CY + U * TILT * (y + radius * b)) for a, b in HEX])


def fill(polys, blur=0.7):
    """Antialiased mask, 0..1."""
    m = np.zeros((CH, CW), np.uint8)
    for p in polys:
        cv2.fillPoly(m, [np.round(np.asarray(p) * 16).astype(np.int32)], 255, cv2.LINE_AA, 4)
    return cv2.GaussianBlur(m, (0, 0), blur).astype(np.float32) / 255


def grade(rgb):
    """The photos are warm and a little dull: pull them towards neutral and open up the lights."""
    x = rgb / 255
    g = x @ np.array([0.114, 0.587, 0.299], np.float32)
    x = g[..., None] + (x - g[..., None]) * 0.34
    x = np.clip((x - 0.10) / 0.76, 0, 1)
    return x * 249


def over(dst, src, x, y):
    """Paste a premultiplied float BGRA image."""
    h, w = src.shape[:2]
    x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, dst.shape[1]), min(y + h, dst.shape[0])
    part = src[y0 - y:y1 - y, x0 - x:x1 - x]
    dst[y0:y1, x0:x1] = part + dst[y0:y1, x0:x1] * (1 - part[..., 3:])


def crop(img):
    ys, xs = np.where(img[..., 3] > 0.02)
    x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
    return img[y0:y1, x0:x1], x0 - CX, y0 - CY


def save(img, name, quality=82):
    a = img[..., 3:]
    rgb = np.where(a > 0, img[..., :3] / np.maximum(a, 1e-4), 0)
    out = np.dstack([rgb[..., ::-1], a * 255]).clip(0, 255).round().astype(np.uint8)
    path = os.path.join(OUT, f"{name}.webp")
    Image.fromarray(out, "RGBA").save(path, quality=quality, method=6)
    return os.path.getsize(path) // 1024


def outline_mask(paths, w, h):
    m = np.zeros((h * SS, w * SS), np.uint8)
    cv2.fillPoly(m, [np.round((p + 0.5) * SS * 16 - 8).astype(np.int32) for p in paths], 255, cv2.LINE_8, 4)   # even-odd: inner paths are holes
    return m


def trim(mask, sigma=1.15, level=0.67):
    """Smooth an oversampled mask and pull its edge in by about half a pixel."""
    b = cv2.GaussianBlur(mask.astype(np.float32), (0, 0), sigma * SS)
    return cv2.resize((b > level).astype(np.float32), (CW, CH), interpolation=cv2.INTER_AREA)


def bleed(rgb, core):
    """Outside the core, repeat the nearest colour from inside, so that no background tints the edges."""
    i = distance_transform_edt(~core, return_distances=False, return_indices=True)
    return np.where(core[..., None], rgb, cv2.GaussianBlur(rgb[i[0], i[1]], (0, 0), 0.8))


def fill_in(rgb, valid):
    """Fill the invalid pixels from their surroundings, near ones first."""
    v = valid.astype(np.float32)
    acc, tot = np.zeros_like(rgb), np.zeros_like(v)
    for s in (2.5, 5, 10, 20, 45):
        w = cv2.GaussianBlur(v, (0, 0), s)
        k = np.clip(w * 3, 0, 1) * (1 - tot)
        acc += cv2.GaussianBlur(rgb * v[..., None], (0, 0), s) / np.maximum(w, 1e-5)[..., None] * k[..., None]
        tot += k
    return np.where(valid[..., None], rgb, acc / np.maximum(tot, 1e-4)[..., None])


def poly_terms(p, deg):
    x, y = (p[:, 0] - 600) / 300, (p[:, 1] - 350) / 300
    return np.stack([x ** i * y ** j for i in range(deg + 1) for j in range(deg + 1 - i)], 1)


def place(layer, rgb, alpha):
    """Draw one layer at its true size. Returns its colours, its mask, and its outline on the canvas."""
    paths = [np.array(p) for p in layer["paths"]]
    if "homography" in layer:
        M = np.array([[1, 0, CX], [0, 1, CY], [0, 0, 1.0]]) @ np.array(layer["homography"])
        out = [cv2.perspectiveTransform(p[None], M)[0] for p in paths]
        inv = np.linalg.inv(M)
        col = cv2.warpPerspective(rgb, inv, (CW, CH), flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        fine = np.array([[1 / SS, 0, 0.5 / SS - 0.5], [0, 1 / SS, 0.5 / SS - 0.5], [0, 0, 1]])
        a = cv2.warpPerspective(alpha, inv @ fine, (CW * SS, CH * SS), flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP)
    else:   # round bodies: a smooth polynomial map, inverted by iteration
        coef = np.array(layer["poly"])
        deg = {6: 2, 10: 3}[len(coef)]

        def f(p):
            return poly_terms(p, deg) @ coef + [CX, CY]
        out = [f(p) for p in paths]
        src, dst = np.vstack(paths), np.vstack(out)
        lin = np.linalg.lstsq(np.c_[dst, np.ones(len(dst))], src, rcond=None)[0]
        lo, hi = np.maximum(dst.min(0) - 6, 0).astype(int), (dst.max(0) + 7).astype(int)
        xs, ys = (np.arange(lo[k] * SS, hi[k] * SS) / SS + 0.5 / SS - 0.5 for k in (0, 1))
        g = np.stack(np.meshgrid(xs, ys), -1).reshape(-1, 2)
        q = np.c_[g, np.ones(len(g))] @ lin
        for _ in range(25):
            q = np.clip(q + 0.8 * (g - f(q)) @ lin[:2], src.min(0) - 25, src.max(0) + 25)
        q = q.reshape(len(ys), len(xs), 2).astype(np.float32)
        col, a = np.zeros((CH, CW, 3), np.float32), np.zeros((CH * SS, CW * SS), np.float32)
        a[lo[1] * SS:hi[1] * SS, lo[0] * SS:hi[0] * SS] = cv2.remap(alpha, q[..., 0], q[..., 1], cv2.INTER_LINEAR)
        c = cv2.remap(rgb, q[..., 0], q[..., 1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        col[lo[1]:hi[1], lo[0]:hi[0]] = cv2.resize(c, tuple(int(v) for v in hi - lo), interpolation=cv2.INTER_AREA)
    return col.clip(0, 255), trim((a > 0.5) & (outline_mask(out, CW, CH) > 0)), out


def ring_tone(name, ring):
    """Median colour of the board around the central cell, away from the mechanism, to match exposures."""
    im = load(name).astype(np.float32)
    h, w = im.shape[:2]
    m = im[..., 3] / 255
    for layer in PARTS[name]["layers"]:
        o = cv2.resize(outline_mask([np.array(p) for p in layer["paths"]], w, h), (w, h), interpolation=cv2.INTER_AREA)
        m = m * (cv2.dilate(o, np.ones((41, 41), np.uint8)) == 0)
    M = np.array(PARTS[name]["plate"]) @ np.array([[1 / U, 0, -CX / U], [0, 1 / (U * TILT), -CY / (U * TILT)], [0, 0, 1]])
    c = cv2.warpPerspective(np.dstack([im[..., :3], m * 255]), M, (CW, CH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    return np.median(c[..., :3][(ring > 0.9) & (c[..., 3] > 250)], axis=0)


def attachment(job):
    """One attachment: its plate with the mechanism painted out, then the mechanism layer by layer."""
    name, R, gain = job
    im = load(name)
    h, w = im.shape[:2]
    dust = np.zeros((h, w), np.uint8)
    for x, y, r in SPECKS.get(name, []):
        cv2.circle(dust, (x, y), r, 1, -1)
    rgb = grade(np.clip(cv2.inpaint(im[..., :3], dust, 3, cv2.INPAINT_TELEA).astype(np.float32) * gain, 0, 255)).astype(np.float32)
    alpha = np.clip((cv2.GaussianBlur(im[..., 3].astype(np.float32) / 255, (0, 0), 0.7) - 0.55) / 0.4, 0, 1)
    layers = PARTS[name]["layers"]
    masks = [cv2.resize(outline_mask([np.array(p) for p in l["paths"]], w, h), (w, h), interpolation=cv2.INTER_AREA).astype(np.float32) / 255 for l in layers]
    whole = np.max(masks, axis=0)

    hole = cv2.dilate((whole > 0.02).astype(np.uint8), np.ones((7, 7), np.uint8))
    base = rgb
    if name == "spring":    # the spring half covers a threaded hole of its plate: rebuild it from the hole beside it
        yy, xx = np.mgrid[-17:18, -24:25]
        e = (xx / 23) ** 2 + (yy / 15) ** 2 < 1
        base = rgb.copy()
        base[232:267, 491:540][e] = rgb[318:353, 421:470][e]
        hole[232:267, 491:540][e] = 0
    base = fill_in(base, (hole == 0) & (alpha > 0.95)) * (hole[..., None] > 0) + base * (hole[..., None] == 0)
    M = np.array(PARTS[name]["plate"]) @ np.array([[1 / U, 0, -CX / U], [0, 1 / (U * TILT), -CY / (U * TILT)], [0, 0, 1]])
    c = cv2.warpPerspective(base.astype(np.float32), M, (CW, CH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    a = cv2.warpPerspective(np.maximum(alpha, whole), M, (CW, CH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    r = R - 0.004
    a = a * np.max([fill([p]) for p in [hexagon(r)] + ([hexagon(r, 0, S3)] if name == "spring" else [])], axis=0)
    out, outlines = np.dstack([c * a[..., None], a]), []
    for layer, m in zip(layers, masks):
        solid = layer["name"] == "bulb"     # its outline is complete, and cleaner than the cut-out of the photo
        core = cv2.erode((m * alpha > 0.97).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))) > 0
        c, a, o = place(layer, bleed(rgb, core), np.ones_like(alpha) if solid else alpha)
        out = np.dstack([c * a[..., None], a]) + out * (1 - a[..., None])
        ys, xs = np.where(a > 0.5)
        outlines.append(cv2.convexHull(np.c_[xs, ys].astype(np.float32))[:, 0])
    return name, out.astype(np.float32), np.vstack(outlines)


def build():
    H, R = fit_reference()
    A = np.array([[1 / U, 0, -CX / U], [0, 1 / (U * TILT), -CY / (U * TILT)], [0, 0, 1]])
    ring = fill([hexagon(1.0)]) - fill([hexagon(R + 0.01)])
    tone = {n: ring_tone(n, ring) for n in PARTS}
    with ProcessPoolExecutor(min(6, os.cpu_count() or 1)) as ex:
        done = list(ex.map(attachment, [(n, R, tone[REF] / tone[n]) for n in PARTS]))

    # one empty cell: the front one of the reference photo, with its outer walls
    f = load(REF).astype(np.float32)
    f[..., :3] *= f[..., 3:] / 255
    w = cv2.warpPerspective(f, H @ A, (CW, CH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    a = w[..., 3] / 255
    g = grade(w[..., :3] / np.maximum(a, 1e-3)[..., None])
    dy = round(S3 * U * TILT)
    top = np.zeros((CH, CW, 4), np.float32)
    top[:CH - dy, :, :3], top[:CH - dy, :, 3] = g[dy:], a[dy:]
    big = hexagon(1.002)
    m = top[..., 3] * fill([big])
    top = np.dstack([top[..., :3] * m[..., None], m])

    # the three outer walls that face the viewer, each straightened from the photo to the true thickness of the board
    drop = np.array([0, THICK / 50 * U * (1 - TILT ** 2) ** 0.5])
    photo = load(REF)
    photo = grade(bleed(photo[..., :3].astype(np.float32), cv2.erode(photo[..., 3], np.ones((5, 5), np.uint8)) > 250))
    corners = big[[5, 4, 3, 2]]
    wall, xs = np.zeros((CH, CW, 3), np.float32), np.arange(CW)
    for k in range(3):
        t0, t1, b0, b1 = (np.array(WALL[i][k + j]) for i in (0, 1) for j in (0, 1))
        src = np.array([(t0 * (1 - u) + t1 * u) * (1 - v) + (b0 * (1 - u) + b1 * u) * v        # stay clear of the edges of the face
                        for u, v in ((0.05, 0.2), (0.95, 0.2), (0.95, 0.84), (0.05, 0.84))])
        dst = np.array([corners[k], corners[k + 1], corners[k + 1] + drop, corners[k] + drop], np.float32)
        face = cv2.warpPerspective(photo, cv2.getPerspectiveTransform(src.astype(np.float32), dst), (CW, CH), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        on = (xs >= (corners[k][0] if k else 0)) & (xs < (corners[k + 1][0] if k < 2 else CW))
        wall[:, on] = face[:, on]
    m = fill([np.vstack([corners, corners[::-1] + drop])])
    cell = np.dstack([wall * m[..., None], m])
    cell = top + cell * (1 - top[..., 3:])
    return R, cell, {n: p for n, p, _ in done}, {n: o for n, _, o in done}


def compose(cells, cell, pad):
    """The empty board: cells from back to front over a soft contact shadow. Returns the image and the origin of cell (0, 0)."""
    pts = np.array([center(c) for c in cells])
    (x0, y0), (x1, y1) = pts.min(0), pts.max(0)
    ox, oy = round(pad + U - x0), round(pad + U * TILT - y0)
    img = np.zeros((round(y1 - y0 + 2 * U * TILT + 2 * pad + 40), round(x1 - x0 + 2 * U + 2 * pad), 4), np.float32)
    for c in sorted(cells, key=lambda c: center(c)[1]):
        x, y = center(c)
        over(img, cell, round(ox + x - CX), round(oy + y - CY))
    solid = img[..., 3]
    sh = np.zeros_like(solid)
    for off, sig, k in ((18, 7, 0.20), (34, 24, 0.16)):
        sh = np.maximum(sh, cv2.GaussianBlur(np.roll(solid, off, 0), (0, 0), sig) * k)
    shadow = np.dstack([np.full_like(sh, 48) * sh, np.full_like(sh, 37) * sh, np.full_like(sh, 28) * sh, sh])
    shadow *= np.clip((len(sh) - 1 - np.arange(len(sh))) / 60, 0, 1)[:, None, None]     # no cut at the lower edge of the image
    return img + shadow * (1 - img[..., 3:]), ox, oy


def pct(v, total):
    return f"{100 * v / total:.2f}%"


def main():
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        os.remove(os.path.join(OUT, f))
    R, cell, parts, outlines = build()
    kb = 0
    crops = {n: crop(p) for n, p in parts.items()}
    for n, (img, _, _) in crops.items():
        kb += save(img, n)
    stage = {}
    for k, (which, cells) in enumerate(BOARDS.items()):
        img, ox, oy = compose(cells, cell, 60)
        kb += save(img, f"board-{which}", 80)
        # the stage holds the board, the tallest part (plus its lift and label), and a margin for the drawn lattice
        side = 112 if which == "wide" else 84
        head = max(-dy - center(LAYOUT[n][k])[1] for n, (_, _, dy) in crops.items()) + LIFT + 60
        X, Y = side + U, head
        W = round(img.shape[1] - 2 * 60 + 2 * side)
        Hh = round(Y - oy + img.shape[0])
        stage[which] = dict(W=W, H=Hh, X=X, Y=Y, img=(X - ox, Y - oy, img.shape[1], img.shape[0]))
        print(which, W, Hh)

    html = []
    w, t = stage["wide"], stage["tall"]
    p3, p2 = 3 * U, S3 * U * TILT
    h = [(U * a, U * TILT * b) for a, b in HEX]
    d = (f"M{h[5][0]:.1f} {h[5][1]:.1f}L{h[0][0]:.1f} {h[0][1]:.1f}L{h[1][0]:.1f} {h[1][1]:.1f}L{h[2][0]:.1f} {h[2][1]:.1f}"
         f"L{h[3][0]:.1f} {h[3][1]:.1f}M{h[2][0]:.1f} {h[2][1]:.1f}h{U:.1f}M{h[5][0]:.1f} {h[5][1]:.1f}L{h[4][0]:.1f} {h[4][1]:.1f}")
    for which, st in stage.items():
        x, y, iw, ih = st["img"]
        # the lattice runs past the stage on every side (the insets of .bd-grid in style.css) and fades into the page
        ex, ey = 0.4 * st["W"], 0.12 * st["H"]
        html.append(f'            <svg class="bd-grid bd-{which}" viewBox="{-ex:.1f} {-ey:.1f} {st["W"] + 2 * ex:.1f} {st["H"] + 2 * ey:.1f}" aria-hidden="true"><defs><pattern id="bd-hex-{which}" width="{p3:.1f}" height="{p2:.2f}" '
                    f'patternUnits="userSpaceOnUse" patternTransform="translate({st["X"] - U:.1f} {st["Y"] - p2 / 2:.2f})"><path transform="translate({U:.1f} {p2 / 2:.2f})" d="{d}"/></pattern></defs>'
                    f'<rect x="{-ex:.1f}" y="{-ey:.1f}" width="100%" height="100%" fill="url(#bd-hex-{which})"/></svg>')
        html.append(f'            <img class="bd-board bd-{which}" src="./assets/gallery/board-{which}.webp" alt="" width="{iw}" height="{ih}" loading="lazy" decoding="async" '
                    f'style="left:{pct(x, st["W"])};top:{pct(y, st["H"])};width:{pct(iw, st["W"])}">')
    items = [(cat, *m) for cat, _, ms in GROUPS for m in ms]
    for i, (cat, photo, mid, name) in enumerate(items):
        img, dx, dy = crops[photo]
        ih, iw = img.shape[:2]
        v = []
        for k, (pre, st) in enumerate((("", w), ("m", t))):
            cx, cy = center(LAYOUT[photo][k])
            v += [f'--{pre}l:{pct(st["X"] + cx + dx, st["W"])}', f'--{pre}t:{pct(st["Y"] + cy + dy, st["H"])}',
                  f'--{pre}w:{pct(iw, st["W"])}', f'--{pre}z:{round(cy / p2 * 2) + (4 if photo == "spring" else 2)}']     # back to front; the spring spans two rows and counts as the front one
        # front faces of the plate, uncovered when the part rises
        r = R - 0.02
        band = []
        for off in (0, S3 * U * TILT) if photo == "spring" else (0,):    # the spring stands on two plates; one path runs around both
            pl = [(U * r * a - dx, U * TILT * r * b - dy + off) for a, b in HEX]
            band += [pl[5], pl[4], pl[3], pl[2], (pl[2][0], pl[2][1] - LIFT), (pl[3][0], pl[3][1] - LIFT), (pl[4][0], pl[4][1] - LIFT), (pl[5][0], pl[5][1] - LIFT), pl[5]]
        poly = ",".join(f"{pct(max(0, min(iw, x)), iw)} {pct(max(0, min(ih, y)), ih)}" for x, y in band)
        hull = cv2.convexHull(np.vstack([hexagon(R)] + ([hexagon(R, 0, S3)] if photo == "spring" else []) + [outlines[photo]]).astype(np.float32))[:, 0]
        hull = cv2.approxPolyDP(hull.reshape(-1, 1, 2), 5, True)[:, 0] - [CX + dx, CY + dy]
        hit = ",".join(f"{100 * min(1, max(0, x / iw)):.0f}% {100 * min(1, max(0, y / ih)):.0f}%" for x, y in hull)
        html.append(f'            <button type="button" class="bd-mod rx--{cat}" data-id="{mid}" data-cat="{cat}" aria-label="{name}" style="--i:{i};{";".join(v)}">'
                    f'<i class="bd-side" style="clip-path:polygon({poly});--a:{pct(pl[4][0], iw)};--b:{pct(pl[3][0], iw)}"></i>'
                    f'<img src="./assets/gallery/{photo}.webp" alt="" width="{iw}" height="{ih}" loading="lazy" decoding="async">'
                    f'<i class="bd-hit" style="clip-path:polygon({hit})"></i></button>')
    legend = []
    for cat, title, ms in GROUPS:
        legend.append(f'            <div class="bd-group rx--{cat}">\n              <button type="button" class="bd-cat" data-cat="{cat}">{title}</button>\n              <p>' +
                      "".join(f'<button type="button" class="bd-name" data-id="{mid}">{name}</button>' for _, mid, name in ms) + "</p>\n            </div>")
    fig = (f'        <!-- One large board with every attachment in place. Built from the photos by tools/build-gallery.py. -->\n'
           f'        <figure class="bd" id="gallery" aria-label="One HiveBoard holding the twelve printed attachments">\n'
           f'          <div class="rx-head">\n            <p class="rx-title"><span class="tz-sec">&sect;</span>One board, twelve attachments</p>\n'
           f'            <span class="rx-aside">Composed from photos of the printed parts</span>\n          </div>\n'
           + '          <div class="bd-legend">\n' + "\n".join(legend) + '\n          </div>\n'
           f'          <div class="bd-stage" style="--ar:{w["W"]}/{w["H"]};--mar:{t["W"]}/{t["H"]};--lift:{100 * LIFT / w["W"]:.2f}cqw;--mlift:{100 * LIFT / t["W"]:.2f}cqw">\n'
           + "\n".join(html) + '\n            <span class="bd-tag" hidden></span>\n          </div>\n        </figure>\n')
    page = os.path.join(ROOT, "index.html")
    src = open(page, encoding="utf-8").read()
    a = src.index('id="gallery"')
    a = src.rindex("<!--", 0, a)
    a = src.rindex("\n", 0, a) + 1
    b = src.index("</figure>\n", a) + len("</figure>\n")
    open(page, "w", encoding="utf-8").write(src[:a] + fig + src[b:])
    print(kb, "KB of images")


if __name__ == "__main__":
    main()
