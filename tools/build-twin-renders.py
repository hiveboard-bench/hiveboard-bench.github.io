"""Render the 3D model of every attachment from the exact viewpoint of its photo.

The slider of the attachment library compares public/assets/modules/<name>_setup.webp (photo) with <name>_3d.webp (model).
tools/twin_poses.json holds, for every photo, its camera (3x4, board millimetres -> photo pixels) and the pose of every
printed part in it, both fitted to the photo. The models come from public/models, and each render has the size of its
photo, so the two images line up pixel by pixel without any scaling in the page.

    python3 tools/build-twin-renders.py [name ...]        needs numpy, opencv-python, pillow and numba
"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
from numba import njit
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOD = os.path.join(ROOT, "public", "assets", "modules")
POSES = json.load(open(os.path.join(ROOT, "tools", "twin_poses.json")))
SS = int(os.environ.get('SS', 3))          # supersampling
SKY = int(os.environ.get('SKY', 72))        # directions of the soft light
LAMP = 28       # samples of the lamp
GREY, DARK = (0.60, 0.61, 0.63), (0.085, 0.10, 0.135)
# linear RGB of the parts that are not dark
PAINT = {"base": GREY, "board": GREY, "blank": GREY, ("lamp", "bulb"): (0.95, 0.70, 0.22), ("button", "knob"): (0.55, 0.035, 0.03),
         ("box", "drawer"): (0.045, 0.14, 0.42), ("lamp", "thread"): GREY}


def stl(path):
    b = open(os.path.join(ROOT, "public", "models", path + ".stl"), "rb").read()
    return np.frombuffer(b[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype(np.float64)


@njit(cache=True)
def zbuffer(T, Z, I, B):
    """T: triangles as (x, y, nearness). Keeps the nearest one per pixel, with its barycentric coordinates."""
    H, W = Z.shape
    for t in range(T.shape[0]):
        x0, y0, w0 = T[t, 0]
        x1, y1, w1 = T[t, 1]
        x2, y2, w2 = T[t, 2]
        d = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(d) < 1e-9:
            continue
        for y in range(max(0, int(np.ceil(min(y0, y1, y2)))), min(H - 1, int(np.floor(max(y0, y1, y2)))) + 1):
            for x in range(max(0, int(np.ceil(min(x0, x1, x2)))), min(W - 1, int(np.floor(max(x0, x1, x2)))) + 1):
                u = ((x - x0) * (y2 - y0) - (x2 - x0) * (y - y0)) / d
                v = ((x1 - x0) * (y - y0) - (x - x0) * (y1 - y0)) / d
                if u < -1e-9 or v < -1e-9 or u + v > 1 + 1e-9:
                    continue
                q = (1 - u - v) * w0 + u * w1 + v * w2
                if q > Z[y, x]:
                    Z[y, x] = q
                    I[y, x] = t
                    B[y, x, 0] = u
                    B[y, x, 1] = v


@njit(cache=True)
def smooth(order, start, fn, area, crease):
    """Normal of every triangle corner: the mean over the faces around the vertex that are nearly in the same plane."""
    out = np.zeros((len(order), 3))
    for g in range(len(start) - 1):
        for a in range(start[g], start[g + 1]):
            i = order[a]
            n = fn[i // 3]
            s = np.zeros(3)
            for b in range(start[g], start[g + 1]):
                j = order[b] // 3
                if n[0] * fn[j, 0] + n[1] * fn[j, 1] + n[2] * fn[j, 2] > crease:
                    s += fn[j] * area[j]
            out[i] = s
    return out


def corner_normals(tri):
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(fn, axis=1)
    fn = fn / np.maximum(area, 1e-12)[:, None]
    _, inv = np.unique(np.round(tri.reshape(-1, 3), 3), axis=0, return_inverse=True)
    inv = inv.ravel()
    order = np.argsort(inv, kind="stable")
    start = np.r_[np.searchsorted(inv[order], np.arange(inv.max() + 1)), len(order)]
    n = smooth(order, start, fn, area, np.cos(np.radians(32)))
    return (n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)).reshape(-1, 3, 3)


def light_depth(tri, d, size):
    """Orthographic depth map along the direction d (towards the light), and the map from points to its pixels."""
    x = np.cross(d, [0.3, 1, 0.2])
    x /= np.linalg.norm(x)
    M = np.stack([x, np.cross(d, x), d])
    p = tri.reshape(-1, 3) @ M.T
    lo, hi = p.min(0), p.max(0)
    s = (size - 5) / max(hi[0] - lo[0], hi[1] - lo[1])
    A, o = M * np.array([s, s, 1])[:, None], np.array([2 - lo[0] * s, 2 - lo[1] * s, 0])
    Z = np.full((size, size), -1e9)
    zbuffer((p * [s, s, 1] + o).reshape(-1, 3, 3), Z, np.full(Z.shape, -1), np.zeros(Z.shape + (2,)))
    return Z.astype(np.float32), A, o, 1 / s


@njit(cache=True)
def shade(X, N, d, Z, A, o, off, bias, soft):
    out = np.zeros(len(X), np.float32)
    m = len(Z) - 1
    for i in range(len(X)):
        c = N[i, 0] * d[0] + N[i, 1] * d[1] + N[i, 2] * d[2]
        if c <= 0:
            continue
        p0, p1, p2 = X[i, 0] + N[i, 0] * off, X[i, 1] + N[i, 1] * off, X[i, 2] + N[i, 2] * off
        u = A[0, 0] * p0 + A[0, 1] * p1 + A[0, 2] * p2 + o[0]
        v = A[1, 0] * p0 + A[1, 1] * p1 + A[1, 2] * p2 + o[1]
        z = A[2, 0] * p0 + A[2, 1] * p1 + A[2, 2] * p2 + bias
        n = 0
        for a in range(-soft, soft + 1):
            for b in range(-soft, soft + 1):
                n += Z[min(m, max(0, int(round(v + 1.5 * a)))), min(m, max(0, int(round(u + 1.5 * b))))] <= z
        out[i] = c * n / (2 * soft + 1) ** 2
    return out


def lit(X, N, tri, d, size, soft=0):
    """How much of the light from direction d reaches the points X with normals N, cosine included."""
    Z, A, o, px = light_depth(tri, d, size)
    return shade(X, N, d, Z, A, o, 1.2 * px + 0.08, px + (0.4 if soft else 0.05), soft)


def blank_plate():
    """The plain plate in front of the shock absorber: a hexagon of the size of the other plates."""
    a = np.radians(np.arange(0, 360, 60))
    q = 44.05 * np.c_[np.cos(a), np.sin(a)]
    t = []
    for i in range(6):
        a, b = q[i], q[(i + 1) % 6]
        t += [[[0, 0, 15], [*a, 15], [*b, 15]], [[0, 0, 0], [*b, 0], [*a, 0]], [[*a, 0], [*b, 0], [*b, 15]], [[*a, 0], [*b, 15], [*a, 15]]]
    return np.array(t, float)


def scene(name):
    """Triangles in board millimetres, and the colour of each."""
    items = [("board", stl("boards/Honeycomb_Panel") - [0, 0, 20])]
    for p in POSES[name]["parts"]:
        M = np.array(p["pose"]).reshape(3, 4)
        t = stl(p["stl"]) if p["stl"] else blank_plate()
        if "x_min" in p:    # one part of a file that holds several
            t = t[t[..., 0].min(1) > p["x_min"]]
        if "stretch" in p:  # the printed M30 bolt is a little longer than the one in the file
            z0, k = p["stretch"]
            t = t.copy()
            t[..., 2] = np.where(t[..., 2] > z0 + 0.01, z0 + (t[..., 2] - z0) * k, t[..., 2])
        items.append((p["name"], t @ M[:, :3].T + M[:, 3]))
    tri = np.concatenate([t for _, t in items])
    col = np.concatenate([np.tile(PAINT.get((name, k), PAINT.get(k, DARK)), (len(t), 1)) for k, t in items])
    nor = np.concatenate([corner_normals(t) for _, t in items])
    return tri, col, nor


def render(name):
    w, h = Image.open(os.path.join(MOD, f"{name}_setup.webp")).size
    tri, col, nor = scene(name)
    P = np.array(POSES[name]["camera"]).reshape(3, 4)
    P = np.array([[SS, 0, (SS - 1) / 2], [0, SS, (SS - 1) / 2], [0, 0, 1]]) @ P
    v = tri.reshape(-1, 3) @ P[:, :3].T + P[:, 3]
    T = np.c_[v[:, :2] / v[:, 2:], 1 / v[:, 2]].reshape(-1, 3, 3)
    Z, I, B = np.full((h * SS, w * SS), -1e18), np.full((h * SS, w * SS), -1), np.zeros((h * SS, w * SS, 2))
    zbuffer(T, Z, I, B)
    on = I >= 0
    t, uv = I[on], B[on]
    b = np.c_[1 - uv.sum(1), uv] * T[t, :, 2]
    b /= b.sum(1, keepdims=True)
    X = (tri[t] * b[..., None]).sum(1)
    N = (nor[t] * b[..., None]).sum(1)
    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
    eye = -np.linalg.solve(P[:, :3], P[:, 3])
    V = eye - X
    V /= np.linalg.norm(V, axis=1, keepdims=True)
    N *= np.where((N * V).sum(1) < 0, -1, 1)[:, None]

    # soft light from the whole sky, brighter near the top, plus a little from below, plus one lamp with a soft shadow
    sky, tot = np.zeros(len(X)), 0
    for k in range(SKY):
        z = (k + 0.5) / SKY
        a = k * np.pi * (3 - 5 ** 0.5)
        d = np.array([np.cos(a) * (1 - z * z) ** 0.5, np.sin(a) * (1 - z * z) ** 0.5, z])
        g = 0.55 + 0.45 * z
        sky += g * lit(X, N, tri, d, 900)
        tot += g * z
    sky /= tot
    side = np.array([0.34, 0.42, 0.84])     # from the back right, as in the photos
    side /= np.linalg.norm(side)
    # a lamp of some size: the shadow is sharp where the part touches the board and softer away from it
    u = np.cross(side, [0, 0, 1])
    u /= np.linalg.norm(u)
    key = np.zeros(len(X))
    for k in range(LAMP):
        q, a = 0.24 * ((k + 0.5) / LAMP) ** 0.5, k * np.pi * (3 - 5 ** 0.5)
        d = side + q * np.cos(a) * u + q * np.sin(a) * np.cross(side, u)
        key += lit(X, N, tri, d / np.linalg.norm(d), 1500, 1) / LAMP
    half = side + V
    half /= np.linalg.norm(half, axis=1, keepdims=True)
    spec = np.clip((N * half).sum(1), 0, 1) ** 38 * (key > 0) * 0.05
    E = 0.05 + 0.10 * np.clip(0.5 - 0.5 * N[:, 2], 0, 1) + 0.68 * sky + 0.36 * key
    rgb = col[t] * E[:, None] + (spec + 0.012 * sky)[:, None]

    im = np.zeros((h * SS, w * SS, 4), np.float32)
    im[on] = np.c_[rgb, np.ones(len(rgb))]
    im = cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA)
    a = im[..., 3:]
    c = np.clip(im[..., :3] / np.maximum(a, 1e-4), 0, 1)
    c = np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)
    out = Image.fromarray(np.round(np.dstack([c, a]) * 255).astype(np.uint8), "RGBA")
    path = os.path.join(sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else MOD, f"{name}_3d.webp")
    out.save(path, quality=86, method=6)
    return f"{name}: {w}x{h}, {os.path.getsize(path) // 1024} KB"


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if a in POSES] or list(POSES)
    render_first = render(names[0])     # compiles the numba functions once, before the workers start
    print(render_first)
    with ProcessPoolExecutor(5) as ex:
        for line in ex.map(render, names[1:]):
            print(line)
