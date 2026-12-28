"""Build the looping clips for the video mosaic at the top of index.html.

For each trial video (downloaded from the GitHub release into a cache folder
when missing) this picks the window with the most motion, speeds it up, crops
it to 16:9 and writes a small silent H.264 mp4 plus a webp poster to
public/assets/showcase/.

usage: python3 tools/build-showcase-clips.py [cache_dir]
needs: ffmpeg, ffprobe, opencv-python, numpy
"""
import json
import os
import subprocess
import sys
import urllib.request

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAW = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, ".cache", "showcase-src")
OUT = os.path.join(ROOT, "public", "assets", "showcase")
RELEASE = "https://github.com/hiveboard-bench/hiveboard-bench.github.io/releases/download/v1.0-v1.0-videos/"
os.makedirs(RAW, exist_ok=True)
os.makedirs(OUT, exist_ok=True)
CLIP = 12.0  # output seconds

# name, source file, speed, size ("big" tiles are 2x2 in the grid), [vertical crop anchor]
# Order matters: it is the tile order in index.html.
CLIPS = [
    ("spot-big-valve", "spot_big_valve.mp4", 2.0, "big"),
    ("so101-button", "s010_button.mp4", 1.0, "small", 0.8),
    ("anymal-key", "anymal_key.mp4", 1.5, "small"),
    ("fr3-ball-valve", "fr3_ball_valve.mov", 1.5, "small"),
    ("ur20-ball-valve-ring", "ur20_ball_valve_ring.mp4", 1.5, "small"),
    ("alterego-breaker", "ALTER_EGO_circuit_breaker.MOV", 1.0, "small"),
    ("spot-key", "spot_key.mp4", 2.0, "small"),
    ("anymal-light-bulb", "anymal_light_bulb.mp4", 1.5, "big"),
    ("so101-valve", "s010_valve_ball.mp4", 1.0, "small", 0.8),
    ("fr3-breaker", "fr3_circuit_breaker.mov", 1.5, "small"),
]


def motion_profile(path, fps=6):
    """Mean absolute frame difference sampled at `fps`."""
    cap = cv2.VideoCapture(path)
    src_fps = cap.get(cv2.CAP_PROP_FPS) or 30
    step = max(1, round(src_fps / fps))
    prev, vals, i = None, [], 0
    while True:
        ok = cap.grab()
        if not ok:
            break
        if i % step == 0:
            _, f = cap.retrieve()
            g = cv2.cvtColor(cv2.resize(f, (160, 90)), cv2.COLOR_BGR2GRAY).astype(np.float32)
            vals.append(0.0 if prev is None else float(np.abs(g - prev).mean()))
            prev = g
        i += 1
    return np.array(vals), src_fps / step


def duration(path):
    return float(subprocess.check_output(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", path]))


for name, src, speed, size, *rest in CLIPS:
    yanchor = rest[0] if rest else 0.5
    path = os.path.join(RAW, src)
    if not os.path.exists(path):
        print(f"downloading {src}")
        urllib.request.urlretrieve(RELEASE + src, path)
    dur = duration(path)
    win = min(CLIP * speed, dur - 0.2)
    m, rate = motion_profile(path)
    n = max(1, int(win * rate))
    if len(m) > n:
        score = np.convolve(m, np.ones(n), "valid")
        start = int(score.argmax()) / rate
    else:
        start = 0.0
    start = max(0.0, min(start, dur - win - 0.1))
    w, h = (1024, 576) if size == "big" else (640, 360)
    vf = (f"setpts=PTS/{speed},fps=24,"
          f"scale={w}:{h}:force_original_aspect_ratio=increase,crop={w}:{h}:(iw-{w})/2:(ih-{h})*{yanchor},"
          f"fade=t=in:st=0:d=0.2,fade=t=out:st={win / speed - 0.2:.2f}:d=0.2")
    out = os.path.join(OUT, f"{name}.mp4")
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{start:.2f}", "-t", f"{win:.2f}", "-i", path,
                    "-an", "-vf", vf, "-c:v", "libx264", "-preset", "slow", "-crf", "27" if size == "small" else "25",
                    "-pix_fmt", "yuv420p", "-profile:v", "main", "-movflags", "+faststart", out], check=True)
    # poster: a frame from the middle of the clip (avoids the fade-in black)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{win / speed / 2:.2f}", "-i", out, "-frames:v", "1",
                    "-c:v", "libwebp", "-quality", "70", os.path.join(OUT, f"{name}.webp")], check=True)
    kb = os.path.getsize(out) // 1024
    print(f"{name:22s} start={start:6.2f}s win={win:5.2f}s {kb} KB")
