"""Build the clips of "Same task, nine platforms": one trial per platform, cut to start together, at real speed.

Every trial video (downloaded from the GitHub release into a cache folder when missing) is turned upright, cropped to 4:3
around the robot and the board, and cut from its first task motion, which is when the protocol starts the clock. A trial
is finished when the mechanism reaches its final position. Both moments were read from the video, frame by frame.
Writes public/assets/race/<task>-<platform>.mp4 and .webp, and the finishing times into #race-data in index.html.

usage: python3 tools/build-race-clips.py [cache_dir]
needs: ffmpeg
"""
import json
import os
import re
import subprocess
import sys
import urllib.request
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAW = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, ".cache", "showcase-src")
OUT = os.path.join(ROOT, "public", "assets", "race")
RELEASE = "https://github.com/hiveboard-bench/hiveboard-bench.github.io/releases/download/v1.0-v1.0-videos/"
TAIL = 1.4      # seconds kept after the finish

# task: platform, source, start, finish, crop (left, top, width) on the upright video scaled to 540 px on its short side
CLIPS = {
    "breaker": [
        ("spot", "spot_circuit_breaker.mp4", 0.9, 29.0, (270, 60, 560)),
        ("so101", "s010_circuit_breaker.mp4", 0.0, 5.65, (0, 185, 540)),
        ("anymal", "anymal_circuit_breaker.mp4", 1.45, 6.5, (60, 0, 640)),
        ("macao", "macao_circuit_breaker.mp4", 2.3, 4.3, (0, 430, 540)),
        ("fr3", "fr3_circuit_breaker.mov", 2.05, 22.2, (130, 0, 720)),
        ("alterego", "ALTER_EGO_circuit_breaker.MOV", 0.0, 8.5, (0, 440, 540)),
        ("softhandpro", "softhandpro_circuit_breaker.mp4", 1.1, 2.5, (0, 430, 540)),
        ("ur20", "ur20_circuit_breaker.mp4", 4.35, 30.7, (280, 0, 640)),
        ("yubi", "yubi_circuit_breaker.mp4", 1.05, 3.95, (117, 0, 720)),
    ],
    "ball-valve": [
        ("spot", "spot_valve.mp4", 0.9, 18.25, (270, 60, 560)),
        ("so101", "s010_valve_ball.mp4", 3.75, 12.1, (0, 145, 540)),
        ("anymal", "anymal_valve_lever.mp4", 0.15, 4.9, (120, 0, 680)),
        ("macao", "macao_torque_valve.mp4", 9.3, 12.15, (0, 430, 540)),
        ("fr3", "fr3_ball_valve.mov", 1.2, 12.4, (30, 60, 640)),
        ("alterego", "ALTER_EGO_ball_valve.MOV", 0.0, 37.3, (0, 440, 540)),
        ("softhandpro", "softhandpro_ballvalve.mp4", 1.1, 2.45, (0, 430, 540)),
        ("ur20", "ur20_valve_ball.mp4", 4.0, 9.2, (300, 0, 640)),
        ("yubi", "yubi_ball_valve.mp4", 1.05, 5.15, (117, 0, 720)),
    ],
}


def ffmpeg(*args):
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-threads", "3", *args], check=True)


def build(job):
    task, (platform, src, start, finish, (x, y, w)) = job
    path = os.path.join(RAW, src)
    if not os.path.exists(path):
        urllib.request.urlretrieve(RELEASE + src, path)
    turn = "transpose=1," if platform in ("alterego", "softhandpro") else ""    # filmed sideways
    vf = (turn + "scale=w='if(gt(iw,ih),-2,540)':h='if(gt(iw,ih),540,-2)'," +
          f"crop={w}:{w * 3 // 4}:{x}:{y},scale=480:360:flags=lanczos,fps=30,setsar=1,format=yuv420p")
    out = os.path.join(OUT, f"{task}-{platform}")
    ffmpeg("-ss", str(start), "-i", path, "-t", str(finish - start + TAIL), "-an", "-vf", vf, "-c:v", "libx264", "-preset", "slow",
           "-crf", "27", "-g", "60", "-movflags", "+faststart", "-map_metadata", "-1", out + ".mp4")
    ffmpeg("-i", out + ".mp4", "-frames:v", "1", "-quality", "72", out + ".webp")
    return task, platform, round(finish - start, 1), os.path.getsize(out + ".mp4")


if __name__ == "__main__":
    os.makedirs(RAW, exist_ok=True)
    os.makedirs(OUT, exist_ok=True)
    with ThreadPoolExecutor(4) as ex:
        done = list(ex.map(build, [(t, c) for t, cs in CLIPS.items() for c in cs]))
    times = {t: {p: s for k, p, s, _ in done if k == t} for t in CLIPS}
    for t in CLIPS:
        print(t, times[t], sum(n for k, *_, n in done if k == t) // 1024, "KB")
    page = os.path.join(ROOT, "index.html")
    html = open(page, encoding="utf-8").read()
    html, n = re.subn(r'(id="race-data">).*?(</script>)', lambda m: m[1] + json.dumps(times, separators=(",", ":")) + m[2], html, flags=re.S)
    if n:
        open(page, "w", encoding="utf-8").write(html)
