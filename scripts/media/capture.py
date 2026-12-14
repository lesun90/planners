#!/usr/bin/env python3
"""The demos' media for the docs: a short GIF, an MP4 and a picture of each run.

  ./le media [DEMO ...]                          runs the demos, then this script
  python3 scripts/media/capture.py [DEMO ...]    the saved runs, through the viewer

A GIF tells a run in four parts, named in a band under the drawing: the search,
the path found, the drive and the result. The words come from stories.toml;
every number in them is read from the run. For each DEMO it writes
docs/media/DEMO/DEMO.gif, DEMO.mp4 (with ffmpeg) and DEMO.png (the path found).
The viewer is driven through window.viewer (scripts/le_viewer.html).
"""

import argparse
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import tomllib
import urllib.parse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cdp import Chrome  # noqa: E402

STORIES = Path(__file__).resolve().parent / "stories.toml"
WIDTH = 960                    # of the drawing, in pixels
BAND = 64                      # the caption band under it
GIF_LIMIT = 4 << 20            # bytes: past this, a README page loads the GIF slowly
LOAD_SECONDS = 120             # for the viewer to read a run
STAGES = ["Search", "Path found", "Drive", "Result"]
MS = {"search": 180, "found": 1200, "drive": 150, "close": 170, "result": 1600}   # per frame
FRAMES = {"search": 15, "drive": 18, "wide": 8, "close": 14}
CLOSE_MIN_WIDTH = 26.0         # metres: the narrowest view of the end of a drive
# The layers of the search, hidden while the robots drive.
SEARCH_LAYERS = ["tree", "added", "removed", "best", "roadmap"]
BG, INK, MUTED, ACCENT = (21, 22, 27), (230, 231, 235), (140, 143, 155), (60, 207, 110)


def font(bold: bool, size: int):
    for path in (f"/usr/share/fonts/truetype/noto/NotoSans-{'Bold' if bold else 'Regular'}.ttf",
                 f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if bold else ''}.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def run_values(info: dict) -> dict:
    """The values the words of a story can name."""
    r = info["result"] or {}
    values = {"iterations": info["iterations"], "seconds": float(r.get("seconds", 0)),
              "length": float(r.get("length", 0)),
              "status": str(r.get("status", "")).replace("_", " ").capitalize()}
    values.update({k: float(v) for k, v in r.get("metrics", {}).items()})
    return values


def say(text: str, values: dict) -> str:
    try:
        return text.format(**values)
    except KeyError as e:
        raise RuntimeError(f"'{text}' names {e}, which this run does not have") from None


def ease(t: float) -> float:
    return t * t * (3 - 2 * t)


def capture(chrome: Chrome, viewer: str, demo: str, story: dict):
    """The frames of the demo's GIF: [(image, stage, caption, value, ms)], and the still."""
    query = "clean&view=2d" + ("&hide=" + urllib.parse.quote(",".join(story["hide"])) if story["hide"] else "")
    chrome.goto(f"{viewer}/{demo}/?{query}", "typeof viewer == 'object'")
    if not chrome.eval(f"Promise.race([viewer.ready.then(() => true), "
                       f"new Promise(ok => setTimeout(() => ok(false), {LOAD_SECONDS * 1000}))])"):
        raise RuntimeError(f"the viewer did not read the run in {LOAD_SECONDS} s (was it run with --viz save?)")
    info = json.loads(chrome.eval("JSON.stringify(viewer.info())"))
    if not info["result"]:
        raise RuntimeError("the run has no result: it did not finish")
    (x0, y0), (x1, y1) = info["scene"]["min"], info["scene"]["max"]
    height = max(WIDTH // 2, min(WIDTH, round(WIDTH * (y1 - y0) / (x1 - x0))))
    chrome.size(WIDTH, height)
    chrome.eval("viewer.fit()")

    values = run_values(info)
    frames = []

    def shot(stage, words, ms, iteration=None):
        image = Image.open(io.BytesIO(chrome.png())).convert("RGB")
        v = dict(values, iteration=info["iterations"] if iteration is None else iteration)
        frames.append((image, stage, say(story[words], v), say(story[words + "_value"], v), ms))
        return image

    # 1. The search grows, faster at the end, so its start is not lost.
    last = info["iterations"]
    n = min(FRAMES["search"], last)
    for it in sorted({max(1, round(last * (k / n) ** 1.6)) for k in range(1, n)}):
        chrome.eval(f"viewer.iteration({it})")
        shot(0, "search", MS["search"], it)

    # 2. The last iteration, with the path found.
    chrome.eval(f"viewer.iteration({last})")
    still = shot(1, "found", MS["found"])

    # 3. The robots drive the solution; the search steps back.
    steps = info["steps"]
    if steps:
        off = {key: False for key in SEARCH_LAYERS}
        off.update({L["id"]: False for L in info["layers"] if L["group"] == "Planner details"})
        chrome.eval(f"viewer.layers({json.dumps(off)})")
        poses = info["solution"][0] if len(info["solution"]) == 1 else []
        near = None
        if story["zoom"] > 0 and poses:
            gx, gy = poses[-1][0], poses[-1][1]
            near = next(i for i, p in enumerate(poses) if math.hypot(p[0] - gx, p[1] - gy) < story["zoom"])
        if not near:
            n = FRAMES["drive"]
            for k in range(n + 1):
                chrome.eval(f"viewer.step({round((steps - 1) * k / n)})")
                shot(2, "drive", MS["drive"])
        else:
            n = FRAMES["wide"]
            for k in range(n + 1):
                chrome.eval(f"viewer.step({round(near * k / n)})")
                shot(2, "drive", MS["drive"])
            # The camera moves in on the end of the drive, framed with a margin.
            xs, ys = [p[0] for p in poses[near:]], [p[1] for p in poses[near:]]
            w = max(CLOSE_MIN_WIDTH, 1.8 * (max(xs) - min(xs)))
            h = max(w * height / WIDTH, 1.8 * (max(ys) - min(ys)))
            w = max(w, h * WIDTH / height)   # the box as the page shows it
            # Inside the scene, where it fits: nothing of the view off the scene's edge.
            x = min(max((min(xs) + max(xs)) / 2, x0 + w / 2), x1 - w / 2) if w < x1 - x0 else (x0 + x1) / 2
            y = min(max((min(ys) + max(ys)) / 2, y0 + h / 2), y1 - h / 2) if h < y1 - y0 else (y0 + y1) / 2
            close = {"x": x, "y": y, "w": w, "h": h}
            wide = {"x": (x0 + x1) / 2, "y": (y0 + y1) / 2, "w": x1 - x0, "h": y1 - y0}
            n, glide = FRAMES["close"], 4
            for k in range(1, n + 1):
                t = ease(min(1.0, k / glide))
                box = {key: wide[key] + (close[key] - wide[key]) * t for key in wide}
                chrome.eval(f"viewer.look({json.dumps(box)})")
                chrome.eval(f"viewer.step({round(near + (steps - 1 - near) * k / n)})")
                shot(2, "drive", MS["close"])

    # 4. The result, held.
    shot(3, "result", MS["result"])
    return frames, still


def compose(frames):
    """Each frame with its band: the four stages, the caption and its value."""
    big, small, bold = font(False, 19), font(False, 14), font(True, 14)
    out = []
    for image, stage, caption, value, ms in frames:
        canvas = Image.new("RGB", (image.width, image.height + BAND), BG)
        canvas.paste(image, (0, 0))
        d = ImageDraw.Draw(canvas)
        x = 16
        for i, name in enumerate(STAGES):
            f = bold if i == stage else small
            d.text((x, image.height + 8), name, font=f, fill=ACCENT if i == stage else MUTED)
            x += d.textlength(name, font=f) + 22
        d.text((16, image.height + 30), caption, font=big, fill=INK)
        d.text((canvas.width - 16 - d.textlength(value, font=big), image.height + 30), value, font=big, fill=INK)
        out.append((canvas, ms))
    return out


def write_gif(frames, path: Path):
    # One palette for every frame, from a few of them, so the colours do not flicker.
    picks = [frames[i][0] for i in sorted({0, len(frames) // 3, 2 * len(frames) // 3, len(frames) - 1})]
    sheet = Image.new("RGB", (picks[0].width, picks[0].height * len(picks)))
    for i, p in enumerate(picks):
        sheet.paste(p, (0, i * p.height))
    palette = sheet.quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f, _ in frames]
    q[0].save(path, save_all=True, append_images=q[1:], duration=[ms for _, ms in frames], loop=0, optimize=True)


def write_mp4(frames, path: Path) -> bool:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        return False
    with tempfile.TemporaryDirectory() as tmp:
        lines = []
        for i, (f, ms) in enumerate(frames):
            f.save(Path(tmp) / f"{i:04d}.png")
            lines += [f"file '{i:04d}.png'", f"duration {ms / 1000}"]
        lines.append(f"file '{len(frames) - 1:04d}.png'")   # else the concat demuxer drops the last duration
        (Path(tmp) / "frames.txt").write_text("\n".join(lines) + "\n")
        subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-f", "concat", "-i", "frames.txt",
                        "-vf", "fps=25,pad=ceil(iw/2)*2:ceil(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                        "-crf", "23", "-movflags", "+faststart", str(path.resolve())], cwd=tmp, check=True)
    return True


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("demos", nargs="*", metavar="DEMO", help="a saved run (default: the demos in stories.toml)")
    p.add_argument("--viewer", default=os.environ.get("LE_VIEWER", "http://localhost:9090"),
                   help="the viewer gateway (default: %(default)s)")
    p.add_argument("--out", default="docs/media", help="where DEMO/ goes (default: %(default)s)")
    a = p.parse_args()
    stories = tomllib.loads(STORIES.read_text())
    default = stories.pop("default")
    failed = []
    chrome = Chrome(width=WIDTH, height=WIDTH * 3 // 4)
    try:
        for demo in a.demos or list(stories):
            story = default | stories.get(demo, {})
            try:
                frames, still = capture(chrome, a.viewer, demo, story)
            except RuntimeError as e:
                print(f"{demo}: {e}", file=sys.stderr)
                failed.append(demo)
                continue
            out = Path(a.out) / demo
            out.mkdir(parents=True, exist_ok=True)
            frames = compose(frames)
            gif, mp4, png = out / f"{demo}.gif", out / f"{demo}.mp4", out / f"{demo}.png"
            write_gif(frames, gif)
            have_mp4 = write_mp4(frames, mp4)
            still.save(png, optimize=True)
            seconds = sum(ms for _, ms in frames) / 1000
            sizes = ", ".join(f"{f.suffix[1:]} {f.stat().st_size // 1024} KB" for f in (gif, mp4, png) if f.exists())
            print(f"{demo}: {len(frames)} frames, {seconds:.1f} s; {sizes}" + ("" if have_mp4 else " (no ffmpeg: no mp4)"))
            if gif.stat().st_size > GIF_LIMIT:
                print(f"{demo}: the GIF is over {GIF_LIMIT >> 20} MB", file=sys.stderr)
    finally:
        chrome.close()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
