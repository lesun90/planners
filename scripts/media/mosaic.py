#!/usr/bin/env python3
"""The README's mosaic and the repository's social preview, from the demos' media.

  python3 scripts/media/mosaic.py

Reads docs/media/<demo>/<demo>.gif and .png (made by capture.py) and writes:
  docs/media/mosaic.gif            six demos playing side by side, for the top of the README
  docs/media/social_preview.png    1280 x 640, for GitHub's social preview (Settings > General)
"""

import sys
from pathlib import Path

from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture import BAND, INK, MUTED, font  # noqa: E402

MEDIA = Path(__file__).resolve().parents[2] / "docs" / "media"
# (demo, label): one per kind of problem.
TILES = [
    ("eplanner", "eplanner: a car with 3 trailers"),
    ("coop_bullet", "10 cars, one cooperative tree"),
    ("tamp", "task and motion planning"),
    ("park_parallel", "Hybrid A*: parallel parking"),
    ("rrt_star", "RRT*: the path gets shorter"),
    ("follow", "waypoints inside tubes"),
]
COLS = 3
STEP_MS = 150      # the mosaic's frame time
LABEL = 28         # the band under each tile, in pixels
BG = (20, 21, 26)  # the viewer's background


def fit(image: Image.Image, w: int, h: int) -> Image.Image:
    """`image` scaled to fit w x h, centred on the viewer's background."""
    image = image.convert("RGB")
    s = min(w / image.width, h / image.height)
    scaled = image.resize((max(1, round(image.width * s)), max(1, round(image.height * s))), Image.LANCZOS)
    tile = Image.new("RGB", (w, h), BG)
    tile.paste(scaled, ((w - scaled.width) // 2, (h - scaled.height) // 2))
    return tile


def gif_frames(path: Path) -> list[tuple[Image.Image, int]]:
    """The GIF's frames without their caption band, each with its duration in ms."""
    g, out = Image.open(path), []
    for i in range(g.n_frames):
        g.seek(i)
        frame = g.convert("RGB")
        out.append((frame.crop((0, 0, frame.width, frame.height - BAND)), g.info.get("duration", 100)))
    return out


def at(frames, ms: int) -> Image.Image:
    """The frame shown `ms` into the GIF, looping."""
    ms %= sum(d for _, d in frames)
    for image, d in frames:
        if ms < d:
            return image
        ms -= d
    return frames[-1][0]


def grid(images: list[Image.Image], tile_w: int, tile_h: int, size: int, gap: int = 0) -> Image.Image:
    """The images in COLS columns, each with its label underneath."""
    rows = (len(images) + COLS - 1) // COLS
    sheet = Image.new("RGB", (COLS * tile_w + (COLS - 1) * gap, rows * (tile_h + LABEL) + (rows - 1) * gap), BG)
    draw, f = ImageDraw.Draw(sheet), font(False, size)
    for k, (image, (_, label)) in enumerate(zip(images, TILES)):
        x, y = (k % COLS) * (tile_w + gap), (k // COLS) * (tile_h + LABEL + gap)
        sheet.paste(fit(image, tile_w, tile_h), (x, y))
        draw.text((x + tile_w // 2, y + tile_h + LABEL // 2), label, font=f, fill=INK, anchor="mm")
    return sheet


def mosaic_gif():
    tile_w, tile_h = 320, 250
    clips = [gif_frames(MEDIA / d / f"{d}.gif") for d, _ in TILES]
    length = max(sum(d for _, d in c) for c in clips)
    frames = [grid([at(c, t) for c in clips], tile_w, tile_h, 15) for t in range(0, length, STEP_MS)]
    # One palette for every frame, so the colours do not flicker. It comes from a
    # frame in four, and an octree: median cut, which weighs colours by their
    # area, gives the dark background most entries and greys out the robots.
    sample = frames[::4]
    strip = Image.new("RGB", (frames[0].width, frames[0].height * len(sample)))
    for k, frame in enumerate(sample):
        strip.paste(frame, (0, k * frames[0].height))
    palette = strip.quantize(colors=255, method=Image.Quantize.FASTOCTREE)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    out = MEDIA / "mosaic.gif"
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=STEP_MS, loop=0, optimize=True)
    print(f"{out.relative_to(MEDIA.parents[1])}: {len(frames)} frames, {out.stat().st_size >> 10} KB")


def social_preview():
    w, h, margin = 1280, 640, 40
    card = Image.new("RGB", (w, h), BG)
    draw = ImageDraw.Draw(card)
    draw.text((margin, 34), "le_planners", font=font(True, 46), fill=INK)
    draw.text((margin, 96), "Motion planning with dynamics in C++: one robot, robot teams, task and motion planning",
              font=font(False, 22), fill=MUTED)
    stills = [Image.open(MEDIA / d / f"{d}.png") for d, _ in TILES]
    gap, top = 12, 150
    tile_w = (w - 2 * margin - (COLS - 1) * gap) // COLS
    tile_h = (h - top - margin // 2 - gap) // 2 - LABEL
    sheet = grid(stills, tile_w, tile_h, 17, gap)
    card.paste(sheet, ((w - sheet.width) // 2, top))
    out = MEDIA / "social_preview.png"
    card.save(out, optimize=True)
    print(f"{out.relative_to(MEDIA.parents[1])}: {card.width} x {card.height}, {out.stat().st_size >> 10} KB")


if __name__ == "__main__":
    mosaic_gif()
    social_preview()
