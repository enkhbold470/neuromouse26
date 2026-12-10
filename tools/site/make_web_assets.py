#!/usr/bin/env python3
"""Build the website's images, clips and share card in docs/images/web/.

The phone photos in docs/images/ were taken sideways (the OLED text runs
vertically) and are 4000x3000 JPEGs of 1.3-2.6 MB. The site and the README use
upright, resized WebP copies instead, and short MP4 clips in place of the
2.7-3.9 MB GIFs. Run this again whenever an original photo, render or GIF
changes.

Needs Pillow, plus ffmpeg and cwebp on PATH (Homebrew: ffmpeg, webp).
Usage: python3 tools/site/make_web_assets.py
"""
import math
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "docs" / "images"
RENDERS = ROOT / "hardware" / "v1-aamc-2026" / "renders"
OUT = SRC / "web"

CW = Image.ROTATE_270   # rotate 90 degrees clockwise
CCW = Image.ROTATE_90   # rotate 90 degrees counter-clockwise

# name: (source, rotation that makes the OLED text read left to right)
PHOTOS = {
    "v2-in-maze": (SRC / "20260523_204208.jpg", CW),
    "v2-oled-ir-test": (SRC / "20260523_204539.jpg", CW),
    "v2-top-down": (SRC / "20260523_204623.jpg", CCW),
    "v2-close-up": (SRC / "20260523_204636.jpg", None),
    "v2-debug-loop": (SRC / "20260523_232430.jpg", CW),
    "v1-pcb-render": (RENDERS / "neuromouse26-v1_hero.jpg", None),
    "v1-kicad-top": (RENDERS / "kicad-top.png", None),
    "debugger-run": (SRC / "sim_gui_run.png", None),
    "debugger-turn": (SRC / "sim_gui_turn.png", None),
    "debugger-telemetry": (SRC / "sim_gui_telemetry.png", None),
}

# The GIF names don't match what they show: maze_fastrun.gif is the first
# attempt reaching the centre (180.5 s) and maze_goal.gif is exploration.
# The clip names follow the GIFs; the page captions describe the content.
CLIPS = {"maze-explore": 0.1, "maze-fastrun": 6.6, "maze-goal": 0.8}  # poster time (s)

BG, INK, MUTED = (8, 17, 22), (238, 246, 245), (168, 184, 183)
ACCENT, WARM = (82, 229, 196), (246, 184, 74)
FONT_BOLD = "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
FONT = "/System/Library/Fonts/Supplemental/Arial.ttf"


def photos():
    for name, (src, rot) in PHOTOS.items():
        im = Image.open(src).convert("RGB")
        if rot is not None:
            im = im.transpose(rot)
        for width in (1200, 640):
            copy = im.copy()
            copy.thumbnail((width, width * 2), Image.LANCZOS)
            copy.save(OUT / f"{name}-{width}.webp", "WEBP", quality=80, method=6)
        print("photo", name)


def clips(tmp):
    for name, poster_at in CLIPS.items():
        gif = SRC / (name.replace("-", "_", 1) + ".gif")
        mp4 = OUT / f"{name}.mp4"
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(gif), "-movflags", "+faststart",
                        "-pix_fmt", "yuv420p", "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2:flags=lanczos",
                        "-c:v", "libx264", "-crf", "23", "-preset", "slow", "-an", str(mp4)], check=True)
        frame = Path(tmp) / f"{name}.png"
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(poster_at), "-i", str(mp4),
                        "-frames:v", "1", str(frame)], check=True)
        subprocess.run(["cwebp", "-quiet", "-q", "80", str(frame), "-o", str(OUT / f"{name}-poster.webp")], check=True)
        print("clip", name)


def fit(path, text, max_width, size):
    while size > 10:
        font = ImageFont.truetype(path, size)
        if font.getlength(text) <= max_width:
            return font
        size -= 2
    return ImageFont.truetype(path, size)


def star(draw, cx, cy, r, fill):
    pts = []
    for i in range(10):
        a = -math.pi / 2 + i * math.pi / 5
        rr = r if i % 2 == 0 else r * 0.45
        pts.append((cx + rr * math.cos(a), cy + rr * math.sin(a)))
    draw.polygon(pts, fill=fill)


def card(w, h, out):
    """Share card: text on the left, the top-down photo on the right."""
    photo = Image.open(SRC / "20260523_204623.jpg").convert("RGB").transpose(CCW)
    im = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(im)
    pw = int(w * 0.40)
    sw, sh = photo.size
    box_h = int(sw * h / pw)
    top = max(0, (sh - box_h) // 2 + int(sh * 0.03))
    im.paste(photo.crop((0, top, sw, top + box_h)).resize((pw, h), Image.LANCZOS), (w - pw, 0))
    fade = Image.new("L", (120, h))
    fd = ImageDraw.Draw(fade)
    for x in range(120):
        fd.line([(x, 0), (x, h)], fill=int(255 * (1 - x / 119)))
    im.paste(Image.new("RGB", (120, h), BG), (w - pw, 0), fade)

    s = h / 630
    x = int(64 * s)
    max_w = w - pw - x - int(40 * s)
    f_title = fit(FONT_BOLD, "NeuroMouse26", max_w, int(100 * s))
    f_sub = fit(FONT_BOLD, "Open-source ESP32-S3", max_w, int(46 * s))
    f_small = ImageFont.truetype(FONT_BOLD, int(24 * s))
    f_body = ImageFont.truetype(FONT, int(26 * s))
    y = int(112 * s)
    d.text((x, y), "3RD OVERALL  ·  AAMC 2026", font=f_small, fill=WARM)
    y += int(50 * s)
    d.text((x, y), "NeuroMouse26", font=f_title, fill=INK)
    y += int(f_title.size * 1.25)
    d.text((x, y), "Open-source ESP32-S3", font=f_sub, fill=ACCENT)
    y += int(f_sub.size * 1.2)
    d.text((x, y), "micromouse robot", font=f_sub, fill=ACCENT)
    y += int(f_sub.size * 1.75)
    d.text((x, y), "Flood-fill maze solving · position PID", font=f_body, fill=MUTED)
    y += int(36 * s)
    d.text((x, y), "IR wall sensing · KiCad hardware · MIT", font=f_body, fill=MUTED)
    yu = h - int(72 * s)
    star(d, x + int(12 * s), yu + int(13 * s), int(13 * s), WARM)
    d.text((x + int(34 * s), yu), "github.com/enkhbold470/neuromouse26", font=f_small, fill=INK)
    im.save(out, quality=88, optimize=True)
    print("card", out.name)


def touch_icon():
    """180 px apple-touch-icon drawn from the same shapes as favicon.svg."""
    k = 180 / 64
    ic = Image.new("RGB", (180, 180), (11, 18, 32))
    d = ImageDraw.Draw(ic)
    m = [(14, 45), (14, 19), (22, 19), (32, 34), (42, 19), (50, 19), (50, 45), (42, 45), (42, 31), (32, 46), (22, 31), (22, 45)]
    d.polygon([(px * k, py * k) for px, py in m], fill=ACCENT)
    for cx in (19, 45):
        d.ellipse([(cx - 5) * k, 9 * k, (cx + 5) * k, 19 * k], fill=WARM)
    ic.save(ROOT / "docs" / "apple-touch-icon.png")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    photos()
    with tempfile.TemporaryDirectory() as tmp:
        clips(tmp)
    card(1200, 630, OUT / "social-card.jpg")               # og:image
    card(1280, 640, OUT / "github-social-preview.jpg")     # GitHub social preview
    touch_icon()
