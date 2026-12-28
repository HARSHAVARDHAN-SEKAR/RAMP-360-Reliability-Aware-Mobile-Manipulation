#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Generate the textures the Gazebo worlds use (deterministic, no downloads).

    python3 scripts/make_textures.py

writes src/ramp_gazebo/models/ramp_textures/materials/textures/*.png.  Worlds reference them as
model://ramp_textures/materials/textures/<name>.png (ramp_gazebo/launch/sim.launch.py puts
share/ramp_gazebo/models on GZ_SIM_RESOURCE_PATH).

Constraint: the wrist-camera detector segments the target box by colour (R > 1.6 G and
R > 1.6 B).  Every texture is checked to stay well below that ratio, so wood, cardboard and
tape can never be mistaken for the box.
"""
import pathlib

import numpy as np
from PIL import Image, ImageFilter

REPO = pathlib.Path(__file__).resolve().parents[1]
OUT = REPO / "src" / "ramp_gazebo" / "models" / "ramp_textures" / "materials" / "textures"
RNG = np.random.default_rng(360)


def noise(h, w, scale, octaves=3):
    """Smooth value noise in [-1, 1] (sum of upsampled random grids)."""
    out = np.zeros((h, w))
    amp, total = 1.0, 0.0
    for o in range(octaves):
        gh, gw = max(2, int(h / scale * 2 ** o)), max(2, int(w / scale * 2 ** o))
        g = RNG.uniform(-1, 1, (gh, gw))
        img = Image.fromarray(((g + 1) * 127.5).astype(np.uint8)).resize((w, h), Image.BICUBIC)
        out += amp * (np.asarray(img, float) / 127.5 - 1)
        total += amp
        amp *= 0.5
    return out / total


def to_img(rgb):
    return Image.fromarray(np.clip(rgb * 255, 0, 255).astype(np.uint8))


def floor_tiles(px=512, tiles=4):
    """2 x 2 m of light grey vinyl tiles (0.5 m), grout lines, per-tile shade, fine speckle."""
    rgb = np.ones((px, px, 3)) * np.array([0.74, 0.75, 0.76])
    t = px // tiles
    for i in range(tiles):
        for j in range(tiles):
            rgb[i * t:(i + 1) * t, j * t:(j + 1) * t] *= 1 + RNG.uniform(-0.035, 0.035)
    rgb *= (1 + 0.04 * noise(px, px, 40))[..., None]
    rgb *= (1 + 0.05 * RNG.standard_normal((px, px)))[..., None]
    for k in range(tiles + 1):
        a = min(px - 2, k * t)
        rgb[max(0, a - 1):a + 2, :] = [0.56, 0.57, 0.58]
        rgb[:, max(0, a - 1):a + 2] = [0.56, 0.57, 0.58]
    return to_img(rgb).filter(ImageFilter.GaussianBlur(0.6))


def stone(w=600, h=360):
    """Dark grey speckled stone countertop (one 1.0 x 0.6 m slab)."""
    base = 0.30 + 0.05 * noise(h, w, 60)
    rgb = np.stack([base, base, base * 1.03], -1)
    sp = RNG.uniform(0, 1, (h, w))
    rgb[sp > 0.985] = [0.62, 0.62, 0.63]
    rgb[sp < 0.012] = [0.12, 0.12, 0.13]
    return to_img(rgb).filter(ImageFilter.GaussianBlur(0.7))


def wood(w=512, h=512, base=(0.78, 0.64, 0.45), strips=0):
    """Light oak / birch: grain along the image x axis (U), optional butcher-block strips."""
    y = np.linspace(0, 1, h)[:, None]
    x = np.linspace(0, 1, w)[None, :]
    warp = 0.03 * noise(h, w, 120)
    grain = np.sin(2 * np.pi * (y * 38 + warp * 30 + 0.4 * np.sin(2 * np.pi * x * 1.3)))
    shade = 1 + 0.07 * grain + 0.05 * noise(h, w, 30)
    if strips:
        k = np.minimum((y[:, 0] * strips).astype(int), strips - 1)
        shade *= (1 + RNG.uniform(-0.05, 0.05, strips))[k][:, None]
        edge = np.abs((y[:, 0] * strips) % 1 - 0.0) < 0.012
        shade[edge, :] *= 0.85
    rgb = np.array(base)[None, None, :] * shade[..., None]
    return to_img(rgb).filter(ImageFilter.GaussianBlur(0.5))


def crate(px=256):
    """Wooden crate face: frame boards, horizontal slats with dark gaps (like Webots' WoodenBox)."""
    img = np.asarray(wood(px, px, base=(0.73, 0.57, 0.37)), float) / 255
    rgb = img.copy()
    gap = np.array([0.24, 0.19, 0.14])
    for k in range(1, 5):
        a = int(k * px / 5)
        rgb[a - 2:a + 2, :] = gap
    b = int(px * 0.09)
    frame = np.asarray(wood(px, px, base=(0.66, 0.51, 0.33)), float) / 255
    for sl in (np.s_[:b, :], np.s_[-b:, :], np.s_[:, :b], np.s_[:, -b:]):
        rgb[sl] = frame[sl]
    rgb[b - 2:b, b:-b] = gap
    rgb[-b:-b + 2, b:-b] = gap
    rgb[b:-b, b - 2:b] = gap
    rgb[b:-b, -b:-b + 2] = gap
    return to_img(rgb)


def cardboard(px=256):
    base = np.array([0.68, 0.55, 0.38])
    rgb = base[None, None, :] * (1 + 0.05 * noise(px, px, 50) + 0.03 * RNG.standard_normal((px, px)))[..., None]
    a, b = int(px * 0.44), int(px * 0.56)
    rgb[a:b, :] = np.array([0.80, 0.73, 0.57])          # packing tape
    return to_img(rgb).filter(ImageFilter.GaussianBlur(0.5))


def subway_tiles(w=600, h=270):
    """1.0 x 0.45 m of white subway tiles (15 x 7.5 cm, running bond), for the backsplash."""
    tw, th = 90, 45
    yy, xx = np.mgrid[0:h, 0:w]
    row = yy // th
    xs = xx + (tw // 2) * (row % 2)
    col = xs // tw
    shade = 1 + RNG.uniform(-0.02, 0.02, (row.max() + 1, col.max() + 1))[row, col]
    rgb = np.array([0.93, 0.93, 0.92])[None, None, :] * shade[..., None]
    grout = (yy % th < 2) | (xs % tw < 2)
    rgb[grout] = [0.74, 0.74, 0.73]
    return to_img(rgb).filter(ImageFilter.GaussianBlur(0.5))


def concrete(px=512):
    v = 0.58 + 0.06 * noise(px, px, 80) + 0.03 * RNG.standard_normal((px, px))
    return to_img(np.stack([v, v, v * 1.02], -1)).filter(ImageFilter.GaussianBlur(0.8))


TEXTURES = {
    "floor_tiles": floor_tiles,
    "stone": stone,
    "oak": lambda: wood(),
    "birch_block": lambda: wood(base=(0.82, 0.72, 0.55), strips=12),
    "crate": crate,
    "cardboard": cardboard,
    "concrete": concrete,
    "subway_tiles": subway_tiles,
}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, fn in TEXTURES.items():
        img = fn()
        a = np.asarray(img, float) + 1.0
        r, g, b = a[..., 0], a[..., 1], a[..., 2]
        red_like = np.mean((r > 1.6 * g) & (r > 1.6 * b) & (r > 80))
        assert red_like == 0.0, f"{name}: {100 * red_like:.2f} % of pixels look like the target box"
        img.save(OUT / f"{name}.png")
        print(f"{name:12s} {img.size[0]}x{img.size[1]}  max R/G {np.max(r / g):.2f}")
    (OUT.parent.parent / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>ramp_textures</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n  <description>Textures for the RAMP-360 worlds, '
        'generated by scripts/make_textures.py.</description>\n</model>\n')
    (OUT.parent.parent / "model.sdf").write_text(
        '<?xml version="1.0"?>\n<sdf version="1.9"><model name="ramp_textures"><static>true</static>'
        '<link name="l"/></model></sdf>\n')


if __name__ == "__main__":
    main()
