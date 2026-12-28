# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""How the generated worlds look (used by scenario_to_world.py).

The scenario's boxes are the collision geometry, the planner's scene and the Nav2 map.  The
dressing only changes how they look:

* every visual stays inside its box at the LiDAR plane (0.43 m), so the scan still matches
  the map (cabinet doors are flush with the box front, plinths are recessed below the plane);
* nothing is red: the wrist-camera detector finds the target box by colour;
* decorations (door, windows, whiteboard, pegboard, picture, baseboards, backsplash) are thin
  visuals on the walls, outside the arm's and the base's reach.

Textures come from scripts/make_textures.py (model://ramp_textures/...).
"""

TEX = "model://ramp_textures/materials/textures/"


def mat(color=(0.6, 0.6, 0.6), texture=None, rough=0.8, metal=0.0, emissive=None):
    c = " ".join(f"{v:.3f}" for v in color) + " 1"
    if texture:
        c = "1 1 1 1"
    albedo = f"<albedo_map>{TEX}{texture}.png</albedo_map>" if texture else ""
    em = f"<emissive>{' '.join(f'{v:.3f}' for v in emissive)} 1</emissive>" if emissive else ""
    return (f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse>"
            f"<specular>0.08 0.08 0.08 1</specular>{em}"
            f"<pbr><metal>{albedo}<roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr>"
            f"</material>")


PLASTER = mat((0.87, 0.86, 0.83), rough=0.95)
CARCASS = mat((0.93, 0.93, 0.92), rough=0.6)
PLINTH = mat((0.20, 0.20, 0.21), rough=0.7)
STEEL = mat((0.72, 0.73, 0.75), rough=0.35, metal=0.8)
DARK_STEEL = mat((0.30, 0.32, 0.35), rough=0.5, metal=0.6)
WHITE = mat((0.95, 0.95, 0.95), rough=0.5)


class Visuals:
    """<visual> elements in world coordinates, for a static link at the origin."""

    def __init__(self, prefix):
        self.prefix, self.n, self.xml = prefix, 0, []

    def box(self, lo, hi, material):
        c = [(a + b) / 2 for a, b in zip(lo, hi)]
        sz = [max(1e-3, b - a) for a, b in zip(lo, hi)]
        self.n += 1
        self.xml.append(
            f'\n        <visual name="{self.prefix}_{self.n}"><pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 0 0</pose>'
            f"<geometry><box><size>{sz[0]:.4f} {sz[1]:.4f} {sz[2]:.4f}</size></box></geometry>{material}</visual>")


class Frame:
    """An axis-aligned box seen from its front face: u along the face, d into the box, z up."""

    def __init__(self, lo, hi, normal):
        nx, ny = normal
        if abs(nx) >= abs(ny):
            self.axis_d, self.sign = 0, (-1 if nx > 0 else 1)
            self.u0, self.u1 = lo[1], hi[1]
            self.front = hi[0] if nx > 0 else lo[0]
        else:
            self.axis_d, self.sign = 1, (-1 if ny > 0 else 1)
            self.u0, self.u1 = lo[0], hi[0]
            self.front = hi[1] if ny > 0 else lo[1]
        self.depth = hi[self.axis_d] - lo[self.axis_d]

    def box(self, u0, u1, d0, d1, z0, z1):
        """(u, depth behind the front face, z) ranges -> world (lo, hi).  d < 0: in front."""
        a, b = self.front + self.sign * d0, self.front + self.sign * d1
        dlo, dhi = min(a, b), max(a, b)
        if self.axis_d == 0:
            return [dlo, u0, z0], [dhi, u1, z1]
        return [u0, dlo, z0], [u1, dhi, z1]


def counter(v, b, normal):
    """Kitchen base cabinets: recessed plinth, carcass, oak doors flush with the front,
    steel bar handles, dark stone worktop in 1 m slabs."""
    f = Frame(b["min"], b["max"], normal)
    top = b["max"][2]
    v.box(*f.box(f.u0, f.u1, 0.06, f.depth, 0.0, 0.10), PLINTH)
    v.box(*f.box(f.u0, f.u1, 0.018, f.depth, 0.10, top - 0.04), CARCASS)
    n = max(1, round((f.u1 - f.u0) / 0.5))
    w = (f.u1 - f.u0) / n
    for k in range(n):
        u0, u1 = f.u0 + k * w + 0.002, f.u0 + (k + 1) * w - 0.002
        v.box(*f.box(u0, u1, 0.0, 0.018, 0.102, top - 0.043), mat(texture="oak", rough=0.6))
        hu = (u0 + 0.06, u0 + 0.20) if k % 2 == 0 else (u1 - 0.20, u1 - 0.06)
        v.box(*f.box(hu[0], hu[1], -0.028, 0.0, top - 0.11, top - 0.098), STEEL)
    nslab = max(1, round((f.u1 - f.u0) / 1.0))
    ws = (f.u1 - f.u0) / nslab
    for k in range(nslab):
        v.box(*f.box(f.u0 + k * ws + 0.001, f.u0 + (k + 1) * ws - 0.001, 0.0, f.depth, top - 0.04, top),
              mat(texture="stone", rough=0.25))


def workbench(v, b, normal, place):
    """Steel drawer cabinet, butcher-block top, yellow floor-marking tape around the drop zone."""
    f = Frame(b["min"], b["max"], normal)
    top = b["max"][2]
    v.box(*f.box(f.u0, f.u1, 0.05, f.depth, 0.0, 0.08), PLINTH)
    v.box(*f.box(f.u0, f.u1, 0.0, f.depth, 0.08, top - 0.04), DARK_STEEL)
    ncol = max(1, round((f.u1 - f.u0) / 0.7))
    wc = (f.u1 - f.u0) / ncol
    for c in range(ncol):
        for (z0, z1) in [(0.09, 0.30), (0.31, 0.50), (0.51, top - 0.05)]:
            u0, u1 = f.u0 + c * wc + 0.01, f.u0 + (c + 1) * wc - 0.01
            v.box(*f.box(u0, u1, -0.004, 0.0, z0, z1), mat((0.38, 0.42, 0.47), rough=0.45, metal=0.5))
            um = (u0 + u1) / 2
            v.box(*f.box(um - 0.08, um + 0.08, -0.022, -0.004, z1 - 0.05, z1 - 0.035), STEEL)
    nslab = max(1, round((f.u1 - f.u0) / 0.7))
    ws = (f.u1 - f.u0) / nslab
    for k in range(nslab):
        v.box(*f.box(f.u0 + k * ws + 0.001, f.u0 + (k + 1) * ws - 0.001, 0.0, f.depth, top - 0.04, top),
              mat(texture="birch_block", rough=0.6))
    if place:
        px, py = place["position"][0], place["position"][1]
        h = place.get("region_half", 0.15)
        t, z0, z1 = 0.025, top, top + 0.0015
        tape = mat((0.95, 0.80, 0.10), rough=0.5)
        v.box([px - h - t, py - h - t, z0], [px + h + t, py - h, z1], tape)
        v.box([px - h - t, py + h, z0], [px + h + t, py + h + t, z1], tape)
        v.box([px - h - t, py - h, z0], [px - h, py + h, z1], tape)
        v.box([px + h, py - h, z0], [px + h + t, py + h, z1], tape)


def wall(v, b, room_lo, room_hi):
    """Plaster wall and a dark baseboard on the room side (below the LiDAR plane)."""
    lo, hi = b["min"], b["max"]
    v.box(lo, hi, PLASTER)
    if hi[0] <= room_lo[0] + 1e-6:
        v.box([hi[0], lo[1], 0], [hi[0] + 0.012, hi[1], 0.08], PLINTH)
    elif lo[0] >= room_hi[0] - 1e-6:
        v.box([lo[0] - 0.012, lo[1], 0], [lo[0], hi[1], 0.08], PLINTH)
    elif hi[1] <= room_lo[1] + 1e-6:
        v.box([lo[0], hi[1], 0], [hi[0], hi[1] + 0.012, 0.08], PLINTH)
    else:
        v.box([lo[0], lo[1] - 0.012, 0], [hi[0], lo[1], 0.08], PLINTH)


def shelf(v, b):
    """Oak shelf board with two steel brackets against the wall."""
    lo, hi = b["min"], b["max"]
    v.box(lo, hi, mat(texture="oak", rough=0.6))
    for x in (lo[0] + 0.12, hi[0] - 0.12):
        v.box([x - 0.012, hi[1] - 0.22, lo[2] - 0.20], [x + 0.012, hi[1], lo[2]], DARK_STEEL)


def wall_decor(v, sc):
    """Door, whiteboard, windows, picture, backsplash and pegboard: thin, on the walls."""
    (x0, y0), (x1, y1) = sc["bounds_min"], sc["bounds_max"]
    door = mat((0.45, 0.34, 0.24), rough=0.6)
    # west wall: door (frame, leaf, handle) and a whiteboard
    v.box([x0, 0.75, 0], [x0 + 0.03, 1.75, 1.98], WHITE)
    v.box([x0 + 0.03, 0.80, 0], [x0 + 0.05, 1.70, 1.93], door)
    v.box([x0 + 0.05, 1.55, 0.98], [x0 + 0.09, 1.65, 1.0], STEEL)
    v.box([x0, 3.30, 0.92], [x0 + 0.02, 5.10, 1.88], mat((0.75, 0.76, 0.78), rough=0.3, metal=0.6))
    v.box([x0 + 0.02, 3.33, 0.95], [x0 + 0.025, 5.07, 1.85], mat((0.97, 0.97, 0.97), rough=0.15))
    for (ya, yb, z) in [(3.6, 4.4, 1.62), (3.6, 4.0, 1.52), (3.7, 4.7, 1.32)]:
        v.box([x0 + 0.025, ya, z], [x0 + 0.027, yb, z + 0.012], mat((0.10, 0.25, 0.55)))
    # south wall: two windows with a little daylight in the glass
    for (wa, wb) in [(1.4, 2.8), (5.2, 6.6)]:
        v.box([wa, y0, 0.92], [wb, y0 + 0.02, 1.80], WHITE)
        v.box([wa + 0.05, y0 + 0.02, 0.97], [wb - 0.05, y0 + 0.025, 1.75],
              mat((0.62, 0.76, 0.88), rough=0.05, emissive=(0.25, 0.32, 0.40)))
        v.box([(wa + wb) / 2 - 0.02, y0 + 0.025, 0.97], [(wa + wb) / 2 + 0.02, y0 + 0.03, 1.75], WHITE)
    # north wall: framed picture west of the counter; tiled backsplash above the counter
    v.box([0.45, y1 - 0.02, 1.05], [1.45, y1, 1.75], mat((0.15, 0.15, 0.16)))
    v.box([0.48, y1 - 0.025, 1.08], [1.42, y1 - 0.02, 1.72], mat((0.20, 0.48, 0.55), rough=0.4))
    v.box([0.70, y1 - 0.03, 1.20], [1.10, y1 - 0.025, 1.45], mat((0.85, 0.80, 0.45), rough=0.4))
    shelves = [o["min"][2] for o in sc["boxes"] if o["name"].startswith("overhead")]
    for b in sc["boxes"]:
        if b["name"].startswith("counter") and b["max"][1] >= y1 - 0.01:
            ztop = b["max"][2]
            zmax = min([ztop + 0.45] + shelves)
            n = max(1, round(b["max"][0] - b["min"][0]))
            w = (b["max"][0] - b["min"][0]) / n
            for k in range(n):
                v.box([b["min"][0] + k * w, y1 - 0.006, ztop], [b["min"][0] + (k + 1) * w, y1, zmax],
                      mat(texture="subway_tiles", rough=0.2))
    # east wall: pegboard with tools above the workbench
    for b in sc["boxes"]:
        if b["name"] == "workbench" and b["max"][0] >= x1 - 0.01:
            ya, yb = b["min"][1] + 0.1, b["max"][1] - 0.1
            v.box([x1 - 0.015, ya, 1.0], [x1, yb, 1.75], mat((0.62, 0.52, 0.38), rough=0.8))
            for (yy, zz, hh) in [(ya + 0.2, 1.25, 0.30), (ya + 0.45, 1.30, 0.25), (ya + 0.7, 1.2, 0.35)]:
                v.box([x1 - 0.03, yy - 0.015, zz], [x1 - 0.015, yy + 0.015, zz + hh], DARK_STEEL)
                v.box([x1 - 0.035, yy - 0.04, zz + hh - 0.05], [x1 - 0.015, yy + 0.04, zz + hh], mat((0.15, 0.35, 0.65)))


def floor(v, sc):
    """Vinyl tiles inside the room, in 2 m patches (the texture holds 4 x 4 tiles of 0.5 m)."""
    (x0, y0), (x1, y1) = sc["bounds_min"], sc["bounds_max"]
    tile = mat(texture="floor_tiles", rough=0.7)
    x = x0
    while x < x1 - 1e-6:
        y = y0
        while y < y1 - 1e-6:
            v.box([x, y, 0.0005], [min(x + 2.0, x1), min(y + 2.0, y1), 0.002], tile)
            y += 2.0
        x += 2.0


def scene_links(sc):
    """One static link per scenario box: the box as collision, the dressing as visuals."""
    room_lo, room_hi = sc["bounds_min"], sc["bounds_max"]
    out = []
    for i, b in enumerate(sc["boxes"]):
        lo, hi, name = b["min"], b["max"], b["name"]
        c = [(a + bb) / 2 for a, bb in zip(lo, hi)]
        s = [bb - a for a, bb in zip(lo, hi)]
        v = Visuals(name)
        if name.startswith("wall"):
            wall(v, b, room_lo, room_hi)
        elif name.startswith("counter"):
            counter(v, b, sc["edge"]["normal"])
        elif name == "workbench":
            pl = sc.get("place")
            workbench(v, b, pl["edge"]["normal"] if pl else (-1, 0), pl)
        elif name.startswith("overhead"):
            shelf(v, b)
        elif name.startswith("clutter"):
            v.box(lo, hi, mat(texture="crate" if i % 2 == 0 else "cardboard", rough=0.85))
        else:
            v.box(lo, hi, mat())
        out.append(f"""
      <link name="{name}">
        <collision name="c"><pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 0 0</pose>
          <geometry><box><size>{s[0]:.4f} {s[1]:.4f} {s[2]:.4f}</size></box></geometry></collision>{''.join(v.xml)}
      </link>""")
    return "".join(out)


def decor_link(sc):
    v = Visuals("decor")
    floor(v, sc)
    wall_decor(v, sc)
    return f"""
      <link name="decor">{''.join(v.xml)}
      </link>"""


def lights(sc):
    """Four ceiling lights (no shadows: cheap in software rendering) plus a dim sun."""
    (x0, y0), (x1, y1) = sc["bounds_min"], sc["bounds_max"]
    out, k = [], 0
    for fx in (0.25, 0.75):
        for fy in (0.25, 0.75):
            k += 1
            x, y = x0 + fx * (x1 - x0), y0 + fy * (y1 - y0)
            out.append(f"""
    <light type="point" name="ceiling_{k}">
      <pose>{x:.2f} {y:.2f} 2.4 0 0 0</pose>
      <diffuse>0.40 0.40 0.40 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>12</range><constant>0.5</constant><linear>0.04</linear><quadratic>0.01</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>""")
    return "".join(out)
