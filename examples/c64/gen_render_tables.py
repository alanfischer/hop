#!/usr/bin/env python3
"""Writes render_tables.h: the C64 renderer's camera and everything about the picture
that doesn't move, worked out here in floating point once.

The camera is fixed, so:
  - the room and the trigger pad are lines in screen coordinates, drawn once;
  - each body's outline is a constant 2D shape, since lite bodies don't rotate: only
    its size changes with depth. The outline is stored at a base size in half pixels
    and scaled per body by a byte, from a table indexed by the body's depth.
  - the runtime projects one point per body (camera constants below, in fixed12).

Shapes mirror bounce_scene.h; change both together.

    python3 gen_render_tables.py > render_tables.h
"""
import math
import itertools

# -- camera (hop's z is up) ----------------------------------------------------
TARGET = (0.0, 0.0, 2.9)
AZIMUTH = math.radians(-62)    # where the eye is, around +z from +x
ELEVATION = math.radians(24)
DISTANCE = 17.0
W, H = 256, 200                # viewport: bitmap columns 4..35, all 200 rows
MARGIN = 3                     # pixels kept clear around the room

def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a):
	l = math.sqrt(dot(a, a))
	return tuple(x / l for x in a)

ce = math.cos(ELEVATION)
EYE = (TARGET[0] + DISTANCE * ce * math.cos(AZIMUTH), TARGET[1] + DISTANCE * ce * math.sin(AZIMUTH),
	TARGET[2] + DISTANCE * math.sin(ELEVATION))
FWD = norm(sub(TARGET, EYE))
RIGHT = norm(cross(FWD, (0, 0, 1)))
UP = cross(RIGHT, FWD)

def cam(p):
	d = sub(p, EYE)
	return dot(d, RIGHT), dot(d, UP), dot(d, FWD)

ROOM = [(x, y, z) for x in (-3, 3) for y in (-3, 3) for z in (0, 6)]

# Scale and center so the room fills the viewport.
proj1 = [(c[0] / c[2], c[1] / c[2]) for c in map(cam, ROOM)]
x_lo, x_hi = min(p[0] for p in proj1), max(p[0] for p in proj1)
y_lo, y_hi = min(p[1] for p in proj1), max(p[1] for p in proj1)
F = min((W - 1 - 2 * MARGIN) / (x_hi - x_lo), (H - 1 - 2 * MARGIN) / (y_hi - y_lo))
CX = (W - 1) / 2 - F * (x_lo + x_hi) / 2
CY = (H - 1) / 2 + F * (y_lo + y_hi) / 2

def screen(p):
	x, y, z = cam(p)
	return CX + F * x / z, CY - F * y / z

# -- depth table -------------------------------------------------------------------
# A body's depth picks its scale: index (Z.raw - Z0) >> 8, 1/16 m a step.
depths = [cam(c)[2] for c in ROOM]
Z_LO = math.floor((min(depths) - 0.6) * 16) / 16
Z_HI = max(depths) + 0.6
NZ = int(math.ceil((Z_HI - Z_LO) * 16))
inv = [F / (Z_LO + (i + 0.5) / 16) for i in range(NZ)]
BASE = inv[0] * 256 / 255       # outlines are stored at this many pixels per metre
SCALE = [round(255 * v / inv[0]) for v in inv]

def raw(v): return int(round(v * 4096))

# -- shapes ------------------------------------------------------------------------
# Each: list of 2D vertices (camera right, camera up; metres) and edges (a, b). The
# line drawer leaves out each line's first pixel, so that XOR-drawn outlines don't
# cancel at shared corners: every vertex must end an odd number of edges.

def project_offset(o): return dot(o, RIGHT), dot(o, UP)

def orient(nverts, edges):
	"""Direct the edges so every vertex ends an odd number of them."""
	for flips in itertools.product((False, True), repeat=len(edges)):
		ends = [0] * nverts
		out = [(b, a) if f else (a, b) for (a, b), f in zip(edges, flips)]
		for a, b in out: ends[b] += 1
		if all(e % 2 for e in ends): return out
	raise SystemExit("no orientation")

def box_shape(hx, hy, hz):
	corners = [(sx * hx, sy * hy, sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
	edges = [(i, i ^ b) for i in range(8) for b in (1, 2, 4) if i < i ^ b]
	return [project_offset(c) for c in corners], orient(8, edges)

def turned(p, about_z, about_x):
	x, y, z = p
	cz, sz, cx, sx = math.cos(about_z), math.sin(about_z), math.cos(about_x), math.sin(about_x)
	x, y = x * cz - y * sz, x * sz + y * cz
	return x, y * cx - z * sx, y * sx + z * cx

def octa_shape(r):
	# It collides as a sphere, so any orientation is honest. Square-on, from this
	# camera, a corner sits on an edge and the XOR-drawn lines cancel; turned 70°
	# (searched for), every corner is 3 pixels from the edges it isn't on, pole up.
	v = [turned(p, math.radians(70), 0) for p in
		[(r, 0, 0), (-r, 0, 0), (0, r, 0), (0, -r, 0), (0, 0, r), (0, 0, -r)]]
	edges = [(a, b) for a in range(6) for b in range(a + 1, 6) if a // 2 != b // 2]
	return [project_offset(p) for p in v], orient(6, edges)

def polygon(points):
	return points, [(i, (i + 1) % len(points)) for i in range(len(points))]

def circle_shape(r, n=12):
	return polygon([(r * math.cos(2 * math.pi * (k + 0.5) / n), r * math.sin(2 * math.pi * (k + 0.5) / n)) for k in range(n)])

def capsule_shape(axis, half, r, n=6):
	"""Outline of a capsule seen from the camera: its spine's projection grown by r."""
	a = [0, 0, 0]
	a[axis] = half
	ax, ay = project_offset(a)
	t = math.atan2(ay, ax)
	pts = []
	for end, base in ((1, t - math.pi / 2), (-1, t + math.pi / 2)):
		for k in range(n + 1):
			ang = base + math.pi * k / n
			pts.append((end * ax + r * math.cos(ang), end * ay + r * math.sin(ang)))
	return polygon(pts)

SHAPES = [   # name, shape (mirrors bounce_scene.h)
	("box", box_shape(0.5, 0.5, 0.5)),
	("pendulum", capsule_shape(2, 0.75, 0.4)),
	("leash", capsule_shape(0, 0.9, 0.3)),
	("octa", octa_shape(0.5)),
	("partner", circle_shape(0.4)),
	("bola", circle_shape(0.35)),
]

# -- static lines --------------------------------------------------------------------

def box_lines(lo, hi):
	corners = [(hi[0] if i & 1 else lo[0], hi[1] if i & 2 else lo[1], hi[2] if i & 4 else lo[2]) for i in range(8)]
	edges = orient(8, [(i, i ^ b) for i in range(8) for b in (1, 2, 4) if i < i ^ b])
	pts = [tuple(int(round(v)) for v in screen(c)) for c in corners]
	return [pts[a] + pts[b] for a, b in edges]

STATIC = box_lines((-3, -3, 0), (3, 3, 6)) + box_lines((-2.8, -2.8, 0), (-0.6, -0.6, 0.2))
for x0, y0, x1, y1 in STATIC:
	assert 0 <= min(x0, x1) and max(x0, x1) < W and 0 <= min(y0, y1) and max(y0, y1) < H

ANCHORS = [("pendulum_anchor", (1.5, 0, 6)), ("leash_anchor", (-1.5, -1, 6))]

# -- output ---------------------------------------------------------------------------------
out = []
p = out.append
p("// Generated by gen_render_tables.py: edit that and rerun it.")
p("#pragma once")
p("#include <stdint.h>")
p("")
p("namespace c64r {")
p("")
p("// camera, fixed12 raw: what it looks at, from how far, and its right / up / forward")
p("// axes (right has no z). Measuring from the target keeps the multiplies small.")
p(f"constexpr int32_t target_x = {raw(TARGET[0])}, target_y = {raw(TARGET[1])}, target_z = {raw(TARGET[2])};")
p(f"constexpr int32_t distance = {raw(DISTANCE)};")
p(f"constexpr int32_t right_x = {raw(RIGHT[0])}, right_y = {raw(RIGHT[1])};")
p(f"constexpr int32_t up_x = {raw(UP[0])}, up_y = {raw(UP[1])}, up_z = {raw(UP[2])};")
p(f"constexpr int32_t fwd_x = {raw(FWD[0])}, fwd_y = {raw(FWD[1])}, fwd_z = {raw(FWD[2])};")
p(f"constexpr int32_t center_x = {raw(CX)}, center_y = {raw(CY)}; // screen position of the view axis")
p("")
p(f"// depth Z picks entry (Z.raw - depth_0) >> 8 of the tables below (1/16 m a step)")
p(f"constexpr int32_t depth_0 = {raw(Z_LO)};")
p(f"constexpr uint8_t depth_steps = {NZ};")
p("// pixels per metre at each depth / 16, fixed12 raw (under 16, for the multiply's fast path)")
p("constexpr uint16_t pixels_per_metre_16[depth_steps] = {")
for i in range(0, NZ, 8): p("\t" + " ".join(f"{raw(v / 16)}," for v in inv[i:i + 8]))
p("};")
p("// outline scale at each depth, out of 256")
p("constexpr uint8_t outline_scale[depth_steps] = {")
for i in range(0, NZ, 16): p("\t" + " ".join(f"{v}," for v in SCALE[i:i + 16]))
p("};")
p("")
p("// Outlines: vertices in half pixels at scale 256 (x right, y down), edges as index pairs.")
p("struct outline { const int8_t * xy; const uint8_t * edges; uint8_t n_verts, n_edges; };")
for name, (verts, edges) in SHAPES:
	hp = [(round(2 * BASE * x), round(-2 * BASE * y)) for x, y in verts]
	assert all(-128 <= c <= 127 for v in hp for c in v), name
	p(f"constexpr int8_t {name}_xy[] = {{ {' '.join(f'{x}, {y},' for x, y in hp)} }};")
	p(f"constexpr uint8_t {name}_edges[] = {{ {' '.join(f'{a}, {b},' for a, b in edges)} }};")
	p(f"constexpr outline {name}_outline = {{ {name}_xy, {name}_edges, {len(verts)}, {len(edges)} }};")
p("// The spheres drawn as sprites: their radii, in the same half pixels at scale 256")
for name, r in (("partner", 0.4), ("bola", 0.35)):
	p(f"constexpr uint8_t {name}_radius_hp = {round(2 * BASE * r)};")
p("")
p("// The room and the trigger pad, drawn once: x0, y0, x1, y1")
p(f"constexpr uint8_t n_static_lines = {len(STATIC)};")
p("constexpr uint8_t static_lines[] = {")
for l in STATIC: p("\t" + " ".join(f"{v}," for v in l))
p("};")
p("")
p("// Rope and spring anchors on the ceiling, on screen")
for name, a in ANCHORS:
	x, y = screen(a)
	p(f"constexpr uint8_t {name}_x = {int(round(x))}, {name}_y = {int(round(y))};")
p("")
p("} // namespace c64r")
print("\n".join(out))

import sys
print(f"F = {F:.1f} px at 1 m depth, depth {Z_LO:.2f}..{Z_HI:.2f} m ({NZ} steps), "
	f"{BASE:.1f} px/m at the nearest", file=sys.stderr)
