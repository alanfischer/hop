#pragma once

// The C64 renderer's portable half: turns the bounce scene into a list of lines on a
// 256×200 viewport of the C64's hi-res bitmap. Shared by the C64 program, its
// simulator test and a host preview, so all three draw the same pixels.
//
// The camera is fixed and lite bodies only translate, so each body's outline is a
// constant 2D shape that only changes size with depth (render_tables.h, written by
// gen_render_tables.py). Per body, one point is projected (a few fixed12 multiplies
// and a table lookup instead of a divide); per vertex, an 8×8-bit scale.
//
// Lines are XOR-drawn: drawing a frame's list a second time erases it and leaves the
// room underneath intact. Each line leaves out its first pixel, so outlines whose
// corners end an odd number of edges don't cancel themselves there.

#include "bounce_scene.h"
#include "render_tables.h"

namespace c64r {

using hop::fixed12;

struct view { uint8_t x, y, s; }; // screen position, and outline scale out of 256

constexpr uint8_t width = 255, height = 199; // largest coordinates

inline uint8_t clamp_to(int16_t v, uint8_t hi) { return v < 0 ? 0 : v > hi ? hi : uint8_t(v); }
inline uint8_t clamp_to(int32_t v, uint8_t hi) { return v < 0 ? 0 : v > hi ? hi : uint8_t(v); }

inline view project(const hop::vec3<fixed12> & p) {
	const fixed12 dx = fixed12::from_raw(p.x.raw - target_x), dy = fixed12::from_raw(p.y.raw - target_y), dz = fixed12::from_raw(p.z.raw - target_z);
	const fixed12 X = dx * fixed12::from_raw(right_x) + dy * fixed12::from_raw(right_y);
	const fixed12 Y = dx * fixed12::from_raw(up_x) + dy * fixed12::from_raw(up_y) + dz * fixed12::from_raw(up_z);
	const fixed12 Z = dx * fixed12::from_raw(fwd_x) + dy * fixed12::from_raw(fwd_y) + dz * fixed12::from_raw(fwd_z);
	const int32_t step = (Z.raw + distance - depth_0) >> 8;
	const uint8_t i = step < 0 ? 0 : step >= depth_steps ? depth_steps - 1 : uint8_t(step);
	const fixed12 ppm = fixed12::from_raw(int32_t(pixels_per_metre_16[i]));
	const int32_t sx = (center_x + (X * ppm).raw * 16 + 2048) >> 12, sy = (center_y - (Y * ppm).raw * 16 + 2048) >> 12;
	return { clamp_to(sx, width), clamp_to(sy, height), outline_scale[i] };
}

struct line_list {
	static constexpr uint8_t capacity = 96; // a frame's lines, and room for the checks' 64
	uint8_t n = 0;
	uint8_t v[4 * capacity];
	void add(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
		uint8_t * q = v + 4 * n++;
		q[0] = x0, q[1] = y0, q[2] = x1, q[3] = y1;
	}
};

inline void add_outline_c(line_list & out, const outline & o, view at) {
	uint8_t x[16], y[16];
	for (uint8_t i = 0; i < o.n_verts; ++i) {
		x[i] = clamp_to(int16_t(at.x + ((int16_t(o.xy[2 * i]) * at.s + 256) >> 9)), width);
		y[i] = clamp_to(int16_t(at.y + ((int16_t(o.xy[2 * i + 1]) * at.s + 256) >> 9)), height);
	}
	for (uint8_t e = 0; e < o.n_edges; ++e) {
		const uint8_t a = o.edges[2 * e], b = o.edges[2 * e + 1];
		out.add(x[a], y[a], x[b], y[b]);
	}
}

#ifdef C64R_ASM // the same in 6502 assembly, draw_6502.s
extern "C" uint8_t outline_lines(const outline * o, const view * at, uint8_t * out);
inline void add_outline(line_list & out, const outline & o, view at) { out.n += outline_lines(&o, &at, out.v + 4 * out.n); }
#else
inline void add_outline(line_list & out, const outline & o, view at) { add_outline_c(out, o, at); }
#endif

// The moving bodies, in the order the views below keep them, with their outlines.
enum : uint8_t { box, pendulum, leash, octa, partner, bola_a, bola_b, n_bodies };
inline const outline * const body_outline[n_bodies] = { &box_outline, &pendulum_outline, &leash_outline, &octa_outline,
	&partner_outline, &bola_outline, &bola_outline };

// Where each moving body is on screen, worked out once a physics tick.
struct scene_view {
	view body[n_bodies];
};

template <typename Scene> scene_view project_scene(const Scene & s) {
	const uint8_t index[n_bodies] = { s.box, s.pendulum, s.leash, s.octa, s.partner, s.bola_a, s.bola_b };
	scene_view v;
	for (uint8_t i = 0; i < n_bodies; ++i) v.body[i] = project(s.world.get_position(index[i]));
	return v;
}

// Halfway between two ticks' views, for a frame in between.
inline scene_view midway(const scene_view & a, const scene_view & b) {
	scene_view m;
	static_assert(sizeof(view) == 3, "views are averaged byte by byte");
	const uint8_t * p = reinterpret_cast<const uint8_t *>(a.body), * q = reinterpret_cast<const uint8_t *>(b.body);
	uint8_t * r = reinterpret_cast<uint8_t *>(m.body);
	for (uint8_t i = 0; i < sizeof m.body; ++i) r[i] = uint8_t((p[i] + q[i] + 1) >> 1);
	return m;
}

inline void build_lines(line_list & out, const scene_view & v) {
	out.n = 0;
	for (uint8_t i = 0; i < n_bodies; ++i) add_outline(out, *body_outline[i], v.body[i]);
	const view * b = v.body;
	out.add(pendulum_anchor_x, pendulum_anchor_y, b[pendulum].x, b[pendulum].y); // spring
	out.add(leash_anchor_x, leash_anchor_y, b[leash].x, b[leash].y);             // rope
	out.add(b[octa].x, b[octa].y, b[partner].x, b[partner].y);                   // spring
	out.add(b[bola_a].x, b[bola_a].y, b[bola_b].x, b[bola_b].y);                 // rope
}

// The lines build_lines makes: every outline's edges (a zero-length one is skipped
// only when drawn), and the four springs and ropes.
constexpr uint8_t frame_lines = box_outline.n_edges + pendulum_outline.n_edges + leash_outline.n_edges +
	octa_outline.n_edges + partner_outline.n_edges + 2 * bola_outline.n_edges + 4;
static_assert(frame_lines <= line_list::capacity, "a frame's lines fit a line_list");

// The C64 hi-res bitmap: 40×25 cells of 8 bytes, a byte 8 pixels across, high bit
// leftmost. The viewport starts at column 32.
constexpr uint16_t bitmap_bytes = 8000;
inline uint16_t pixel_byte(uint8_t x, uint8_t y) { return uint16_t((y >> 3) * 320 + (y & 7) + ((x >> 3) + 4) * 8); }

// The reference line drawer; the 6502 one must XOR exactly these pixels. Bresenham
// along the longer axis, stepping from the lower end (leftmost, or topmost for a
// steep line) with the error starting at half the long side; the line's first pixel
// as given, (x0, y0), is left out.
inline void draw_lines_ref(uint8_t * bitmap, const uint8_t * list, uint8_t count) {
	for (; count; --count, list += 4) {
		uint8_t x0 = list[0], y0 = list[1], x1 = list[2], y1 = list[3];
		const uint8_t dx = x1 > x0 ? x1 - x0 : x0 - x1, dy = y1 > y0 ? y1 - y0 : y0 - y1;
		const bool x_major = dx >= dy;
		const uint8_t n = x_major ? dx : dy, minor = x_major ? dy : dx;
		if (!n) continue;
		const bool swapped = x_major ? x1 < x0 : y1 < y0;
		if (swapped) {
			uint8_t t = x0; x0 = x1; x1 = t;
			t = y0; y0 = y1; y1 = t;
		}
		const int8_t minor_step = x_major ? (y1 < y0 ? -1 : 1) : (x1 < x0 ? -1 : 1);
		uint8_t x = x0, y = y0, err = n >> 1;
		for (uint16_t k = 0; k <= n; ++k) {
			if (swapped ? k < n : k > 0) bitmap[pixel_byte(x, y)] ^= uint8_t(0x80 >> (x & 7));
			if (x_major) ++x; else ++y;
			if (err < minor) {
				err = uint8_t(err - minor + n);
				if (x_major) y += minor_step; else x += minor_step;
			} else {
				err -= minor;
			}
		}
	}
}

} // namespace c64r
