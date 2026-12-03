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

#include <type_traits>

#include "bounce_scene.h"
#include "render_tables.h"

namespace c64r {

using hop::fixed12;

struct view { uint8_t x, y, s; }; // screen position, and outline scale out of 256

constexpr uint8_t width = 255, height = 199; // largest coordinates

inline uint8_t clamp_to(int16_t v, uint8_t hi) { return v < 0 ? 0 : v > hi ? hi : uint8_t(v); }
inline uint8_t clamp_to(int32_t v, uint8_t hi) { return v < 0 ? 0 : v > hi ? hi : uint8_t(v); }

inline view project(const hop::vec3<fixed12> & p);
// A fixed8 position as fixed12, exactly: 4 more fraction bits.
inline view project(const hop::vec3<hop::fixed8> & p) {
	auto widen = [](hop::fixed8 v) { return fixed12::from_raw(int32_t(uint32_t(int32_t(v.raw)) << 4)); };
	return project(hop::vec3<fixed12>(widen(p.x), widen(p.y), widen(p.z)));
}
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
	static constexpr uint8_t capacity = 32; // a frame's lines, and an outline's for the checks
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

// Whether a moving body touches the trigger pad: world::overlaps's test (does the
// body's rounded box reach the pad's?), with the same result, on the raw numbers and
// against each body's reach worked out at compile time. Each axis's gap first, which
// rules out a body away from the pad with no multiply, then the sum of the gaps'
// squares, each rounded as T's multiply rounds it, against the radii's. On the 6502,
// overlaps itself in fixed8 is 1 KB of code (every add saturates) and calling it more,
// past the room the C64 program has left; this is ~400 bytes.
template <typename T> struct pad_reach {
	using raw = decltype(T {}.raw);
	// The squares, of gaps no bigger than far below: in fixed8, 16 bits hold them
	// (squares_fit), and a 16-bit multiply is far less code on the 6502 than a 32-bit one.
	using square = std::conditional_t<sizeof(raw) == 2, uint16_t, uint32_t>;
	static constexpr square one = square(hop::scalar_traits<T>::one().raw);
	static constexpr square squared(square v) { return square((v * v + one / 2) / one); } // T's multiply: to nearest, ties up

	raw at[3];                // the pad's center
	raw reach[n_bodies][3];   // the pad's and each body's half extents, added
	square r2[n_bodies];      // the pad's and each body's radii, added, squared
	raw far[n_bodies];        // the largest gap whose square isn't past r2: farther is apart
	static constexpr raw mm(int v) { return hop::scalar_traits<T>::from_milli(v).raw; }
	constexpr pad_reach() : at { mm(bounce::pad_x), mm(bounce::pad_y), mm(bounce::pad_z) }, reach {}, r2 {}, far {} {
		using bounce::size_mm;
		const size_mm size[n_bodies] = { bounce::box_size, bounce::pendulum_size, bounce::leash_size, bounce::octa_size,
			bounce::partner_size, bounce::bola_size, bounce::bola_size };
		const size_mm & pad = bounce::pad_size;
		for (uint8_t i = 0; i < n_bodies; ++i) { // added as lite adds them: in T
			reach[i][0] = raw(mm(pad.hx) + mm(size[i].hx));
			reach[i][1] = raw(mm(pad.hy) + mm(size[i].hy));
			reach[i][2] = raw(mm(pad.hz) + mm(size[i].hz));
			const raw r = raw(mm(pad.r) + mm(size[i].r));
			r2[i] = squared(square(r));
			// Rounding lets a gap a little past r square to no more than r does (with r 0,
			// up to 11 raw in fixed8).
			far[i] = r;
			while (squared(square(far[i] + 1)) <= r2[i]) ++far[i];
		}
	}
	// Squaring a gap up to far, plus a half for rounding, fits a square: 255 raw at most
	// in 16 bits.
	constexpr bool squares_fit() const {
		for (uint8_t i = 0; i < n_bodies; ++i)
			if (far[i] > (sizeof(raw) == 2 ? 255 : 46340)) return false;
		return true;
	}
};
template <typename T> inline constexpr pad_reach<T> pad_reach_of {};

template <typename T> bool touches_pad(const hop::vec3<T> & p, uint8_t body) {
	using reach_t = pad_reach<T>;
	static_assert(pad_reach_of<T>.squares_fit(), "the squared gaps fit their type");
	using raw = typename reach_t::raw;
	using square = typename reach_t::square;
	const reach_t & c = pad_reach_of<T>;
	square gaps = 0;
#ifdef __clang__
#pragma clang loop unroll(disable)
#endif
	for (uint8_t k = 0; k < 3; ++k) {
		raw d = raw(p[k].raw - c.at[k]);
		if (d < 0) d = raw(-d);
		const raw gap = raw(d - c.reach[body][k]);
		if (gap > c.far[body]) return false; // too far on this axis alone
		if (gap > 0) gaps = square(gaps + reach_t::squared(square(gap)));
	}
	return gaps <= c.r2[body];
}

// Where each moving body is on screen, worked out once a physics tick, and which touch
// the trigger pad, a bit per body (on_pad), as the full demo asks each tick: their
// sprites turn yellow, as the full demo tints its bodies.
struct scene_view {
	view body[n_bodies];
	uint8_t on_pad;
};

template <typename Scene> scene_view project_scene(const Scene & s) {
	const uint8_t index[n_bodies] = { s.box, s.pendulum, s.leash, s.octa, s.partner, s.bola_a, s.bola_b };
	scene_view v;
	v.on_pad = 0;
	for (uint8_t i = 0; i < n_bodies; ++i) {
		const auto p = s.world.get_position(index[i]);
		v.body[i] = project(p);
		if (touches_pad(p, i)) v.on_pad |= uint8_t(1 << i);
	}
	return v;
}

// How the demo runs: a physics tick of tick_milli, shown as frames_per_tick frames,
// the last the tick itself and the others evenly between it and the one before.
#ifndef FRAMES_PER_TICK
#define FRAMES_PER_TICK 4
#endif
#ifndef TICK_MILLI
#define TICK_MILLI bounce::demo_tick_milli
#endif
constexpr uint8_t frames_per_tick = FRAMES_PER_TICK;
constexpr int tick_milli = TICK_MILLI;
static_assert(frames_per_tick >= 1 && frames_per_tick <= 16, "1 to 16 frames a tick");

// The frames between the last tick's views a and this one's b: each byte moved k/n of
// the way at frame k of n, in 8.8 fixed point, and on_pad the nearer tick's. The steps
// are worked out once a tick, a multiply by a constant each; a frame only adds them (a
// general multiply is a slow library call on the 6502). The last frame is b exactly.
class between {
public:
	between(const scene_view & a, const scene_view & b) : b_(b), on_pad_(a.on_pad) {
		const uint8_t * p = bytes(a), * q = bytes(b);
		for (uint8_t i = 0; i < n; ++i) {
			step_[i] = int16_t((q[i] - p[i]) * weight); // |255 * 128| at most: frames_per_tick >= 2 here
			at_[i] = uint16_t(p[i] * 256 + 128);       // the value in 8.8, plus a half for rounding
		}
	}
	// The next frame's views.
	scene_view next() {
		if (++k_ >= frames_per_tick) return b_;
		scene_view m;
		m.on_pad = 2 * k_ >= frames_per_tick ? b_.on_pad : on_pad_; // the nearer tick's
		uint8_t * r = reinterpret_cast<uint8_t *>(m.body);
		for (uint8_t i = 0; i < n; ++i) {
			at_[i] = uint16_t(at_[i] + step_[i]); // stays between the ends: no overflow
			r[i] = uint8_t(at_[i] >> 8);
		}
		return m;
	}

private:
	static constexpr uint8_t n = sizeof(scene_view::body);
	static_assert(sizeof(view) == 3, "views are interpolated byte by byte");
	static constexpr int16_t weight = int16_t((256 + frames_per_tick / 2) / frames_per_tick); // 1/n, out of 256
	static const uint8_t * bytes(const scene_view & v) { return reinterpret_cast<const uint8_t *>(v.body); }
	const scene_view & b_;
	int16_t step_[n];
	uint16_t at_[n];
	uint8_t on_pad_;
	uint8_t k_ = 0;
};

// A frame's lines: the springs and ropes. Every body is a sprite (below); add_outline
// would draw one as lines instead, as the box was drawn before it had a sprite.
inline void build_lines(line_list & out, const scene_view & v) {
	out.n = 0;
	const view * b = v.body;
	out.add(pendulum_anchor_x, pendulum_anchor_y, b[pendulum].x, b[pendulum].y); // spring
	out.add(leash_anchor_x, leash_anchor_y, b[leash].x, b[leash].y);             // rope
	out.add(b[octa].x, b[octa].y, b[partner].x, b[partner].y);                   // spring
	out.add(b[bola_a].x, b[bola_a].y, b[bola_b].x, b[bola_b].y);                 // rope
}

// The lines build_lines makes: the four springs and ropes (a zero-length one is skipped
// only when drawn).
constexpr uint8_t frame_lines = 4;
static_assert(frame_lines <= line_list::capacity, "a frame's lines fit a line_list");

// Every moving body is drawn with the VIC's sprites, all eight of them: they cost
// nothing a frame, and a sprite's pixels change only when its body's size does. The
// lines to them (springs, ropes) are still lines.
//
// The spheres (sprites 0-2) are circles. A sprite is 24×21 pixels, so a circle of
// radius up to 10 is drawn at full resolution; a nearer one is drawn at half its
// radius in a sprite doubled both ways. The octahedron (3), the pendulum (4-5, too
// tall for one sprite), the leash (6) and the box (7) are their outlines, drawn by
// gen_render_tables.py into doubled sprites at 8 sizes, a size bucket per 16 steps of
// the outline scale. (The picture is drawn at 90% of the viewport so that the leash
// and the box fit one sprite each.)
constexpr uint8_t n_sprites = 8, sprite_bytes = 63;
constexpr uint8_t sprite_doubled = 0x80;
struct sprite_def {
	uint8_t body;
	uint8_t radius_hp; // a circle's radius (half pixels at scale 256), or 0: a drawn shape
	uint8_t shape;     // a drawn shape's row of sprite_shapes, and of sprite_shape_offset
};
inline constexpr sprite_def sprite_defs[n_sprites] = {
	{ partner, partner_radius_hp, 0 }, { bola_a, bola_radius_hp, 0 }, { bola_b, bola_radius_hp, 0 },
	{ octa, 0, 0 },                    { pendulum, 0, 1 },              { pendulum, 0, 2 },
	{ leash, 0, 3 },                   { box, 0, 4 },
};

// Where a sprite is, in the VIC's coordinates (the bitmap's top left is x 24, y 50;
// the viewport starts at its column 32), and what it holds: a circle's radius in
// sprite pixels, or a drawn shape's size bucket; bit 7 set when doubled.
struct sprite_view {
	uint16_t x;
	uint8_t y, shape;
};

inline sprite_view place_sprite(uint8_t i, view v) {
	const sprite_def & d = sprite_defs[i];
	int8_t ox, oy;
	uint8_t shape;
	if (d.radius_hp) { // a circle, centered on its sprite pixel (11, 10)
		const uint8_t r = uint8_t((d.radius_hp * v.s + 256) >> 9); // in screen pixels, rounded as the outlines are
		if (r <= 10)
			ox = -11, oy = -10, shape = r;
		else
			ox = -22, oy = -20, shape = uint8_t(sprite_doubled | ((r + 1) >> 1));
	} else {
		ox = sprite_shape_offset[d.shape][0], oy = sprite_shape_offset[d.shape][1];
		shape = uint8_t(sprite_doubled | ((v.s - 128) >> 4));
	}
	return { uint16_t(24 + 32 + v.x + ox), uint8_t(50 + v.y + oy), shape };
}

inline void place_sprites(const scene_view & v, sprite_view (&out)[n_sprites]) {
	for (uint8_t i = 0; i < n_sprites; ++i) out[i] = place_sprite(i, v.body[sprite_defs[i].body]);
}

// A circle's outline into a sprite's 63 bytes (3 a row, high bit leftmost): midpoint
// circle, centered on pixel (11, 10).
inline void draw_sprite_circle(uint8_t * d, uint8_t r) {
	for (uint8_t i = 0; i < sprite_bytes; ++i) d[i] = 0;
	auto plot = [d](int8_t x, int8_t y) {
		const uint8_t c = uint8_t(11 + x), row = uint8_t(10 + y);
		d[row * 3 + (c >> 3)] |= uint8_t(0x80 >> (c & 7));
	};
	int8_t x = int8_t(r), y = 0, err = int8_t(1 - r);
	while (x >= y) {
		plot(x, y), plot(-x, y), plot(x, -y), plot(-x, -y);
		plot(y, x), plot(-y, x), plot(y, -x), plot(-y, -x);
		++y;
		if (err < 0) {
			err = int8_t(err + 2 * y + 1);
		} else {
			--x;
			err = int8_t(err + 2 * (y - x) + 1);
		}
	}
}

// Every circle a sprite can hold, radius 0 to 10 (a doubled sprite's too: it only
// halves the radius), drawn once at startup.
constexpr uint8_t max_sprite_radius = 10;
using sprite_circles = uint8_t[max_sprite_radius + 1][sprite_bytes];
inline void make_sprite_circles(sprite_circles & circles) {
	for (uint8_t r = 0; r <= max_sprite_radius; ++r) draw_sprite_circle(circles[r], r);
}

// The 63 bytes sprite i shows for a shape.
inline const uint8_t * sprite_pixels(uint8_t i, uint8_t shape, const sprite_circles & circles) {
	const uint8_t s = uint8_t(shape & ~sprite_doubled);
	return sprite_defs[i].radius_hp ? circles[s] : sprite_shapes[sprite_defs[i].shape][s];
}

// A frame's sprites, as the VIC's registers take them: x low bytes and y at $D000-
// $D00F, x's ninth bits ($D010), the doubled ones ($D017 and $D01D alike), and their
// colours ($D027-$D02E).
struct sprite_regs {
	uint8_t xy[2 * n_sprites], x_high, doubled, colour[n_sprites];
};
static_assert(sizeof(sprite_regs) == 26, "written to frame files as 26 bytes");

constexpr uint8_t sprite_colour = 14, sprite_colour_on_pad = 7; // light blue, yellow

// The registers for a frame's sprites; on_pad: its scene_view's.
inline sprite_regs sprite_registers(const sprite_view (&s)[n_sprites], uint8_t on_pad) {
	sprite_regs r {};
	for (uint8_t i = 0; i < n_sprites; ++i) {
		r.xy[2 * i] = uint8_t(s[i].x);
		r.xy[2 * i + 1] = s[i].y;
		if (s[i].x & 0x100) r.x_high |= uint8_t(1 << i);
		if (s[i].shape & sprite_doubled) r.doubled |= uint8_t(1 << i);
		r.colour[i] = on_pad & (1 << sprite_defs[i].body) ? sprite_colour_on_pad : sprite_colour;
	}
	return r;
}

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
