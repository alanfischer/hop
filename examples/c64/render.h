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
// A fixed8 position as fixed12, exactly: 4 more fraction bits.
inline view project(const hop::vec3<hop::fixed8> & p) {
	auto widen = [](hop::fixed8 v) { return fixed12::from_raw(int32_t(uint32_t(int32_t(v.raw)) << 4)); };
	return project(hop::vec3<fixed12>(widen(p.x), widen(p.y), widen(p.z)));
}

// The lines build_lines makes: the four springs and ropes (a zero-length one is skipped
// only when drawn).
constexpr uint8_t frame_lines = 4;

// Up to Capacity lines, x0, y0, x1, y1 each: a frame's (line_list), or an outline's,
// for the checks (outline_list).
template <uint8_t Capacity> struct basic_line_list {
	static constexpr uint8_t capacity = Capacity;
	uint8_t n = 0;
	uint8_t v[4 * capacity];
	void add(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
		uint8_t * q = v + 4 * n++;
		q[0] = x0, q[1] = y0, q[2] = x1, q[3] = y1;
	}
};
using line_list = basic_line_list<frame_lines>;
using outline_list = basic_line_list<16>;
static_assert(box_outline.n_edges <= outline_list::capacity && pendulum_outline.n_edges <= outline_list::capacity &&
	              leash_outline.n_edges <= outline_list::capacity && octa_outline.n_edges <= outline_list::capacity &&
	              partner_outline.n_edges <= outline_list::capacity && bola_outline.n_edges <= outline_list::capacity,
              "an outline's lines fit an outline_list");

inline void add_outline_c(outline_list & out, const outline & o, view at) {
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
inline void add_outline(outline_list & out, const outline & o, view at) { out.n += outline_lines(&o, &at, out.v + 4 * out.n); }
#else
inline void add_outline(outline_list & out, const outline & o, view at) { add_outline_c(out, o, at); }
#endif

// The moving bodies, in the order the views below keep them.
enum : uint8_t { box, pendulum, leash, octa, partner, bola_a, bola_b, n_bodies };

// Where each moving body is on screen, worked out once a physics tick, and which touched
// the trigger pad during it, a bit per body (on_pad): lite's simulator::touched, which
// catches a body that bounces on the floor through the pad and is out of it again by
// the tick's end. Their sprites turn yellow, as the full demo tints its bodies.
struct scene_view {
	view body[n_bodies];
	uint8_t on_pad;
};

// The scene's simulator index of each moving body, in the order above.
struct body_indices {
	uint8_t of[n_bodies];
	template <typename Scene>
	explicit body_indices(const Scene & s) : of { s.box, s.pendulum, s.leash, s.octa, s.partner, s.bola_a, s.bola_b } {}
};

template <typename Scene> scene_view project_scene(const Scene & s) {
	const body_indices index(s);
	scene_view v;
	v.on_pad = 0;
	for (uint8_t i = 0; i < n_bodies; ++i) {
		v.body[i] = project(s.sim.get_position(index.of[i]));
		if (s.sim.touched(s.pad, index.of[i])) v.on_pad |= uint8_t(1 << i);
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
// plot stays a call: inlined at its eight sites (as llvm-mos v22.1.0 and later do), it
// costs 3 KB of code that runs once, and the C64's program no longer fits.
inline void draw_sprite_circle(uint8_t * d, uint8_t r) {
	for (uint8_t i = 0; i < sprite_bytes; ++i) d[i] = 0;
	auto plot = [d](int8_t x, int8_t y) __attribute__((noinline)) {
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

// The number type's name, top left, as the other demos show theirs: in the C64's own
// font (its character ROM's lower-case set), a cell each from cell (1, 1), written into
// a bitmap once, like the room. Lines are XOR-drawn, so one crossing it leaves it whole.
// glyph(code): the 8 bytes of a screen code in that set. The C64 program reads its
// ROM; the host preview and the simulator, which have none, read label_font, the same
// bytes for the characters a label uses (which emu6502.py also answers the C64 program
// with when it reads them from the ROM).
inline uint8_t screen_code(char c) { return c >= 'a' && c <= 'z' ? uint8_t(c - 'a' + 1) : uint8_t(c); }
// Kept a loop, out of line: unrolled for its known characters, it was 700 bytes.
template <typename Glyph> HOP_LITE_COLD void draw_label(uint8_t * bitmap, Glyph glyph) {
	uint8_t * cell = bitmap + 320 + 8; // row 1, column 1
#ifdef __clang__
#pragma clang loop unroll(disable)
#endif
	for (const char * s = bounce::demo_scalar_name; *s; ++s, cell += 8) {
		const uint8_t * g = glyph(screen_code(*s));
#ifdef __clang__
#pragma clang loop unroll(disable)
#endif
		for (uint8_t r = 0; r < 8; ++r) cell[r] = g[r];
	}
}
struct label_glyph {
	char c;
	uint8_t rows[8];
};
inline constexpr label_glyph label_font[] = {
	{ 'd', { 0x00, 0x06, 0x06, 0x3E, 0x66, 0x66, 0x3E, 0x00 } }, { 'e', { 0x00, 0x00, 0x3C, 0x66, 0x7E, 0x60, 0x3C, 0x00 } },
	{ 'f', { 0x00, 0x0E, 0x18, 0x3E, 0x18, 0x18, 0x18, 0x00 } }, { 'i', { 0x00, 0x18, 0x00, 0x38, 0x18, 0x18, 0x3C, 0x00 } },
	{ 'x', { 0x00, 0x00, 0x66, 0x3C, 0x18, 0x3C, 0x66, 0x00 } }, { '1', { 0x18, 0x18, 0x38, 0x18, 0x18, 0x18, 0x7E, 0x00 } },
	{ '2', { 0x3C, 0x66, 0x06, 0x0C, 0x30, 0x60, 0x7E, 0x00 } }, { '8', { 0x3C, 0x66, 0x66, 0x3C, 0x66, 0x66, 0x3C, 0x00 } },
};
inline const uint8_t * label_font_glyph(uint8_t code) {
	for (const label_glyph & g : label_font)
		if (screen_code(g.c) == code) return g.rows;
	return label_font[0].rows; // not reached: every label character is there
}
inline void draw_label(uint8_t * bitmap) {
	draw_label(bitmap, [](uint8_t code) { return label_font_glyph(code); });
}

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
