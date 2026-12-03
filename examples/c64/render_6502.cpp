// The C64 program's frame loop, without the C64: built for the 6502 simulator with the
// assembly line drawer, and for the host with the reference one (see build.sh). Each
// prints a hash of every frame shown, which must agree; the simulator also checks the
// assembly drawer against the reference on random lines first, and counts cycles.
// The simulator's 64 KB has room for one bitmap with this program, so frames are
// drawn over one another in it: erasing a frame, then drawing the next, as the C64
// does in each of its two buffers (render_preview checks that pair of buffers).
#include <stdio.h>
#include <string.h>

#include "render.h"
#ifdef __mos__
#include "scene_image_load.h" // the scene built already: ~6 KB less code (gen_scene_image.cpp)
#endif

#ifndef TICKS
#define TICKS 40
#endif

#ifdef __mos__
extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
extern "C" void draw_lines_init();
#include <stdlib.h> // the simulator's clock() counts cycles
#define CLOCK() clock()
#else
#define CLOCK() 0ul
#endif

alignas(256) static uint8_t buf[c64r::bitmap_bytes]; // starting on a page

static void draw(const uint8_t * list, uint8_t n) {
#ifdef __mos__
	draw_lines(list, n, uint8_t(reinterpret_cast<uintptr_t>(buf) >> 8));
#else
	c64r::draw_lines_ref(buf, list, n);
#endif
}

static uint32_t hash(const uint8_t * p) {
	uint32_t h = 2166136261u;
	for (uint16_t i = 0; i < c64r::bitmap_bytes; ++i) h = (h ^ p[i]) * 16777619u;
	return h;
}

#ifdef __mos__
static uint32_t drawn_hash(const uint8_t * list, uint8_t n, bool reference) {
	memset(buf, 0, sizeof buf);
	if (reference) c64r::draw_lines_ref(buf, list, n);
	else draw(list, n);
	return hash(buf);
}

static uint32_t rnd_state = 12345;
static uint8_t rnd(uint8_t hi) {
	rnd_state ^= rnd_state << 13;
	rnd_state ^= rnd_state >> 17;
	rnd_state ^= rnd_state << 5;
	return uint8_t((uint32_t(uint8_t(rnd_state >> 8)) * (hi + 1u)) >> 8);
}

// The assembly drawer against the reference: the same lines drawn by each from a
// clear bitmap, compared by hash: the edge cases, then 2560 random lines in batches
// (of 20, as few as the edge cases: the simulator's memory is full).
static long check_lines() {
	constexpr uint8_t batch = 20;
	static uint8_t list[4 * batch];
	long bad = 0;
	static const uint8_t edge[][4] = {
		{ 0, 0, 255, 199 }, { 255, 199, 0, 0 }, { 0, 199, 255, 0 }, { 255, 0, 0, 199 }, { 0, 0, 255, 0 },
		{ 255, 0, 0, 0 }, { 0, 0, 0, 199 }, { 0, 199, 0, 0 }, { 7, 7, 8, 8 }, { 8, 8, 7, 7 }, { 10, 10, 10, 10 },
		{ 3, 5, 200, 5 }, { 3, 5, 3, 150 }, { 100, 100, 150, 150 }, { 150, 100, 100, 150 }, { 255, 199, 254, 199 },
		{ 0, 100, 255, 101 }, { 100, 0, 101, 199 }, { 101, 199, 100, 0 }, { 255, 101, 0, 100 },
	};
	static_assert(sizeof edge / 4 <= batch, "the edge cases are one batch");
	for (uint8_t pass = 0; pass <= 2560 / batch; ++pass) {
		uint8_t n = 0;
		if (pass == 0)
			for (; n < sizeof edge / 4; ++n) memcpy(list + 4 * n, edge[n], 4);
		else
			for (; n < batch; ++n) {
				const bool small = n & 1; // short lines too, like the outlines'
				const uint8_t x = rnd(255), y = rnd(199);
				list[4 * n] = x, list[4 * n + 1] = y;
				list[4 * n + 2] = small ? uint8_t(x + rnd(24) - 12) : rnd(255);
				list[4 * n + 3] = small ? uint8_t(y + rnd(24) - 12) : rnd(199);
				if (list[4 * n + 3] > 199) list[4 * n + 3] = y;
			}
		if (drawn_hash(list, n, false) != drawn_hash(list, n, true)) {
			++bad;
			for (uint8_t i = 0; i < n; ++i)
				if (drawn_hash(list + 4 * i, 1, false) != drawn_hash(list + 4 * i, 1, true) && bad < 10)
					printf("MISMATCH line %u %u %u %u\n", list[4 * i], list[4 * i + 1], list[4 * i + 2], list[4 * i + 3]);
		}
	}
	return bad;
}

// The assembly outline_lines against add_outline_c, at random views.
static long check_outlines() {
	static const c64r::outline * const outlines[] = { &c64r::box_outline, &c64r::pendulum_outline, &c64r::leash_outline,
		&c64r::octa_outline, &c64r::partner_outline, &c64r::bola_outline };
	static c64r::outline_list a, b;
	long bad = 0;
	for (int i = 0; i < 3000; ++i) {
		const c64r::outline & o = *outlines[i % 6];
		const c64r::view v = { rnd(255), rnd(199), uint8_t(i < 6 ? 255 : rnd(255)) };
		a.n = b.n = 0;
		c64r::add_outline(a, o, v);
		c64r::add_outline_c(b, o, v);
		if (a.n != b.n || memcmp(a.v, b.v, 4 * a.n)) {
			if (bad++ < 10) printf("MISMATCH outline %d at %u %u scale %u\n", i % 6, v.x, v.y, v.s);
		}
	}
	return bad;
}
#endif

int main() {
#ifdef __mos__
	draw_lines_init();
	const long bad = check_lines();
	printf("line drawer: %ld mismatching batches\n", bad);
	const long bad_outlines = check_outlines();
	printf("outlines: %ld mismatches\n", bad_outlines);
	if (bad || bad_outlines) return 1;
#endif
#ifdef __mos__
	alignas(built_scene) static uint8_t storage[sizeof(built_scene)];
	auto & s = load_scene_image(storage);
#else
	static bounce::scene<bounce::demo_scalar> s;
	bounce::build(s);
#endif
	memset(buf, 0, sizeof buf);
	draw(c64r::static_lines, c64r::n_static_lines);
	// Not the label (c64r::draw_label): a copy made once, which ./build.sh c64 checks
	// against the host preview, and the simulator's 64 KB has no room left for it.
	static c64r::line_list shown;
	static uint8_t sprite_data[2][c64r::n_sprites][c64r::sprite_bytes]; // each buffer's, as on the C64
	static uint8_t sprite_shape[2][c64r::n_sprites];
	memset(sprite_shape, 0xFF, sizeof sprite_shape);
	static c64r::sprite_circles circles;
	c64r::make_sprite_circles(circles);
	uint8_t back = 0;
	constexpr uint8_t F = c64r::frames_per_tick;

	unsigned long c_physics = 0, c_project = 0, c_build = 0, c_erase = 0, c_draw = 0, c_sprites = 0, t;
	unsigned long pixels = 0;
	c64r::scene_view before = c64r::project_scene(s);
	for (int tick = 0; tick < TICKS; ++tick) {
		t = CLOCK();
		s.world.update(bounce::demo_scalar::from_milli(c64r::tick_milli));
		c_physics += CLOCK() - t;
		t = CLOCK();
		const c64r::scene_view now = c64r::project_scene(s);
		c64r::between frames(before, now); // the steps between ticks: counted with the projection
		c_project += CLOCK() - t;
		for (uint8_t k = 1; k <= F; ++k) {
			c64r::line_list & l = shown;
			t = CLOCK();
			draw(l.v, l.n);
			c_erase += CLOCK() - t;
			t = CLOCK();
			const c64r::scene_view v = frames.next();
			c64r::build_lines(l, v);
			c_build += CLOCK() - t;
			t = CLOCK();
			draw(l.v, l.n);
			c_draw += CLOCK() - t;
			// The sprites: placed, and their pixels copied where their shape has changed.
			t = CLOCK();
			c64r::sprite_view sv[c64r::n_sprites];
			c64r::place_sprites(v, sv);
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				if (sprite_shape[back][i] != sv[i].shape) {
					memcpy(sprite_data[back][i], c64r::sprite_pixels(i, sv[i].shape, circles), c64r::sprite_bytes);
					sprite_shape[back][i] = sv[i].shape;
				}
			const c64r::sprite_regs regs = c64r::sprite_registers(sv, v.on_pad);
			c_sprites += CLOCK() - t;
			uint32_t sh = 2166136261u;
			for (uint8_t i = 0; i < sizeof regs; ++i) sh = (sh ^ reinterpret_cast<const uint8_t *>(&regs)[i]) * 16777619u;
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				for (uint8_t b = 0; b < c64r::sprite_bytes; ++b) sh = (sh ^ sprite_data[back][i][b]) * 16777619u;
			back ^= 1;
			for (uint8_t i = 0; i < l.n; ++i) {
				const uint8_t * q = l.v + 4 * i;
				const uint8_t dx = q[2] > q[0] ? q[2] - q[0] : q[0] - q[2], dy = q[3] > q[1] ? q[3] - q[1] : q[1] - q[3];
				pixels += dx > dy ? dx : dy;
			}
			printf("frame %d %08lx %08lx\n", tick * F + k - 1, (unsigned long)hash(buf), (unsigned long)sh);
		}
		before = now;
	}
#ifdef __mos__
	const unsigned frames = TICKS * F;
	printf("per %d ms tick (%d frames a tick): physics %lu, projection %lu\n", c64r::tick_milli, F, c_physics / TICKS, c_project / TICKS);
	printf("per frame: line list %lu, erase %lu, draw %lu (%lu pixels, %lu cycles a pixel with setup), sprites %lu\n", c_build / frames,
		c_erase / frames, c_draw / frames, pixels / frames, pixels ? c_draw / pixels : 0, c_sprites / frames);
	const unsigned long per_tick = (c_physics + c_project + c_build + c_erase + c_draw + c_sprites) / TICKS;
	const unsigned long tenths = (985248ul * F * 10 + per_tick / 2) / per_tick; // frames a second, rounded
	printf("%lu cycles a tick: %lu%% of real time on a PAL C64, %lu.%lu frames a second\n", per_tick,
		(985248ul / 10 * c64r::tick_milli + per_tick / 2) / per_tick, tenths / 10, tenths % 10);
#endif
	return 0;
}
