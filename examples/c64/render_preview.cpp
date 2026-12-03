// Runs the C64 program's frame loop on the host, with the reference line drawer, and
// writes each frame shown: its 8000-byte C64 bitmap, then its sprites (the 8 register
// bytes of c64r::sprite_regs, then each sprite's 63 bytes). preview.py turns them into
// a GIF. Also checks that erasing a frame (drawing its lines again) leaves exactly the
// room behind.
//
//   c++ -std=c++17 -O2 -I../../include render_preview.cpp -o render_preview
//   ./render_preview frames.bin [ticks] && python3 preview.py frames.bin preview.gif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "render.h"

#ifndef FRAMES_PER_TICK
#define FRAMES_PER_TICK 2 // 1, or 2 with a frame halfway between ticks
#endif

int main(int argc, char ** argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: %s frames.bin [ticks]\n", argv[0]);
		return 2;
	}
	const int ticks = argc > 2 ? atoi(argv[2]) : 150;
	FILE * f = fopen(argv[1], "wb");
	if (!f) return 1;

	static bounce::scene<hop::fixed12> s;
	bounce::build(s);

	static uint8_t room[c64r::bitmap_bytes], buf[2][c64r::bitmap_bytes];
	c64r::draw_lines_ref(room, c64r::static_lines, c64r::n_static_lines);
	memcpy(buf[0], room, sizeof room);
	memcpy(buf[1], room, sizeof room);
	static c64r::line_list shown[2];

	c64r::scene_view before = c64r::project_scene(s);
	uint8_t back = 0;
	long max_lines = 0;
	for (int t = 0; t < ticks; ++t) {
		s.world.update(hop::fixed12::from_milli(200));
		const c64r::scene_view now = c64r::project_scene(s);
		for (int k = FRAMES_PER_TICK - 1; k >= 0; --k) {
			const c64r::scene_view v = k ? c64r::midway(before, now) : now;
			c64r::line_list & l = shown[back];
			c64r::draw_lines_ref(buf[back], l.v, l.n); // erase what this buffer showed
			if (memcmp(buf[back], room, sizeof room)) {
				fprintf(stderr, "tick %d: erasing left pixels behind\n", t);
				return 1;
			}
			c64r::build_lines(l, v);
			if (l.n > max_lines) max_lines = l.n;
			c64r::draw_lines_ref(buf[back], l.v, l.n);
			fwrite(buf[back], 1, sizeof buf[back], f);
			c64r::sprite_view sv[c64r::n_sprites];
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				sv[i] = c64r::place_sprite(v.body[c64r::sprite_body[i]], c64r::sprite_radius_hp[i]);
			const c64r::sprite_regs regs = c64r::sprite_registers(sv);
			fwrite(&regs, 1, sizeof regs, f);
			for (uint8_t i = 0; i < c64r::n_sprites; ++i) {
				uint8_t data[c64r::sprite_bytes];
				c64r::draw_sprite_circle(data, sv[i].shape);
				fwrite(data, 1, sizeof data, f);
			}
			back ^= 1;
		}
		before = now;
	}
	fclose(f);
	printf("%d ticks, %d frames, at most %ld lines a frame\n", ticks, ticks * FRAMES_PER_TICK, max_lines);
	return 0;
}
