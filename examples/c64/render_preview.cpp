// Runs the C64 program's frame loop on the host, with the reference line drawer, and
// writes each frame shown: its 8000-byte C64 bitmap, then its sprites (the 26 register
// bytes of c64r::sprite_regs, then each sprite's 63 bytes). preview.py turns them into
// a GIF. Also checks that erasing a frame (drawing its lines again) leaves exactly the
// room behind, and that the renderer's trigger pad test agrees with world::overlaps.
//
//   c++ -std=c++17 -O2 -I../../include render_preview.cpp -o render_preview
//   ./render_preview frames.bin [ticks] && python3 preview.py frames.bin preview.gif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "render.h"


int main(int argc, char ** argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: %s frames.bin [ticks]\n", argv[0]);
		return 2;
	}
	const int ticks = argc > 2 ? atoi(argv[2]) : 150;
	FILE * f = fopen(argv[1], "wb");
	if (!f) return 1;

	static bounce::scene<bounce::demo_scalar> s;
	bounce::build(s);

	static uint8_t room[c64r::bitmap_bytes], buf[2][c64r::bitmap_bytes];
	c64r::draw_lines_ref(room, c64r::static_lines, c64r::n_static_lines);
	memcpy(buf[0], room, sizeof room);
	memcpy(buf[1], room, sizeof room);
	static c64r::line_list shown[2];

	static c64r::sprite_circles circles;
	c64r::make_sprite_circles(circles);
	c64r::scene_view before = c64r::project_scene(s);
	uint8_t back = 0;
	long max_lines = 0, pad_frames = 0;
	int first_pad_tick = -1;
	for (int t = 0; t < ticks; ++t) {
		s.world.update(bounce::demo_scalar::from_milli(c64r::tick_milli));
		const c64r::scene_view now = c64r::project_scene(s);
		const uint8_t index[c64r::n_bodies] = { s.box, s.pendulum, s.leash, s.octa, s.partner, s.bola_a, s.bola_b };
		for (uint8_t i = c64r::box + 1; i < c64r::n_bodies; ++i)
			if (bool(now.on_pad & (1 << i)) != s.world.overlaps(s.pad, index[i])) {
				fprintf(stderr, "tick %d: body %d's pad test disagrees with world::overlaps\n", t, i);
				return 1;
			}
		if (now.on_pad && first_pad_tick < 0) first_pad_tick = t;
		c64r::between frames(before, now);
		for (uint8_t k = 1; k <= c64r::frames_per_tick; ++k) {
			const c64r::scene_view v = frames.next();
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
			c64r::place_sprites(v, sv);
			const c64r::sprite_regs regs = c64r::sprite_registers(sv, v.on_pad);
			pad_frames += v.on_pad != 0;
			fwrite(&regs, 1, sizeof regs, f);
			for (uint8_t i = 0; i < c64r::n_sprites; ++i) fwrite(c64r::sprite_pixels(i, sv[i].shape, circles), 1, c64r::sprite_bytes, f);
			back ^= 1;
		}
		before = now;
	}
	fclose(f);
	printf("%d ticks of %d ms, %d frames, at most %ld lines a frame, %ld with a sprite on the pad (from tick %d)\n", ticks,
	       c64r::tick_milli, ticks * c64r::frames_per_tick, max_lines, pad_frames, first_pad_tick);
	return 0;
}
