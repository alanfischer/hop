// hop's bounce demo on a Commodore 64: hop::lite physics in fixed12, drawn as a
// wireframe into two hi-res bitmaps in turn (see render.h, and c64.ld for the memory
// map). Built by `./build.sh c64` into bounce.prg: LOAD and RUN it.
//
// The raster interrupt (c64_start.s) shows each finished buffer in the bottom border,
// so the program never waits for the beam: it builds the next frame's lines while
// the last one waits to be shown, and only then waits, if at all, for the buffer it
// will draw in to leave the screen.
#include <new>
#include <string.h>

#include "render.h"

extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
extern "C" void draw_lines_init();
extern "C" void c64_take_over(); // c64_start.s
extern "C" volatile uint8_t c64_flip, c64_flip_bank, c64_flip_d018;

#ifndef FRAMES_PER_TICK
#define FRAMES_PER_TICK 2 // 1, or 2 with a frame halfway between ticks
#endif

namespace {

volatile uint8_t & reg(uint16_t address) { return *reinterpret_cast<volatile uint8_t *>(address); }

// Bitmap A at $C000 with its colours at $E000 (VIC bank 3), bitmap B at $A000 with
// its colours at $8000 (bank 2).
constexpr uint8_t bitmap_page[2] = { 0xC0, 0xA0 };
constexpr uint16_t screen[2] = { 0xE000, 0x8000 };
constexpr uint8_t vic_bank[2] = { 0, 1 };        // $DD00's low bits, inverted: bank 3, bank 2
constexpr uint8_t vic_memory[2] = { 0x80, 0x08 }; // $D018: screen at bank+$2000 / bitmap at +0; screen at +0 / bitmap at +$2000

// The I/O registers are mapped in only to touch them: bitmap A lies under them.
void io_in() { reg(0x01) = 0x35; }
void io_out() { reg(0x01) = 0x34; }

// Asks the raster interrupt to show a buffer from the next frame on.
void show(uint8_t b) {
	c64_flip_bank = vic_bank[b];
	c64_flip_d018 = vic_memory[b];
	c64_flip = 1;
}

// Waits until the buffer last asked for is shown, and so the other one isn't.
void wait_shown() {
	while (c64_flip) {}
}

using scene_t = bounce::scene<hop::fixed12>;
alignas(scene_t) uint8_t scene_storage[sizeof(scene_t)]; // in bss: not part of the .prg
c64r::line_list lists[3];

} // namespace

int main() {
	c64_take_over();
	io_in();
	reg(0xD011) = 0x2B; // screen off while setting up (bitmap mode, 25 rows)
	reg(0xD016) = 0x08; // hi-res, 40 columns
	reg(0xD020) = 14;   // light blue border
	io_out();

	for (uint8_t b = 0; b < 2; ++b) {
		memset(reinterpret_cast<void *>(uint16_t(bitmap_page[b]) << 8), 0, c64r::bitmap_bytes);
		memset(reinterpret_cast<void *>(screen[b]), 0xE6, 1000); // light blue on blue: the 64's own colours
	}
	draw_lines_init();
	for (uint8_t b = 0; b < 2; ++b) draw_lines(c64r::static_lines, c64r::n_static_lines, bitmap_page[b]);

	scene_t & s = *new (scene_storage) scene_t;
	bounce::build(s);

	show(0);
	wait_shown();
	io_in();
	reg(0xD011) = 0x3B; // screen on
	io_out();

	// What each buffer shows, and the next frame's lines.
	c64r::line_list * shown[2] = { &lists[0], &lists[1] }, * next = &lists[2];
	c64r::scene_view before = c64r::project_scene(s);
	uint8_t back = 1;
	for (;;) {
		s.world.update(hop::fixed12::from_milli(200));
		const c64r::scene_view now = c64r::project_scene(s);
		for (uint8_t k = FRAMES_PER_TICK; k-- > 0;) {
			c64r::build_lines(*next, k ? c64r::midway(before, now) : now);
			wait_shown(); // the last frame: then this buffer is off the screen
			c64r::line_list * const old = shown[back];
			draw_lines(old->v, old->n, bitmap_page[back]); // erase what this buffer showed last
			draw_lines(next->v, next->n, bitmap_page[back]);
			shown[back] = next;
			next = old;
			show(back);
			back ^= 1;
		}
		before = now;
	}
}
