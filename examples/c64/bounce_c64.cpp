// hop's bounce demo on a Commodore 64: hop::lite physics in fixed12, drawn as a
// wireframe into two hi-res bitmaps in turn (see render.h, and c64.ld for the memory
// map). Built by `./build.sh c64` into bounce.prg: LOAD and RUN it.
//
// The raster interrupt (c64_start.s) shows each finished buffer in the bottom border,
// so the program never waits for the beam: it builds the next frame's lines while
// the last one waits to be shown, and only then waits, if at all, for the buffer it
// will draw in to leave the screen.
//
// The three spheres are sprites. The VIC reads a sprite's pixels from the bank it
// shows, so each buffer has its own three, in the room left after its bitmap ($BF40,
// $DF40): a circle is drawn into the hidden buffer's sprite only when its size
// changes, and the interrupt moves the sprites as it switches buffers.
#include <string.h>

#include "render.h"
#include "scene_image.h" // written by gen_scene_image.cpp: the scene, already built

extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
extern "C" void draw_lines_init();
extern "C" void c64_take_over(); // c64_start.s
extern "C" volatile uint8_t c64_flip, c64_flip_bank, c64_flip_d018, c64_flip_sprites[8];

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
// Each buffer's sprites, just past its bitmap, and the VIC's pointers to them (in
// 64-byte blocks from the bank's start), the last bytes of the buffer's screen.
constexpr uint16_t sprite_data[2] = { 0xDF40, 0xBF40 };
constexpr uint8_t sprite_block[2] = { 0x7D, 0xFD };

// The I/O registers are mapped in only to touch them: bitmap A lies under them.
void io_in() { reg(0x01) = 0x35; }
void io_out() { reg(0x01) = 0x34; }

// Asks the raster interrupt to show a buffer from the next frame on, and its sprites.
void show(uint8_t b, const c64r::sprite_regs & sprites) {
	const uint8_t * r = reinterpret_cast<const uint8_t *>(&sprites);
	for (uint8_t i = 0; i < sizeof sprites; ++i) c64_flip_sprites[i] = r[i];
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
static_assert(scene_image_size == sizeof(scene_t), "scene_image.h is this build's scene");
c64r::line_list lists[3];
uint8_t sprite_shape[2][c64r::n_sprites]; // what each buffer's sprites have drawn in them
// The circles, in the RAM below the program that the KERNAL no longer needs.
__attribute__((section(".noinit.sprite_circles"))) uint8_t sprite_circles[c64r::max_sprite_radius + 1][c64r::sprite_bytes];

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
		memset(reinterpret_cast<void *>(sprite_data[b]), 0, c64r::n_sprites * 64);
		for (uint8_t i = 0; i < c64r::n_sprites; ++i) {
			reg(screen[b] + 0x3F8 + i) = uint8_t(sprite_block[b] + i);
			sprite_shape[b][i] = 0xFF; // none drawn yet
		}
	}
	io_in();
	for (uint8_t i = 0; i < c64r::n_sprites; ++i) reg(0xD027 + i) = 14; // light blue
	reg(0xD01C) = 0;                                                   // hi-res, not multicolour
	reg(0xD01B) = 0;                                                   // in front of the bitmap
	reg(0xD015) = (1 << c64r::n_sprites) - 1;                          // on (off-screen until placed)
	io_out();
	draw_lines_init();
	c64r::make_sprite_circles(sprite_circles);
	for (uint8_t b = 0; b < 2; ++b) draw_lines(c64r::static_lines, c64r::n_static_lines, bitmap_page[b]);

	// The scene, built: its non-zero runs copied over bss's zeros (see gen_scene_image.cpp).
	{
		const uint8_t * p = scene_image;
		uint8_t * d = scene_storage;
		while (p != scene_image + sizeof scene_image) {
			d += *p++;
			for (uint8_t n = *p++; n; --n) *d++ = *p++;
		}
	}
	scene_t & s = *reinterpret_cast<scene_t *>(scene_storage);

	show(0, c64r::sprite_regs {}); // the room alone, the sprites at 0, 0: under the border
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
			const c64r::scene_view v = k ? c64r::midway(before, now) : now;
			c64r::build_lines(*next, v);
			c64r::sprite_view sv[c64r::n_sprites];
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				sv[i] = c64r::place_sprite(v.body[c64r::sprite_body[i]], c64r::sprite_radius_hp[i]);
			wait_shown(); // the last frame: then this buffer is off the screen
			c64r::line_list * const old = shown[back];
			draw_lines(old->v, old->n, bitmap_page[back]); // erase what this buffer showed last
			draw_lines(next->v, next->n, bitmap_page[back]);
			shown[back] = next;
			next = old;
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				if (sprite_shape[back][i] != sv[i].shape) {
					memcpy(reinterpret_cast<void *>(sprite_data[back] + 64 * i), sprite_circles[sv[i].shape & ~c64r::sprite_doubled],
					       c64r::sprite_bytes);
					sprite_shape[back][i] = sv[i].shape;
				}
			show(back, c64r::sprite_registers(sv));
			back ^= 1;
		}
		before = now;
	}
}
