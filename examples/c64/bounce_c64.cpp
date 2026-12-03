// hop's bounce demo on a Commodore 64: hop::lite physics in fixed12, drawn as a
// wireframe into two hi-res bitmaps in turn (see render.h, and c64.ld for the memory
// map). Built by `./build.sh c64` into bounce.prg: LOAD and RUN it.
//
// The raster interrupt (c64_start.s) shows each finished buffer in the bottom border,
// so the program never waits for the beam: it builds the next frame's lines while
// the last one waits to be shown, and only then waits, if at all, for the buffer it
// will draw in to leave the screen.
//
// Every moving body is drawn with sprites (render.h); only the springs and ropes are
// lines. The VIC reads a sprite's pixels from the bank it shows, so each buffer has its
// own eight: three in the room left after its bitmap ($BF40, $DF40), five more
// elsewhere in its bank. A sprite's pixels are copied into the hidden buffer's only
// when its shape changes, and the interrupt moves and colours the sprites as it
// switches buffers: yellow while their body touches the trigger pad.
#include <string.h>

#include "render.h"
#include "scene_image_load.h"

extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
extern "C" void draw_lines_init();
extern "C" void c64_take_over(); // c64_start.s
extern "C" volatile uint8_t c64_flip, c64_flip_bank, c64_flip_d018, c64_flip_sprites[sizeof(c64r::sprite_regs)];


namespace {

volatile uint8_t & reg(uint16_t address) { return *reinterpret_cast<volatile uint8_t *>(address); }

// Bitmap A at $C000 with its colours at $E000 (VIC bank 3), bitmap B at $A000 with
// its colours at $8000 (bank 2).
constexpr uint8_t bitmap_page[2] = { 0xC0, 0xA0 };
constexpr uint16_t screen[2] = { 0xE000, 0x8000 };
constexpr uint8_t vic_bank[2] = { 0, 1 };        // $DD00's low bits, inverted: bank 3, bank 2
constexpr uint8_t vic_memory[2] = { 0x80, 0x08 }; // $D018: screen at bank+$2000 / bitmap at +0; screen at +0 / bitmap at +$2000
constexpr uint16_t vic_base[2] = { 0xC000, 0x8000 };

// The I/O registers are mapped in only to touch them: bitmap A lies under them.
void io_in() { reg(0x01) = 0x35; }
void io_out() { reg(0x01) = 0x34; }
// The character ROM in at $D000 (and only it), to read the C64's font. The raster
// interrupt maps the I/O registers in for itself and back, so it can come meanwhile.
void chargen_in() { reg(0x01) = 0x31; }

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

using scene_t = bounce::scene<bounce::demo_scalar>;
alignas(scene_t) uint8_t scene_storage[sizeof(scene_t)]; // in bss: not part of the .prg
c64r::line_list lists[3];

// Each buffer's sprites: three just past its bitmap, five more in its bank, 64-byte
// aligned (the VIC points at sprites by 64-byte block): bank 3's in bss (under the
// KERNAL), bank 2's at the start of the program's second part ($8400, c64.ld).
alignas(64) uint8_t sprites_a[c64r::n_sprites - 3][64];
alignas(64) __attribute__((section(".sprites_b"))) uint8_t sprites_b[c64r::n_sprites - 3][64];
uint8_t * sprite_at[2][c64r::n_sprites];  // where each buffer's sprite i is
uint8_t sprite_shape[2][c64r::n_sprites]; // what each has drawn in it
// The circles, in the RAM below the program that the KERNAL no longer needs.
__attribute__((section(".noinit.sprite_circles"))) c64r::sprite_circles circles;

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
		for (uint8_t i = 0; i < c64r::n_sprites; ++i) {
			uint8_t * at = i < 3 ? reinterpret_cast<uint8_t *>(uint16_t(bitmap_page[b]) * 256 + 0x1F40 + 64 * i)
			                     : (b ? sprites_b : sprites_a)[i - 3];
			memset(at, 0, 64);
			sprite_at[b][i] = at;
			reg(screen[b] + 0x3F8 + i) = uint8_t((reinterpret_cast<uint16_t>(at) - vic_base[b]) >> 6);
			sprite_shape[b][i] = 0xFF; // none drawn yet
		}
	}
	io_in();
	reg(0xD01C) = 0;                                                   // hi-res, not multicolour
	reg(0xD01B) = 0;                                                   // in front of the bitmap
	reg(0xD015) = (1 << c64r::n_sprites) - 1;                          // on (off-screen until placed)
	io_out();
	draw_lines_init();
	c64r::make_sprite_circles(circles);
	for (uint8_t b = 0; b < 2; ++b) draw_lines(c64r::static_lines, c64r::n_static_lines, bitmap_page[b]);
	chargen_in(); // the label, from the ROM's lower-case set ($D800)
	for (uint8_t b = 0; b < 2; ++b)
		c64r::draw_label(reinterpret_cast<uint8_t *>(uint16_t(bitmap_page[b]) << 8),
		                 [](uint8_t code) { return reinterpret_cast<const uint8_t *>(0xD800 + 8 * code); });
	io_out();

	scene_t & s = load_scene_image(scene_storage); // built already: see gen_scene_image.cpp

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
		s.world.update(bounce::demo_scalar::from_milli(c64r::tick_milli));
		const c64r::scene_view now = c64r::project_scene(s);
		c64r::between frames(before, now);
		for (uint8_t k = 1; k <= c64r::frames_per_tick; ++k) {
			const c64r::scene_view v = frames.next();
			c64r::build_lines(*next, v);
			c64r::sprite_view sv[c64r::n_sprites];
			c64r::place_sprites(v, sv);
			wait_shown(); // the last frame: then this buffer is off the screen
			c64r::line_list * const old = shown[back];
			draw_lines(old->v, old->n, bitmap_page[back]); // erase what this buffer showed last
			draw_lines(next->v, next->n, bitmap_page[back]);
			shown[back] = next;
			next = old;
			for (uint8_t i = 0; i < c64r::n_sprites; ++i)
				if (sprite_shape[back][i] != sv[i].shape) {
					memcpy(sprite_at[back][i], c64r::sprite_pixels(i, sv[i].shape, circles), c64r::sprite_bytes);
					sprite_shape[back][i] = sv[i].shape;
				}
			show(back, c64r::sprite_registers(sv, v.on_pad));
			back ^= 1;
		}
		before = now;
	}
}
