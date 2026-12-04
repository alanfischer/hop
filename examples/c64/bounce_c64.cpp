// hop's bounce demo on a Commodore 64: hop::lite physics in fixed12, drawn as a
// wireframe into two hi-res bitmaps in turn (see render.h, and c64.ld for the memory
// map). Built by `./build.sh c64` into bounce.prg: LOAD and RUN it.
//
// The program runs the physics ahead and queues each frame; the raster interrupt
// (c64_irq, c64_start.s) shows one every C64_REFRESHES_PER_FRAME refreshes and draws
// the next into the buffer off the screen, so frames come at an even pace rather than
// a tick's four in a burst and then a long hold.
//
// Every moving body is drawn with sprites (render.h); only the springs and ropes are
// lines. The VIC reads a sprite's pixels from the bank it shows, so each buffer has its
// own eight: three in the room left after its bitmap ($BF40, $DF40), five more
// elsewhere in its bank. A sprite's pixels are copied into the hidden buffer's only
// when its shape changes, and the interrupt moves and colours the sprites as it
// switches buffers: yellow while their body touches the trigger pad.
#include <stddef.h>
#include <string.h>

#include "render.h"
#include "scene_image_load.h"

extern "C" void draw_lines(const uint8_t * list, uint8_t count, uint8_t bitmap_hi);
extern "C" void draw_lines_init();
extern "C" void c64_take_over(); // c64_start.s

// A frame for the interrupt, worked out whole here so the interrupt only draws lines,
// copies sprites and sets registers. Frames alternate buffers, so the one two slots
// back is what this frame's buffer shows: the interrupt erases its lines, and main
// leaves those two slots alone. The interrupt is assembly: one in C costs the whole
// program its static stack. Its offsets: C64_FRAME_* in c64_start.s.
struct c64_frame {
	c64r::line_list lines;
	uint8_t page;   // the bitmap's
	uint8_t copies; // sprites given new pixels
	struct { uint8_t * to; const uint8_t * from; } copy[c64r::n_sprites];
	c64r::sprite_regs regs;
	uint8_t bank, d018; // $DD00's low bits, $D018
};
static_assert(sizeof(c64_frame) == 79 && offsetof(c64_frame, page) == 17 && offsetof(c64_frame, copy) == 19 &&
                  offsetof(c64_frame, regs) == 51,
              "c64_start.s's C64_FRAME_*");
// The interrupt takes frames at head, main adds them at tail, up to queue_room ahead
// (three and a half ticks, to ride out runs of slow ones). In a named section: out of
// the zero page, which LTO would otherwise take from main's stack frame.
constexpr uint8_t queue_size = 16, queue_room = queue_size - 2;
extern "C" {
__attribute__((section(".bss.c64_irq"))) c64_frame c64_queue[queue_size];
__attribute__((section(".bss.c64_irq"))) volatile uint8_t c64_queue_head, c64_queue_tail;
__attribute__((section(".bss.c64_irq"))) volatile uint8_t c64_pending; // a frame drawn, not yet shown
extern c64_frame * const c64_queue_at[queue_size] = {
	c64_queue,      c64_queue + 1,  c64_queue + 2,  c64_queue + 3,  c64_queue + 4,  c64_queue + 5,
	c64_queue + 6,  c64_queue + 7,  c64_queue + 8,  c64_queue + 9,  c64_queue + 10, c64_queue + 11,
	c64_queue + 12, c64_queue + 13, c64_queue + 14, c64_queue + 15,
};
}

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

using scene_t = bounce::scene<bounce::demo_scalar>;
alignas(scene_t) uint8_t scene_storage[sizeof(scene_t)]; // in bss: not part of the .prg

// Each buffer's sprites: three just past its bitmap, five more in its bank, 64-byte
// aligned (the VIC points at sprites by 64-byte block): bank 3's in bss (under the
// KERNAL), bank 2's at the start of the program's second part ($8400, c64.ld).
alignas(64) uint8_t sprites_a[c64r::n_sprites - 3][64];
alignas(64) __attribute__((section(".sprites_b"))) uint8_t sprites_b[c64r::n_sprites - 3][64];
// The circles, in the RAM below the program that the KERNAL no longer needs.
__attribute__((section(".noinit.sprite_circles"))) c64r::sprite_circles circles;
uint8_t * sprite_at[2][c64r::n_sprites];  // where each buffer's sprite i is
uint8_t sprite_shape[2][c64r::n_sprites]; // what each has drawn in it

// Adds buffer b's frame showing v to the queue, waiting for room.
__attribute__((minsize, noinline)) void queue_frame(uint8_t b, const c64r::scene_view & v) {
	while (uint8_t(c64_queue_tail - c64_queue_head) >= queue_room) {}
	c64_frame & f = c64_queue[c64_queue_tail % queue_size];
	c64r::build_lines(f.lines, v);
	c64r::sprite_view sv[c64r::n_sprites];
	c64r::place_sprites(v, sv);
	f.page = bitmap_page[b];
	f.copies = 0;
	for (uint8_t i = 0; i < c64r::n_sprites; ++i)
		if (sprite_shape[b][i] != sv[i].shape) {
			f.copy[f.copies++] = { sprite_at[b][i], c64r::sprite_pixels(i, sv[i].shape, circles) };
			sprite_shape[b][i] = sv[i].shape;
		}
	f.regs = c64r::sprite_registers(sv, v.on_pad);
	f.bank = vic_bank[b];
	f.d018 = vic_memory[b];
	asm volatile("" ::: "memory"); // the frame written before the interrupt can see it
	c64_queue_tail = uint8_t(c64_queue_tail + 1);
}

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

	// The room alone in buffer 0, the sprites at 0, 0 (under the border): a frame
	// otherwise zero, as bss is.
	c64_queue[0].page = bitmap_page[0];
	c64_queue[0].bank = vic_bank[0];
	c64_queue[0].d018 = vic_memory[0];
	c64_queue_tail = 1;
	while (c64_queue_head != c64_queue_tail || c64_pending) {}
	io_in();
	reg(0xD011) = 0x3B; // screen on
	io_out();

	c64r::scene_view before = c64r::project_scene(s);
	uint8_t back = 1;
	for (;;) {
		s.world.update(bounce::demo_scalar::from_milli(c64r::tick_milli));
		const c64r::scene_view now = c64r::project_scene(s);
		c64r::between frames(before, now);
		for (uint8_t k = 1; k <= c64r::frames_per_tick; ++k) {
			queue_frame(back, frames.next());
			back ^= 1;
		}
		before = now;
	}
}
