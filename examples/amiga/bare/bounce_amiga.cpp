// bounce_amiga.cpp — the bounce scene (scenes::build_bounce) on hop's full simulator in
// fixed8, positions and rotation both (physics.cpp), drawn in wireframe on a bare
// Amiga: no operating system once boot.s has loaded it, just the custom chips.
//
// Display: 320×256 PAL low resolution, 4 bitplanes. Three are redrawn every frame,
// double-buffered with two copper lists; the fourth holds the room, drawn once. The
// blitter clears the back buffer while the CPU projects the vertices. The CPU then
// works out every line's blit into a queue, and goes back to the physics: the blitter
// draws the queue's lines in its line mode, starting each from its interrupt, and
// shows the frame when it is done.
//
// Time: CIA-A's time-of-day counter counts vertical blanks (50 a second on PAL) with no
// interrupt or CPU help, so it is real time however long a tick takes; CIA-B's counts
// scan lines, which times each tick and each frame's drawing to 64 µs. Each loop runs
// the ticks that real time asks for (dt = tick_raw/256 s, 39 ms), at most two, and
// draws one frame. A machine that can't keep up drops the time it can't make
// up, and the scene runs in slow motion; the HUD shows by how much.
//
// After 512 ticks the HUD shows a hash of every body's position and orientation, the
// one `../build/host_bench 512 40 f8r` prints on a PC: the same bits.

#include <cstdint>
#include <cstring>

#include "physics.h"

extern "C" void rt_heap(char * begin, char * end);
extern "C" uint32_t get_vbr(const uint8_t * exec);
extern "C" void blit_irq();
extern "C" void blit_next();
extern char __bss_start[], _end[];
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

namespace {

// --- the custom chips ---

inline volatile uint16_t & reg(unsigned off) { return *reinterpret_cast<volatile uint16_t *>(0xdff000u + off); }
inline volatile uint32_t & reg32(unsigned off) { return *reinterpret_cast<volatile uint32_t *>(0xdff000u + off); }
enum : unsigned {
	DMACONR = 0x002, INTENAR = 0x01c, INTREQR = 0x01e, BLTCON0 = 0x040, BLTCON1 = 0x042, BLTAFWM = 0x044, BLTALWM = 0x046,
	BLTCPT = 0x048, BLTAPT = 0x050, BLTDPT = 0x054, BLTSIZE = 0x058, BLTCMOD = 0x060, BLTBMOD = 0x062,
	BLTAMOD = 0x064, BLTDMOD = 0x066, BLTBDAT = 0x072, BLTADAT = 0x074, COP1LC = 0x080, COPJMP1 = 0x088, DMACON = 0x096,
	INTENA = 0x09a, INTREQ = 0x09c, COLOR00 = 0x180,
};
// The CIAs' time-of-day counters: CIA-A's counts vertical blanks (50 Hz), CIA-B's
// horizontal ones (15,625 Hz on PAL, 64 µs). Reading the high byte latches the rest.
inline uint32_t tod_at(unsigned base) {
	auto cia = [](unsigned a) -> volatile uint8_t & { return *reinterpret_cast<volatile uint8_t *>(a); };
	const uint32_t hi = cia(base + 0x200), mid = cia(base + 0x100), lo = cia(base);
	return hi << 16 | mid << 8 | lo;
}
inline uint32_t tod() { return tod_at(0xbfe801); }
inline uint32_t lines() { return tod_at(0xbfd800); }

void wait_blitter() {
	const uint16_t early = reg(DMACONR); // the first read can come too early on some Agnus revisions
	(void)early;
	while (reg(DMACONR) & 0x4000) {}
}

constexpr int W = 320, H = 256, ROW = W / 8, PLANE = ROW * H, DEPTH = 3;
// Planes 0-2 are redrawn every frame; plane 3 holds the room, drawn once and shared by
// both buffers. Colours 8-15 are 0-7 over the room. A colour with one bit set is one
// blit a line, two bits two: the shapes with the most lines, the spheres and the
// capsules, get one bit.
constexpr uint16_t palette[16] = {
	0x112, // background
	0x99a, // springs, ropes and text
	0x4cf, // spheres
	0xe54, // box
	0xfa3, // capsules
	0xb7f, // octahedron
	0xbdd, // where spheres and capsules cross
	0xfff, // where lines cross
	0x778, // the room
	0x99a, 0x4cf, 0xe54, 0xfa3, 0xb7f, 0xbdd, 0xfff,
};

struct buffer {
	uint8_t * bits; // DEPTH planes, one after another
	uint16_t * copper;
};
buffer screens[2];
uint8_t * room; // the fourth plane

uint16_t * build_copper(uint16_t * c, uint8_t * bits) {
	auto move = [&](uint16_t r, uint16_t v) { *c++ = r; *c++ = v; };
	move(0x08e, 0x2c81); // DIWSTRT
	move(0x090, 0x2cc1); // DIWSTOP
	move(0x092, 0x0038); // DDFSTRT
	move(0x094, 0x00d0); // DDFSTOP
	move(0x100, 0x4200); // BPLCON0: 4 planes, colour
	move(0x102, 0);      // BPLCON1
	move(0x104, 0);      // BPLCON2
	move(0x106, 0x0c00); // BPLCON3 (AGA; ignored before)
	move(0x108, 0);      // BPL1MOD
	move(0x10a, 0);      // BPL2MOD
	move(0x10c, 0x0011); // BPLCON4 (AGA)
	move(0x1fc, 0);      // FMODE (AGA): the original fetch, as OCS/ECS
	for (int i = 0; i < 16; ++i) move(uint16_t(COLOR00 + 2 * i), palette[i]);
	for (int p = 0; p <= DEPTH; ++p) {
		const uint32_t a = uint32_t(reinterpret_cast<uintptr_t>(p < DEPTH ? bits + p * PLANE : room));
		move(uint16_t(0x0e0 + 4 * p), uint16_t(a >> 16));
		move(uint16_t(0x0e2 + 4 * p), uint16_t(a));
	}
	*c++ = 0xffff;
	*c++ = 0xfffe;
	return c;
}

void take_over(uint8_t * chip) {
	reg(INTENA) = 0x7fff;
	reg(INTREQ) = 0x7fff;
	reg(INTREQ) = 0x7fff;
	reg(DMACON) = 0x7fff;
	*reinterpret_cast<volatile uint8_t *>(0xbfed01) = 0x7f; // CIA-A interrupts off
	*reinterpret_cast<volatile uint8_t *>(0xbfdd00) = 0x7f; // CIA-B
	for (unsigned s = 0; s < 8; ++s) {                       // sprites off
		reg(0x142 + 8 * s) = 0;
		reg(0x144 + 8 * s) = 0;
		reg(0x146 + 8 * s) = 0;
	}
	uint8_t * p = chip;
	room = p;
	memset(room, 0, PLANE);
	p += PLANE;
	for (auto & s : screens) {
		s.bits = p;
		p += DEPTH * PLANE;
		memset(s.bits, 0, DEPTH * PLANE);
	}
	for (auto & s : screens) {
		s.copper = reinterpret_cast<uint16_t *>(p);
		p = reinterpret_cast<uint8_t *>(build_copper(s.copper, s.bits));
	}
	reg32(COP1LC) = uint32_t(reinterpret_cast<uintptr_t>(screens[0].copper));
	reg(COPJMP1) = 0;
	reg(DMACON) = 0x8000 | 0x0200 | 0x0100 | 0x0080 | 0x0040; // DMA, bitplanes, copper, blitter
}

void clear(uint8_t * bits) {
	wait_blitter();
	reg(BLTCON0) = 0x0100; // D only, all zeros
	reg(BLTCON1) = 0;
	reg(BLTAFWM) = 0xffff;
	reg(BLTALWM) = 0xffff;
	reg(BLTDMOD) = 0;
	reg32(BLTDPT) = uint32_t(reinterpret_cast<uintptr_t>(bits));
	reg(BLTSIZE) = uint16_t((DEPTH * H) << 6 | ROW / 2);
}

// What every line shares: one-pixel A data, a solid pattern, a row's modulo.
void line_setup() {
	wait_blitter();
	reg(BLTADAT) = 0x8000;
	reg(BLTBDAT) = 0xffff;
	reg(BLTAFWM) = 0xffff;
	reg(BLTALWM) = 0xffff;
	reg(BLTCMOD) = ROW;
	reg(BLTDMOD) = ROW;
}

// --- the blitter queue ---
//
// Each line is a blit a plane, worked out by the CPU into this queue. The blitter's
// interrupt (level 3, on finishing a blit) starts the next, so the CPU runs the physics
// while the blitter draws; the last entry of a frame shows it. The registers every line
// shares (line_setup) are set while the queue is empty. The CPU fills the queue before
// starting it: while the blitter runs it takes most of chip RAM's time, and on a stock
// A1200 the CPU's code and data are all there.

struct blit {
	uint16_t con0, con1, amod, bmod; // con0 0: show a frame, the copper list at cpt
	uint32_t cpt, apt;
	uint16_t size;
};
constexpr int queue_max = 1024; // a frame needs about 400
blit queue[queue_max];
volatile int q_head, q_tail; // the next to start, and the next free
volatile bool blitting;      // one of the queue's blits is running

// A frame's blits are queued while the blitter is idle, and start together (start_queue).
void push(const blit & b) {
	if (q_tail == queue_max) return; // can't happen with this scene; a line is dropped
	queue[q_tail] = b;
	q_tail = q_tail + 1;
}

void start_queue() {
	reg(INTENA) = 0x0040; // hold the blitter's interrupt
	blit_next();
	reg(INTENA) = 0xc040;
}

bool queue_idle() { return !blitting && q_head == q_tail; }

// --- drawing ---

uint8_t * target; // the back buffer's first plane

// A line in colour c (1 to 7), clipped to the screen (Cohen–Sutherland) and queued for
// the blitter in line mode (the Hardware Reference Manual's recipe), a blit for each
// plane whose bit c sets: it steps along the longer axis one pixel a cycle, ORing each
// into the plane. The work common to the planes is done once, and a line already on
// the screen skips the clipping.
int outcode(int x, int y) { return (x < 0) | (x >= W) << 1 | (y < 0) << 2 | (y >= H) << 3; }

void line(int x0, int y0, int x1, int y1, int c) {
	if (unsigned(x0) >= unsigned(W) || unsigned(x1) >= unsigned(W) || unsigned(y0) >= unsigned(H) || unsigned(y1) >= unsigned(H)) {
		for (int k = 0;; ++k) {
			const int o0 = outcode(x0, y0), o1 = outcode(x1, y1);
			if (!(o0 | o1)) break;
			if ((o0 & o1) || k == 4) return;
			const int o = o0 ? o0 : o1;
			int x, y;
			if (o & 1) { x = 0; y = y0 + (y1 - y0) * (0 - x0) / (x1 - x0); }
			else if (o & 2) { x = W - 1; y = y0 + (y1 - y0) * (W - 1 - x0) / (x1 - x0); }
			else if (o & 4) { y = 0; x = x0 + (x1 - x0) * (0 - y0) / (y1 - y0); }
			else { y = H - 1; x = x0 + (x1 - x0) * (H - 1 - y0) / (y1 - y0); }
			if (o == o0) { x0 = x; y0 = y; } else { x1 = x; y1 = y; }
		}
	}
	int dx = x1 - x0, dy = y1 - y0;
	const bool left = dx < 0, up = dy < 0;
	if (left) dx = -dx;
	if (up) dy = -dy;
	// The octant: SUD when x is the longer axis (the sometimes-step goes up or down),
	// AUL when the always-step goes up or left, SUL when the sometimes-step does.
	int dmax = dx, dmin = dy, oct;
	if (dx >= dy) oct = 4 | (up ? 2 : 0) | (left ? 1 : 0);
	else {
		dmax = dy;
		dmin = dx;
		oct = (left ? 2 : 0) | (up ? 1 : 0);
	}
	const int16_t err = int16_t(4 * dmin - 2 * dmax);
	const uint16_t shift = uint16_t((x0 & 15) << 12);
	const uint16_t size = uint16_t((dmax + 1) << 6 | 2);
	uint8_t * start = target + (y0 << 5) + (y0 << 3) + ((x0 >> 3) & ~1);
	blit b;
	b.con0 = uint16_t(shift | 0x0bca); // A, C and D; D = A·B + ¬A·C
	b.con1 = uint16_t(shift | (err < 0 ? 0x40 : 0) | oct << 2 | 1);
	b.amod = uint16_t(4 * (dmin - dmax));
	b.bmod = uint16_t(4 * dmin);
	b.apt = uint32_t(int32_t(err)); // the blitter's running error: set again each time
	b.size = size;
	for (int p = 0; p < DEPTH; ++p, start += PLANE) {
		if (!(c >> p & 1)) continue;
		b.cpt = uint32_t(reinterpret_cast<uintptr_t>(start)); // and D
		push(b);
	}
}

// A 5×7 font for the HUD: rows top to bottom, bit 4 the leftmost pixel.
const char glyph_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.%:-/";
const uint8_t glyphs[][7] = {
	{ 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e }, { 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e }, // 0 1
	{ 0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f }, { 0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e }, // 2 3
	{ 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 }, { 0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e }, // 4 5
	{ 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e }, { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 }, // 6 7
	{ 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e }, { 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c }, // 8 9
	{ 0x0e, 0x11, 0x11, 0x11, 0x1f, 0x11, 0x11 }, { 0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e }, // A B
	{ 0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e }, { 0x1c, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1c }, // C D
	{ 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f }, { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10 }, // E F
	{ 0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0f }, { 0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 }, // G H
	{ 0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e }, { 0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0c }, // I J
	{ 0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11 }, { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f }, // K L
	{ 0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11 }, { 0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11 }, // M N
	{ 0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e }, { 0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10 }, // O P
	{ 0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d }, { 0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11 }, // Q R
	{ 0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e }, { 0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 }, // S T
	{ 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e }, { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04 }, // U V
	{ 0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0a }, { 0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11 }, // W X
	{ 0x11, 0x11, 0x0a, 0x04, 0x04, 0x04, 0x04 }, { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f }, // Y Z
	{ 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0c }, { 0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03 }, // . %
	{ 0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00 }, { 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00 }, // : -
	{ 0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00 },                                               // /
};

int8_t glyph_of[128]; // glyphs' index by character, -1 for none

// Text in one plane, at target: the room's, which is drawn once, so the HUD is written
// only when it changes (once a second). Nothing of the room is in its rows.
void text(int x, int y, const char * s) {
	for (; *s; ++s, x += 6) {
		const int g = glyph_of[*s & 127];
		if (g < 0) continue;
		uint8_t * p = target + y * ROW + (x >> 3);
		for (int r = 0; r < 7; ++r, p += ROW) {
			const unsigned v = unsigned(glyphs[g][r]) << 11 >> (x & 7); // the row's 5 pixels, at x
			p[0] |= uint8_t(v >> 8);
			p[1] |= uint8_t(v);
		}
	}
}

// Text building without printf.
struct str {
	char s[64];
	int n = 0;
	str & operator<<(const char * t) { while (*t && n < 63) s[n++] = *t++; s[n] = 0; return *this; }
	str & num(uint32_t v, int min_digits = 1) {
		char d[12];
		int k = 0;
		do { d[k++] = char('0' + v % 10); v /= 10; } while (v || k < min_digits);
		while (k && n < 63) s[n++] = d[--k];
		s[n] = 0;
		return *this;
	}
	str & tenths(uint32_t v) {
		num(v / 10);
		*this << ".";
		return num(v % 10);
	}
	str & hex(uint32_t v) {
		for (int i = 7; i >= 0 && n < 63; --i) s[n++] = "0123456789ABCDEF"[v >> (4 * i) & 15];
		s[n] = 0;
		return *this;
	}
};

// --- the camera: from (7, -11, 6.5) m towards (0, 0, 2.8), worked out on a PC. Positions
// in 1/256 m, the axes in 1/16384. ---

constexpr int32_t eye[3] = { 1792, -2816, 1664 };
constexpr int32_t cam_r[3] = { 13823, 8796, 0 }, cam_u[3] = { -2401, 3774, 15762 }, cam_f[3] = { -8462, 13297, -4473 };
constexpr int32_t focal = 350, cx = 168, cy = 124;

struct pt {
	int16_t x, y;
	int16_t z; // depth in 1/256 m; 0 when behind the camera
};

pt project(int32_t x, int32_t y, int32_t z) {
	const int32_t dx = x - eye[0], dy = y - eye[1], dz = z - eye[2];
	const int32_t zc = (dx * cam_f[0] + dy * cam_f[1] + dz * cam_f[2]) >> 14;
	if (zc < 128) return { 0, 0, 0 };
	const int32_t xc = (dx * cam_r[0] + dy * cam_r[1] + dz * cam_r[2]) >> 14;
	const int32_t yc = (dx * cam_u[0] + dy * cam_u[1] + dz * cam_u[2]) >> 14;
	return { int16_t(cx + focal * xc / zc), int16_t(cy - focal * yc / zc), int16_t(zc) };
}

void segment(const pt & a, const pt & b, int c) {
	if (a.z && b.z) line(a.x, a.y, b.x, b.y, c);
}

// --- wireframes, in each body's own frame, in 1/256 m ---

constexpr int16_t cos8[8] = { 16384, 11585, 0, -11585, -16384, -11585, 0, 11585 };
inline int32_t c8(int k) { return cos8[k & 7]; }
inline int32_t s8(int k) { return c8(k - 2); }

struct model {
	static constexpr int max_v = 64, max_e = 80;
	int16_t v[max_v][3];
	uint8_t e[max_e][2];
	int nv = 0, ne = 0;
	int colour = 1;
	int sphere = 0; // a sphere's radius: its outline is drawn round its projected centre

	int vertex(int32_t x, int32_t y, int32_t z) {
		v[nv][0] = int16_t(x);
		v[nv][1] = int16_t(y);
		v[nv][2] = int16_t(z);
		return nv++;
	}
	void edge(int a, int b) {
		e[ne][0] = uint8_t(a);
		e[ne][1] = uint8_t(b);
		++ne;
	}
	// Points c + r(cos θ·e1 + sin θ·e2), θ = 45° k for k in [k0, k1]: a polyline, closed
	// when it goes all the way round. e1 and e2 are unit vectors in 1/16384.
	void arc(const int32_t c[3], const int32_t e1[3], const int32_t e2[3], int32_t r, int k0, int k1) {
		const bool closed = k1 - k0 == 8;
		const int first = nv, last_k = closed ? k1 - 1 : k1;
		for (int k = k0; k <= last_k; ++k) {
			int32_t p[3];
			for (int i = 0; i < 3; ++i) p[i] = c[i] + (r * (c8(k) * e1[i] + s8(k) * e2[i] >> 14) >> 14);
			const int n = vertex(p[0], p[1], p[2]);
			if (n > first) edge(n - 1, n);
		}
		if (closed) edge(nv - 1, first);
	}
};

constexpr int32_t X[3] = { 16384, 0, 0 }, Y[3] = { 0, 16384, 0 }, Z[3] = { 0, 0, 16384 };
constexpr int32_t NX[3] = { -16384, 0, 0 }, NZ[3] = { 0, 0, -16384 };
constexpr int32_t O[3] = { 0, 0, 0 };

void box(model & m, int32_t h) {
	for (int i = 0; i < 8; ++i) m.vertex(i & 1 ? h : -h, i & 2 ? h : -h, i & 4 ? h : -h);
	for (int i = 0; i < 8; ++i)
		for (int b = 1; b < 8; b <<= 1)
			if (!(i & b)) m.edge(i, i | b);
}

void octahedron(model & m, int32_t r) {
	for (int a = 0; a < 3; ++a)
		for (int s = -1; s <= 1; s += 2) m.vertex(a == 0 ? s * r : 0, a == 1 ? s * r : 0, a == 2 ? s * r : 0);
	for (int i = 0; i < 6; ++i)
		for (int j = i + 1; j < 6; ++j)
			if (i / 2 != j / 2) m.edge(i, j);
}

void sphere(model & m, int32_t r) {
	m.arc(O, X, Y, r, 0, 8); // equator
	m.arc(O, X, Z, r, 0, 8); // a meridian: these two show it turning
	m.sphere = r;
}

// From a to b along axis (a unit vector), radius r; e1 and e2 complete the frame.
void capsule(model & m, const int32_t a[3], const int32_t b[3], const int32_t axis[3], const int32_t naxis[3],
             const int32_t e1[3], const int32_t e2[3], int32_t r) {
	const int ra = m.nv;
	m.arc(a, e1, e2, r, 0, 8);
	const int rb = m.nv;
	m.arc(b, e1, e2, r, 0, 8);
	for (int k = 0; k < 8; k += 2) m.edge(ra + k, rb + k);
	m.arc(b, e1, axis, r, 0, 4);
	m.arc(b, e2, axis, r, 0, 4);
	m.arc(a, e1, naxis, r, 0, 4);
	m.arc(a, e2, naxis, r, 0, 4);
}

// --- the scene ---

model models[n_bodies];
pose poses[n_bodies];

void build_models() {
	// build_bounce's dynamic bodies, in order (examples/scenes.h).
	box(models[0], 128);
	models[0].colour = 3;
	{ // the pendulum: along z, ±0.75 m, radius 0.4
		const int32_t a[3] = { 0, 0, -192 }, b[3] = { 0, 0, 192 };
		capsule(models[1], a, b, Z, NZ, X, Y, 102);
		models[1].colour = 4;
	}
	{ // the leash: along x, ±0.9 m, radius 0.3
		const int32_t a[3] = { -230, 0, 0 }, b[3] = { 230, 0, 0 };
		capsule(models[2], a, b, X, NX, Y, Z, 77);
		models[2].colour = 4;
	}
	octahedron(models[3], 128);
	models[3].colour = 5;
	sphere(models[4], 102);
	sphere(models[5], 90);
	sphere(models[6], 90);
	models[4].colour = models[5].colour = models[6].colour = 2;
}

pt body_pts[n_bodies][model::max_v];
pt body_centres[n_bodies];

// Each vertex of body i, on the screen. The body's rotation and the camera's are
// combined first, into one matrix in 1/16384, so a vertex takes nine 16-bit multiplies.
void project_body(int i) {
	const int16_t * p = poses[i].p;
	const int16_t * q = poses[i].r; // column-major: [row + 3 col], 1/256
	const int32_t * cam[3] = { cam_r, cam_u, cam_f };
	int16_t m[3][3];
	for (int r = 0; r < 3; ++r)
		for (int c = 0; c < 3; ++c)
			m[r][c] = int16_t((cam[r][0] * q[3 * c] + cam[r][1] * q[3 * c + 1] + cam[r][2] * q[3 * c + 2]) >> 8);
	const int32_t d[3] = { p[0] - eye[0], p[1] - eye[1], p[2] - eye[2] };
	int32_t t[3];
	for (int r = 0; r < 3; ++r) t[r] = (d[0] * cam[r][0] + d[1] * cam[r][1] + d[2] * cam[r][2]) >> 14;
	const model & md = models[i];
	for (int k = 0; k < md.nv; ++k) {
		const int16_t * v = md.v[k];
		int32_t c[3];
		for (int r = 0; r < 3; ++r) c[r] = t[r] + ((int32_t(m[r][0]) * v[0] + int32_t(m[r][1]) * v[1] + int32_t(m[r][2]) * v[2]) >> 14);
		body_pts[i][k] = c[2] < 128 ? pt { 0, 0, 0 } : pt { int16_t(cx + focal * c[0] / c[2]), int16_t(cy - focal * c[1] / c[2]), int16_t(c[2]) };
	}
	body_centres[i] = t[2] < 128 ? pt { 0, 0, 0 } : pt { int16_t(cx + focal * t[0] / t[2]), int16_t(cy - focal * t[1] / t[2]), int16_t(t[2]) };
}

void draw_body(int i) {
	const model & m = models[i];
	const pt * sp = body_pts[i];
	for (int k = 0; k < m.ne; ++k) segment(sp[m.e[k][0]], sp[m.e[k][1]], m.colour);
	if (m.sphere) {
		const pt c = body_centres[i];
		if (!c.z) return;
		const int32_t rs = focal * m.sphere / c.z;
		int px = c.x + int(rs), py = c.y;
		for (int k = 1; k <= 8; ++k) { // an octagon
			const int x = c.x + int(rs * c8(k) >> 14), y = c.y - int(rs * s8(k) >> 14);
			line(px, py, x, y, m.colour);
			px = x;
			py = y;
		}
	}
}

// The room's inside, x and y in ±3 m and z from 0 to 6 m, into the room plane: once.
void draw_room() {
	pt c[8];
	for (int i = 0; i < 8; ++i) c[i] = project(i & 1 ? 768 : -768, i & 2 ? 768 : -768, i & 4 ? 1536 : 0);
	uint8_t * const keep = target;
	target = room;
	line_setup();
	for (int i = 0; i < 8; ++i)
		for (int b = 1; b < 8; b <<= 1)
			if (!(i & b)) segment(c[i], c[i | b], 1);
	start_queue();
	while (!queue_idle()) {}
	q_head = q_tail = 0;
	target = keep;
}

void draw_links() {
	// Springs and ropes, centre to centre or to their anchors in the ceiling.
	segment(body_centres[1], project(384, 0, 1536), 1);
	segment(body_centres[2], project(-384, -256, 1536), 1);
	segment(body_centres[3], body_centres[4], 1);
	segment(body_centres[5], body_centres[6], 1);
}

} // namespace

// Starts the queue's next blit, showing any frame finished before it; from the blitter
// interrupt (start.s's blit_irq), and from push when the blitter is idle.
extern "C" void blit_next() {
	for (int h = q_head; h != q_tail; ++h) {
		const blit & b = queue[h];
		if (!b.con0) { // the frame is drawn: its copper list from the next vertical blank on
			reg32(COP1LC) = b.cpt;
			reg(INTREQ) = 0x0020; // and the next vertical blank says when
			continue;
		}
		reg(BLTCON0) = b.con0;
		reg(BLTCON1) = b.con1;
		reg(BLTAMOD) = b.amod;
		reg(BLTBMOD) = b.bmod;
		reg32(BLTCPT) = b.cpt;
		reg32(BLTDPT) = b.cpt;
		reg32(BLTAPT) = b.apt;
		reg(BLTSIZE) = b.size;
		q_head = h + 1;
		blitting = true;
		return;
	}
	q_head = q_tail;
	blitting = false;
}

extern "C" [[noreturn]] void rt_panic(int code) {
	reg(DMACON) = 0x0100; // bitplanes off: just the background colour
	for (;;) reg(COLOR00) = uint16_t(0xf00 | (code & 15) << 4);
}

extern "C" [[noreturn]] void amiga_main(char * block, uint32_t size, uint8_t * chip, uint32_t, const uint8_t * exec) {
	take_over(chip);
	for (auto * f = __init_array_start; f != __init_array_end; ++f) (*f)();
	rt_heap(_end + 8 - (uintptr_t(_end) & 7), block + size - 65536);
	// The blitter's interrupt: level 3's vector, wherever the vector table is.
	*reinterpret_cast<void (**)()>(get_vbr(exec) + 0x6c) = blit_irq;
	reg(INTREQ) = 0x0040;
	reg(INTENA) = 0xc040;

	// What we run on: the CPU from ExecBase's AttnFlags, and whether this program was
	// loaded into fast RAM (anything past the 2 MB of chip RAM).
	const uint16_t attn = uint16_t(exec[296] << 8 | exec[297]);
	const char * cpu = attn & 0x80 ? "68060" : attn & 0x08 ? "68040" : attn & 0x04 ? "68030" : attn & 0x02 ? "68020" : "68000";
	const char * mem = uintptr_t(block) >= 0x200000 ? "FAST RAM" : "CHIP RAM";

	physics_init();
	build_models();
	draw_room();
	for (auto & g : glyph_of) g = -1;
	for (int i = 0; glyph_chars[i]; ++i) glyph_of[int(glyph_chars[i])] = int8_t(i);

	// Time in 1/12800 s: a frame is 256, a tick tick_raw · 50.
	constexpr uint32_t tick_time = tick_raw * 50;
	uint32_t ticks = 0, frames_drawn = 0, behind = 0, drawn_tick = 0, second = ~0u;
	// Scan lines spent ticking and drawing (the CPU's part: the blitter draws while the
	// physics runs) since the start, for the HUD's means.
	uint32_t tick_lines = 0, draw_lines = 0;
	uint64_t hash = 0;
	const uint32_t start = tod();
	uint32_t last = start;
	int back = 1;
	reg(INTREQ) = 0x0020;
	for (;;) {
		const uint32_t now = tod();
		behind += ((now - last) & 0xffffff) * 256;
		last = now;
		int n = 0;
		for (; n < 2 && behind >= tick_time; ++n, behind -= tick_time) {
			const uint32_t t0 = lines();
			physics_tick();
			tick_lines += (lines() - t0) & 0xffffff;
			if (++ticks == 512) hash = physics_hash();
		}
		if (behind > 2 * tick_time) behind = 2 * tick_time; // can't keep up: slow motion from here

		// A frame of the ticks since the last, once the blitter has drawn that one and it
		// has been on the screen since a vertical blank, so the back buffer is free.
		if (ticks == drawn_tick || !queue_idle() || !(reg(INTREQR) & 0x0020)) {
			if (!n) while (tod() == now) {}
			continue;
		}
		drawn_tick = ticks;
		const uint32_t d0 = lines();
		buffer & b = screens[back];
		reg(INTENA) = 0x0040; // the clear is the CPU's own blit
		clear(b.bits);
		physics_poses(poses);
		for (int i = 0; i < n_bodies; ++i) project_body(i); // while the blitter clears

		// The HUD, in the room's plane, once a second: real and simulated time, the speed
		// and frame rate, and the means since the start of a tick's physics and a frame's
		// drawing (the CPU's part).
		const uint32_t real = (tod() - start) & 0xffffff; // frames
		++frames_drawn;
		if (real / 50 != second) {
			second = real / 50;
			str l1, l2, l3, l4;
			l1 << "HOP FIXED8  " << cpu << "  " << mem;
			l2 << "TICK ";
			l2.num(ticks) << "  SIM ";
			l2.tenths(ticks * tick_raw * 10 / 256) << " S  REAL ";
			l2.tenths(real / 5) << " S";
			l3 << "SPEED ";
			l3.num(real ? uint32_t(uint64_t(ticks) * tick_raw * 5000 / (uint64_t(real) * 256)) : 0) << " %  FPS ";
			l3.tenths(real ? frames_drawn * 500 / real : 0);
			l4 << "PHYSICS ";
			l4.tenths(ticks ? uint32_t(uint64_t(tick_lines) * 64 / 100 / ticks) : 0) << " MS A TICK  DRAWING ";
			l4.tenths(frames_drawn > 1 ? uint32_t(uint64_t(draw_lines) * 64 / 100 / (frames_drawn - 1)) : 0) << " MS";
			target = room;
			memset(room + 3 * ROW, 0, 35 * ROW);
			text(4, 3, l1.s);
			text(4, 12, l2.s);
			text(4, 21, l3.s);
			text(4, 30, l4.s);
			if (hash) {
				str l5;
				l5 << "HASH AT 512 ";
				l5.hex(uint32_t(hash >> 32)).hex(uint32_t(hash));
				text(4, 246, l5.s);
			}
		}

		target = b.bits;
		wait_blitter();
		reg(INTREQ) = 0x0040;
		reg(INTENA) = 0xc040;
		line_setup();
		q_head = q_tail = 0;
		draw_links();
		for (int i = 0; i < n_bodies; ++i) draw_body(i);
		blit show {};
		show.cpt = uint32_t(reinterpret_cast<uintptr_t>(b.copper));
		push(show);
		start_queue();
		back ^= 1;
		draw_lines += (lines() - d0) & 0xffffff;
	}
}
