// amiga_emu.cpp — runs bounce.adf's program on Musashi, as a 68020 with just enough of
// an Amiga around it to find crashes and hangs and to see its frames: boot.s's
// loading and relocation done here, the chips stubbed (the blitter's clear done, its
// lines not drawn, each blit finished at once with its interrupt, the vertical blank
// always signalled, the CIAs' time-of-day counters run off the cycle count), exec's
// Supervisor() as the vector base's movec would answer it (0), every other exception
// reported with the address it came from, and the screen written out as a PPM from the
// copper list's bitplane pointers and colours. The program runs in user mode, as it
// does from the boot block.
//
// Usage: amiga_emu <bounce.adf> <boot.elf> [frames=100] [ppm prefix]
//   Loads the program at 0x100000. Writes <prefix>NNN.ppm for every tenth frame drawn.
//   With PROFILE=<file>, writes Musashi's cycles at every image offset there (zero-wait
//   timings: no chip RAM, no DMA), for profile.py functions with build/bounce_0.elf.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
#include "m68k.h"
}

static uint8_t * pages[1 << 20];
static inline uint8_t * page(uint32_t a) {
	uint8_t *& p = pages[(a & 0xffffffff) >> 12];
	if (!p) p = (uint8_t *)calloc(4096, 1);
	return p;
}
static inline uint8_t rd8m(uint32_t a) { return page(a)[a & 4095]; }
static inline void wr8m(uint32_t a, uint8_t v) { page(a)[a & 4095] = v; }

static const uint32_t load_at = 0x100000, chip_at = 0x80000, exec_at = 0x4000, trap = 0x200;
static uint32_t block_size, copper = 0, bltdpt = 0, bltcon0 = 0;
static uint16_t intena = 0, intreq = 0;
static uint64_t cyc_base = 0, flips = 0;
static int frames_wanted = 100;
static bool running = false;
static std::string prefix;
static uint32_t last_pc[16];
static int last_i = 0;
static std::vector<uint64_t> prof; // cycles by image offset / 2, with PROFILE
static uint64_t prof_cycles = 0;

static inline uint64_t cycles() { return cyc_base + m68k_cycles_run(); }

static void dump_screen() {
	if (prefix.empty() || flips % 10) return;
	uint32_t planes[4] = {}, colours[16] = {};
	for (uint32_t c = copper; c < copper + 400; c += 4) {
		const uint32_t r = rd8m(c) << 8 | rd8m(c + 1), v = rd8m(c + 2) << 8 | rd8m(c + 3);
		if (r == 0xffff) break;
		if (r >= 0xe0 && r < 0xf0) {
			const int p = (r - 0xe0) / 4;
			if (r & 2) planes[p] = (planes[p] & 0xffff0000) | v;
			else planes[p] = (planes[p] & 0xffff) | v << 16;
		}
		if (r >= 0x180 && r < 0x1a0) colours[(r - 0x180) / 2] = v;
	}
	char name[512];
	snprintf(name, sizeof name, "%s%03llu.ppm", prefix.c_str(), (unsigned long long)flips);
	FILE * f = fopen(name, "wb");
	fprintf(f, "P6 320 256 255\n");
	for (int y = 0; y < 256; ++y)
		for (int x = 0; x < 320; ++x) {
			int c = 0;
			for (int p = 0; p < 4; ++p) c |= (rd8m(planes[p] + y * 40 + x / 8) >> (7 - x % 8) & 1) << p;
			const uint8_t rgb[3] = { uint8_t((colours[c] >> 8 & 15) * 17), uint8_t((colours[c] >> 4 & 15) * 17), uint8_t((colours[c] & 15) * 17) };
			fwrite(rgb, 1, 3, f);
		}
	fclose(f);
}

// Level 3 while the blitter's interrupt is both requested and enabled.
static void update_irq() { m68k_set_irq((intena & 0x4000) && (intena & intreq & 0x0040) ? 3 : 0); }
static void set_clr(uint16_t & r, uint16_t v) { r = v & 0x8000 ? uint16_t(r | (v & 0x7fff)) : uint16_t(r & ~v); }

static unsigned rd8(uint32_t a) {
	if (a >= 0xbfd000 && a < 0xbff000) {
		const uint64_t c = cycles();
		const uint32_t frames = uint32_t(c / 283750), lines = uint32_t(c / 908); // 14.1875 MHz: PAL frame, line
		switch (a) {
		case 0xbfe801: return frames & 0xff;
		case 0xbfe901: return frames >> 8 & 0xff;
		case 0xbfea01: return frames >> 16 & 0xff;
		case 0xbfd800: return lines & 0xff;
		case 0xbfd900: return lines >> 8 & 0xff;
		case 0xbfda00: return lines >> 16 & 0xff;
		}
		return 0;
	}
	if (a >= 0xdff000 && a < 0xdff200) {
		if (a == 0xdff01f) return 0x20; // INTREQR: the vertical blank, always
		return 0;                       // DMACONR: the blitter never busy
	}
	return rd8m(a);
}
static void wr8(uint32_t a, unsigned v) {
	if (a >= 0xdff000 && a < 0xdff200) {
		static uint8_t regs[0x200];
		regs[a - 0xdff000] = uint8_t(v);
		const uint32_t r = (a - 0xdff000) & ~1u;
		auto w = [&](uint32_t o) { return uint32_t(regs[o] << 8 | regs[o + 1]); };
		if (a & 1) {
			if (r == 0x082) { // COP1LC's low half: a flip
				copper = w(0x80) << 16 | w(0x82);
				++flips;
				dump_screen();
			}
			if (r == 0x040) bltcon0 = w(0x40);
			if (r == 0x056) bltdpt = w(0x54) << 16 | w(0x56);
			if (r == 0x058 && bltcon0 == 0x0100) { // a clear
				const uint32_t s = w(0x58), h = s >> 6 ? s >> 6 : 1024, wd = s & 63 ? s & 63 : 64;
				for (uint32_t i = 0; i < h * wd * 2; ++i) wr8m(bltdpt + i, 0);
			}
			if (r == 0x058) intreq |= 0x0040; // any blit: done, at once
			if (r == 0x09a) set_clr(intena, uint16_t(w(0x9a)));
			if (r == 0x09c) set_clr(intreq, uint16_t(w(0x9c)));
			if (r == 0x058 || r == 0x09a || r == 0x09c) update_irq();
		}
		return;
	}
	if (a >= 0xbfd000 && a < 0xbff000) return;
	static int reported = 0;
	if (running && a < 0x1000 && (a < 0x6c || a >= 0x70) && reported++ < 1) { // but level 3's vector // the vectors and ExecBase: nothing writes there
		fprintf(stderr, "write to %08x from image offset %#x;", a, last_pc[(last_i + 15) & 15] - load_at);
		for (int r = M68K_REG_D0; r <= M68K_REG_A7; ++r) fprintf(stderr, " %08x", m68k_get_reg(nullptr, m68k_register_t(r)));
		if (const char * w = getenv("WATCH")) {
			const uint32_t wa = load_at + uint32_t(strtoul(w, nullptr, 16));
			fprintf(stderr, "; watched:");
			for (int k = 0; k < 6; ++k) fprintf(stderr, " %08x", m68k_read_memory_32(wa + 4 * k));
		}
		fprintf(stderr, "\n");
	}
	wr8m(a, uint8_t(v));
}

extern "C" {
unsigned int m68k_read_memory_8(unsigned int a) { return rd8(a); }
unsigned int m68k_read_memory_16(unsigned int a) { return rd8(a) << 8 | rd8(a + 1); }
unsigned int m68k_read_memory_32(unsigned int a) { return m68k_read_memory_16(a) << 16 | m68k_read_memory_16(a + 2); }
void m68k_write_memory_8(unsigned int a, unsigned int v) { wr8(a, v); }
void m68k_write_memory_16(unsigned int a, unsigned int v) { wr8(a, v >> 8); wr8(a + 1, v); }
void m68k_write_memory_32(unsigned int a, unsigned int v) { m68k_write_memory_16(a, v >> 16); m68k_write_memory_16(a + 2, v); }
unsigned int m68k_read_immediate_16(unsigned int a) { return m68k_read_memory_16(a); }
unsigned int m68k_read_immediate_32(unsigned int a) { return m68k_read_memory_32(a); }
unsigned int m68k_read_pcrelative_8(unsigned int a) { return rd8(a); }
unsigned int m68k_read_pcrelative_16(unsigned int a) { return m68k_read_memory_16(a); }
unsigned int m68k_read_pcrelative_32(unsigned int a) { return m68k_read_memory_32(a); }
unsigned int m68k_read_disassembler_8(unsigned int a) { return rd8m(a); }
unsigned int m68k_read_disassembler_16(unsigned int a) { return rd8m(a) << 8 | rd8m(a + 1); }
unsigned int m68k_read_disassembler_32(unsigned int a) { return m68k_read_disassembler_16(a) << 16 | m68k_read_disassembler_16(a + 2); }

void instr_hook(unsigned int pc) {
	if (pc == exec_at - 30) m68k_set_reg(M68K_REG_D0, 0); // Supervisor(): the vector base; then rts
	if (pc == trap) {
		const uint32_t sp = m68k_get_reg(nullptr, M68K_REG_SP);
		const uint32_t sr = m68k_read_memory_16(sp), at = m68k_read_memory_32(sp + 2), fmt = m68k_read_memory_16(sp + 6);
		fprintf(stderr, "exception: vector %u, stacked pc %08x (image offset %#x), sr %04x; last pcs:", (fmt & 0xfff) / 4, at, at - load_at, sr);
		for (int i = 0; i < 16; ++i) fprintf(stderr, " %#x", last_pc[(last_i + i) & 15] - load_at);
		fprintf(stderr, "\n");
		exit(2);
	}
	if (!prof.empty()) { // the cycles since the last hook were the last instruction's
		const uint64_t c = cycles(), o = (last_pc[(last_i + 15) & 15] - load_at) / 2;
		if (o < prof.size()) prof[o] += c - prof_cycles;
		prof_cycles = c;
	}
	last_pc[last_i] = pc;
	last_i = (last_i + 1) & 15;
}
}

int main(int argc, char ** argv) {
	if (argc < 3) {
		fprintf(stderr, "usage: amiga_emu <bounce.adf> <boot.elf> [frames] [ppm prefix]\n");
		return 1;
	}
	if (argc > 3) frames_wanted = atoi(argv[3]);
	if (argc > 4) prefix = argv[4];
	FILE * f = fopen(argv[1], "rb");
	std::vector<uint8_t> disk(901120);
	if (!f || fread(disk.data(), 1, disk.size(), f) != disk.size()) return 1;
	fclose(f);
	// boot.s's four parameters, where nm says they are.
	auto param = [&](const char * name) {
		std::string cmd = std::string("m68k-linux-gnu-nm ") + argv[2];
		FILE * p = popen(cmd.c_str(), "r");
		char line[256];
		uint32_t v = 0;
		while (fgets(line, sizeof line, p)) {
			unsigned off;
			char t, n[200];
			if (sscanf(line, "%x %c %199s", &off, &t, n) == 3 && !strcmp(n, name))
				v = uint32_t(disk[off] << 24 | disk[off + 1] << 16 | disk[off + 2] << 8 | disk[off + 3]);
		}
		pclose(p);
		return v;
	};
	block_size = param("memsize");
	const uint32_t loadsize = param("loadsize"), reloff = param("reloff"), nreloc = param("nreloc");
	fprintf(stderr, "block %u bytes, load %u, %u relocations\n", block_size, loadsize, nreloc);
	for (uint32_t i = 0; i < loadsize; ++i) wr8m(load_at + i, disk[1024 + i]);
	for (uint32_t i = 0; i < nreloc; ++i) {
		const uint32_t o = m68k_read_memory_32(load_at + reloff + 4 * i);
		m68k_write_memory_32(load_at + o, m68k_read_memory_32(load_at + o) + load_at);
	}
	for (uint32_t v = 0; v < 256; ++v) m68k_write_memory_32(v * 4, trap);
	m68k_write_memory_16(trap, 0x4e71);       // nop, caught by the hook
	m68k_write_memory_16(exec_at + 296, 0x03); // AttnFlags: a 68020 (and so a 68010)
	m68k_write_memory_16(exec_at - 30, 0x4e75); // Supervisor(): rts, after the hook

	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68020);
	m68k_pulse_reset();
	m68k_set_reg(M68K_REG_A0, load_at);
	m68k_set_reg(M68K_REG_D0, block_size);
	m68k_set_reg(M68K_REG_A1, chip_at);
	m68k_set_reg(M68K_REG_D1, 65536);
	m68k_set_reg(M68K_REG_A6, exec_at);
	m68k_set_reg(M68K_REG_SP, 0x7c000);  // the supervisor stack, for interrupts
	m68k_set_reg(M68K_REG_SR, 0x0000);   // user mode, interrupts unmasked
	m68k_set_reg(M68K_REG_SP, 0x7fff0);
	m68k_set_reg(M68K_REG_PC, load_at);
	uint64_t last_flip_cycles = 0, last_flips = 0;
	if (getenv("PROFILE")) prof.assign(1 << 20, 0);
	running = true;
	while (flips < uint64_t(frames_wanted)) {
		cyc_base += m68k_execute(1 << 20);
		if (flips != last_flips) last_flips = flips, last_flip_cycles = cycles();
		else if (cycles() - last_flip_cycles > 400000000ull) {
			fprintf(stderr, "no frame for 400M cycles; pc %08x (image offset %#x)\n", m68k_get_reg(nullptr, M68K_REG_PC),
				m68k_get_reg(nullptr, M68K_REG_PC) - load_at);
			return 3;
		}
	}
	fprintf(stderr, "%llu frames in %.1f s of 68020 time\n", (unsigned long long)flips, cycles() / 14.1875e6);
	if (const char * p = getenv("PROFILE")) { // profile.py's format: address, cycles, misses, data accesses, count
		FILE * o = fopen(p, "w");
		for (size_t i = 0; i < prof.size(); ++i)
			if (prof[i]) fprintf(o, "%zx %llu 0 0 1\n", 2 * i, (unsigned long long)prof[i]);
		fclose(o);
	}
	return 0;
}
