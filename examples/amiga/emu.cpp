// emu.cpp — run a static m68k Linux ELF on Musashi (https://github.com/kstenerud/Musashi)
// as a 68020, counting cycles. Just enough Linux for glibc's static startup, a few
// writes and exit; see build.sh for the Musashi configuration it needs.
//
// Usage: emu <elf> [args...]
//   Prints per-tick means to stderr when the program calls tick_mark (m68k_bench.cpp).
//   env PROFILE=<file>  per instruction address, from the first tick_mark to stop_mark:
//                       "addr cycles i-misses data-accesses executions" (profile.py reads it)
//   env PROFILE_TICKS=<lo>-<hi>  limit PROFILE to updates lo..hi (counted from 0)
//   env TICKS=<file>    per tick: "cycles i-misses data-accesses"
//   env MULSTACK=<file> every 32-bit multiply (muls.l, mulu.l) in the ticks, with the
//                       return addresses of the six frames above it, read off the %a6
//                       chain (so build with -fno-omit-frame-pointer): "pc ret1..ret6
//                       count" (profile.py multiplies reads it)
//
// Cycle model: Musashi's 68020 instruction timings assume instructions come from the
// cache and operands over a zero-wait bus. On top of that we count, per instruction:
//   - instruction-cache misses, simulating the 68020's 256-byte cache (64 longwords,
//     direct mapped), and
//   - data accesses (reads and writes, a misaligned long counted once),
// so a memory model (chip RAM, fast RAM) can be applied afterwards.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <array>
#include <elf.h>
#include <map>
#include <string>
#include <vector>

extern "C" {
#include "m68k.h"
}

// ---- memory: 4 KB pages, allocated on first touch ----
static uint8_t * pages[1 << 20];
static inline uint8_t * page(uint32_t a) {
	uint8_t *& p = pages[a >> 12];
	if (!p) p = (uint8_t *)calloc(4096, 1);
	return p;
}
static inline uint8_t rd8(uint32_t a) { return page(a)[a & 4095]; }
static inline void wr8(uint32_t a, uint8_t v) { page(a)[a & 4095] = v; }
static inline uint32_t rd16(uint32_t a) { return (rd8(a) << 8) | rd8(a + 1); }
static inline uint32_t rd32(uint32_t a) { return (rd16(a) << 16) | rd16(a + 2); }
static inline void wr16(uint32_t a, uint32_t v) { wr8(a, v >> 8); wr8(a + 1, v); }
static inline void wr32(uint32_t a, uint32_t v) { wr16(a, v >> 16); wr16(a + 2, v); }

// ---- accounting ----
static uint64_t data_acc = 0, imiss = 0;
static uint32_t icache_tag[64];
static bool icache_valid[64];
static inline void ifetch_long(uint32_t a) {
	uint32_t idx = (a >> 2) & 63, tag = a >> 8;
	if (!icache_valid[idx] || icache_tag[idx] != tag) {
		icache_valid[idx] = true;
		icache_tag[idx] = tag;
		++imiss;
	}
}

extern "C" {
unsigned int m68k_read_memory_8(unsigned int a) { ++data_acc; return rd8(a); }
unsigned int m68k_read_memory_16(unsigned int a) { ++data_acc; return rd16(a); }
unsigned int m68k_read_memory_32(unsigned int a) { ++data_acc; return rd32(a); }
void m68k_write_memory_8(unsigned int a, unsigned int v) { ++data_acc; wr8(a, v); }
void m68k_write_memory_16(unsigned int a, unsigned int v) { ++data_acc; wr16(a, v); }
void m68k_write_memory_32(unsigned int a, unsigned int v) { ++data_acc; wr32(a, v); }
unsigned int m68k_read_immediate_16(unsigned int a) { ifetch_long(a & ~3u); return rd16(a); }
unsigned int m68k_read_immediate_32(unsigned int a) {
	ifetch_long(a & ~3u);
	if (a & 2) ifetch_long((a + 4) & ~3u);
	return rd32(a);
}
unsigned int m68k_read_pcrelative_8(unsigned int a) { ++data_acc; return rd8(a); }
unsigned int m68k_read_pcrelative_16(unsigned int a) { ++data_acc; return rd16(a); }
unsigned int m68k_read_pcrelative_32(unsigned int a) { ++data_acc; return rd32(a); }
unsigned int m68k_read_disassembler_8(unsigned int a) { return rd8(a); }
unsigned int m68k_read_disassembler_16(unsigned int a) { return rd16(a); }
unsigned int m68k_read_disassembler_32(unsigned int a) { return rd32(a); }
}

// ---- process state ----
static uint32_t brk_start, brk_cur, mmap_next = 0x60000000, tp = 0;
static bool exited = false;
static int exit_code = 0;
static uint32_t text_lo, text_hi, tick_mark_addr, stop_mark_addr;
static uint64_t tick_syscalls = 0, tick_fpu = 0, tick_instr = 0;

// profile, per halfword of text: cycles, i-misses, data accesses, executions
struct prof_t { uint64_t cyc, miss, data, n; };
static std::vector<prof_t> prof;
static bool profiling = false;
static int prof_lo = 0, prof_hi = 1 << 30; // PROFILE_TICKS
static uint64_t cyc_base = 0; // cycles from earlier m68k_execute calls
static uint64_t last_cyc = 0, last_miss = 0, last_data = 0;
static uint32_t last_pc = 0;
static bool have_last = false;

struct tick_t { uint64_t cyc, miss, data; };
static std::vector<tick_t> ticks;
static tick_t tick_start;
static int marks = 0;
static uint32_t prev_pc = 0;
static bool mulstack_on = false;
static std::map<std::array<uint32_t, 7>, uint64_t> mulstack;

static inline uint64_t now_cycles() { return cyc_base + m68k_cycles_run(); }

static void do_syscall();

extern "C" void instr_hook(unsigned int pc) {
	uint64_t c = now_cycles();
	// marks - 1 is the update running: the bench marks once before the first
	if (profiling && have_last && last_pc >= text_lo && last_pc < text_hi && marks - 1 >= prof_lo &&
	    marks - 1 <= prof_hi) {
		prof_t & p = prof[(last_pc - text_lo) >> 1];
		p.cyc += c - last_cyc;
		p.miss += imiss - last_miss;
		p.data += data_acc - last_data;
		p.n++;
	}
	last_cyc = c, last_miss = imiss, last_data = data_acc, last_pc = pc, have_last = true;

	if (pc < 0x1000) {
		fprintf(stderr, "emu: jumped to %08x from %08x (exception?)\n", pc, prev_pc);
		exit(2);
	}
	prev_pc = pc;

	if (pc == tick_mark_addr) {
		tick_t t { c, imiss, data_acc };
		if (marks > 0) ticks.push_back({ t.cyc - tick_start.cyc, t.miss - tick_start.miss, t.data - tick_start.data });
		tick_start = t;
		profiling = true;
		++marks;
	}
	if (pc == stop_mark_addr) profiling = false;
	if (profiling && (rd16(pc) & 0xF000) == 0xF000) ++tick_fpu;
	if (profiling) ++tick_instr;
	if (mulstack_on && profiling && (rd16(pc) & 0xFFC0) == 0x4C00) { // muls.l / mulu.l
		std::array<uint32_t, 7> k {};
		k[0] = pc;
		uint32_t fp = m68k_get_reg(nullptr, M68K_REG_A6);
		for (int i = 1; i < 7 && fp >= 0x1000 && fp < 0xF0000000u; ++i) {
			k[i] = rd32(fp + 4);
			fp = rd32(fp);
		}
		++mulstack[k];
	}
	if (rd16(pc) == 0x4E40) { // trap #0
		if (profiling) ++tick_syscalls;
		do_syscall();
		m68k_set_reg(M68K_REG_PC, pc + 2);
		if (exited) m68k_end_timeslice();
	}
}

static uint32_t reg(m68k_register_t r) { return m68k_get_reg(nullptr, r); }

static void do_syscall() {
	// Linux/m68k: the number in d0, arguments in d1-d5 and a0, the result in d0.
	uint32_t nr = reg(M68K_REG_D0), a1 = reg(M68K_REG_D1), a2 = reg(M68K_REG_D2), a3 = reg(M68K_REG_D3);
	int32_t ret = 0;
	switch (nr) {
	case 1: case 247: exited = true; exit_code = (int)a1; break; // exit, exit_group
	case 4: // write
		if (a1 == 1 || a1 == 2) {
			for (uint32_t i = 0; i < a3; ++i) fputc(rd8(a2 + i), a1 == 1 ? stdout : stderr);
		}
		ret = (int32_t)a3;
		break;
	case 146: { // writev
		ret = 0;
		for (uint32_t v = 0; v < a3; ++v) {
			uint32_t base = rd32(a2 + v * 8), len = rd32(a2 + v * 8 + 4);
			for (uint32_t i = 0; i < len; ++i) fputc(rd8(base + i), a1 == 1 ? stdout : stderr);
			ret += len;
		}
		break;
	}
	case 45: // brk
		if (a1 >= brk_start && a1 < 0x50000000) brk_cur = a1;
		ret = (int32_t)brk_cur;
		break;
	case 192: { // mmap2: anonymous only, never freed
		uint32_t len = (a2 + 4095) & ~4095u;
		ret = (int32_t)mmap_next;
		mmap_next += len + 4096;
		break;
	}
	case 91: case 125: case 238: case 175: ret = 0; break; // munmap, mprotect, madvise, sigprocmask
	case 333: ret = (int32_t)tp; break;                     // get_thread_area
	case 334: tp = a1; ret = 0; break;                      // set_thread_area
	case 253: case 20: case 221: ret = 1000; break;         // set_tid_address, getpid, gettid
	case 352: for (uint32_t i = 0; i < a2; ++i) wr8(a1 + i, (uint8_t)(i * 37 + 11)); ret = (int32_t)a2; break; // getrandom
	case 191: wr32(a2, 8 << 20); wr32(a2 + 4, 0xFFFFFFFF); ret = 0; break; // ugetrlimit
	default:
		ret = -38; // ENOSYS: set_robust_list, rseq, statx, readlinkat, ...
	}
	m68k_set_reg(M68K_REG_D0, (uint32_t)ret);
}

int main(int argc, char ** argv) {
	if (argc < 2) { fprintf(stderr, "usage: emu <elf> [args]\n"); return 1; }
	mulstack_on = getenv("MULSTACK") != nullptr;
	if (const char * r = getenv("PROFILE_TICKS")) {
		if (sscanf(r, "%d-%d", &prof_lo, &prof_hi) == 1) prof_hi = prof_lo;
	}
	FILE * f = fopen(argv[1], "rb");
	if (!f) { perror(argv[1]); return 1; }
	std::vector<uint8_t> img;
	{ uint8_t buf[65536]; size_t n; while ((n = fread(buf, 1, sizeof buf, f)) > 0) img.insert(img.end(), buf, buf + n); }
	fclose(f);
	auto be16 = [&](size_t o) { return (uint32_t)(img[o] << 8 | img[o + 1]); };
	auto be32 = [&](size_t o) { return be16(o) << 16 | be16(o + 2); };
	uint32_t entry = be32(24), phoff = be32(28), shoff = be32(32);
	uint32_t phentsize = be16(42), phnum = be16(44), shentsize = be16(46), shnum = be16(48);
	uint32_t phdr_addr = 0, end = 0;
	for (uint32_t i = 0; i < phnum; ++i) {
		size_t o = phoff + i * phentsize;
		uint32_t type = be32(o), off = be32(o + 4), vaddr = be32(o + 8), filesz = be32(o + 16), memsz = be32(o + 20), flags = be32(o + 24);
		if (type == PT_LOAD) {
			for (uint32_t k = 0; k < filesz; ++k) wr8(vaddr + k, img[off + k]);
			for (uint32_t k = filesz; k < memsz; ++k) wr8(vaddr + k, 0);
			if (off == 0) phdr_addr = vaddr + phoff;
			if (vaddr + memsz > end) end = vaddr + memsz;
			if (flags & PF_X) text_lo = vaddr, text_hi = vaddr + memsz;
		}
	}
	brk_start = brk_cur = (end + 4095) & ~4095u;

	// find tick_mark and stop_mark in the symbol table
	for (uint32_t i = 0; i < shnum; ++i) {
		size_t sh = shoff + i * shentsize;
		if (be32(sh + 4) != SHT_SYMTAB) continue;
		uint32_t off = be32(sh + 16), size = be32(sh + 20), link = be32(sh + 24);
		uint32_t stroff = be32(shoff + link * shentsize + 16);
		for (uint32_t s = 0; s < size; s += 16) {
			const char * name = (const char *)&img[stroff + be32(off + s)];
			if (!strcmp(name, "tick_mark")) tick_mark_addr = be32(off + s + 4);
			if (!strcmp(name, "stop_mark")) stop_mark_addr = be32(off + s + 4);
		}
	}
	if (!tick_mark_addr) fprintf(stderr, "emu: no tick_mark symbol; no per-tick numbers\n");
	prof.assign((text_hi - text_lo) / 2 + 1, {});

	// stack: argc, argv, envp, auxv, then strings (glibc's static startup finds the TLS
	// segment through AT_PHDR)
	uint32_t sp = 0xC0000000;
	std::vector<uint32_t> argp;
	for (int i = 1; i < argc; ++i) {
		size_t n = strlen(argv[i]) + 1;
		sp -= n;
		for (size_t k = 0; k < n; ++k) wr8(sp + k, argv[i][k]);
		argp.push_back(sp);
	}
	sp -= 16;
	uint32_t rnd = sp;
	for (int k = 0; k < 16; ++k) wr8(rnd + k, k * 13 + 7);
	sp &= ~15u;
	std::vector<uint32_t> words;
	words.push_back((uint32_t)argp.size());
	for (auto a : argp) words.push_back(a);
	words.push_back(0); // argv end
	words.push_back(0); // envp end
	uint32_t aux[][2] = { { AT_PHDR, phdr_addr }, { AT_PHENT, phentsize }, { AT_PHNUM, phnum }, { AT_PAGESZ, 4096 },
		{ AT_ENTRY, entry }, { AT_UID, 0 }, { AT_EUID, 0 }, { AT_GID, 0 }, { AT_EGID, 0 }, { AT_HWCAP, 0 },
		{ AT_SECURE, 0 }, { AT_RANDOM, rnd }, { AT_NULL, 0 } };
	for (auto & a : aux) words.push_back(a[0]), words.push_back(a[1]);
	sp -= words.size() * 4;
	for (size_t i = 0; i < words.size(); ++i) wr32(sp + i * 4, words[i]);

	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68020);
	m68k_pulse_reset();
	m68k_set_reg(M68K_REG_SR, 0x0000); // user mode
	m68k_set_reg(M68K_REG_USP, sp);
	m68k_set_reg(M68K_REG_SP, sp);
	m68k_set_reg(M68K_REG_PC, entry);

	while (!exited) {
		int ran = m68k_execute(1 << 24);
		cyc_base += ran;
	}
	fflush(stdout);

	if (!ticks.empty()) {
		uint64_t c = 0, m = 0, d = 0, worst = 0;
		for (auto & t : ticks) { c += t.cyc, m += t.miss, d += t.data; if (t.cyc > worst) worst = t.cyc; }
		size_t n = ticks.size();
		fprintf(stderr, "ticks %zu: mean base cycles %.0f (worst %llu), i-misses %.0f, data accesses %.0f, syscalls in ticks %llu, FPU instructions in ticks %llu, instructions per tick %.0f\n", n,
			(double)c / n, (unsigned long long)worst, (double)m / n, (double)d / n, (unsigned long long)tick_syscalls, (unsigned long long)tick_fpu, (double)tick_instr / n);
		if (const char * tf = getenv("TICKS")) {
			FILE * o = fopen(tf, "w");
			for (auto & t : ticks) fprintf(o, "%llu %llu %llu\n", (unsigned long long)t.cyc, (unsigned long long)t.miss, (unsigned long long)t.data);
			fclose(o);
		}
	}
	if (const char * mf = getenv("MULSTACK")) {
		FILE * o = fopen(mf, "w");
		for (auto & kv : mulstack) {
			for (auto a : kv.first) fprintf(o, "%08x ", (unsigned)a);
			fprintf(o, "%llu\n", (unsigned long long)kv.second);
		}
		fclose(o);
	}
	if (const char * pf = getenv("PROFILE")) {
		FILE * o = fopen(pf, "w");
		for (size_t i = 0; i < prof.size(); ++i)
			if (prof[i].n)
				fprintf(o, "%08x %llu %llu %llu %llu\n", (unsigned)(text_lo + i * 2), (unsigned long long)prof[i].cyc,
					(unsigned long long)prof[i].miss, (unsigned long long)prof[i].data, (unsigned long long)prof[i].n);
		fclose(o);
	}
	return exit_code;
}
