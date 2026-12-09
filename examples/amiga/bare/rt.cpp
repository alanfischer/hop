// rt.cpp — the little of a C and C++ runtime that hop's bounce scene needs on a bare
// Amiga, in place of glibc: memory functions, a bump allocator, the soft-float helpers
// GCC calls for the scene's setup, and stubs for what libstdc++'s headers reference.
//
// Built with -fno-builtin and -fno-tree-loop-distribute-patterns, so GCC doesn't turn
// these loops back into calls to themselves.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>

#include "softfloat.h"

extern "C" [[noreturn]] void rt_panic(int code);

// --- memory ---

extern "C" void * memcpy(void * d, const void * s, size_t n) {
	auto * dc = static_cast<char *>(d);
	auto * sc = static_cast<const char *>(s);
	if (!((uintptr_t(dc) | uintptr_t(sc)) & 3)) {
		for (; n >= 4; n -= 4, dc += 4, sc += 4) *reinterpret_cast<uint32_t *>(dc) = *reinterpret_cast<const uint32_t *>(sc);
	}
	while (n--) *dc++ = *sc++;
	return d;
}

extern "C" void * memmove(void * d, const void * s, size_t n) {
	auto * dc = static_cast<char *>(d);
	auto * sc = static_cast<const char *>(s);
	if (dc <= sc || dc >= sc + n) return memcpy(d, s, n);
	while (n--) dc[n] = sc[n];
	return d;
}

extern "C" void * memset(void * d, int c, size_t n) {
	auto * dc = static_cast<unsigned char *>(d);
	while (n && (uintptr_t(dc) & 3)) {
		*dc++ = static_cast<unsigned char>(c);
		--n;
	}
	const uint32_t w = 0x01010101u * static_cast<unsigned char>(c);
	for (; n >= 4; n -= 4, dc += 4) *reinterpret_cast<uint32_t *>(dc) = w;
	while (n--) *dc++ = static_cast<unsigned char>(c);
	return d;
}

// --- the heap: a bump allocator. The scene allocates about 40 KB as it's built and a
// few KB more as its vectors grow; nothing is worth giving back. ---

static char * heap_next;
static char * heap_end;

extern "C" void rt_heap(char * begin, char * end) {
	heap_next = begin;
	heap_end = end;
}

extern "C" size_t rt_heap_used(char * begin) { return size_t(heap_next - begin); }

static void * allocate(size_t n) {
	n = (n + 7) & ~size_t(7);
	if (n > size_t(heap_end - heap_next)) rt_panic(1);
	void * p = heap_next;
	heap_next += n;
	return p;
}

void * operator new(size_t n) { return allocate(n); }
void * operator new[](size_t n) { return allocate(n); }
void operator delete(void *) noexcept {}
void operator delete(void *, size_t) noexcept {}
void operator delete[](void *) noexcept {}
void operator delete[](void *, size_t) noexcept {}

// --- soft float (softfloat.h): only the scene's setup calls these ---

static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }

extern "C" float __addsf3(float a, float b) { return u2f(sf::add(f2u(a), f2u(b))); }
extern "C" float __subsf3(float a, float b) { return u2f(sf::add(f2u(a), f2u(b) ^ 0x80000000u)); }
extern "C" float __mulsf3(float a, float b) { return u2f(sf::mul(f2u(a), f2u(b))); }
extern "C" int __ltsf2(float a, float b) { return sf::less(f2u(a), f2u(b)) ? -1 : sf::less(f2u(b), f2u(a)) ? 1 : 0; }
extern "C" int __fixsfsi(float a) { return sf::to_int(f2u(a)); }
extern "C" float __truncdfsf2(double d) {
	uint64_t u;
	memcpy(&u, &d, 8);
	return u2f(sf::from_double(u));
}

// --- what libstdc++'s headers and GCC reference ---

namespace std {
void __throw_length_error(const char *) { rt_panic(2); }
void __throw_bad_array_new_length() { rt_panic(2); }
void __throw_bad_alloc() { rt_panic(2); }
bool _Sp_make_shared_tag::_S_eq(const type_info & ti) noexcept { return &ti == &_S_ti(); }
} // namespace std

extern "C" {
char __libc_single_threaded = 1; // shared_ptr counts without atomics
void * __dso_handle = nullptr;
int __cxa_atexit(void (*)(void *), void *, void *) { return 0; } // nothing is ever torn down
void __cxa_pure_virtual() { rt_panic(3); }
void __assert_fail(const char *, const char *, unsigned, const char *) { rt_panic(4); }
void abort() { rt_panic(5); }
}
