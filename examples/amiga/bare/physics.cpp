// physics.cpp — the bounce scene (scenes::build_bounce) on hop's full simulator in fixed8,
// positions and rotation both. See physics.h.

#include "physics.h"

#include <cstring>

#include "scenes.h"

namespace {

using T = hop::fixed8;
using Sim = hop::simulator<T>;

Sim * sim;
scenes::scene<Sim> * sc;

} // namespace

void physics_init() {
	sim = new Sim;
	sc = new scenes::scene<Sim>(scenes::build_bounce(*sim));
}

void physics_tick() { sim->update(T::from_raw(tick_raw)); }

void physics_poses(pose * out) {
	for (int i = 0; i < n_bodies; ++i) {
		const auto & s = *sc->bodies[sc->first_dynamic + i];
		const auto & p = s.get_position();
		const auto & q = s.get_orientation();
		out[i].p[0] = p.x.raw;
		out[i].p[1] = p.y.raw;
		out[i].p[2] = p.z.raw;
		for (int k = 0; k < 9; ++k) out[i].r[k] = q.data[k].raw;
	}
}

namespace {

// FNV-1a of n bytes at p, two at a time, each 16-bit raw value little-endian.
uint64_t hash_words(uint64_t h, const void * p, size_t n) {
	for (size_t i = 0; i < n; i += 2) {
		uint16_t x;
		memcpy(&x, static_cast<const char *>(p) + i, 2);
		const unsigned char b[2] = { (unsigned char)x, (unsigned char)(x >> 8) };
		h = scenes::fnv(h, b, 2);
	}
	return h;
}

} // namespace

// m68k_bench's hash: every body's position and orientation, each scalar's raw value
// little-endian.
uint64_t physics_hash() {
	uint64_t h = scenes::fnv_basis;
	for (auto & b : sc->bodies) {
		auto p = b->get_position();
		auto q = b->get_orientation();
		h = hash_words(h, &p, sizeof p);
		h = hash_words(h, &q, sizeof q);
	}
	return h;
}
