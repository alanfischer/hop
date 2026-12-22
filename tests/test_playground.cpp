// The web playground's world (web/playground.h) on both engines: every scene runs in every
// scalar the page offers, and grabbing, dragging, letting go and throwing work in each.
#include <cmath>
#include <cstdio>
#include <memory>

#include "../web/playground.h"

static int failures = 0;
#define CHECK(c)                                                       \
	do {                                                               \
		if (!(c)) {                                                    \
			std::printf("FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); \
			++failures;                                                \
		}                                                              \
	} while (0)

using D3 = hop::vec3<double>;

template <typename W> static D3 at(const W & w, int i) { return hop::vec3_cast<double>(w.sc.bodies[i]->get_position()); }

template <typename Sim> static void run(const char * engine) {
	using T = typename Sim::scalar_type;
	for (int scene = 0; scene < 6; ++scene) {
		const auto world = std::make_unique<playground::world<Sim>>(scene);
		auto & w = *world;
		const int n = static_cast<int>(w.sc.bodies.size());
		for (const auto & b : w.sc.bodies)
			CHECK(b); // lite had room for it
		const size_t links = w.constraints().size();
		CHECK(links == (scene == playground::bounce ? 4u : 0u));
		// The pile's 216 bodies take most of the time, in a sanitized build above all.
		const int brief = scene == playground::pile ? 8 : 1;
		w.step(64 / brief);

		// A body dragged 2 m up (the room's box, or the last body) and let go.
		const int body = scene == playground::bounce ? w.sc.first_dynamic : n - 1;
		const D3 from = at(w, body);
		CHECK(!w.grab(-1, from) && (w.sc.first_dynamic == 0 || !w.grab(0, from))); // nothing, or a fixed body
		CHECK(w.grab(body, from));
		CHECK(w.constraints().size() == links + 1);
		const D3 to(from.x, from.y, from.z + 1);
		w.drag(to);
		w.step(128 / brief);
		if (scene == playground::spinners) // nothing else pulls on it: it follows the hand
			CHECK(hop::length(at(w, body) - to) < 0.1);
		w.release();
		w.release(); // twice is once
		CHECK(w.constraints().size() == links);

		CHECK(!w.sc.pad == (scene != playground::bounce));

		// More balls than there is room for: the oldest are thrown again.
		for (int i = 0; i < playground::max_balls + 3; ++i) {
			const int ball = w.throw_ball({ 0, 0, 4 }, { 1, i * 0.1 - 1, 0 }, 22);
			CHECK(ball == n + i % playground::max_balls && w.sc.bodies[ball]);
			w.step(brief == 1 ? 2 : 1);
		}
		w.grab(n, at(w, n)); // held as it is thrown again: let go of
		for (int i = 0; i < playground::max_balls; ++i)
			w.throw_ball({ 0, 0, 4 }, { 1, 0, 0 }, 5);
		CHECK(w.held == -1);
		w.step(256 / brief);

		int parked = 0;
		double far = 0;
		for (size_t i = w.sc.first_dynamic; i < w.sc.bodies.size(); ++i) {
			const D3 p = at(w, static_cast<int>(i));
			far = std::fmax(far, std::fmax(std::fabs(p.x), std::fmax(std::fabs(p.y), std::fabs(p.z))));
			if (w.beyond_reach(*w.sc.bodies[i])) {
				CHECK(!w.sc.bodies[i]->active());
				++parked;
			}
		}
		CHECK(far < playground::reach + 5); // parked where it left, not gone
		std::printf("  %-9s %-8s %-9s %3d bodies, %d parked, furthest %.1f m\n", engine, ex::scalar_name<T>(),
		            playground::scene_names[scene], static_cast<int>(w.sc.bodies.size()), parked, far);
	}
}

// The bounce room's pad: a ball dropped on it touches it, one dropped beside it doesn't.
template <typename Sim> static void check_pad() {
	const auto world = std::make_unique<playground::world<Sim>>(playground::bounce);
	auto & w = *world;
	for (int i = w.sc.first_dynamic; i < static_cast<int>(w.sc.bodies.size()); ++i)
		w.sc.bodies[i]->set_position(scenes::v3<typename Sim::scalar_type>(2, 2, 4)); // out of the way
	const int on = w.throw_ball({ -1.7, -1.7, 1 }, { 0, 0, -1 }, 2), beside = w.throw_ball({ 1.5, -1.7, 1 }, { 0, 0, -1 }, 2);
	w.step(1);
	CHECK(!w.on_pad[on] && !w.on_pad[beside]);
	w.step(24); // both reach the floor
	CHECK(w.on_pad[on] && !w.on_pad[beside]);
}

template <typename T> static void both() {
	check_pad<hop::simulator<T>>();
	check_pad<playground::lite_simulator<T>>();
	run<hop::simulator<T>>("hop");
	run<playground::lite_simulator<T>>("hop::lite");
}

int main() {
	both<float>();
	both<hop::fixed16>();
	both<hop::fixed8>();
	if (failures) {
		std::printf("%d check(s) failed.\n", failures);
		return 1;
	}
	std::printf("All playground tests passed.\n");
	return 0;
}
