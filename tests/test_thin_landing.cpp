// A thin body landing. The corner that lands first stops it and it is spun about that corner
// while its middle goes on down: through the floor, if it is thin, and a mesh or a
// heightfield does not push it back from there. simulator::add_core_point is what stops it.
//
// Throws sword-sized boxes at every angle onto each kind of floor. None may go through, and
// none may come out of its landing with more energy than it fell with, not even one that
// hits hard at a corner and is spun past the angular speed limit (simulator::cap_spin).

#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <vector>

#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>
#include <hop/traceables/trimesh_traceable.h>

using T = double;
using V = hop::vec3<T>;

static V vec(T x, T y, T z) {
	V v;
	v.set(x, y, z);
	return v;
}

enum floor_kind { box_floor, mesh_floor, field_floor };
static const char * floor_names[] = { "box", "mesh", "heightfield" };

static hop::shape<T>::ptr make_floor(floor_kind kind) {
	const int n = 21;
	const T half = 10;
	if (kind == box_floor)
		return std::make_shared<hop::shape<T>>(hop::aa_box<T>(vec(-half, -1, -half), vec(half, 0, half)));
	if (kind == field_floor) {
		std::vector<float> h(n * n, 0.0f);
		auto f = std::make_unique<hop::heightfield_traceable<T>>();
		f->build(n, n, h.data(), vec(1, 1, 1), V());
		return std::make_shared<hop::shape<T>>(std::move(f));
	}
	std::vector<V> verts;
	std::vector<hop::trimesh_traceable<T>::triangle> tris;
	for (int z = 0; z < n; ++z)
		for (int x = 0; x < n; ++x)
			verts.push_back(vec(x - half, 0, z - half));
	for (int z = 0; z + 1 < n; ++z)
		for (int x = 0; x + 1 < n; ++x) {
			const int a = z * n + x, b = a + 1, c = a + n, d = c + 1;
			tris.push_back({ a, c, b });
			tris.push_back({ b, c, d });
		}
	auto m = std::make_unique<hop::trimesh_traceable<T>>();
	m->build(verts.data(), (int)verts.size(), tris.data(), (int)tris.size());
	return std::make_shared<hop::shape<T>>(std::move(m));
}

struct outcome {
	int through = 0;
	T deepest = 0;   // of any corner, metres under the floor
	T gained = 0;    // most energy any drop had over what it began with, as a fraction
};

static outcome drop(floor_kind kind, T thickness, int count, T bounce, T speed) {
	std::mt19937 rng(7);
	auto rnd = [&](T a, T b) { return a + (b - a) * (T)(rng() / 4294967296.0); };
	const V half = vec(0.067, 0.43, thickness / 2);
	const T m = 1, g = 9.8;
	const V inertia = vec(m * (half.y * half.y + half.z * half.z) / 3, m * (half.x * half.x + half.z * half.z) / 3,
	                      m * (half.x * half.x + half.y * half.y) / 3);
	const auto ground = make_floor(kind);
	outcome out;
	for (int i = 0; i < count; ++i) {
		hop::simulator<T> sim;
		hop::simulator_config<T> config;
		config.integrator = hop::integrator_type::improved;
		config.default_contact_mode = hop::contact_mode::speculative;
		config.gravity = vec(0, -g, 0);
		sim.set_config(config);
		auto floor = std::make_shared<hop::solid<T>>();
		floor->add_shape(ground);
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T {});
		sim.add_solid(floor);
		auto s = std::make_shared<hop::solid<T>>();
		s->add_shape(std::make_shared<hop::shape<T>>(hop::aa_box<T>(vec(-half.x, -half.y, -half.z), half)));
		s->set_mass(m);
		s->set_inertia(inertia);
		hop::material<T> stuff = s->get_material();
		stuff.restitution = bounce;
		s->set_material(stuff);
		floor->set_material(stuff);
		s->set_position(vec(rnd(-1, 1), rnd(0.5, 1.2), rnd(-1, 1)));
		hop::quat<T> q;
		V axis = vec(rnd(-1, 1), rnd(-1, 1), rnd(-1, 1));
		hop::normalize(axis);
		hop::set_quat_from_axis_angle(q, axis, rnd(0, 6.28));
		s->set_orientation_from_quat(q);
		s->set_velocity(vec(rnd(-1.5, 1.5), 0.7 - speed, rnd(-1.5, 1.5)));
		if (i % 2)
			s->set_angular_velocity(vec(rnd(-5, 5), rnd(-5, 5), rnd(-5, 5)));
		sim.add_solid(s);
		auto energy = [&] {
			hop::mat3<T> Rt;
			hop::transpose(Rt, s->get_orientation());
			V w, v = s->get_velocity();
			hop::mul(w, Rt, s->get_angular_velocity());
			return m * hop::dot(v, v) / 2 + (w.x * w.x * inertia.x + w.y * w.y * inertia.y + w.z * w.z * inertia.z) / 2 +
			       m * g * s->get_position().y;
		};
		const T began = energy();
		bool lost = false;
		for (int t = 0; t < 240 && !lost; ++t) {
			sim.update(1.0 / 60);
			for (int c = 0; c < 8; ++c) {
				V p;
				hop::mul(p, s->get_orientation(), vec(c & 1 ? half.x : -half.x, c & 2 ? half.y : -half.y, c & 4 ? half.z : -half.z));
				out.deepest = std::fmax(out.deepest, -(p.y + s->get_position().y));
			}
			out.gained = std::fmax(out.gained, energy() / began - 1);
			lost = s->get_position().y < -0.02;
		}
		out.through += lost;
	}
	return out;
}

int main() {
	int failed = 0;
	printf("test_thin_landing:\n");
	const int count = 100;
	for (int kind = box_floor; kind <= field_floor; ++kind)
		for (T thickness : { 0.01, 0.02, 0.08 })
			for (T speed : { 0.0, 6.0 }) {
				const T bounce = speed > 0 ? 0.5 : 0.0;
				const outcome o = drop((floor_kind)kind, thickness, count, bounce, speed);
				const bool ok = o.through == 0 && o.gained < 0.001;
				failed += !ok;
				printf("  %-11s %.0f cm thick, thrown at %.0f m/s, bounce %.1f: %d of %d through; deepest corner %.1f cm; energy +%.1f%% %s\n",
				       floor_names[kind], thickness * 100, speed, bounce, o.through, count, o.deepest * 100, o.gained * 100, ok ? "" : "FAILED");
			}
	return failed != 0;
}
