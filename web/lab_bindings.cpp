// lab_bindings.cpp — the scenes of examples/scenes.h in any built position/rotation
// scalar pairing, for the browser (web/lab.html). Build with web/build_lab.sh.
//
//   const w = new Module.World(scene, position, rotation); // indices, see below
//   w.step(n);                  // n ticks of 1/64 s
//   w.shapes();                 // [{body, kind, a: [..], b: [..], r}] once
//   w.state();                  // Float32Array, 7 per body: x y z, qx qy qz qw
//   Module.report(position, rotation) // spin measures, as examples/headless_scalars
//   Module.built(kind)          // whether a scalar is in this build
//
// Scalars are ex::scalar_kind (examples/example_common.h): 0 float, 1 double,
// 2 fixed8, 3 fixed12, 4 fixed16, 5 fixed32. Like the examples, the lab builds every
// pairing of float, fixed16 and fixed8, and of all six with -DHOP_EXAMPLES_ALL_SCALARS.
// Scenes: 0 bounce, 1 tumble, 2 turntable, 3 spinners.

#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <hop/hop.h>
#include <cmath>
#include <memory>

#include "scenes.h"

using emscripten::val;

namespace {

constexpr double dt_s = 1.0 / 64;

template <typename X> double D(X v) { return hop::scalar_cast<double>(v); }

struct world_base {
	virtual ~world_base() = default;
	virtual void step(int n) = 0;
	virtual val shapes() const = 0;
	virtual val state() const = 0;
	virtual double energy() const = 0;
	double time = 0;
};

template <typename T, typename Q> struct world : world_base {
	using Sim = hop::simulator<T, Q>;
	Sim sim;
	scenes::scene<Sim> sc;
	mutable std::vector<float> buf; // state()'s output, viewed in place by JavaScript

	explicit world(int scene) {
		switch (scene) {
		case 1: sc = scenes::build_tumble(sim); break;
		case 2: sc = scenes::build_turntable(sim); break;
		case 3: sc = scenes::build_spinners(sim); break;
		default: sc = scenes::build_bounce(sim); break;
		}
		buf.resize(sc.bodies.size() * 7);
	}

	void step(int n) override {
		const T dt = scenes::num<T>(dt_s);
		for (int i = 0; i < n; ++i)
			sim.update(dt);
		time += n * dt_s;
	}

	static val arr(std::initializer_list<double> v) {
		val a = val::array();
		for (double x : v)
			a.call<void>("push", x);
		return a;
	}

	val shapes() const override {
		val out = val::array();
		for (size_t i = 0; i < sc.bodies.size(); ++i) {
			const auto & b = sc.bodies[i];
			for (const auto & sh : b->get_shapes()) {
				val o = val::object();
				o.set("body", static_cast<int>(i));
				o.set("fixed", b->has_infinite_mass());
				switch (sh->get_type()) {
				case hop::shape_type::box: {
					const auto & bx = sh->get_box();
					o.set("kind", std::string("box"));
					o.set("a", arr({ D(bx.mins.x), D(bx.mins.y), D(bx.mins.z) }));
					o.set("b", arr({ D(bx.maxs.x), D(bx.maxs.y), D(bx.maxs.z) }));
					break;
				}
				case hop::shape_type::sphere: {
					const auto & s = sh->get_sphere();
					o.set("kind", std::string("sphere"));
					o.set("a", arr({ D(s.origin.x), D(s.origin.y), D(s.origin.z) }));
					o.set("r", D(s.radius));
					break;
				}
				case hop::shape_type::capsule: {
					const auto & c = sh->get_capsule();
					o.set("kind", std::string("capsule"));
					o.set("a", arr({ D(c.origin.x), D(c.origin.y), D(c.origin.z) }));
					o.set("b", arr({ D(c.direction.x), D(c.direction.y), D(c.direction.z) }));
					o.set("r", D(c.radius));
					break;
				}
				case hop::shape_type::convex_solid: {
					// The scenes' only convex is the octahedron: report its vertex radius.
					const auto & cs = sh->get_convex_solid();
					o.set("kind", std::string("octahedron"));
					o.set("r", cs.planes.empty() ? 0.5 : D(cs.planes[0].distance) * std::sqrt(3.0));
					break;
				}
				default: continue;
				}
				out.call<void>("push", o);
			}
		}
		return out;
	}

	val state() const override {
		for (size_t i = 0; i < sc.bodies.size(); ++i) {
			const auto & s = *sc.bodies[i];
			const auto & p = s.get_position();
			const auto & q = s.get_orientation_quat();
			float * o = &buf[i * 7];
			o[0] = (float)D(p.x); o[1] = (float)D(p.y); o[2] = (float)D(p.z);
			o[3] = (float)D(q.x); o[4] = (float)D(q.y); o[5] = (float)D(q.z); o[6] = (float)D(q.w);
		}
		return val(emscripten::typed_memory_view(buf.size(), buf.data()));
	}

	// Kinetic + rotational + gravitational energy of the dynamic bodies.
	double energy() const override {
		double e = 0;
		for (size_t i = sc.first_dynamic; i < sc.bodies.size(); ++i)
			e += scenes::energy(*sc.bodies[i], -D(sim.get_gravity().z));
		return e;
	}
};

} // namespace

// A pairing from JavaScript's scalar indices; one that isn't built runs float.
ex::scalar_pair pair(int position, int rotation) { return { ex::scalar_kind(position), ex::scalar_kind(rotation) }; }

bool built(int kind) { return ex::scalar_built(ex::scalar_kind(kind)); }

class World {
	std::unique_ptr<world_base> w_;

public:
	World(int scene, int position, int rotation) {
		w_ = ex::with_scalars(pair(position, rotation), [&](auto t, auto q) -> std::unique_ptr<world_base> {
			return std::make_unique<world<typename decltype(t)::type, typename decltype(q)::type>>(scene);
		});
	}
	void step(int n) { w_->step(n); }
	val shapes() const { return w_->shapes(); }
	val state() const { return w_->state(); }
	double energy() const { return w_->energy(); }
	double time() const { return w_->time; }
};

// The free-spin and T-handle measures for one pairing, against double:
//   spin: worst orientation error (degrees) of a cube spun freely for 60 s, against the
//         exact rotation by the ω it held each tick
//   rate: that cube's spin rate after 60 s over its start
//   flip: seconds until the T-handle first turns over (its z axis passes through
//         horizontal), or -1 if it never does in 30 s
val report(int position, int rotation) {
	return ex::with_scalars(pair(position, rotation), [&](auto t, auto q) {
		using T = typename decltype(t)::type;
		using Sim = hop::simulator<T, typename decltype(q)::type>;
		const T dt = scenes::num<T>(dt_s);
		const int per_second = static_cast<int>(1 / dt_s);
		Sim sim { hop::vec3<T>() };
		auto sc = scenes::build_spinners(sim);
		auto & cube = *sc.bodies[0];
		auto & handle = *sc.bodies[1];
		const double rate0 = hop::length(hop::vec3_cast<double>(cube.get_angular_velocity()));
		scenes::spin_reference ref;
		double worst = 0, flip = -1;
		for (int i = 0; i < 60 * per_second; ++i) {
			ref.step(hop::vec3_cast<double>(cube.get_angular_velocity()), dt_s);
			sim.update(dt);
			worst = std::fmax(worst, scenes::angle_deg(scenes::orientation(cube), ref.q));
			if (flip < 0 && i < 30 * per_second) {
				const hop::quat<double> h = scenes::orientation(handle);
				if (1 - 2 * (h.x * h.x + h.y * h.y) < 0) // body z · world z
					flip = (i + 1) * dt_s;
			}
		}
		val o = val::object();
		o.set("spin", worst);
		o.set("rate", hop::length(hop::vec3_cast<double>(cube.get_angular_velocity())) / rate0);
		o.set("flip", flip);
		return o;
	});
}

EMSCRIPTEN_BINDINGS(hop_lab) {
	emscripten::class_<World>("World")
	    .constructor<int, int, int>()
	    .function("step", &World::step)
	    .function("shapes", &World::shapes)
	    .function("state", &World::state)
	    .function("energy", &World::energy)
	    .function("time", &World::time);
	emscripten::function("report", &report);
	emscripten::function("built", &built);
}
