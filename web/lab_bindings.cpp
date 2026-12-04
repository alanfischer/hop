// lab_bindings.cpp — the scenes of examples/scenes.h in any built position/rotation
// scalar pairing, for the browser (web/lab.html). Build with web/build_lab.sh.
//
//   const w = new Module.World(scene, position, rotation); // indices, see below
//   w.step(n);                  // n ticks of 1/64 s
//   w.shapes();                 // [{body, kind, a: [..], b: [..], r}] once
//   w.state();                  // Float32Array, 7 per body: x y z, qx qy qz qw
//   Module.report(position, rotation) // headless metrics, as examples/headless_scalars
//
// Scalars: 0 double, 1 float, 2 fixed32, 3 fixed16, 4 fixed12, 5 fixed8.
// Scenes:  0 bounce, 1 tumble, 2 turntable, 3 spinners.

#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <hop/hop.h>
#include <cmath>
#include <memory>

#include "scenes.h"

using emscripten::val;

namespace {

constexpr double dt_s = 1.0 / 64;

template <typename X> double D(X v) { return hop::detail::to_double(v); }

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
	std::vector<float> buf;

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
		auto & b = const_cast<std::vector<float> &>(buf);
		for (size_t i = 0; i < sc.bodies.size(); ++i) {
			const auto & s = *sc.bodies[i];
			const auto & p = s.get_position();
			const auto & q = s.get_orientation_quat();
			float * o = &b[i * 7];
			o[0] = (float)D(p.x); o[1] = (float)D(p.y); o[2] = (float)D(p.z);
			o[3] = (float)D(q.x); o[4] = (float)D(q.y); o[5] = (float)D(q.z); o[6] = (float)D(q.w);
		}
		return val(emscripten::typed_memory_view(b.size(), b.data()));
	}

	// Kinetic + rotational + gravitational energy of the dynamic bodies.
	double energy() const override {
		double e = 0;
		for (size_t i = sc.first_dynamic; i < sc.bodies.size(); ++i) {
			const auto & s = *sc.bodies[i];
			if (s.has_infinite_mass())
				continue;
			const double m = D(s.get_mass());
			const auto & v = s.get_velocity();
			const auto & w = s.get_angular_velocity();
			const auto & I = s.get_inertia();
			const auto & R = s.get_orientation();
			double wb[3];
			for (int c = 0; c < 3; ++c)
				wb[c] = D(R.at(0, c)) * D(w.x) + D(R.at(1, c)) * D(w.y) + D(R.at(2, c)) * D(w.z);
			e += 0.5 * m * (D(v.x) * D(v.x) + D(v.y) * D(v.y) + D(v.z) * D(v.z));
			e += 0.5 * (D(I.x) * wb[0] * wb[0] + D(I.y) * wb[1] * wb[1] + D(I.z) * wb[2] * wb[2]);
			e += m * -D(sim.get_gravity().z) * D(s.get_position().z);
		}
		return e;
	}
};

template <typename F> auto with_pair(int p, int r, F && f) {
	using namespace hop;
	// The pairings the examples build: same type, or a rotation scalar at least as precise.
	auto tag = [](auto x) { return x; };
	(void)tag;
	switch (p * 10 + r) {
	case 0: return f(double {}, double {});
	case 11: return f(float {}, float {});
	case 10: return f(float {}, double {});
	case 22: return f(fixed32 {}, fixed32 {});
	case 33: return f(fixed16 {}, fixed16 {});
	case 32: return f(fixed16 {}, fixed32 {});
	case 44: return f(fixed12 {}, fixed12 {});
	case 43: return f(fixed12 {}, fixed16 {});
	case 42: return f(fixed12 {}, fixed32 {});
	case 55: return f(fixed8 {}, fixed8 {});
	case 54: return f(fixed8 {}, fixed12 {});
	case 53: return f(fixed8 {}, fixed16 {});
	case 52: return f(fixed8 {}, fixed32 {});
	default: return f(double {}, double {});
	}
}

bool built(int p, int r) {
	switch (p * 10 + r) {
	case 0: case 11: case 10: case 22: case 33: case 32: case 44: case 43: case 42: case 55: case 54: case 53: case 52: return true;
	default: return false;
	}
}

} // namespace

class World {
	std::unique_ptr<world_base> w_;

public:
	World(int scene, int position, int rotation) {
		w_ = with_pair(position, rotation, [&](auto t, auto q) -> std::unique_ptr<world_base> {
			return std::make_unique<world<decltype(t), decltype(q)>>(scene);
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
	return with_pair(position, rotation, [&](auto t, auto q) {
		using T = decltype(t);
		using Q = decltype(q);
		using Sim = hop::simulator<T, Q>;
		val o = val::object();
		const T dt = scenes::num<T>(dt_s);
		{
			Sim sim { hop::vec3<T>() };
			auto sc = scenes::build_spinners(sim);
			auto & cube = *sc.bodies[0];
			auto & handle = *sc.bodies[1];
			const double rate0 = 1.92; // |(0.96, 1.2, 1.28)|
			hop::quat<double> ref;
			double worst = 0, flip = -1;
			for (int i = 0; i < 64 * 60; ++i) {
				const auto w = cube.get_angular_velocity();
				sim.update(dt);
				const double wx = D(w.x), wy = D(w.y), wz = D(w.z), wl = std::sqrt(wx * wx + wy * wy + wz * wz);
				if (wl > 0) {
					hop::quat<double> dq, nq;
					hop::set_quat_from_axis_angle(dq, hop::vec3<double>(wx / wl, wy / wl, wz / wl), wl * dt_s);
					hop::mul(nq, dq, ref);
					ref = nq;
				}
				const auto & cq = cube.get_orientation_quat();
				hop::quat<double> got(D(cq.x), D(cq.y), D(cq.z), D(cq.w));
				hop::normalize(got);
				const double d = std::fabs(got.x * ref.x + got.y * ref.y + got.z * ref.z + got.w * ref.w);
				worst = std::fmax(worst, 2 * std::acos(std::fmin(1.0, d)) * 180 / M_PI);
				if (flip < 0 && i < 64 * 30) {
					const auto & hq = handle.get_orientation_quat();
					hop::quat<double> h(D(hq.x), D(hq.y), D(hq.z), D(hq.w));
					hop::normalize(h);
					const double zz = 1 - 2 * (h.x * h.x + h.y * h.y); // body z · world z
					if (zz < 0)
						flip = (i + 1) * dt_s;
				}
			}
			const auto w = cube.get_angular_velocity();
			o.set("spin", worst);
			o.set("rate", std::sqrt(D(w.x) * D(w.x) + D(w.y) * D(w.y) + D(w.z) * D(w.z)) / rate0);
			o.set("flip", flip);
		}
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
