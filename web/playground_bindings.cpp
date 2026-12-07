// playground_bindings.cpp — web/playground.h for JavaScript (web/index.html). Built
// by CMake with -DHOP_BUILD_WEB=ON under emcmake (see README.md).
//
//   const p = new Module.Playground(scene, position, rotation);
//   p.step(n);                // n ticks of 1/64 s
//   p.count();                // bodies so far; thrown balls add to it
//   p.shapes(from);           // [{body, fixed, kind, a: [..], b: [..], r, points: [..]}]
//                             // for bodies from `from` on
//   p.state();                // Float32Array, 9 per body: x y z, qx qy qz qw, speed, awake
//   p.lines();                // Float32Array, 7 per constraint: ax ay az, bx by bz, spring
//   p.throwBall(ox, oy, oz, dx, dy, dz, speed); // its body index
//   p.grab(body, x, y, z);    // hang body by that world point; false if it can't be held
//   p.drag(x, y, z); p.release();
//   Module.sceneNames(); Module.built(kind);
//
// Scenes are playground::scene_id. Scalars are ex::scalar_kind (examples/
// example_common.h): 0 float, 1 double, 2 fixed8, 3 fixed12, 4 fixed16, 5 fixed32.
// Like the examples, it builds every pairing of float, fixed16 and fixed8, and of all
// six with -DHOP_EXAMPLES_ALL_SCALARS.

#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <memory>
#include <string>
#include <vector>

#include "playground.h"

using emscripten::val;

namespace {

template <typename X> double D(X v) { return hop::scalar_cast<double>(v); }
hop::vec3<double> V(double x, double y, double z) { return { x, y, z }; }

val arr(std::initializer_list<double> v) {
	val a = val::array();
	for (double x : v)
		a.call<void>("push", x);
	return a;
}

struct base {
	virtual ~base() = default;
	virtual void step(int n) = 0;
	virtual int count() const = 0;
	virtual val shapes(int from) const = 0;
	virtual val state() const = 0;
	virtual val lines() const = 0;
	virtual int throw_ball(hop::vec3<double> from, hop::vec3<double> dir, double speed) = 0;
	virtual bool grab(int body, hop::vec3<double> at) = 0;
	virtual void drag(hop::vec3<double> to) = 0;
	virtual void release() = 0;
	virtual double time() const = 0;
};

template <typename T, typename Q> struct typed : base {
	playground::world<T, Q> w;
	mutable std::vector<float> state_buf, line_buf; // viewed in place by JavaScript

	explicit typed(int scene) : w(scene) {}

	void step(int n) override { w.step(n); }
	int count() const override { return static_cast<int>(w.bodies.size()); }

	val shapes(int from) const override {
		val out = val::array();
		for (int i = from; i < count(); ++i) {
			const auto & b = *w.bodies[i];
			for (const auto & sh : b.get_shapes()) {
				val o = val::object();
				o.set("body", i);
				o.set("fixed", b.has_infinite_mass());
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
					// The corners, for the page to hull: hop caches them, once per plane triple.
					const auto & cs = sh->get_convex_solid();
					hop::ensure_vertices(cs);
					val pts = val::array();
					for (const auto & v : cs.vertices)
						for (double x : { D(v.x), D(v.y), D(v.z) })
							pts.call<void>("push", x);
					o.set("kind", std::string("convex"));
					o.set("points", pts);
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
		state_buf.resize(w.bodies.size() * 9);
		for (size_t i = 0; i < w.bodies.size(); ++i) {
			const auto & s = *w.bodies[i];
			const auto & p = s.get_position();
			const auto & q = s.get_orientation_quat();
			float * o = &state_buf[i * 9];
			o[0] = (float)D(p.x); o[1] = (float)D(p.y); o[2] = (float)D(p.z);
			o[3] = (float)D(q.x); o[4] = (float)D(q.y); o[5] = (float)D(q.z); o[6] = (float)D(q.w);
			o[7] = (float)hop::length(hop::vec3_cast<double>(s.get_velocity()));
			o[8] = s.active() ? 1.f : 0.f;
		}
		return val(emscripten::typed_memory_view(state_buf.size(), state_buf.data()));
	}

	// Each constraint between its anchors, as view::draw_constraints draws them.
	val lines() const override {
		const auto & cs = w.sim.get_constraints();
		line_buf.resize(cs.size() * 7);
		auto anchor = [](const hop::solid<T, Q> & s, const hop::vec3<T> & local) {
			hop::mat3<double> R;
			hop::set_mat3_from_quat(R, scenes::orientation(s));
			hop::vec3<double> out;
			hop::mul(out, R, hop::vec3_cast<double>(local));
			hop::add(out, hop::vec3_cast<double>(s.get_position()));
			return out;
		};
		for (size_t i = 0; i < cs.size(); ++i) {
			const auto & c = *cs[i];
			const hop::vec3<double> a = anchor(*c.get_start_solid(), c.get_local_anchor_a());
			const hop::vec3<double> b = c.get_end_solid() ? anchor(*c.get_end_solid(), c.get_local_anchor_b())
			                                              : hop::vec3_cast<double>(c.get_end_point());
			float * o = &line_buf[i * 7];
			o[0] = (float)a.x; o[1] = (float)a.y; o[2] = (float)a.z;
			o[3] = (float)b.x; o[4] = (float)b.y; o[5] = (float)b.z;
			o[6] = c.get_type() == hop::constraint<T, Q>::type::spring ? 1.f : 0.f;
		}
		return val(emscripten::typed_memory_view(line_buf.size(), line_buf.data()));
	}

	int throw_ball(hop::vec3<double> from, hop::vec3<double> dir, double speed) override {
		return w.throw_ball(from, dir, speed);
	}
	bool grab(int body, hop::vec3<double> at) override { return w.grab(body, at); }
	void drag(hop::vec3<double> to) override { w.drag(to); }
	void release() override { w.release(); }
	double time() const override { return w.time; }
};

} // namespace

class Playground {
	std::unique_ptr<base> p_;

public:
	// A pairing from JavaScript's scalar indices; one that isn't built runs float.
	Playground(int scene, int position, int rotation) {
		p_ = ex::with_scalars({ ex::scalar_kind(position), ex::scalar_kind(rotation) }, [&](auto t, auto q) -> std::unique_ptr<base> {
			return std::make_unique<typed<typename decltype(t)::type, typename decltype(q)::type>>(scene);
		});
	}
	void step(int n) { p_->step(n); }
	int count() const { return p_->count(); }
	val shapes(int from) const { return p_->shapes(from); }
	val state() const { return p_->state(); }
	val lines() const { return p_->lines(); }
	int throwBall(double ox, double oy, double oz, double dx, double dy, double dz, double speed) {
		return p_->throw_ball(V(ox, oy, oz), V(dx, dy, dz), speed);
	}
	bool grab(int body, double x, double y, double z) { return p_->grab(body, V(x, y, z)); }
	void drag(double x, double y, double z) { p_->drag(V(x, y, z)); }
	void release() { p_->release(); }
	double time() const { return p_->time(); }
};

val scene_names() {
	val a = val::array();
	for (const char * n : playground::scene_names)
		a.call<void>("push", std::string(n));
	return a;
}

bool built(int kind) { return ex::scalar_built(ex::scalar_kind(kind)); }

EMSCRIPTEN_BINDINGS(hop_playground) {
	emscripten::class_<Playground>("Playground")
	    .constructor<int, int, int>()
	    .function("step", &Playground::step)
	    .function("count", &Playground::count)
	    .function("shapes", &Playground::shapes)
	    .function("state", &Playground::state)
	    .function("lines", &Playground::lines)
	    .function("throwBall", &Playground::throwBall)
	    .function("grab", &Playground::grab)
	    .function("drag", &Playground::drag)
	    .function("release", &Playground::release)
	    .function("time", &Playground::time);
	emscripten::function("sceneNames", &scene_names);
	emscripten::function("built", &built);
}
