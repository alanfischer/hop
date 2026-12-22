// playground_bindings.cpp — web/playground.h for JavaScript (web/index.html). Built
// by CMake with -DHOP_BUILD_WEB=ON under emcmake (see README.md).
//
//   const p = new Module.Playground(engine, scene, position, rotation, mode);
//   p.step(n);                // n ticks of 1/64 s
//   p.shapes(from);           // [{body, fixed, kind, a: [..], b: [..], r, points: [..]}]
//                             // for bodies from `from` on
//   p.pad();                  // the trigger pad, {kind, a, b, at: [..]}, or null
//   p.state();                // Float32Array, 10 per body: x y z, qx qy qz qw, parked, awake,
//                             // on the pad during the last step()
//   p.lines();                // Float32Array, 7 per constraint: ax ay az, bx by bz, spring
//   p.throwBall(ox, oy, oz, dx, dy, dz, speed); // its body index
//   p.grab(body, x, y, z);    // hang body by that world point; false if it can't be held
//   p.drag(x, y, z); p.release(); p.time();
//   Module.engineNames(); Module.sceneNames(); Module.modeNames(); Module.built(kind);
//
// Engines are playground::engine_id: 0 hop::simulator, 1 hop::lite::simulator, which has no
// rotation or contact modes and ignores those two. Scenes are playground::scene_id; modes
// index playground::modes (0 speculative, 1 sweep_slide). Scalars are ex::scalar_kind (examples/example_common.h): 0 float,
// 1 double, 2 fixed8, 3 fixed12, 4 fixed16, 5 fixed32.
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

template <typename X> val vec(const hop::vec3<X> & v) {
	val a = val::array();
	a.call<void>("push", ex::dbl(v.x), ex::dbl(v.y), ex::dbl(v.z));
	return a;
}

// The page's view of a world, whatever its scalars.
struct playground_base {
	virtual ~playground_base() = default;
	virtual void step(int n) = 0;
	virtual val shapes(int from) const = 0;
	virtual val pad() const = 0;
	virtual val state() const = 0;
	virtual val lines() = 0;
	virtual int throwBall(double ox, double oy, double oz, double dx, double dy, double dz, double speed) = 0;
	virtual bool grab(int body, double x, double y, double z) = 0;
	virtual void drag(double x, double y, double z) = 0;
	virtual void release() = 0;
	virtual double time() const = 0;
};

// A rounded box, a lite body's one shape, as shapes() gives it.
template <typename T> void describe(val & o, const hop::rounded_box<T> & c) {
	const auto h = hop::vec3_cast<double>(c.half);
	const double r = ex::dbl(c.radius);
	if (r == 0) {
		o.set("kind", std::string("box"));
		o.set("a", vec(hop::vec3<double>(-h.x, -h.y, -h.z)));
		o.set("b", vec(h));
	} else if (hop::length(h) == 0) {
		o.set("kind", std::string("sphere"));
		o.set("a", vec(h));
		o.set("r", r);
	} else {
		o.set("kind", std::string("capsule"));
		o.set("a", vec(hop::vec3<double>(-h.x, -h.y, -h.z)));
		o.set("b", vec(hop::vec3<double>(2 * h.x, 2 * h.y, 2 * h.z)));
		o.set("r", r);
	}
}

template <typename Sim> struct typed : playground_base {
	playground::world<Sim> w;
	mutable std::vector<float> state_buf, line_buf; // viewed in place by JavaScript

	typed(int scene, int mode) : w(scene, mode) {}

	void step(int n) override { w.step(n); }

	val shapes(int from) const override {
		val out = val::array();
		for (int i = from; i < static_cast<int>(w.sc.bodies.size()); ++i) {
			const auto & b = *w.sc.bodies[i];
			if constexpr (!Sim::has_rotation) { // lite
				val o = val::object();
				o.set("body", i);
				o.set("fixed", b.has_infinite_mass());
				describe(o, b.get_rounded_box());
				out.call<void>("push", o);
			} else for (const auto & sh : b.get_shapes()) {
				val o = val::object();
				o.set("body", i);
				o.set("fixed", b.has_infinite_mass());
				switch (sh->get_type()) {
				case hop::shape_type::box:
					o.set("kind", std::string("box"));
					o.set("a", vec(sh->get_box().mins));
					o.set("b", vec(sh->get_box().maxs));
					break;
				case hop::shape_type::sphere:
					o.set("kind", std::string("sphere"));
					o.set("a", vec(sh->get_sphere().origin));
					o.set("r", ex::dbl(sh->get_sphere().radius));
					break;
				case hop::shape_type::capsule:
					o.set("kind", std::string("capsule"));
					o.set("a", vec(sh->get_capsule().origin));
					o.set("b", vec(sh->get_capsule().direction));
					o.set("r", ex::dbl(sh->get_capsule().radius));
					break;
				case hop::shape_type::convex_solid: {
					// The corners, for the page to hull: hop caches them, once per plane triple.
					const auto & cs = sh->get_convex_solid();
					hop::ensure_vertices(cs);
					val pts = val::array();
					for (const auto & v : cs.vertices)
						pts.call<void>("push", ex::dbl(v.x), ex::dbl(v.y), ex::dbl(v.z));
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

	val pad() const override {
		if (!w.sc.pad)
			return val::null();
		val o = val::object();
		describe(o, w.sc.pad->get_rounded_box());
		o.set("at", vec(w.sc.pad->get_position()));
		return o;
	}

	val state() const override {
		state_buf.resize(w.sc.bodies.size() * 10);
		for (size_t i = 0; i < w.sc.bodies.size(); ++i) {
			const auto & s = *w.sc.bodies[i];
			const auto & p = s.get_position();
			const auto & q = s.get_orientation_quat();
			float * o = &state_buf[i * 10];
			o[0] = (float)ex::dbl(p.x); o[1] = (float)ex::dbl(p.y); o[2] = (float)ex::dbl(p.z);
			o[3] = (float)ex::dbl(q.x); o[4] = (float)ex::dbl(q.y); o[5] = (float)ex::dbl(q.z); o[6] = (float)ex::dbl(q.w);
			o[7] = !s.active() && w.beyond_reach(s) ? 1.f : 0.f; // parked by park_strays
			o[8] = s.active() ? 1.f : 0.f;
			o[9] = i < w.on_pad.size() && w.on_pad[i] ? 1.f : 0.f;
		}
		return val(emscripten::typed_memory_view(state_buf.size(), state_buf.data()));
	}

	// Each constraint between its anchors, as view::draw_constraints draws them.
	val lines() override {
		const auto cs = w.constraints();
		line_buf.resize(cs.size() * 7);
		auto anchor = [](const auto & s, const auto & local) {
			hop::mat3<double> R;
			hop::set_mat3_from_quat(R, scenes::orientation(s));
			hop::vec3<double> out;
			hop::mul(out, R, hop::vec3_cast<double>(local));
			hop::add(out, hop::vec3_cast<double>(s.get_position()));
			return out;
		};
		for (size_t i = 0; i < cs.size(); ++i) {
			const auto & c = cs[i];
			const hop::vec3<double> a = anchor(*c->get_start_solid(), c->get_local_anchor_a());
			const hop::vec3<double> b = c->get_end_solid() ? anchor(*c->get_end_solid(), c->get_local_anchor_b())
			                                               : hop::vec3_cast<double>(c->get_end_point());
			float * o = &line_buf[i * 7];
			o[0] = (float)a.x; o[1] = (float)a.y; o[2] = (float)a.z;
			o[3] = (float)b.x; o[4] = (float)b.y; o[5] = (float)b.z;
			o[6] = c->get_type() == Sim::constraint_type::spring ? 1.f : 0.f;
		}
		return val(emscripten::typed_memory_view(line_buf.size(), line_buf.data()));
	}

	int throwBall(double ox, double oy, double oz, double dx, double dy, double dz, double speed) override {
		return w.throw_ball({ ox, oy, oz }, { dx, dy, dz }, speed);
	}
	bool grab(int body, double x, double y, double z) override { return w.grab(body, { x, y, z }); }
	void drag(double x, double y, double z) override { w.drag({ x, y, z }); }
	void release() override { w.release(); }
	double time() const override { return w.time; }
};

// A pairing from JavaScript's scalar indices; one that isn't built runs float.
playground_base * make(int engine, int scene, int position, int rotation, int mode) {
	if (engine == playground::engine_lite)
		return ex::with_scalar(ex::scalar_kind(position), [&](auto t) -> playground_base * {
			return new typed<playground::lite_simulator<typename decltype(t)::type>>(scene, mode);
		});
	return ex::with_scalars({ ex::scalar_kind(position), ex::scalar_kind(rotation) }, [&](auto t, auto q) -> playground_base * {
		return new typed<hop::simulator<typename decltype(t)::type, typename decltype(q)::type>>(scene, mode);
	});
}

val engine_names() {
	val a = val::array();
	for (const char * n : playground::engine_names)
		a.call<void>("push", std::string(n));
	return a;
}

val scene_names() {
	val a = val::array();
	for (const char * n : playground::scene_names)
		a.call<void>("push", std::string(n));
	return a;
}

val mode_names() {
	val a = val::array();
	for (const char * n : playground::mode_names)
		a.call<void>("push", std::string(n));
	return a;
}

bool built(int kind) { return ex::scalar_built(ex::scalar_kind(kind)); }

} // namespace

EMSCRIPTEN_BINDINGS(hop_playground) {
	using emscripten::allow_raw_pointers;
	emscripten::class_<playground_base>("Playground")
	    .constructor(&make, allow_raw_pointers())
	    .function("step", &playground_base::step)
	    .function("shapes", &playground_base::shapes)
	    .function("pad", &playground_base::pad)
	    .function("state", &playground_base::state)
	    .function("lines", &playground_base::lines)
	    .function("throwBall", &playground_base::throwBall)
	    .function("grab", &playground_base::grab)
	    .function("drag", &playground_base::drag)
	    .function("release", &playground_base::release)
	    .function("time", &playground_base::time);
	emscripten::function("engineNames", &engine_names);
	emscripten::function("sceneNames", &scene_names);
	emscripten::function("modeNames", &mode_names);
	emscripten::function("built", &built);
}
