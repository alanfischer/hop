// simulator<T, Q>: positions in T, orientations and angular velocities in Q.
//
// The mixed-scalar arithmetic in hop/math/mixed.h against a double reference; every
// class instantiated for mixed pairings; and the simulator in mixed pairings: free
// spin keeps the rotation scalar's precision, contacts and joints still behave, and a
// run is deterministic.

#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>
#include <hop/traceables/plane_traceable.h>
#include <hop/traceables/trimesh_traceable.h>
#include <random>

#include "../examples/scenes.h"

using namespace hop;

// Every class, for pairings across the scalar types. The mesh traceables need T of
// fixed16, fixed32 or floating point (their tolerances have no fixed8/fixed12 case).
#define HOP_INSTANTIATE(T, Q)                                                                                            \
	template class hop::simulator<T, Q>;                                                                                \
	template class hop::solid<T, Q>;                                                                                    \
	template class hop::constraint<T, Q>;                                                                               \
	template class hop::shape<T, Q>;                                                                                    \
	template class hop::bvh_manager<T, Q>;                                                                              \
	template class hop::plane_traceable<T, Q>;
#define HOP_INSTANTIATE_MESH(T, Q)                                                                                       \
	template class hop::trimesh_traceable<T, Q>;                                                                        \
	template class hop::heightfield_traceable<T, Q>;
HOP_INSTANTIATE(hop::fixed8, hop::fixed12)
HOP_INSTANTIATE(hop::fixed8, hop::fixed16)
HOP_INSTANTIATE(hop::fixed8, hop::fixed32)
HOP_INSTANTIATE(hop::fixed12, hop::fixed16)
HOP_INSTANTIATE(hop::fixed16, hop::fixed32)
HOP_INSTANTIATE_MESH(hop::fixed16, hop::fixed32)
HOP_INSTANTIATE(float, double)
HOP_INSTANTIATE_MESH(float, double)
HOP_INSTANTIATE(double, hop::fixed32)
HOP_INSTANTIATE_MESH(double, hop::fixed32)

namespace {

const double pi = 3.14159265358979323846; // MSVC has no M_PI

template <typename X> double D(X v) { return detail::to_double(v); }
template <typename X> X F(double d) { return detail::from_double<X>(d); }
template <typename X> double ulp() {
	if constexpr (std::is_floating_point_v<X>)
		return 0;
	else
		return 1.0 / double(int64_t(1) << X::bits);
}
template <typename X> vec3<X> v3(double x, double y, double z) { return { F<X>(x), F<X>(y), F<X>(z) }; }

// mul_as / dot3_as round to nearest: within half a unit of the result. div_as
// truncates: within one. scalar_cast rounds: within half. amax/bmax keep the results
// inside the result type's range.
template <typename To, typename A, typename B> void test_primitives(const char * label, double amax, double bmax) {
	std::mt19937 g(7);
	std::uniform_real_distribution<double> ua(-amax, amax), ub(-bmax, bmax);
	const double half = ulp<To>() / 2 + 1e-12, one = ulp<To>() + 1e-12;
	for (int i = 0; i < 20000; ++i) {
		const A a0 = F<A>(ua(g)), a1 = F<A>(ua(g)), a2 = F<A>(ua(g));
		const B b0 = F<B>(ub(g)), b1 = F<B>(ub(g)), b2 = F<B>(ub(g));
		const double m = D(a0) * D(b0);
		assert(std::fabs(D(mul_as<To>(a0, b0)) - m) <= half);
		const double d3 = D(a0) * D(b0) + D(a1) * D(b1) + D(a2) * D(b2);
		assert(std::fabs(D(dot3_as<To>(a0, b0, a1, b1, a2, b2)) - d3) <= half);
		if (std::fabs(D(b0)) > 0.25) {
			const double q = D(a0) / D(b0);
			assert(std::fabs(D(div_as<To>(a0, b0)) - q) <= one);
		}
		assert(std::fabs(D(scalar_cast<To>(a0)) - D(a0)) <= half);
	}
	printf("  primitives[%s]: OK\n", label);
}

// Same-type, each function is the plain expression, bit for bit, but for dot3_as in a
// fixed-point type: that is dot(), a fused sum (hop/math/fused.h), the exact sum of the
// products rounded once to nearest.
template <typename T> void test_same_type(const char * label) {
	std::mt19937 g(3);
	std::uniform_real_distribution<double> u(-8, 8);
	for (int i = 0; i < 5000; ++i) {
		const T a = F<T>(u(g)), b = F<T>(u(g)), c = F<T>(u(g)), d = F<T>(u(g)), e = F<T>(u(g)), f = F<T>(u(g));
		assert(mul_as<T>(a, b) == a * b);
		if (b != T {})
			assert(div_as<T>(a, b) == a / b);
		if constexpr (is_fixed_scalar_v<T>) {
			const T r = dot3_as<T>(a, b, c, d, e, f);
			assert(r == dot(vec3<T>(a, c, e), vec3<T>(b, d, f)));
			const double exact = D(a) * D(b) + D(c) * D(d) + D(e) * D(f);
			const double unit = D(T::from_raw(1)), err = D(r) - exact;
			if (std::fabs(exact) < 120) // inside fixed8's range: no wrap
				assert(err > -unit / 2 - 1e-12 && err <= unit / 2 + 1e-12);
		} else
			assert(dot3_as<T>(a, b, c, d, e, f) == a * b + c * d + e * f);
		assert(scalar_cast<T>(a) == a);
	}
	printf("  same_type[%s]: OK\n", label);
}

// Rotation of a body as a double matrix, from its quat.
template <typename S> hop::mat3<double> rotation(const S & s) {
	const auto & q = s.get_orientation_quat();
	quat<double> qd(D(q.x), D(q.y), D(q.z), D(q.w));
	normalize(qd);
	mat3<double> m;
	set_mat3_from_quat(m, qd);
	return m;
}

double angle_deg(const mat3<double> & a, const mat3<double> & b) {
	double tr = 0;
	for (int i = 0; i < 9; ++i)
		tr += a.data[i] * b.data[i];
	return std::acos(std::fmax(-1.0, std::fmin(1.0, (tr - 1) / 2))) * 180 / pi;
}

// Free spin, no contacts, 60 s at 1/64 s: the worst angle between the body and the
// exact rotation by the ω it held each tick.
template <typename T, typename Q> double spin_error_deg() {
	simulator_config<T, Q> config;
	config.gravity = vec3<T>();
	simulator<T, Q> sim(config);
	auto s = std::make_shared<solid<T, Q>>();
	s->add_shape(std::make_shared<shape<T, Q>>(sphere<T>(F<T>(0.5))));
	s->set_inertia(v3<T>(0.1, 0.1, 0.1));
	s->set_angular_velocity(v3<Q>(0.576, 0.72, 0.768)); // 1.2 rad/s
	sim.add_solid(s);
	const T dt = F<T>(1.0 / 64);
	quat<double> ref;
	double worst = 0;
	for (int i = 0; i < 64 * 60; ++i) {
		const auto w = s->get_angular_velocity();
		sim.update(dt);
		const vec3<double> wd(D(w.x), D(w.y), D(w.z));
		const double wl = std::sqrt(wd.x * wd.x + wd.y * wd.y + wd.z * wd.z);
		quat<double> dq, q;
		set_quat_from_axis_angle(dq, vec3<double>(wd.x / wl, wd.y / wl, wd.z / wl), wl / 64);
		mul(q, dq, ref);
		ref = q;
		mat3<double> m;
		set_mat3_from_quat(m, ref);
		worst = std::fmax(worst, angle_deg(rotation(*s), m));
	}
	return worst;
}

void test_spin_precision() {
	// The rotation scalar sets the precision; the position scalar hardly matters.
	const double e88 = spin_error_deg<fixed8, fixed8>();
	const double e8_16 = spin_error_deg<fixed8, fixed16>();
	const double e8_32 = spin_error_deg<fixed8, fixed32>();
	const double e16_32 = spin_error_deg<fixed16, fixed32>();
	const double e_fd = spin_error_deg<float, double>();
	printf("  spin_precision: fixed8/fixed8 %.3f°, fixed8/fixed16 %.3f°, fixed8/fixed32 %.4f°, fixed16/fixed32 %.4f°, float/double %.5f°\n", e88,
	       e8_16, e8_32, e16_32, e_fd);
	assert(e8_32 < 0.05);
	assert(e16_32 < 0.05);
	assert(e_fd < 0.01);
	assert(e8_16 < e88 / 4);
}

// A T-handle spun about its intermediate axis, nudged, in zero gravity: the spin is
// unstable and the handle turns over every few seconds (the Dzhanibekov effect). The
// nudge grows from a change in ω of about 0.002 rad/s a tick, half a fixed8 step, so
// it only survives in a rotation scalar that holds angular velocity finely. Returns the
// seconds until the handle's z axis first points down, or -1.
template <typename T, typename Q> double handle_first_flip() {
	simulator<T, Q> sim;
	auto sc = scenes::build_spinners(sim); // the web lab's scene; its second body is the handle
	const auto & handle = *sc.bodies[1];
	for (int i = 1; i <= 64 * 20; ++i) {
		sim.update(F<T>(1.0 / 64));
		if (rotation(handle).data[8] < 0) // body z · world z
			return i / 64.0;
	}
	return -1;
}

void test_intermediate_axis_flip() {
	const double ref = handle_first_flip<double, double>();
	const double f8_32 = handle_first_flip<fixed8, fixed32>(), f16_32 = handle_first_flip<fixed16, fixed32>();
	printf("  intermediate_axis_flip: first flip at %.2f s in double, %.2f s fixed8/fixed32, %.2f s fixed16/fixed32\n", ref, f8_32, f16_32);
	assert(ref > 0);
	assert(std::fabs(f8_32 - ref) < 0.25);
	assert(std::fabs(f16_32 - ref) < 0.25);
}

// A tilted box with inertia dropped on a floor: it lands, tips onto a face and comes
// to rest there, at its half-height, face down.
template <typename T, typename Q> void test_box_settles(const char * label) {
	simulator<T, Q> sim;
	auto floor = std::make_shared<solid<T, Q>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(v3<T>(-4, -4, -1), v3<T>(4, 4, 0))));
	sim.add_solid(floor);

	auto box = std::make_shared<solid<T, Q>>();
	auto m = box->get_material();
	m.restitution = F<T>(0.2);
	m.static_friction = F<T>(0.6);
	m.dynamic_friction = F<T>(0.4);
	box->set_material(m);
	box->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(v3<T>(-0.4, -0.4, -0.4), v3<T>(0.4, 0.4, 0.4))));
	box->set_inertia(v3<T>(0.107, 0.107, 0.107));
	quat<Q> tilt;
	set_quat_from_axis_angle(tilt, vec3<Q>(F<Q>(0.6), F<Q>(0.8), Q {}), F<Q>(0.5));
	box->set_orientation_from_quat(tilt);
	box->set_position(v3<T>(0, 0, 1.5));
	sim.add_solid(box);

	for (int i = 0; i < 64 * 6; ++i)
		sim.update(F<T>(1.0 / 64));
	const double z = D(box->get_position().z);
	// Face down: some body axis is (anti)parallel to world z.
	const mat3<double> r = rotation(*box);
	double best = 0;
	for (int c = 0; c < 3; ++c)
		best = std::fmax(best, std::fabs(r.data[2 + c * 3]));
	printf("  box_settles[%s]: z %.3f, face-down cos %.5f\n", label, z, best);
	assert(std::fabs(z - 0.4) < 0.03);
	assert(best > 0.999);
}

// A capsule hung from a fixed point by a rigid joint, started tilted 1 rad. With a
// 0.4 rad swing limit it swings within the cone once it has come back into it; the
// same pendulum without the limit (the control) keeps swinging to about 1 rad.
template <typename T, typename Q> double joint_max_swing(bool limited) {
	simulator<T, Q> sim;
	auto bob = std::make_shared<solid<T, Q>>();
	bob->set_contact_mode(contact_mode::speculative);
	bob->add_shape(std::make_shared<shape<T, Q>>(capsule<T>(v3<T>(0, 0, -0.5), v3<T>(0, 0, 1), F<T>(0.15))));
	bob->set_inertia(v3<T>(0.1, 0.1, 0.02));
	quat<Q> bent;
	set_quat_from_axis_angle(bent, vec3<Q>(scalar_traits<Q>::one(), Q {}, Q {}), F<Q>(1.0));
	bob->set_orientation_from_quat(bent);
	// Centre half a metre from the anchor (3.5 up) along the tilted spine.
	bob->set_position(v3<T>(0, 0.5 * std::sin(1.0), 3.5 - 0.5 * std::cos(1.0)));
	sim.add_solid(bob);

	// The joint frames put +X (the twist axis) along the capsule, so swing is its tilt.
	quat<Q> frame;
	set_quat_from_axis_angle(frame, vec3<Q>(Q {}, scalar_traits<Q>::one(), Q {}), F<Q>(-1.5707963));
	auto joint = std::make_shared<constraint<T, Q>>(bob, v3<T>(0, 0, 3.5));
	joint->set_type(constraint<T, Q>::type::rigid);
	joint->set_local_anchor_a(v3<T>(0, 0, 0.5));
	joint->set_frame_a(frame);
	joint->set_frame_b(frame);
	if (limited)
		joint->set_swing_span(F<T>(0.4));
	sim.add_constraint(joint);

	double worst = 0;
	for (int i = 0; i < 64 * 5; ++i) {
		sim.update(F<T>(1.0 / 64));
		T swing, twist;
		assert(joint->measure_limits(swing, twist, sim.get_config().epsilon));
		if (i >= 64)
			worst = std::fmax(worst, D(swing));
		// Still hanging from its anchor.
		vec3<T> d;
		sub(d, bob->get_position(), v3<T>(0, 0, 3.5));
		assert(std::fabs(std::sqrt(D(dot(d, d))) - 0.5) < 0.06);
	}
	return worst;
}

template <typename T, typename Q> void test_joint_limit(const char * label) {
	const double limited = joint_max_swing<T, Q>(true), free = joint_max_swing<T, Q>(false);
	printf("  joint_limit[%s]: widest swing %.3f rad with a 0.4 limit, %.3f without\n", label, limited, free);
	assert(limited < 0.4 + 0.08);
	assert(free > 0.8);
}

// The same mixed run twice gives the same bits.
template <typename T, typename Q> void test_deterministic(const char * label) {
	auto run = [] {
		simulator<T, Q> sim;
		auto floor = std::make_shared<solid<T, Q>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T {});
		floor->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(v3<T>(-4, -4, -1), v3<T>(4, 4, 0))));
		sim.add_solid(floor);
		std::vector<std::shared_ptr<solid<T, Q>>> bodies;
		for (int i = 0; i < 4; ++i) {
			auto b = std::make_shared<solid<T, Q>>();
			b->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(v3<T>(-0.3, -0.3, -0.3), v3<T>(0.3, 0.3, 0.3))));
			b->set_inertia(v3<T>(0.06, 0.06, 0.06));
			b->set_position(v3<T>(0.2 * i, 0.1 * i, 1 + 0.7 * i));
			b->set_angular_velocity(v3<Q>(1 - 0.4 * i, 0.5, 0.3 * i));
			sim.add_solid(b);
			bodies.push_back(b);
		}
		for (int i = 0; i < 64 * 3; ++i)
			sim.update(F<T>(1.0 / 64));
		uint64_t h = 1469598103934665603ull;
		auto mix = [&](const void * p, size_t n) {
			for (size_t k = 0; k < n; ++k) {
				h ^= static_cast<const unsigned char *>(p)[k];
				h *= 1099511628211ull;
			}
		};
		for (auto & b : bodies) {
			mix(&b->get_position(), sizeof(b->get_position()));
			mix(&b->get_orientation_quat(), sizeof(b->get_orientation_quat()));
		}
		return h;
	};
	assert(run() == run());
	printf("  deterministic[%s]: OK\n", label);
}

} // namespace

int main() {
	printf("mixed-scalar arithmetic:\n");
	test_primitives<fixed8, fixed16, fixed8>("fixed16·fixed8→fixed8", 1, 40);
	test_primitives<fixed8, fixed32, fixed8>("fixed32·fixed8→fixed8", 1, 40);
	test_primitives<fixed16, fixed8, fixed8>("fixed8·fixed8→fixed16", 4, 4);
	test_primitives<fixed12, fixed16, fixed12>("fixed16·fixed12→fixed12", 1, 600);
	test_primitives<fixed16, fixed32, fixed16>("fixed32·fixed16→fixed16", 1, 1000);
	test_primitives<fixed32, fixed16, fixed32>("fixed16·fixed32→fixed32", 1, 1000);
	test_primitives<fixed16, double, fixed16>("double·fixed16→fixed16", 1, 1000);
	test_same_type<fixed8>("fixed8");
	test_same_type<fixed12>("fixed12");
	test_same_type<fixed16>("fixed16");
	test_same_type<fixed32>("fixed32");
	test_same_type<float>("float");

	printf("simulator<T, Q>:\n");
	test_spin_precision();
	test_intermediate_axis_flip();
	test_box_settles<fixed16, fixed32>("fixed16/fixed32");
	test_box_settles<fixed12, fixed16>("fixed12/fixed16");
	test_box_settles<fixed8, fixed16>("fixed8/fixed16");
	test_box_settles<float, double>("float/double");
	test_joint_limit<fixed16, fixed32>("fixed16/fixed32");
	test_joint_limit<fixed8, fixed16>("fixed8/fixed16");
	test_joint_limit<float, double>("float/double");
	test_deterministic<fixed8, fixed16>("fixed8/fixed16");
	test_deterministic<fixed16, fixed32>("fixed16/fixed32");
	printf("all mixed-scalar tests passed\n");
	return 0;
}
