// headless_scalars.cpp — how each pairing of position scalar and rotation scalar
// holds up, against a double/double reference.
//
// Usage: headless_scalars [--dt <seconds>] [--seconds <s>]
//
// A simulator<T, Q> keeps positions, velocities and masses in T and orientations in Q.
// This runs a few scenes in every pairing of the types the examples build (float,
// fixed16 and fixed8; all six with -DHOP_EXAMPLES_ALL_SCALARS=ON) and reports, per pairing:
//
//   spin°   free isotropic spin for 60 s (ω = 1.2 rad/s about a tilted axis, no
//           contacts): worst angle between the body's orientation and the exact
//           rotation by the ω it held each tick. Pure orientation precision.
//   rate    that spin's ω after 60 s as a fraction of its start. ω is a velocity, so
//           it lives in the position scalar; 1.000 is perfect.
//   bounce  scenes::build_bounce for --seconds: bodies that left the room, and the
//           mechanical energy (kinetic + rotational + gravitational) averaged over the
//           last 5 s as a fraction of the first 5 s (elastic, so 1.00 is perfect; the
//           springs store some of it, so even double drifts a little).
//   tumble  scenes::build_tumble for 12 s: the deepest any body's surface went into
//           the tilted floor (mm; a few mm is the solver's working penetration), and
//           bodies that ended outside the trough.
//   carried scenes::build_turntable for 6 s: how far round the innermost rider was
//           carried, as a fraction of the table's own turn (friction carry; double
//           gives the baseline).
//
// The step defaults to 1/64 s, which every fixed type holds exactly.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/hop.h>
#include <type_traits>

#include "scenes.h"

namespace {

double dt_s = 1.0 / 64;
double seconds = 30;

template <typename X> double D(X v) { return hop::detail::to_double(v); }
template <typename X> hop::vec3<double> D3(const hop::vec3<X> & v) { return { D(v.x), D(v.y), D(v.z) }; }

template <typename X> const char * name() {
	if constexpr (std::is_same_v<X, float>) return "float";
	else if constexpr (std::is_same_v<X, double>) return "double";
	else if constexpr (std::is_same_v<X, hop::fixed8>) return "fixed8";
	else if constexpr (std::is_same_v<X, hop::fixed12>) return "fixed12";
	else if constexpr (std::is_same_v<X, hop::fixed16>) return "fixed16";
	else return "fixed32";
}

// Rotation of the body frame as a double matrix, from the solid's quat.
template <typename S> void rot(double m[9], const S & s) {
	const auto & q = s.get_orientation_quat();
	hop::quat<double> qd(D(q.x), D(q.y), D(q.z), D(q.w));
	double l = std::sqrt(qd.x * qd.x + qd.y * qd.y + qd.z * qd.z + qd.w * qd.w);
	qd.x /= l; qd.y /= l; qd.z /= l; qd.w /= l;
	hop::mat3<double> r;
	hop::set_mat3_from_quat(r, qd);
	for (int i = 0; i < 9; ++i)
		m[i] = r.data[i];
}

template <typename S> double energy(const S & s, double g) {
	if (s.has_infinite_mass())
		return 0;
	const double m = D(s.get_mass());
	const auto v = D3(s.get_velocity()), w = D3(s.get_angular_velocity()), p = D3(s.get_position()), I = D3(s.get_inertia());
	double R[9];
	rot(R, s);
	// body-frame ω = Rᵀω
	const double wb[3] = { R[0] * w.x + R[1] * w.y + R[2] * w.z, R[3] * w.x + R[4] * w.y + R[5] * w.z, R[6] * w.x + R[7] * w.y + R[8] * w.z };
	return 0.5 * m * (v.x * v.x + v.y * v.y + v.z * v.z) + 0.5 * (I.x * wb[0] * wb[0] + I.y * wb[1] * wb[1] + I.z * wb[2] * wb[2]) + m * g * p.z;
}

// Angle in degrees between two orientations given as double matrices.
double angle_between(const double a[9], const double b[9]) {
	double tr = 0;
	for (int c = 0; c < 3; ++c)
		for (int r = 0; r < 3; ++r)
			tr += a[r + c * 3] * b[r + c * 3]; // trace(Aᵀ B)
	double ct = std::fmax(-1.0, std::fmin(1.0, (tr - 1) / 2));
	return std::acos(ct) * 180 / M_PI;
}

struct result {
	double spin_deg = 0;
	double spin_rate = 0;
	int bounce_escaped = 0;
	double bounce_energy = 0;
	int tumble_lost = 0, tumble_n = 0;
	double tumble_sink_mm = 0;
	double table_carry = 0;
	bool blew_up = false;
};

template <typename T, typename Q> result run() {
	using Sim = hop::simulator<T, Q>;
	using solid_t = typename Sim::solid_class;
	const T dt = scenes::num<T>(dt_s);
	result r;

	// spin
	{
		Sim sim { hop::vec3<T>() };
		auto s = std::make_shared<solid_t>();
		s->add_shape(std::make_shared<typename Sim::shape_class>(hop::sphere<T>(scenes::num<T>(0.5))));
		s->set_inertia(scenes::v3<T>(0.1, 0.1, 0.1));
		const hop::vec3<double> axis(0.48, 0.6, 0.64); // unit
		const double rate = 1.2;
		s->set_angular_velocity(scenes::v3<T>(axis.x * rate, axis.y * rate, axis.z * rate));
		sim.add_solid(s);
		const int ticks = static_cast<int>(60 / dt_s);
		// The reference steps the exact rotation by the ω the body held over each tick,
		// so this measures orientation error alone; how well ω itself keeps is "rate".
		hop::quat<double> ref_q;
		for (int i = 1; i <= ticks; ++i) {
			const auto w = D3(s->get_angular_velocity());
			sim.update(dt);
			const double wl = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
			if (wl > 0) {
				hop::quat<double> dq, q;
				hop::set_quat_from_axis_angle(dq, hop::vec3<double>(w.x / wl, w.y / wl, w.z / wl), wl * D(dt));
				hop::mul(q, dq, ref_q);
				ref_q = q;
			}
			hop::mat3<double> m;
			hop::set_mat3_from_quat(m, ref_q);
			double got[9];
			rot(got, *s);
			r.spin_deg = std::fmax(r.spin_deg, angle_between(got, m.data));
		}
		const auto w = D3(s->get_angular_velocity());
		r.spin_rate = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z) / rate;
	}

	// bounce
	{
		Sim sim;
		auto sc = scenes::build_bounce(sim);
		const int ticks = static_cast<int>(seconds / dt_s), window = static_cast<int>(5 / dt_s);
		double e_first = 0, e_last = 0;
		for (int i = 0; i < ticks; ++i) {
			sim.update(dt);
			double e = 0;
			for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b)
				e += energy(*sc.bodies[b], 9.81);
			if (i < window)
				e_first += e;
			if (i >= ticks - window)
				e_last += e;
		}
		r.bounce_energy = e_last / e_first;
		for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b) {
			const auto p = D3(sc.bodies[b]->get_position());
			if (!(std::fabs(p.x) < 3.2 && std::fabs(p.y) < 3.2 && p.z > -0.2 && p.z < 6.2))
				++r.bounce_escaped;
		}
		if (!std::isfinite(r.bounce_energy))
			r.blew_up = true;
	}

	// tumble
	{
		Sim sim;
		auto sc = scenes::build_tumble(sim);
		const double c = std::cos(0.21), sn = std::sin(0.21); // the floor's surface normal is (0, -sn, c)
		for (int i = 0; i < static_cast<int>(12 / dt_s); ++i) {
			sim.update(dt);
			for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b) {
				const auto p = D3(sc.bodies[b]->get_position());
				// Nearest a body's surface can come to its center: box 0.4, sphere 0.4, capsule 0.25.
				const double reach = (b - sc.first_dynamic) % 3 == 2 ? 0.25 : 0.4;
				if (std::fabs(p.x) < 3.6 && p.y > -3.6 && p.y < 3.6)
					r.tumble_sink_mm = std::fmax(r.tumble_sink_mm, (reach - (-sn * p.y + c * p.z)) * 1000);
			}
		}
		for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b) {
			const auto p = D3(sc.bodies[b]->get_position());
			++r.tumble_n;
			if (!(std::fabs(p.x) < 4.1 && std::fabs(p.y) < 4.1 && p.z > -1.4))
				++r.tumble_lost;
		}
	}

	// turntable: the innermost rider's angle round the table, unwrapped, over the
	// table's own (1 rad/s for 6 s)
	{
		Sim sim;
		auto sc = scenes::build_turntable(sim);
		double prev = 0, total = 0;
		for (int i = 0; i < static_cast<int>(6 / dt_s); ++i) {
			sim.update(dt);
			const auto p = D3(sc.bodies[sc.first_dynamic]->get_position());
			const double a = std::atan2(p.y, p.x);
			double d = a - prev;
			if (d > M_PI) d -= 2 * M_PI;
			if (d < -M_PI) d += 2 * M_PI;
			total += d;
			prev = a;
		}
		r.table_carry = total / 6.0;
	}
	return r;
}

template <typename T, typename Q> void row() {
	const result r = run<T, Q>();
	char pair[32];
	std::snprintf(pair, sizeof pair, "%s / %s", name<T>(), name<Q>());
	std::printf("%-20s %8.3f  %5.3f   %3d    %5.2f   %6.1f  %d/%d    %5.3f\n", pair, r.spin_deg, r.spin_rate, r.bounce_escaped,
	            r.bounce_energy, r.tumble_sink_mm, r.tumble_lost, r.tumble_n, r.table_carry);
	std::fflush(stdout);
}

} // namespace

int main(int argc, char ** argv) {
	for (int i = 1; i + 1 < argc; ++i) {
		if (!std::strcmp(argv[i], "--dt"))
			dt_s = std::atof(argv[++i]);
		else if (!std::strcmp(argv[i], "--seconds"))
			seconds = std::atof(argv[++i]);
	}
	std::printf("step %.4f s, bounce %.0f s\n\n", dt_s, seconds);
	std::printf("%-20s %8s %6s %7s %8s %8s %5s %8s\n", "position / rotation", "spin°", "rate", "escaped", "energy", "sink mm", "lost", "carried");
	// Every pairing: each position scalar with each rotation scalar, its own first.
	// double/double is always run: it is the reference the others are read against.
	// The rest are the types the examples build (example_common.h).
	auto each = [](auto f) {
#if defined(HOP_EXAMPLES_ALL_SCALARS)
		f(double {});
#endif
		f(float {});
#if defined(HOP_EXAMPLES_ALL_SCALARS)
		f(hop::fixed32 {});
#endif
		f(hop::fixed16 {});
#if defined(HOP_EXAMPLES_ALL_SCALARS)
		f(hop::fixed12 {});
#endif
		f(hop::fixed8 {});
	};
#if !defined(HOP_EXAMPLES_ALL_SCALARS)
	row<double, double>();
	std::printf("\n");
#endif
	each([&](auto t) {
		using T = decltype(t);
		row<T, T>();
		each([&](auto q) {
			using Q = decltype(q);
			if constexpr (!std::is_same_v<T, Q>)
				row<T, Q>();
		});
		std::printf("\n");
	});
	return 0;
}
