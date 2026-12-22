// headless_scalars.cpp — how each pairing of position scalar and rotation scalar
// holds up, against a double/double reference.
//
// Usage: headless_scalars [--dt <seconds>] [--seconds <s>]
//
// A simulator<T, Q> keeps positions, velocities and masses in T, and orientations and
// angular velocities in Q.
// This runs a few scenes in every pairing of the types the examples build (float,
// fixed16 and fixed8; all six with -DHOP_EXAMPLES_ALL_SCALARS=ON) and reports, per pairing:
//
//   spin°   free isotropic spin for 60 s (ω = 1.2 rad/s about a tilted axis, no
//           contacts): worst angle between the body's orientation and the exact
//           rotation by the ω it held each tick. Pure orientation precision.
//   rate    that spin's ω after 60 s as a fraction of its start (ω is in the rotation
//           scalar); 1.000 is perfect.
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

#include "scenes.h"

namespace {

double dt_s = 1.0 / 64;
double seconds = 30;

template <typename X> hop::vec3<double> D3(const hop::vec3<X> & v) { return hop::vec3_cast<double>(v); }

struct result {
	double spin_deg = 0;
	double spin_rate = 0;
	int bounce_escaped = 0;
	double bounce_energy = 0;
	int tumble_lost = 0, tumble_n = 0;
	double tumble_sink_mm = 0;
	double table_carry = 0;
};

template <typename T, typename Q> result run() {
	using Sim = hop::simulator<T, Q>;
	using solid_t = typename Sim::solid_class;
	const T dt = scenes::num<T>(dt_s);
	result r;

	// spin
	{
		hop::simulator_config<T, Q> config;
		config.gravity = hop::vec3<T>();
		Sim sim(config);
		auto s = std::make_shared<solid_t>();
		s->add_shape(std::make_shared<typename Sim::shape_class>(hop::sphere<T>(scenes::num<T>(0.5))));
		s->set_inertia(scenes::v3<T>(0.1, 0.1, 0.1));
		const hop::vec3<double> axis(0.48, 0.6, 0.64); // unit
		const double rate = 1.2;
		s->set_angular_velocity(scenes::v3<Q>(axis.x * rate, axis.y * rate, axis.z * rate));
		sim.add_solid(s);
		// The reference turns by the ω the body held over each tick, so this measures
		// orientation error alone; how well ω itself keeps is "rate".
		scenes::spin_reference ref;
		for (int i = 0; i < static_cast<int>(60 / dt_s); ++i) {
			ref.step(D3(s->get_angular_velocity()), dt_s);
			sim.update(dt);
			r.spin_deg = std::fmax(r.spin_deg, scenes::angle_deg(scenes::orientation(*s), ref.q));
		}
		r.spin_rate = hop::length(D3(s->get_angular_velocity())) / rate;
	}

	// bounce
	{
		Sim sim;
		auto sc = scenes::build_bounce(sim);
		const int ticks = static_cast<int>(seconds / dt_s), window = static_cast<int>(5 / dt_s);
		double e_first = 0, e_last = 0;
		for (int i = 0; i < ticks; ++i) {
			sim.update(dt);
			if (i >= window && i < ticks - window)
				continue;
			double e = 0;
			for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b)
				e += scenes::energy(*sc.bodies[b], 9.81);
			(i < window ? e_first : e_last) += e;
		}
		r.bounce_energy = e_last / e_first;
		for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b) {
			const auto p = D3(sc.bodies[b]->get_position());
			if (!(std::fabs(p.x) < 3.2 && std::fabs(p.y) < 3.2 && p.z > -0.2 && p.z < 6.2))
				++r.bounce_escaped;
		}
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
		r.tumble_n = static_cast<int>(sc.bodies.size()) - sc.first_dynamic;
		for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b) {
			const auto p = D3(sc.bodies[b]->get_position());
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
			if (d > scenes::pi) d -= 2 * scenes::pi;
			if (d < -scenes::pi) d += 2 * scenes::pi;
			total += d;
			prev = a;
		}
		r.table_carry = total / 6.0;
	}
	return r;
}

template <typename T, typename Q> void row() {
	const result r = run<T, Q>();
	std::printf("%-20s %8.3f  %5.3f   %3d    %5.2f   %6.1f  %d/%d    %5.3f\n", ex::scalar_name<T, Q>(), r.spin_deg, r.spin_rate, r.bounce_escaped,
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
	// double/double is the reference the others are read against, run even when the
	// examples don't build double; then every pairing of the built types
	// (example_common.h), each position scalar with its own type first.
	using K = ex::scalar_kind;
	const K order[] = { K::double_, K::float_, K::fixed32, K::fixed16, K::fixed12, K::fixed8 };
	if (!ex::scalar_built(K::double_)) {
		row<double, double>();
		std::printf("\n");
	}
	auto show = [](K p, K q) { ex::with_scalars({ p, q }, [](auto t, auto r) { row<typename decltype(t)::type, typename decltype(r)::type>(); }); };
	for (K p : order) {
		if (!ex::scalar_built(p))
			continue;
		show(p, p);
		for (K q : order)
			if (q != p && ex::scalar_built(q))
				show(p, q);
		std::printf("\n");
	}
	return 0;
}
