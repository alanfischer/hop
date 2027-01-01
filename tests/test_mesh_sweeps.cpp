// Sphere, box and convex-solid sweeps against mesh triangles (#134).
//
// Each mover must hit a triangle's open edge or corner when it gets there, even with its
// centre beside the triangle, and get a normal from the features that touch. Meanwhile
// a body sliding over a flat mesh must not catch on the seams between its triangles.
// The direct sweeps run in every scalar type; the simulator slides in double.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <memory>
#include <type_traits>
#include <vector>

#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>
#include <hop/traceables/trimesh_traceable.h>

static const double pi = 3.14159265358979323846;  // MSVC has no M_PI

template <typename S> static S num(double d) {
	if constexpr (std::is_floating_point_v<S>)
		return S(d);
	else
		return S::from_float((float)d);
}
template <typename S> static double dbl(S v) { return (double)hop::scalar_traits<S>::to_float(v); }

template <typename S> struct mesh_kit {
	using V = hop::vec3<S>;
	using Tri = typename hop::trimesh_traceable<S>::triangle;

	static V vec(double x, double y, double z) { return V(num<S>(x), num<S>(y), num<S>(z)); }

	static std::shared_ptr<hop::solid<S>> box(double hx, double hy, double hz) {
		hop::aa_box<S> b(vec(-hx, -hy, -hz), vec(hx, hy, hz));
		auto s = std::make_shared<hop::solid<S>>();
		s->add_shape(std::make_shared<hop::shape<S>>(b));
		return s;
	}

	static std::shared_ptr<hop::solid<S>> sphere(double r) {
		auto s = std::make_shared<hop::solid<S>>();
		s->add_shape(std::make_shared<hop::shape<S>>(hop::sphere<S>(V(), num<S>(r))));
		return s;
	}

	// An upright capsule of radius r, its bottom at the origin minus `below`.
	static std::shared_ptr<hop::solid<S>> capsule(double r, double below, double height) {
		auto s = std::make_shared<hop::solid<S>>();
		s->add_shape(std::make_shared<hop::shape<S>>(
		    hop::capsule<S>(vec(0, r - below, 0), vec(0, height - 2 * r, 0), num<S>(r))));
		return s;
	}

	// An upright prism of `sides` faces, radius r, half height h: a faceted cylinder.
	static std::shared_ptr<hop::solid<S>> prism(int sides, double r, double h) {
		hop::convex_solid<S> cs;
		cs.planes.push_back(hop::plane<S>(vec(0, 1, 0), num<S>(h)));
		cs.planes.push_back(hop::plane<S>(vec(0, -1, 0), num<S>(h)));
		for (int i = 0; i < sides; ++i) {
			const double a = 2 * pi * i / sides;
			cs.planes.push_back(hop::plane<S>(vec(std::cos(a), 0, std::sin(a)), num<S>(r)));
		}
		auto s = std::make_shared<hop::solid<S>>();
		s->add_shape(std::make_shared<hop::shape<S>>(cs));
		return s;
	}

	static hop::mat3<S> yaw(double a) {
		const S c = num<S>(std::cos(a)), sn = num<S>(std::sin(a)), z {}, one = num<S>(1);
		return hop::mat3<S>(c, z, sn, z, one, z, -sn, z, c);
	}

	// An up-facing rectangle at height y over [x0,x1]×[z0,z1], split into n×n cells of
	// two triangles each.
	static std::unique_ptr<hop::trimesh_traceable<S>> floor(double x0, double x1, double z0, double z1, double y, int n) {
		std::vector<V> v;
		std::vector<Tri> t;
		for (int j = 0; j <= n; ++j)
			for (int i = 0; i <= n; ++i)
				v.push_back(vec(x0 + (x1 - x0) * i / n, y, z0 + (z1 - z0) * j / n));
		auto at = [&](int i, int j) { return j * (n + 1) + i; };
		for (int j = 0; j < n; ++j)
			for (int i = 0; i < n; ++i) {
				t.push_back({at(i, j), at(i, j + 1), at(i + 1, j + 1)});
				t.push_back({at(i, j), at(i + 1, j + 1), at(i + 1, j)});
			}
		auto m = std::make_unique<hop::trimesh_traceable<S>>();
		m->build(v.data(), (int)v.size(), t.data(), (int)t.size());
		return m;
	}

	static hop::collision<S> sweep(hop::traceable<S> & mesh, hop::solid<S> * body, const V & from, const V & motion,
	                               double margin = 0, const hop::mat3<S> & mesh_orientation = hop::mat3<S>()) {
		body->set_position(from);
		hop::segment<S> seg;
		V to;
		hop::add(to, from, motion);
		seg.set_start_end(from, to);
		hop::collision<S> c;
		c.reset();
		c.time = hop::scalar_traits<S>::one();
		mesh.trace_solid(&c, 1, body, V(), mesh_orientation, seg, num<S>(margin), hop::default_trace_query);
		return c;
	}
};

static bool close_to(double a, double b, double tol) { return std::fabs(a - b) < tol; }

// --- Seams: a body moving over a flat mesh never meets its internal edges ---

// Swept straight across many seams, resting on the floor or a hair into or above it, a
// box, a prism, a sphere and a capsule report no hit along the motion, yawed or not (#141).
template <typename S> static void slide_over_seams_reports_nothing(const char * type) {
	using K = mesh_kit<S>;
	for (int cells : {1, 4, 20}) {
		if (cells == 1 && std::is_same_v<S, hop::fixed16>)
			continue;  // a 20 m triangle is past fixed16's closest-point precision
		auto mesh = K::floor(-10, 10, -10, 10, 0, cells);
		for (double yaw : {0.0, 0.3, pi / 4})
			for (double gap : {0.0, -0.0005, 0.0005})
				for (int kind = 0; kind < 4; ++kind) {
					const char * names[] = {"box", "prism", "sphere", "capsule"};
					auto body = kind == 0   ? K::box(0.5, 0.5, 0.5)
					            : kind == 1 ? K::prism(12, 0.5, 0.5)
					            : kind == 2 ? K::sphere(0.5)
					                        : K::capsule(0.4, 0.5, 1.8);
					body->set_orientation(K::yaw(yaw));
					for (auto dir : {K::vec(3, 0, 0), K::vec(0, 0, 3), K::vec(1.8, 0, 2.4)}) {
						auto c = K::sweep(*mesh, body.get(), K::vec(-2.3, 0.5 + gap, -2.1), dir);
						const double t = dbl(c.time);
						const bool blocked = t < 1 && t > 0;
						const bool sideways = t < 1 && std::fabs(dbl(c.normal.y)) < 0.99;
						if (blocked || sideways)
							printf("  FAIL %s %s cells=%d yaw=%.2f gap=%.4f: t=%.3f n=(%.2f,%.2f,%.2f)\n", type,
							       names[kind], cells, yaw, gap, t, dbl(c.normal.x), dbl(c.normal.y), dbl(c.normal.z));
						assert(!blocked && "a slide over a flat mesh is not stopped");
						assert(!sideways && "and anything it reports is the floor, not a seam");
					}
				}
	}
}

// --- Edges: the misses #134 fixes ---

// A thin shelf (one quad, open edges) at y = 1 over x in [1, 3]. A box whose bottom is
// below the shelf moves +x into the shelf's open edge. Its centre is beside the shelf
// until it is half inside, which the old support-plane test needed before it saw a hit.
template <typename S> static void box_hits_shelf_edge(const char * type) {
	using K = mesh_kit<S>;
	auto mesh = K::floor(1, 3, -1, 1, 1, 1);
	auto box = K::box(0.5, 0.5, 0.5);
	// Bottom at 0.9, top at 1.9: the shelf's edge at x = 1 meets the box's +x face when
	// the centre is at 0.5, t = 1.5 / 2.
	auto c = K::sweep(*mesh, box.get(), K::vec(-1, 1.4, 0), K::vec(2, 0, 0));
	const bool ok = close_to(dbl(c.time), 0.75, 0.01) && dbl(c.normal.x) < -0.99 && close_to(dbl(c.impact.x), 1, 0.01) &&
	                close_to(dbl(c.impact.y), 1, 0.01);
	if (!ok)
		printf("  FAIL %s box_hits_shelf_edge: t=%.4f n=(%.2f,%.2f,%.2f) impact=(%.3f,%.3f)\n", type, dbl(c.time),
		       dbl(c.normal.x), dbl(c.normal.y), dbl(c.normal.z), dbl(c.impact.x), dbl(c.impact.y));
	assert(ok && "hits the shelf's edge when its face gets there, pushed straight back, touching the edge");
}

// A sphere dropped beside the shelf, centre 0.3 out past its edge, lands on the edge.
template <typename S> static void sphere_lands_on_shelf_edge(const char * type) {
	using K = mesh_kit<S>;
	auto mesh = K::floor(1, 3, -1, 1, 1, 1);
	auto ball = K::sphere(0.5);
	auto c = K::sweep(*mesh, ball.get(), K::vec(0.7, 3, 0), K::vec(0, -3, 0));
	// Touches the edge (x = 1, y = 1) when the centre is 0.4 above it: y = 1.4.
	const double y = 3 - 3 * dbl(c.time);
	const bool ok = close_to(y, 1.4, 0.01) && close_to(dbl(c.normal.x), -0.6, 0.02) && close_to(dbl(c.normal.y), 0.8, 0.02);
	if (!ok)
		printf("  FAIL %s sphere_lands_on_shelf_edge: y=%.4f n=(%.2f,%.2f,%.2f)\n", type, y, dbl(c.normal.x),
		       dbl(c.normal.y), dbl(c.normal.z));
	assert(ok && "lands on the edge, pushed out from the edge, not the face");
}

// A box tipped 45° about z, its lowest corner beside the shelf, dropped past the shelf's
// edge: its slanted face lands on the edge.
template <typename S> static void turned_box_lands_on_shelf_edge(const char * type) {
	using K = mesh_kit<S>;
	auto mesh = K::floor(1, 3, -1, 1, 1, 1);
	auto box = K::box(0.5, 0.5, 0.5);
	const double c45 = std::sqrt(0.5);
	const S c = num<S>(c45), z {}, one = num<S>(1);
	box->set_orientation(hop::mat3<S>(c, -c, z, c, c, z, z, z, one));
	// Centre at x = 0.8. Its lower-right face, normal (c45, -c45, 0), meets the edge
	// (1, 1) when (0.2 - (1 - y)) · c45 = 0.5: y = 0.8 + 0.5 / c45.
	auto r = K::sweep(*mesh, box.get(), K::vec(0.8, 3, 0), K::vec(0, -3, 0));
	const double y = 3 - 3 * dbl(r.time);
	const bool ok = close_to(y, 0.8 + 0.5 / c45, 0.01) && close_to(dbl(r.normal.x), -c45, 0.02) &&
	                close_to(dbl(r.normal.y), c45, 0.02);
	if (!ok)
		printf("  FAIL %s turned_box_lands_on_shelf_edge: y=%.4f n=(%.2f,%.2f,%.2f)\n", type, y, dbl(r.normal.x),
		       dbl(r.normal.y), dbl(r.normal.z));
	assert(ok && "the slanted face lands on the edge, along the face's normal");
}

// A prism (a convex solid) against a turned mesh used to pass straight through.
template <typename S> static void convex_hits_turned_mesh(const char * type) {
	using K = mesh_kit<S>;
	auto mesh = K::floor(-3, 3, -3, 3, 0, 3);
	auto prism = K::prism(12, 0.5, 0.5);
	auto c = K::sweep(*mesh, prism.get(), K::vec(0.2, 2, 0.1), K::vec(0, -3, 0), 0, K::yaw(pi / 2));
	const double y = 2 - 3 * dbl(c.time);
	const bool ok = close_to(y, 0.5, 0.01) && close_to(dbl(c.normal.y), 1, 0.01);
	if (!ok)
		printf("  FAIL %s convex_hits_turned_mesh: y=%.4f n.y=%.3f\n", type, y, dbl(c.normal.y));
	assert(ok && "lands on the turned floor");
}

// Starting inside: a zero-length sweep reports the exact depth along the shallowest way
// out, measured against the surface inflated by the margin.
template <typename S> static void overlap_depth(const char * type) {
	using K = mesh_kit<S>;
	auto mesh = K::floor(-3, 3, -3, 3, 0, 3);
	auto box = K::box(0.5, 0.5, 0.5);
	for (double margin : {0.0, 0.01}) {
		auto c = K::sweep(*mesh, box.get(), K::vec(0.2, 0.45, 0.3), typename K::V(), margin);
		const bool ok = dbl(c.time) == 0 && close_to(dbl(c.depth), 0.05 + margin, 1e-3) &&
		                close_to(dbl(c.normal.y), 1, 1e-3) && close_to(dbl(c.impact.y), 0, 1e-3);
		if (!ok)
			printf("  FAIL %s overlap_depth margin=%.2f: t=%.3f depth=%.5f n.y=%.3f impact.y=%.4f\n", type, margin,
			       dbl(c.time), dbl(c.depth), dbl(c.normal.y), dbl(c.impact.y));
		assert(ok && "depth against the inflated floor, straight up, touching the floor");
	}
}

// Floor at y = 0 for x < 0, then a plane rising (deg > 0) or falling (deg < 0) from x = 0.
// A box, sphere or capsule resting on the floor slides +x across the crease (#141).
template <typename S> static void crease(const char * type) {
	using K = mesh_kit<S>;
	for (int kind = 0; kind < 3; ++kind) {
		auto body = kind == 0 ? K::box(0.5, 0.5, 0.5) : kind == 1 ? K::sphere(0.5) : K::capsule(0.4, 0.5, 1.8);
		auto slide = [&](double deg, double gap, double margin, bool with_floor) {
			const double rise = 5 * std::tan(deg * pi / 180);
			std::vector<typename K::V> v = {K::vec(-5, 0, -5), K::vec(0, 0, -5), K::vec(0, 0, 5),
			                                K::vec(-5, 0, 5), K::vec(5, rise, -5), K::vec(5, rise, 5)};
			std::vector<typename K::Tri> t = {{1, 2, 5}, {1, 5, 4}};
			if (with_floor) {
				t.push_back({0, 2, 1});
				t.push_back({0, 3, 2});
			}
			hop::trimesh_traceable<S> mesh;
			mesh.build(v.data(), (int)v.size(), t.data(), (int)t.size());
			return K::sweep(mesh, body.get(), K::vec(-2, 0.5 + gap, 0), K::vec(4, 0, 0), margin);
		};
		auto check = [&](bool ok, const hop::collision<S> & c, double deg, double gap, double margin, bool floor_on = true) {
			if (!ok)
				printf("  FAIL %s kind %d crease %.0f° gap %.4f margin %.3f floor %d: t=%.3f n=(%.3f,%.3f,%.3f)\n", type,
				       kind, deg, gap, margin, (int)floor_on, dbl(c.time), dbl(c.normal.x), dbl(c.normal.y), dbl(c.normal.z));
			assert(ok && "a crease blocks only where the body truly runs into it");
		};
		for (double gap : {0.0, -0.0005}) {
			// Into a ramp's foot, steep or gentle: it rides up the ramp's face. The crease is
			// concave, so inactive.
			for (double deg : {20.0, 3.0}) {
				auto c = slide(deg, gap, 0, true);
				check(dbl(c.time) < 1 && close_to(dbl(c.normal.x), -std::sin(deg * pi / 180), 0.01), c, deg, gap, 0);
			}
			// Off a crest onto a slope, gentle (an inactive edge) or sharp (an active one, met
			// level: a graze, not a wall). Without the floor too, where the floor's own contact
			// can't hide it, and with the speculative margin.
			for (double deg : {-3.0, -20.0})
				for (double margin : {0.0, 0.008})
					for (bool with_floor : {true, false}) {
						if (with_floor && margin > 0)
							continue;  // inside the floor's inflated shell, the floor answers at t = 0
						auto c = slide(deg, gap, margin, with_floor);
						check(dbl(c.time) == 1, c, deg, gap, margin, with_floor);
					}
		}
	}
}

// Starting 3 mm into a wall (x = 0, facing +x) and moving away from it, down onto the
// floor 1 m below: an exact trace is not stopped by the wall it leaves but lands on the
// floor, with the wall among the start contacts (#141). Heading into the wall, or with a
// margin (speculative discovery), the wall still answers at time 0.
template <typename S> static void leaves_start_overlap(const char * type) {
	using K = mesh_kit<S>;
	std::vector<typename K::V> v = {K::vec(0, 0, -2), K::vec(0, 0, 2), K::vec(0, 3, 2), K::vec(0, 3, -2),
	                                K::vec(3, 0, -2), K::vec(3, 0, 2)};
	std::vector<typename K::Tri> t = {{0, 2, 1}, {0, 3, 2}, {0, 5, 4}, {0, 1, 5}};
	hop::trimesh_traceable<S> mesh;
	mesh.build(v.data(), (int)v.size(), t.data(), (int)t.size());
	for (int kind = 0; kind < 2; ++kind) {
		auto body = kind == 0 ? K::box(0.5, 0.5, 0.5) : K::capsule(0.5, 0.5, 1.0);
		const char * name = kind == 0 ? "box" : "capsule";
		auto trace = [&](const typename K::V & motion, double margin, hop::collision<S> out[], int max_out) {
			const auto from = K::vec(0.5 - 0.003, 1.5, 0);
			body->set_position(from);
			hop::segment<S> seg;
			typename K::V to;
			hop::add(to, from, motion);
			seg.set_start_end(from, to);
			return mesh.trace_solid(out, max_out, body.get(), typename K::V(), hop::mat3<S>(), seg, num<S>(margin),
			                        hop::default_trace_query);
		};
		auto fail = [&](const char * what, int n, const hop::collision<S> & c) {
			printf("  FAIL %s %s %s: n=%d t=%.4f depth=%.4f n=(%.3f,%.3f,%.3f)\n", type, name, what, n, dbl(c.time),
			       dbl(c.depth), dbl(c.normal.x), dbl(c.normal.y), dbl(c.normal.z));
		};
		hop::collision<S> out[4];
		// Away and down: the floor at t = 0.5, then the wall it started in.
		int n = trace(K::vec(1, -2, 0), 0, out, 4);
		bool ok = n == 2 && close_to(dbl(out[0].time), 0.5, 0.01) && close_to(dbl(out[0].normal.y), 1, 1e-3) &&
		          dbl(out[1].time) == 0 && close_to(dbl(out[1].depth), 0.003, 1e-3) && close_to(dbl(out[1].normal.x), 1, 1e-3);
		if (!ok)
			fail("away and down", n, out[0]);
		assert(ok && "moving out of the wall lands on the floor, the wall a start contact");
		// The blocking hit alone: the floor.
		n = trace(K::vec(1, -2, 0), 0, out, 1);
		ok = n == 1 && close_to(dbl(out[0].time), 0.5, 0.01);
		if (!ok)
			fail("away and down, one result", n, out[0]);
		assert(ok && "the blocking hit is the floor");
		// Away along the wall, nothing ahead: the wall is the start contact.
		n = trace(K::vec(1, 0, 2), 0, out, 4);
		ok = n == 1 && dbl(out[0].time) == 0 && close_to(dbl(out[0].normal.x), 1, 1e-3);
		if (!ok)
			fail("away", n, out[0]);
		assert(ok && "with nothing ahead, the start contact comes first");
		// Into the wall: stopped at once.
		n = trace(K::vec(-1, -2, 0), 0, out, 4);
		ok = n >= 1 && dbl(out[0].time) == 0 && close_to(dbl(out[0].normal.x), 1, 1e-3);
		if (!ok)
			fail("into", n, out[0]);
		assert(ok && "heading into the wall blocks at the start");
		// Discovery: the wall answers at time 0 whichever way the body heads.
		n = trace(K::vec(1, -2, 0), 0.01, out, 4);
		ok = n >= 1 && dbl(out[0].time) == 0 && close_to(dbl(out[0].normal.x), 1, 1e-3);
		if (!ok)
			fail("away with a margin", n, out[0]);
		assert(ok && "a margin trace reports the wall it starts in");
	}
}

template <typename S> static void direct(const char * type) {
	slide_over_seams_reports_nothing<S>(type);
	box_hits_shelf_edge<S>(type);
	sphere_lands_on_shelf_edge<S>(type);
	turned_box_lands_on_shelf_edge<S>(type);
	convex_hits_turned_mesh<S>(type);
	overlap_depth<S>(type);
	crease<S>(type);
	leaves_start_overlap<S>(type);
	printf("  %s: seams, creases, shelf edges, turned mesh, overlap depth and leaving a start overlap ok\n", type);
}

// --- Through the simulator: a frictionless box shoved across a fine flat mesh keeps its
// speed and stays flat ---

template <typename Ground> static void slide_keeps_speed(const char * name, Ground && make_ground) {
	using K = mesh_kit<double>;
	using V = K::V;
	for (double yaw : {0.0, 0.4}) {
		hop::simulator<double> sim;
		auto config = sim.get_config();
		config.gravity = V(0, -20, 0);
		config.default_contact_mode = hop::contact_mode::speculative;
		sim.set_config(config);
		auto world = std::make_shared<hop::solid<double>>();
		world->set_infinite_mass();
		world->set_coefficient_of_gravity(0);
		world->add_shape(std::make_shared<hop::shape<double>>(make_ground()));
		world->set_collision_scope(1);
		world->set_collide_with_scope(0);
		hop::material<double> world_mat;
		world_mat.static_friction = 0;
		world_mat.dynamic_friction = 0;
		world->set_material(world_mat);
		sim.add_solid(world);

		auto box = K::box(0.4, 0.4, 0.4);
		box->set_mass(1);
		box->set_inertia(V(0.1, 0.1, 0.1));
		box->set_orientation(K::yaw(yaw));
		auto box_mat = box->get_material();
		box_mat.static_friction = 0;
		box_mat.dynamic_friction = 0;
		box_mat.restitution = 0;
		box->set_material(box_mat);
		box->set_position(V(-6, 0.4, 0.13));
		sim.add_solid(box);
		box->set_contact_mode(hop::contact_mode::speculative);
		box->set_collision_scope(0);
		box->set_collide_with_scope(1);

		for (int i = 0; i < 30; ++i)
			sim.update(1.0 / 60.0);  // settle
		box->set_velocity(V(4, 0, 0));
		double slowest = 1e9, highest = -1e9, lowest = 1e9, spin = 0;
		for (int i = 0; i < 120; ++i) {
			sim.update(1.0 / 60.0);
			const V p = box->get_position();
			slowest = std::min(slowest, box->get_velocity().x);
			highest = std::max(highest, p.y);
			lowest = std::min(lowest, p.y);
			spin = std::max(spin, hop::length(box->get_angular_velocity()));
		}
		const bool ok = slowest > 3.6 && highest < 0.45 && lowest > 0.35 && spin < 0.5;
		if (!ok)
			printf("  FAIL %s yaw=%.1f: slowest %.3f, y in [%.4f, %.4f], max spin %.3f\n", name, yaw, slowest, lowest,
			       highest, spin);
		assert(ok && "slides across the seams without catching or hopping");
	}
	printf("  a box slides across %s ok\n", name);
}

// --- Several surfaces of one mesh (#125) ---
//
// Bodies shoved into a corner: floor y = 0, walls x = W and z = W. Before a traceable
// reported every surface it touched, one mesh gave each body one contact a tick and let
// a crowd press it in by centimetres.
// walls: 0 one mesh, 1 three meshes, 2 three box solids.
static double corner_press(int kind, int walls) {
	using K = mesh_kit<float>;
	using V = K::V;
	const float W = 3;
	hop::simulator<float> sim;
	auto cfg = sim.get_config();
	cfg.gravity = V(0, -20, 0);
	cfg.default_contact_mode = hop::contact_mode::speculative;
	sim.set_config(cfg);
	std::vector<V> v;
	std::vector<K::Tri> t;
	auto quad = [&](V a, V b, V c, V d) {
		const int i = (int)v.size();
		v.insert(v.end(), {a, b, c, d});
		t.push_back({i, i + 1, i + 2});
		t.push_back({i, i + 2, i + 3});
	};
	quad(V(-10, 0, -10), V(-10, 0, W), V(W, 0, W), V(W, 0, -10));  // floor
	quad(V(W, 0, -10), V(W, 0, W), V(W, 4, W), V(W, 4, -10));      // wall x = W
	quad(V(-10, 0, W), V(-10, 4, W), V(W, 4, W), V(W, 0, W));      // wall z = W
	auto add_wall = [&](std::shared_ptr<hop::shape<float>> shape) {
		auto w = std::make_shared<hop::solid<float>>();
		w->set_infinite_mass();
		w->set_coefficient_of_gravity(0);
		w->add_shape(std::move(shape));
		w->set_collision_scope(1);
		w->set_collide_with_scope(0);
		sim.add_solid(w);
	};
	auto add_mesh = [&](const K::Tri * tris, int n) {
		auto m = std::make_unique<hop::trimesh_traceable<float>>();
		m->build(v.data(), (int)v.size(), tris, n);
		add_wall(std::make_shared<hop::shape<float>>(std::move(m)));
	};
	auto add_box = [&](V lo, V hi) { add_wall(std::make_shared<hop::shape<float>>(hop::aa_box<float>(lo, hi))); };
	if (walls == 0) {
		add_mesh(t.data(), (int)t.size());
	} else if (walls == 1) {
		for (int q = 0; q < 3; ++q)
			add_mesh(&t[2 * q], 2);
	} else {
		add_box(V(-10, -1, -10), V(W, 0, W));
		add_box(V(W, -1, -10), V(W + 1, 4, W));
		add_box(V(-10, -1, W), V(W, 4, W + 1));
	}

	std::vector<std::shared_ptr<hop::solid<float>>> bodies;
	for (int k = 0; k < 6; ++k) {
		auto b = std::make_shared<hop::solid<float>>();
		if (kind == 0)
			b->add_shape(std::make_shared<hop::shape<float>>(hop::aa_box<float>(V(-.25f, -.25f, -.25f), V(.25f, .25f, .25f))));
		else if (kind == 1)
			b->add_shape(std::make_shared<hop::shape<float>>(hop::sphere<float>(V(), .25f)));
		else
			b->add_shape(std::make_shared<hop::shape<float>>(hop::capsule<float>(V(0, -.15f, 0), V(0, .3f, 0), .25f)));
		b->set_mass(1);
		b->set_inertia(V(.04f, .04f, .04f));
		const float d = 0.6f * k * 0.7f;
		b->set_position(V(W - 0.3f - d, kind == 2 ? 0.41f : 0.26f, W - 0.3f - d));
		sim.add_solid(b);
		b->set_contact_mode(hop::contact_mode::speculative);
		b->set_collision_scope(2);
		b->set_collide_with_scope(3);
		bodies.push_back(b);
	}
	double worst = 0;
	for (int i = 0; i < 900; ++i) {
		for (auto & b : bodies)
			b->add_force(V(56.6f, 0, 56.6f));
		sim.update(1.0f / 60.0f);
		if (i < 180) // still settling: without FMA a capsule spikes 4 mm at tick 130
			continue;
		for (auto & b : bodies) {
			// A rolled sphere's bound is its local box turned, up to √3 too big, so a
			// rounded shape is measured by its turned spine.
			hop::aa_box<float> bb;
			const auto & sh = *b->get_shapes()[0];
			if (kind == 0) {
				b->get_bound_about_position(bb);
			} else if (kind == 1) {
				hop::find_bounding_box(bb, sh.get_sphere());
			} else {
				hop::capsule<float> c = sh.get_capsule();
				hop::mul(c.origin, b->get_orientation(), sh.get_capsule().origin);
				hop::mul(c.direction, b->get_orientation(), sh.get_capsule().direction);
				hop::find_bounding_box(bb, c);
			}
			const V p = b->get_position();
			worst = std::max({worst, (double)(p.x + bb.maxs.x - W), (double)(p.z + bb.maxs.z - W),
			                  (double)-(p.y + bb.mins.y)});
		}
	}
	// Nor into each other: capsules held the walls by sinking 40 cm into their neighbours.
	double nested = 0;
	for (size_t i = 0; i < bodies.size(); ++i)
		for (size_t j = 0; j < i; ++j) {
			hop::collision<float> c;
			hop::segment<float> still;
			still.origin = bodies[i]->get_position();
			hop::test_solid(c, bodies[i].get(), still, bodies[j].get(), sim.get_config().epsilon);
			if (c.time <= 0)
				nested = std::max(nested, (double)c.depth);
		}
	if (nested >= 0.03)
		printf("  FAIL kind %d walls %d: %.4f into each other\n", kind, walls, nested);
	assert(nested < 0.03 && "a crowd holds itself apart");
	return worst;
}

// Every kind against every wall build (#125, #139).
static void corner_holds() {
	const char * kinds[] = {"boxes", "spheres", "capsules"};
	const char * walls[] = {"one mesh", "three meshes", "three boxes"};
	for (int kind = 0; kind < 3; ++kind) {
		for (int w = 0; w < 3; ++w) {
			const double in = corner_press(kind, w);
			if (in >= 0.003)
				printf("  FAIL corner of %s lets %s %.4f in\n", walls[w], kinds[kind], in);
			assert(in < 0.003 && "a corner holds a crowd");
		}
		printf("  a corner holds a crowd of %s ok\n", kinds[kind]);
	}
}

int main() {
	printf("test_mesh_sweeps:\n");
	direct<double>("double");
	direct<float>("float");
	direct<hop::fixed32>("fixed32");
	direct<hop::fixed16>("fixed16");
	slide_keeps_speed("a trimesh", [] { return mesh_kit<double>::floor(-10, 10, -10, 10, 0, 40); });
	slide_keeps_speed("a heightfield", [] {
		const int n = 41;
		std::vector<float> h(n * n, 0.0f);
		auto f = std::make_unique<hop::heightfield_traceable<double>>();
		f->build(n, n, h.data(), mesh_kit<double>::vec(0.5, 1, 0.5), mesh_kit<double>::V());
		return f;
	});
	corner_holds();
	printf("ALL PASSED\n");
	return 0;
}
