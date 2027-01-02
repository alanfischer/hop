#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>

using namespace hop;

// A frictionless surface with restitution `cor`, combined as minimum so it governs a
// contact with a default-material (average) partner.
template <typename T> static material<T> elastic(T cor) {
	material<T> m;
	m.restitution = cor;
	m.combine = restitution_combine::minimum;
	m.static_friction = T {};
	m.dynamic_friction = T {};
	return m;
}

static constexpr float EPS = 0.1f;

static bool approx(float a, float b, float tol = EPS) { return std::fabs(a - b) < tol; }

// A traceable floor at z=0 for testing traceable dispatch paths.
// Implements collision by tracing the other solid's bounding box lowest z
// extent against the floor plane.
template <typename T> class test_floor_traceable : public hop::traceable<T> {
	using tr = scalar_traits<T>;

public:
	void get_bound(aa_box<T> & result) override {
		result.mins = { tr::from_int(-10), tr::from_int(-10), -tr::one() };
		result.maxs = { tr::from_int(10), tr::from_int(10), T {} };
	}

	// The floor is the plane z=0 in local space; a rotation just turns its normal.
	// Working with the world-space rotated plane (n = R·ẑ through `position`) needs
	// no query transform and is identity-equivalent to the old z-axis version.
	void trace_segment(collision<T> & result, const vec3<T> & position, const mat3<T> & orientation,
	                   const segment<T> & seg, const trace_query &) override {
		vec3<T> n;
		mul(n, orientation, vec3<T>(T {}, T {}, tr::one())); // world floor normal
		T denom = dot(n, seg.direction);
		if (denom >= T {})
			return;
		T t = (dot(n, position) - dot(n, seg.origin)) / denom;
		if (t >= T {} && t <= tr::one() && t < result.time) {
			result.time = t;
			mul(result.point, seg.direction, t);
			add(result.point, seg.origin);
			result.normal = n;
		}
	}

	int trace_solid(collision<T> out[], int max_out, solid<T> * s, const vec3<T> & position, const mat3<T> & orientation,
	                const segment<T> & seg, T margin, const trace_query & query) override {
		if (max_out < 1)
			return 0;
		out[0].reset();
		trace_one(out[0], s, position, orientation, seg, margin, query);
		return out[0].time < scalar_traits<T>::one() || out[0].depth > T {} ? 1 : 0;
	}

	void trace_one(collision<T> & result, solid<T> * s, const vec3<T> & position, const mat3<T> & orientation,
	                 const segment<T> & seg, T margin, const trace_query &) {
		vec3<T> n, neg_n;
		mul(n, orientation, vec3<T>(T {}, T {}, tr::one()));
		neg(neg_n, n);
		// Deepest extent of the mover toward the floor (along -n) over its shapes.
		T deepest = T {};
		for (auto & shape : s->get_shapes()) {
			vec3<T> sup;
			support(sup, *shape, neg_n);
			T extent = dot(sup, neg_n);
			if (extent > deepest)
				deepest = extent;
		}
		// Signed distance of the mover's deepest point to the plane (through
		// `position`, normal n) at the sweep start. The inflated surface is at
		// `margin`; recover the true gap as (margin - depth).
		T deepest_dist = (dot(n, seg.origin) - dot(n, position)) - deepest;
		if (deepest_dist <= margin) {
			if (result.time > T {}) {
				result.time = T {};
				result.point.set(seg.origin);
				result.normal = n;
				result.depth = margin - deepest_dist;
				fill_impact(result, position, n);
			}
			return;
		}
		T denom = dot(n, seg.direction);
		if (denom >= T {})
			return; // moving away from / parallel to the floor
		T t = (margin - deepest_dist) / denom;
		if (t >= T {} && t <= tr::one() && t < result.time) {
			result.time = t;
			mul(result.point, seg.direction, t);
			add(result.point, seg.origin);
			result.normal = n;
			fill_impact(result, position, n);
		}
	}

private:
	// traceable contract: impact = world contact point on the floor surface (the
	// mover origin projected onto the plane through `position` with normal n).
	void fill_impact(collision<T> & result, const vec3<T> & position, const vec3<T> & n) {
		T g = dot(n, result.point) - dot(n, position);
		vec3<T> ns;
		mul(ns, n, g);
		sub(result.impact, result.point, ns);
	}
};

// Helper: create a traceable floor at z=0
template <typename T>
static std::shared_ptr<solid<T>> make_traceable_floor(simulator<T> & sim, test_floor_traceable<T> & traceable) {
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_coefficient_of_gravity(T {});
	material<T> wall_mat;
	wall_mat.restitution = scalar_traits<T>::one();
	wall->set_material(wall_mat);
	wall->add_shape(std::make_shared<shape<T>>(&traceable));
	sim.add_solid(wall);
	return wall;
}

// Helper: create a floor wall at z=0
template <typename T> static std::shared_ptr<solid<T>> make_floor(simulator<T> & sim) {
	using tr = scalar_traits<T>;
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_coefficient_of_gravity(T {});
	material<T> wall_mat;
	wall_mat.restitution = tr::one();
	wall->set_material(wall_mat);
	wall->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(tr::from_int(-10), tr::from_int(-10), -tr::one()),
	                                                     vec3<T>(tr::from_int(10), tr::from_int(10), T {}))));
	sim.add_solid(wall);
	return wall;
}

// Helper: a static, perfectly elastic, FRICTIONLESS box at `pos`. Friction is averaged
// across a pair (see solve_contacts), so make_floor's default 0.5 would dissipate on any
// angled hit — energy-conservation tests need this instead.
template <typename T> static std::shared_ptr<solid<T>> make_frictionless_wall(simulator<T> & sim, const aa_box<T> & box, const vec3<T> & pos) {
	using tr = scalar_traits<T>;
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_coefficient_of_gravity(T {});
	material<T> wall_mat;
	wall_mat.restitution = tr::one();
	wall_mat.static_friction = T {};
	wall_mat.dynamic_friction = T {};
	wall->set_material(wall_mat);
	wall->add_shape(std::make_shared<shape<T>>(box));
	wall->set_position(pos);
	sim.add_solid(wall);
	return wall;
}

// Helper: create a convex cube with given half-extent
template <typename T> static hop::convex_solid<T> make_convex_cube(T half) {
	using tr = scalar_traits<T>;
	T one = tr::one();
	T zero = T {};
	T neg_one = -one;
	hop::convex_solid<T> cs;
	cs.planes.push_back(hop::plane<T>(one, zero, zero, half));
	cs.planes.push_back(hop::plane<T>(neg_one, zero, zero, half));
	cs.planes.push_back(hop::plane<T>(zero, one, zero, half));
	cs.planes.push_back(hop::plane<T>(zero, neg_one, zero, half));
	cs.planes.push_back(hop::plane<T>(zero, zero, one, half));
	cs.planes.push_back(hop::plane<T>(zero, zero, neg_one, half));
	return cs;
}

// Helper: create a convex floor at z=0 as a convex_solid (thick slab), `half` wide each way
template <typename T>
static std::shared_ptr<solid<T>> make_convex_floor(simulator<T> & sim, T half = scalar_traits<T>::from_int(10)) {
	using tr = scalar_traits<T>;
	T one = tr::one();
	T zero = T {};
	T neg_one = -one;
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_coefficient_of_gravity(zero);
	material<T> wall_mat;
	wall_mat.restitution = one;
	wall->set_material(wall_mat);
	// Convex slab: 6 planes forming a 2·half x 2·half x 1 box centered at z=-0.5
	hop::convex_solid<T> cs;
	cs.planes.push_back(hop::plane<T>(zero, zero, one, zero));              // top face at z=0
	cs.planes.push_back(hop::plane<T>(zero, zero, neg_one, one));           // bottom face at z=-1
	cs.planes.push_back(hop::plane<T>(one, zero, zero, half));     // +x
	cs.planes.push_back(hop::plane<T>(neg_one, zero, zero, half)); // -x
	cs.planes.push_back(hop::plane<T>(zero, one, zero, half));     // +y
	cs.planes.push_back(hop::plane<T>(zero, neg_one, zero, half)); // -y
	wall->add_shape(std::make_shared<shape<T>>(cs));
	sim.add_solid(wall);
	return wall;
}

// A frictionless, perfectly elastic unit-mass sphere dropped from z — the recipe both
// bounce tests below need.
template <typename T> static std::shared_ptr<solid<T>> make_bouncy_sphere(simulator<T> & sim, T z) {
	using tr = scalar_traits<T>;
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	s->set_material(elastic<T>(tr::one()));
	s->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s->set_position({ T {}, T {}, z });
	sim.add_solid(s);
	return s;
}

// Test: sphere drops onto floor and bounces (COR=1 should preserve energy)
template <typename T> static void test_sphere_floor_bounce(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_floor_bounce[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	auto sphere = make_bouncy_sphere(sim, tr::from_int(5));

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(sphere->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.4f);
	printf("OK\n");
}

// Worst fraction of its initial energy a frictionless cor=1 body keeps over `ticks`.
// E = ½v² + g·h in float, so one threshold reads the same for every T; g comes from
// the simulator so the potential term uses the value the integrator actually applied.
// Tracks the minimum rather than the final sample because energy oscillates within a
// bounce, making an end-of-run reading phase-dependent.
template <typename T> static float retained_energy(simulator<T> & sim, const solid<T> & body, int ticks) {
	using tr = scalar_traits<T>;
	const float g = -tr::to_float(sim.get_config().gravity.z);
	auto energy = [&]() {
		return 0.5f * tr::to_float(length_squared(body.get_velocity())) + g * tr::to_float(body.get_position().z);
	};
	sim.update(tr::from_milli(16)); // one tick in, so e0 is a post-gravity baseline
	const float e0 = energy();
	float lowest = e0;
	for (int i = 0; i < ticks; ++i) {
		sim.update(tr::from_milli(16));
		float e = energy();
		if (e < lowest)
			lowest = e;
	}
	return lowest / e0;
}

// Test: a cor=1 ball bouncing on a floor must not bleed energy tick after tick. The
// restitution reference credits only the untravelled part of the tick's gravity
// increment (see solve_contacts); crediting none of it cost one tick of height per
// bounce. Checks total energy rather than a z-height because float and fixed32 hide
// the leak whenever they stay phase-locked to the tick grid — only fixed16's
// quantized rebound broke that lock, so a height check would pass on two of three.
template <typename T> static void test_bounce_energy_conservation(const char * label) {
	using tr = scalar_traits<T>;
	printf("  bounce_energy_conservation[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);
	auto ball = make_bouncy_sphere(sim, tr::from_int(3));

	float retained = retained_energy(sim, *ball, 1200); // ~13 bounces at dt = 16 ms
	printf("retained=%.3f ", retained);
	// Pre-fix: fixed16 fell to 0.56, float to 0.87. The residual few percent is the
	// tick-quantized bounce itself, not a drift.
	assert(retained > 0.97f);
	printf("OK\n");
}

// Test: the same conservation check with angled hits and multi-contact ticks, where
// update_solid's sweep snaps to one contact and slides the remainder into the next.
// Guards the whole path rather than the head-on case the test above pins; note it does
// NOT discriminate the toi composition on its own, since the second contact here is a
// vertical wall and gravity has no component along that normal.
template <typename T> static void test_corner_bounce_energy_conservation(const char * label) {
	using tr = scalar_traits<T>;
	printf("  corner_bounce_energy_conservation[%s]: ", label);
	simulator<T> sim;

	// Closed frictionless room, so the body keeps hitting things for the whole run.
	const T zero {}, h = tr::from_int(3), thick = tr::one(), top = tr::from_int(6);
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(-h, -h, -thick), vec3<T>(h, h, zero)), vec3<T>());
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(-h, -h, zero), vec3<T>(h, h, thick)), vec3<T>(zero, zero, top));
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(-thick, -h, zero), vec3<T>(zero, h, top)), vec3<T>(-h, zero, zero));
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(zero, -h, zero), vec3<T>(thick, h, top)), vec3<T>(h, zero, zero));
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(-h, -thick, zero), vec3<T>(h, zero, top)), vec3<T>(zero, -h, zero));
	make_frictionless_wall(sim, aa_box<T>(vec3<T>(-h, zero, zero), vec3<T>(h, thick, top)), vec3<T>(zero, h, zero));

	auto ball = make_bouncy_sphere(sim, tr::from_int(4));
	ball->set_position({ tr::one(), zero, tr::from_int(4) });
	// Aimed into a corner fast enough that a floor and a wall land in the same tick.
	ball->set_velocity({ -tr::from_int(7), -tr::from_int(6), -tr::from_int(5) });

	float retained = retained_energy(sim, *ball, 1500);
	printf("retained=%.3f ", retained);
	assert(retained > 0.97f); // pre-fix: 0.895
	printf("OK\n");
}

// Test: box-box collision — two boxes moving toward each other
template <typename T> static void test_box_box_collision(const char * label) {
	using tr = scalar_traits<T>;
	printf("  box_box_collision[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto box1 = std::make_shared<solid<T>>();
	box1->set_mass(tr::one());
	box1->set_material(elastic<T>(tr::one()));
	box1->add_shape(
	    std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	box1->set_position({ -tr::from_int(3), T {}, T {} });
	box1->set_velocity({ tr::from_int(2), T {}, T {} });
	sim.add_solid(box1);

	auto box2 = std::make_shared<solid<T>>();
	box2->set_mass(tr::one());
	box2->set_material(elastic<T>(tr::one()));
	box2->add_shape(
	    std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	box2->set_position({ tr::from_int(3), T {}, T {} });
	box2->set_velocity({ -tr::from_int(2), T {}, T {} });
	sim.add_solid(box2);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float v1x = tr::to_float(box1->get_velocity().x);
	float v2x = tr::to_float(box2->get_velocity().x);
	printf("v1x=%.2f v2x=%.2f ", v1x, v2x);
	assert(v1x < -1.0f);
	assert(v2x > 1.0f);
	printf("OK\n");
}

// Test: sphere-sphere collision
template <typename T> static void test_sphere_sphere_collision(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_sphere_collision[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_material(elastic<T>(tr::one()));
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s1->set_position({ -tr::from_int(3), T {}, T {} });
	s1->set_velocity({ tr::from_int(3), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_material(elastic<T>(tr::one()));
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s2->set_position({ tr::from_int(3), T {}, T {} });
	s2->set_velocity({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(s2);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float v1x = tr::to_float(s1->get_velocity().x);
	float v2x = tr::to_float(s2->get_velocity().x);
	printf("v1x=%.2f v2x=%.2f ", v1x, v2x);
	assert(v1x < -1.0f);
	assert(v2x > 1.0f);
	printf("OK\n");
}

// Test: capsule-box collision
template <typename T> static void test_capsule_box_collision(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_box_collision[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	auto cap = std::make_shared<solid<T>>();
	cap->set_mass(tr::one());
	cap->set_material(elastic<T>(tr::from_milli(800)));
	cap->add_shape(std::make_shared<shape<T>>(hop::capsule<T>(vec3<T>(), vec3<T>(T {}, T {}, tr::one()), tr::from_milli(300))));
	cap->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(cap);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(cap->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.2f);
	printf("OK\n");
}

// Test: restitution — COR=0 should stop bouncing
template <typename T> static void test_inelastic_collision(const char * label) {
	using tr = scalar_traits<T>;
	printf("  inelastic_collision[%s]: ", label);
	simulator<T> sim;

	auto floor = make_floor(sim);
	auto floor_mat = floor->get_material();
	floor_mat.restitution = T {};
	floor->set_material(floor_mat);

	auto sphere = std::make_shared<solid<T>>();
	sphere->set_mass(tr::one());
	sphere->set_material(elastic<T>(T {}));
	sphere->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sphere->set_position({ T {}, T {}, tr::from_int(3) });
	sim.add_solid(sphere);

	for (int i = 0; i < 300; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(sphere->get_position().z);
	float vz = tr::to_float(sphere->get_velocity().z);
	printf("z=%.2f vz=%.2f ", z, vz);
	assert(z < 1.5f);
	assert(std::fabs(vz) < 1.0f);
	printf("OK\n");
}

// Test: deactivation (sleeping)
template <typename T> static void test_deactivation(const char * label) {
	using tr = scalar_traits<T>;
	printf("  deactivation[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	auto sphere = std::make_shared<solid<T>>();
	sphere->set_mass(tr::one());
	material<T> sphere_mat;
	sphere_mat.restitution = T {};
	sphere_mat.combine = restitution_combine::minimum;
	sphere->set_material(sphere_mat);
	sphere->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sphere->set_position({ T {}, T {}, tr::from_int(2) });
	sim.add_solid(sphere);

	for (int i = 0; i < 500; ++i)
		sim.update(tr::from_milli(10));

	bool active = sphere->active();
	printf("active=%d ", active);
	assert(!active);
	printf("OK\n");
}

// Test: scope filtering — non-matching scopes should not collide
template <typename T> static void test_scope_filtering(const char * label) {
	using tr = scalar_traits<T>;
	printf("  scope_filtering[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collision_scope(1);
	s1->set_collide_with_scope(1);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s1->set_position({ -tr::from_int(2), T {}, T {} });
	s1->set_velocity({ tr::from_int(3), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collision_scope(2);
	s2->set_collide_with_scope(2);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s2->set_position({ tr::from_int(2), T {}, T {} });
	s2->set_velocity({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(s2);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float x1 = tr::to_float(s1->get_position().x);
	float x2 = tr::to_float(s2->get_position().x);
	printf("x1=%.2f x2=%.2f ", x1, x2);
	assert(x1 > 0.0f);
	assert(x2 < 0.0f);
	printf("OK\n");
}

// Test: constraint (rope — default: pulls only when stretched past rest_length)
template <typename T> static void test_constraint(const char * label) {
	using tr = scalar_traits<T>;
	printf("  constraint[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collide_with_scope(0);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s1->set_position({ -tr::from_int(2), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collide_with_scope(0);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	s2->set_position({ tr::from_int(2), T {}, T {} });
	sim.add_solid(s2);

	auto c = std::make_shared<constraint<T>>(s1, s2);
	c->set_spring_constant(tr::from_int(10));
	c->set_damping_constant(tr::one());
	sim.add_constraint(c);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float dist = std::fabs(tr::to_float(s1->get_position().x) - tr::to_float(s2->get_position().x));
	printf("dist=%.2f ", dist);
	assert(dist < 4.0f);
	printf("OK\n");
}

// Test: spring constraint (bilateral) — pushes apart when too close, pulls when too far.
// Bodies start at distance 0.5, spring rest length is 2.0; they should end up roughly 2.0 apart.
template <typename T> static void test_spring_constraint(const char * label) {
	using tr = scalar_traits<T>;
	printf("  spring_constraint[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collide_with_scope(0);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s1->set_position({ -tr::from_milli(250), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collide_with_scope(0);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s2->set_position({ tr::from_milli(250), T {}, T {} });
	sim.add_solid(s2);

	auto c = std::make_shared<constraint<T>>(s1, s2);
	c->set_type(constraint<T>::type::spring);
	c->set_rest_length(tr::from_int(2));
	c->set_spring_constant(tr::from_int(10));
	c->set_damping_constant(tr::from_int(2));
	sim.add_constraint(c);

	for (int i = 0; i < 400; ++i)
		sim.update(tr::from_milli(10));

	float dist = std::fabs(tr::to_float(s1->get_position().x) - tr::to_float(s2->get_position().x));
	printf("dist=%.2f ", dist);
	// Started at 0.5 apart; spring (rest=2.0) must push them apart past the initial gap.
	assert(dist > 1.5f && dist < 2.5f);
	printf("OK\n");
}

// Test: local anchor offsets shift where the constraint attaches. Two bodies starting at the
// same X, anchor_a at (+1,0,0) on s1 and anchor_b at (-1,0,0) on s2: rope with rest=0 should
// pull anchors together, which equilibrates with the bodies' centers ~2 apart.
template <typename T> static void test_constraint_anchors(const char * label) {
	using tr = scalar_traits<T>;
	printf("  constraint_anchors[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collide_with_scope(0);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s1->set_position({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collide_with_scope(0);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s2->set_position({ tr::from_int(3), T {}, T {} });
	sim.add_solid(s2);

	auto c = std::make_shared<constraint<T>>(s1, s2);
	c->set_type(constraint<T>::type::spring);
	c->set_rest_length(T {});
	c->set_local_anchor_a({ tr::one(), T {}, T {} });   // +1 on s1 (toward s2)
	c->set_local_anchor_b({ -tr::one(), T {}, T {} });  // -1 on s2 (toward s1)
	c->set_spring_constant(tr::from_int(5));
	c->set_damping_constant(tr::from_int(6));  // overdamped — fixed16 settles cleanly
	sim.add_constraint(c);

	for (int i = 0; i < 800; ++i)
		sim.update(tr::from_milli(10));

	// When anchors meet (rest=0), the centers are |anchor_a| + |anchor_b| = 2 apart.
	float dist = std::fabs(tr::to_float(s1->get_position().x) - tr::to_float(s2->get_position().x));
	printf("dist=%.2f ", dist);
	assert(dist > 1.7f && dist < 2.3f);
	printf("OK\n");
}

// A sphere or capsule swept onto a big convex_solid stops at its face. Under GJK, fixed16
// lost the contact to cancellation on a slab this wide and the sweep passed straight through.
template <typename T> static void test_rounded_onto_big_convex(const char * label) {
	using tr = scalar_traits<T>;
	for (int capsule = 0; capsule < 2; ++capsule) {
		simulator<T> sim;
		auto slab = make_convex_floor(sim, tr::from_int(20));
		const T r = tr::from_milli(400), gap = tr::from_milli(3);
		auto b = std::make_shared<solid<T>>();
		b->set_mass(tr::one());
		if (capsule)
			b->add_shape(std::make_shared<shape<T>>(hop::capsule<T>({}, { tr::from_milli(300), T {}, T {} }, r)));
		else
			b->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(r)));
		const vec3<T> p0(tr::from_milli(123), tr::from_milli(456), r + gap);
		b->set_position(p0);
		sim.add_solid(b);
		segment<T> seg;
		seg.set_start_dir(p0, { T {}, T {}, -tr::from_milli(20) });
		collision<T> c;
		sim.test_solid(c, b.get(), seg, slab.get());
		const float travel = tr::to_float(c.time) * 0.02f;
		printf("  rounded_onto_big_convex[%s %s]: t=%.4f, stops %.2f mm short ", label, capsule ? "capsule" : "sphere",
		       tr::to_float(c.time), (0.003f - travel) * 1000);
		assert(c.time < tr::one());
		assert(travel <= 0.003f && travel > 0.0015f);
		printf("OK\n");
	}
}

// Coulomb friction for a light body: a 20 g box on a floor (mu 0.5) pushed by 2·mu·m·g
// slides at mu·g whatever its mass. In fixed16 a friction impulse that small was tested
// non-zero by squaring it, which rounds to 0 below ~0.004, so a non-rotating box had no
// friction at all (a ≈ 2·mu·g); and the cone's magnitude came from length(), so a
// rotating one had too much (a ≈ 0.7·mu·g).
template <typename T> static void test_light_body_friction(const char * label) {
	using tr = scalar_traits<T>;
	for (int rotating = 0; rotating < 2; ++rotating) {
		simulator<T> sim;
		const T mu = tr::half(), mass = tr::from_milli(20), h = tr::from_milli(100);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T {});
		material<T> floor_mat;
		floor_mat.static_friction = mu;
		floor_mat.dynamic_friction = mu;
		floor->set_material(floor_mat);
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>({ -tr::from_int(50), -tr::from_int(5), -tr::one() }, { tr::from_int(50), tr::from_int(5), T {} })));
		sim.add_solid(floor);
		auto b = std::make_shared<solid<T>>();
		b->set_mass(mass);
		material<T> b_mat;
		b_mat.static_friction = mu;
		b_mat.dynamic_friction = mu;
		b->set_material(b_mat);
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>({ -h, -h, -h }, { h, h, h })));
		if (rotating) {
			const T I = mass * tr::from_milli(80) / tr::from_int(12);
			b->set_inertia({ I, I, I });
		}
		b->set_position({ T {}, T {}, h });
		sim.add_solid(b);
		for (int i = 0; i < 50; ++i)
			sim.update(tr::from_milli(10));
		const T push = tr::from_int(2) * mu * mass * tr::from_milli(9810);
		const float v0 = tr::to_float(b->get_velocity().x);
		for (int i = 0; i < 100; ++i) {
			b->add_force({ push, T {}, T {} });
			b->activate();
			sim.update(tr::from_milli(10));
		}
		const float a = tr::to_float(b->get_velocity().x) - v0; // over 1 s
		printf("  light_body_friction[%s %s]: a=%.3f (expected 4.905) ", label, rotating ? "rotating" : "linear", a);
		// A box that can turn is held by a manifold, whose rows share the friction budget
		// less exactly than a single point does: it comes out 4-9% short, on either
		// contact path (speculative always had it; sweep_slide has since its resting
		// manifold). The box that can't turn keeps the tight bound.
		assert(std::fabs(a - 4.905f) < (rotating ? 0.6f : 0.3f));
		printf("OK\n");
	}
}

// A stiff zero-rest-length spring holds a hanging body m·g/k below its anchor. fixed16's
// length() reads any separation under ~4 mm as 0, which left such a spring pushing nothing
// until the body had sagged past it: at k = 5000 the 1.96 mm sag came out 4.1 mm.
template <typename T> static void test_spring_holds_near_its_anchor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  spring_holds_near_its_anchor[%s]: ", label);
	simulator<T> sim;
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	s->set_collide_with_scope(0);
	s->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	sim.add_solid(s);
	auto c = std::make_shared<constraint<T>>(s, vec3<T> {});
	c->set_type(constraint<T>::type::spring);
	c->set_rest_length(T {});
	c->set_spring_constant(tr::from_int(5000));
	c->set_damping_constant(tr::from_int(141)); // critical: 2·sqrt(k·m)
	sim.add_constraint(c);
	for (int i = 0; i < 400; ++i)
		sim.update(tr::from_milli(10));
	const float sag = -tr::to_float(s->get_position().z);
	const float expected = 9.81f / 5000.0f;
	printf("sag=%.2f mm (expected %.2f) ", sag * 1000, expected * 1000);
	assert(std::fabs(sag - expected) < expected * 0.1f);
	printf("OK\n");
}

// Test: load-aware sleep. A sprung pair settling toward equilibrium can hit the sleep
// velocity threshold simultaneously at non-rest — without the constraint::is_loaded check
// in the deactivation loop, both bodies freeze mid-decay and the system never reaches its
// rest length. With it, they stay awake until the spring is actually unloaded.
template <typename T> static void test_spring_sleep_aware(const char * label) {
	using tr = scalar_traits<T>;
	printf("  spring_sleep_aware[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collide_with_scope(0);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s1->set_position({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collide_with_scope(0);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s2->set_position({ tr::from_int(3), T {}, T {} });
	sim.add_solid(s2);

	auto c = std::make_shared<constraint<T>>(s1, s2);
	c->set_type(constraint<T>::type::spring);
	c->set_rest_length(tr::from_int(2));
	c->set_spring_constant(tr::from_int(5));
	c->set_damping_constant(tr::from_int(6));  // overdamped — slow tail crosses the sleep gate before rest
	sim.add_constraint(c);

	for (int i = 0; i < 600; ++i)
		sim.update(tr::from_milli(10));

	float dist = std::fabs(tr::to_float(s1->get_position().x) - tr::to_float(s2->get_position().x));
	printf("dist=%.2f ", dist);
	assert(dist < 2.05f);
	printf("OK\n");
}

// Test: a rope at rest (slack, below rest length) should still allow its endpoints to sleep —
// load-aware sleep must not over-correct and pin every constrained body awake.
template <typename T> static void test_rope_slack_sleeps(const char * label) {
	using tr = scalar_traits<T>;
	printf("  rope_slack_sleeps[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->set_collide_with_scope(0);
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s1->set_position({ -tr::half(), T {}, T {} });
	sim.add_solid(s1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->set_collide_with_scope(0);
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(100))));
	s2->set_position({ tr::half(), T {}, T {} });
	sim.add_solid(s2);

	// Rope rest = 2; bodies 1 apart — well within slack, no force.
	auto c = std::make_shared<constraint<T>>(s1, s2);
	c->set_rest_length(tr::from_int(2));
	sim.add_constraint(c);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	assert(!s1->active());
	assert(!s2->active());
	printf("OK\n");
}

// Test: add/remove solid
template <typename T> static void test_add_remove_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  add_remove_solid[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	s1->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sim.add_solid(s1);
	assert(sim.get_solids().size() == 1);

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	s2->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sim.add_solid(s2);
	assert(sim.get_solids().size() == 2);

	sim.remove_solid(s1);
	assert(sim.get_solids().size() == 1);

	sim.remove_solid(s2);
	assert(sim.get_solids().size() == 0);

	printf("OK\n");
}

// Test: impact point for sphere dropping onto floor
template <typename T> static void test_impact_sphere_on_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  impact_sphere_on_floor[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	collision<T> last_col;
	bool got = false;

	auto sph = std::make_shared<solid<T>>();
	sph->set_mass(tr::one());
	sph->set_material(elastic<T>(tr::one()));
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sph->set_position({ T {}, T {}, tr::from_int(2) });
	sph->set_collision_callback([&](const collision<T> & c) {
		last_col.set(c);
		got = true;
	});
	sim.add_solid(sph);

	for (int i = 0; i < 200 && !got; ++i)
		sim.update(tr::from_milli(10));

	assert(got);
	float pz = tr::to_float(last_col.point.z);
	float iz = tr::to_float(last_col.impact.z);
	printf("point.z=%.2f impact.z=%.2f ", pz, iz);
	assert(approx(pz, 0.5f, 0.15f));
	assert(approx(iz, 0.0f, 0.15f));
	printf("OK\n");
}

// Test: impact point for segment trace (should equal point)
template <typename T> static void test_impact_segment_trace(const char * label) {
	using tr = scalar_traits<T>;
	printf("  impact_segment_trace[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	collision<T> result;
	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { T {}, T {}, -tr::from_int(10) };
	sim.trace_segment(result, seg);

	float pz = tr::to_float(result.point.z);
	float iz = tr::to_float(result.impact.z);
	printf("point.z=%.2f impact.z=%.2f ", pz, iz);
	assert(approx(pz, 0.0f, 0.01f));
	assert(approx(iz, pz, 0.001f));
	printf("OK\n");
}

// Test: impact point for box-on-floor collision
template <typename T> static void test_impact_box_on_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  impact_box_on_floor[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	collision<T> last_col;
	bool got = false;

	auto box = std::make_shared<solid<T>>();
	box->set_mass(tr::one());
	box->set_material(elastic<T>(tr::one()));
	box->add_shape(
	    std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	box->set_position({ T {}, T {}, tr::from_int(3) });
	box->set_collision_callback([&](const collision<T> & c) {
		last_col.set(c);
		got = true;
	});
	sim.add_solid(box);

	for (int i = 0; i < 200 && !got; ++i)
		sim.update(tr::from_milli(10));

	assert(got);
	float pz = tr::to_float(last_col.point.z);
	float iz = tr::to_float(last_col.impact.z);
	printf("point.z=%.2f impact.z=%.2f ", pz, iz);
	assert(approx(pz, 0.5f, 0.15f));
	assert(approx(iz, 0.0f, 0.15f));
	printf("OK\n");
}

// Test: a solid resting on a TRACEABLE floor reports impact ON the floor surface,
// not at the mover center. Guards the traceable contact-point contract and the
// collide.h no-clobber (it used to copy col.point over the traceable's impact).
template <typename T> static void test_impact_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  impact_traceable_floor[%s]: ", label);
	simulator<T> sim;

	test_floor_traceable<T> traceable;
	make_traceable_floor(sim, traceable);

	collision<T> last_col;
	bool got = false;

	auto sph = std::make_shared<solid<T>>();
	sph->set_mass(tr::one());
	sph->set_material(elastic<T>(tr::one()));
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sph->set_position({ T {}, T {}, tr::from_int(2) });
	sph->set_collision_callback([&](const collision<T> & c) {
		last_col.set(c);
		got = true;
	});
	sim.add_solid(sph);

	for (int i = 0; i < 200 && !got; ++i)
		sim.update(tr::from_milli(10));

	assert(got);
	float pz = tr::to_float(last_col.point.z);
	float iz = tr::to_float(last_col.impact.z);
	printf("point.z=%.2f impact.z=%.2f ", pz, iz);
	assert(approx(pz, 0.5f, 0.2f)); // mover origin ~one radius above the floor
	assert(approx(iz, 0.0f, 0.2f)); // contact ON the floor (was ≈point before fix)
	printf("OK\n");
}

// Test: sphere-capsule collision — sphere hits a static capsule head-on
template <typename T> static void test_sphere_capsule_collision(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_capsule_collision[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto cap = std::make_shared<solid<T>>();
	cap->set_infinite_mass();
	cap->set_coefficient_of_gravity(T {});
	material<T> cap_mat;
	cap_mat.restitution = tr::one();
	cap->set_material(cap_mat);
	cap->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, -tr::one()), vec3<T>(T {}, T {}, tr::from_int(2)), tr::half())));
	cap->set_position({ T {}, T {}, T {} });
	sim.add_solid(cap);

	auto sph = std::make_shared<solid<T>>();
	sph->set_mass(tr::one());
	sph->set_material(elastic<T>(tr::one()));
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	sph->set_position({ tr::from_int(5), T {}, T {} });
	sph->set_velocity({ -tr::from_int(5), T {}, T {} });
	sim.add_solid(sph);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float vx = tr::to_float(sph->get_velocity().x);
	printf("vx=%.2f ", vx);
	assert(vx > 1.0f);
	printf("OK\n");
}

// Test: two perpendicular capsules — one drops onto the other's midpoint.
template <typename T> static void test_capsule_capsule_perpendicular(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_capsule_perpendicular[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto c1 = std::make_shared<solid<T>>();
	c1->set_infinite_mass();
	c1->set_coefficient_of_gravity(T {});
	material<T> c1_mat;
	c1_mat.restitution = tr::one();
	c1->set_material(c1_mat);
	c1->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(-tr::from_int(2), T {}, T {}), vec3<T>(tr::from_int(4), T {}, T {}), tr::from_milli(300))));
	c1->set_position({ T {}, T {}, T {} });
	sim.add_solid(c1);

	auto c2 = std::make_shared<solid<T>>();
	c2->set_mass(tr::one());
	c2->set_material(elastic<T>(tr::one()));
	c2->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, -tr::from_int(2), T {}), vec3<T>(T {}, tr::from_int(4), T {}), tr::from_milli(300))));
	c2->set_position({ T {}, T {}, tr::from_int(3) });
	c2->set_velocity({ T {}, T {}, -tr::from_int(5) });
	sim.add_solid(c2);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(c2->get_position().z);
	float vz = tr::to_float(c2->get_velocity().z);
	printf("z=%.2f vz=%.2f ", z, vz);
	assert(z > 0.3f);
	assert(vz > 0.0f);
	printf("OK\n");
}

// A turned capsule is where its turn puts it, against a sphere and against a capsule. The
// rounded×rounded pairs read the spine in the shape's own frame, so a capsule turned to lie
// along y was traced standing along z: a body passing its side went straight through.
template <typename T> static void test_tilted_capsule_rounded_pairs(const char * label) {
	using tr = scalar_traits<T>;
	printf("  tilted_capsule_rounded_pairs[%s]: ", label);
	for (int mover = 0; mover < 2; ++mover) { // a sphere, then a capsule lying along x
		simulator<T> sim;
		{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }
		// Spine along z, turned a quarter about x: it lies along y, from -1 to 1.
		auto cap = sim.add_body(rounded_box<T>::capsule(2, tr::one(), tr::from_milli(300)), { T {}, T {}, T {} }, T {}, body_static);
		quat<T> q;
		set_quat_from_axis_angle(q, vec3<T>(tr::one(), T {}, T {}), tr::from_milli(1571));
		cap->set_orientation_from_quat(q);
		// Passing 0.9 along y: through the turned spine's side, 0.9 clear of the upright one.
		const vec3<T> start(tr::from_int(3), tr::from_milli(900), T {});
		auto body = mover == 0 ? sim.add_body(rounded_box<T>::sphere(tr::from_milli(300)), start, tr::one())
		                       : sim.add_body(rounded_box<T>::capsule(0, tr::half(), tr::from_milli(300)), start, tr::one());
		body->set_velocity({ -tr::from_int(5), T {}, T {} });
		// Standing where it would cross, the two overlap.
		auto probe = sim.add_body(mover == 0 ? rounded_box<T>::sphere(tr::from_milli(300))
		                                     : rounded_box<T>::capsule(0, tr::half(), tr::from_milli(300)),
		                          { T {}, tr::from_milli(900), tr::from_int(20) }, T {}, body_static);
		probe->set_position({ T {}, tr::from_milli(900), T {} });
		assert(sim.overlaps(probe, cap) && sim.overlaps(cap, probe));
		sim.remove_solid(probe);
		for (int i = 0; i < 100; ++i)
			sim.update(tr::from_milli(10));
		float x = tr::to_float(body->get_position().x), vx = tr::to_float(body->get_velocity().x);
		printf("%s x=%.2f vx=%.2f ", mover == 0 ? "sphere" : "capsule", x, vx);
		assert(x > 0.5f && vx > 1.0f); // bounced back off it
	}
	printf("OK\n");
}

// A capsule whose end is deep in a box overlaps it, at either end. Past GJK's reach (the core
// inside the box) the plane-inflation backstop took the spine as running back from its start,
// not on along it, so only an end on one side was seen.
template <typename T> static void test_capsule_end_deep_in_box(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_end_deep_in_box[%s]: ", label);
	for (int accurate = 0; accurate < 2; ++accurate)
		for (int side = 0; side < 2; ++side) {
			simulator_config<T> c;
			c.gravity = { T {}, T {}, T {} };
			c.accurate_narrowphase = accurate;
			simulator<T> sim(c);
			// Spine along x from -1 to 1, turned a hair so the pair takes the oriented paths.
			auto cap = sim.add_body(rounded_box<T>::capsule(0, tr::one(), tr::from_milli(200)), { T {}, T {}, T {} }, tr::one());
			quat<T> q;
			set_quat_from_axis_angle(q, vec3<T>(T {}, T {}, tr::one()), tr::from_milli(10));
			cap->set_orientation_from_quat(q);
			// A box from 0.5 to 3 along x, or from -3 to -0.5: one end 0.5 into it.
			const T x = side ? -tr::from_milli(1750) : tr::from_milli(1750);
			auto box = sim.add_body(rounded_box<T>::box({ tr::from_milli(1250), tr::one(), tr::one() }), { x, T {}, T {} }, T {}, body_static);
			assert(sim.overlaps(cap, box) && sim.overlaps(box, cap));
		}
	printf("OK\n");
}

// A capsule touching the floor and a wall at once is pushed out of both. Pushed out of one,
// its trace started inside the other and it stayed put; spinning, it turned on into them
// tick after tick, until the nearest way out of the wall was through it.
template <typename T> static void test_capsule_wedged_in_corner(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_wedged_in_corner[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }
	auto floor = sim.add_body(rounded_box<T>::box({ tr::from_int(3), tr::from_int(3), tr::half() }), { T {}, T {}, -tr::half() }, T {}, body_static);
	auto wall = sim.add_body(rounded_box<T>::box({ tr::from_int(3), tr::half(), tr::from_int(3) }), { T {}, -tr::from_milli(3500), tr::from_int(3) }, T {}, body_static);
	// Spine along z turned 45° about x: its lower end 2 cm into the floor, its upper 2 cm into the wall.
	auto cap = sim.add_body(rounded_box<T>::capsule(2, tr::from_milli(800), tr::from_milli(300)),
	                        { T {}, -tr::from_milli(2154), tr::from_milli(846) }, tr::one());
	cap->set_inertia({ tr::half(), tr::half(), tr::from_milli(100) });
	quat<T> q;
	set_quat_from_axis_angle(q, vec3<T>(tr::one(), T {}, T {}), tr::from_milli(785));
	cap->set_orientation_from_quat(q);
	// How far in: the depth a trace that doesn't move reports, zero when clear.
	auto depth = [&](const typename simulator<T>::solid_ptr & b) {
		collision<T> c;
		segment<T> still;
		still.origin = cap->get_position();
		test_solid(c, cap.get(), still, b.get(), sim.get_config().epsilon);
		return c.time <= T {} ? tr::to_float(c.depth) : 0.0f;
	};
	assert(depth(floor) > 0.015f && depth(wall) > 0.015f);
	sim.update(tr::from_milli(10));
	const float in_floor = depth(floor), in_wall = depth(wall);
	printf("in floor %.1f mm, in wall %.1f mm ", in_floor * 1000, in_wall * 1000);
	assert(in_floor < 0.002f && in_wall < 0.002f); // out, or touching
	printf("OK\n");
}

// Two capsules that cross between their ends collide, turned or not, in either mode, whether
// they start clear or crossed. Only the ends of a slow pair were ever tested, and not a pair
// already crossed, so one went on through the other.
template <typename T> static void test_crossed_capsules_collide(const char * label) {
	using tr = scalar_traits<T>;
	printf("  crossed_capsules_collide[%s]: ", label);
	for (auto mode : { contact_mode::sweep_slide, contact_mode::speculative })
		for (int turned = 0; turned < 2; ++turned)
			for (int overlap : { -400, 10, 300, 600 }) { // mm: clear, then in; at 600 the spines meet
				simulator<T> sim;
				{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }
				// Lying along y, by its shape or by a quarter turn about x.
				auto still = sim.add_body(rounded_box<T>::capsule(turned ? 2 : 1, tr::one(), tr::from_milli(300)), { T {}, T {}, T {} }, T {}, body_static);
				if (turned) {
					quat<T> q;
					set_quat_from_axis_angle(q, vec3<T>(tr::one(), T {}, T {}), tr::from_milli(1571));
					still->set_orientation_from_quat(q);
				}
				auto body = sim.add_body(rounded_box<T>::capsule(2, tr::one(), tr::from_milli(300)), { tr::from_milli(600 - overlap), T {}, T {} }, tr::one());
				body->set_contact_mode(mode);
				body->set_velocity({ -tr::one(), T {}, T {} }); // 1 cm a tick
				if (overlap > 0) {
					collision<T> c;
					segment<T> point;
					point.origin = body->get_position();
					test_solid(c, body.get(), point, still.get(), sim.get_config().epsilon);
					assert(c.time == T {} && c.collider == still.get());
					assert(std::abs(tr::to_float(c.depth) - overlap * 0.001f) < 0.02f);
				}
				for (int i = 0; i < 100; ++i)
					sim.update(tr::from_milli(10));
				assert(std::abs(tr::to_float(body->get_position().x)) > 0.55f);
				if (overlap < 600)
					assert(body->get_position().x > T {}); // the side it came from
			}
	printf("OK\n");
}

// A capsule hit on its side is touched there, not at a tip, and a capsule laid across another
// balances on it.
template <typename T> static void test_capsule_side_contact_point(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_side_contact_point[%s]: ", label);
	for (int kind = 0; kind < 3; ++kind) { // dropped off centre on a sphere, across a capsule, along one
		simulator<T> sim;
		const T r = tr::from_milli(300);
		auto under = sim.add_body(kind == 0 ? rounded_box<T>::sphere(r) : rounded_box<T>::capsule(kind == 1 ? 1 : 0, tr::one(), r), { T {}, T {}, T {} }, T {}, body_static);
		auto body = sim.add_body(rounded_box<T>::capsule(0, tr::one(), r), { tr::from_milli(400), T {}, tr::one() }, tr::one());
		segment<T> down;
		down.origin = body->get_position();
		down.direction.set(T {}, T {}, -tr::one());
		collision<T> c;
		test_solid(c, body.get(), down, under.get(), sim.get_config().epsilon);
		assert(c.time < tr::one());
		// Along it they share -0.6 to 1, whose middle is 0.2.
		assert(std::abs(tr::to_float(c.impact.x) - (kind == 2 ? 0.2f : 0.0f)) < 0.02f);
		assert(std::abs(tr::to_float(c.impact.z) - 0.3f) < 0.02f);
	}
	for (auto mode : { contact_mode::sweep_slide, contact_mode::speculative }) {
		simulator<T> sim;
		const T r = tr::from_milli(300);
		sim.add_body(rounded_box<T>::capsule(1, tr::one(), r), { T {}, T {}, T {} }, T {}, body_static);
		auto body = sim.add_body(rounded_box<T>::capsule(0, tr::one(), r), { T {}, T {}, tr::from_milli(650) }, tr::one());
		body->set_inertia({ tr::from_milli(100), tr::from_milli(400), tr::from_milli(400) });
		body->set_contact_mode(mode);
		for (int i = 0; i < 100; ++i)
			sim.update(tr::from_milli(10));
		const float z = tr::to_float(body->get_position().z);
		printf("z=%.3f ", z);
		assert(z > 0.58f && z < 0.63f);
	}
	printf("OK\n");
}

// Spheres off the centre of a turned body are where its turn puts them.
template <typename T> static void test_offset_sphere_turned(const char * label) {
	using tr = scalar_traits<T>;
	printf("  offset_sphere_turned[%s]: ", label);
	simulator<T> sim;
	auto arm = std::make_shared<solid<T>>();
	arm->set_infinite_mass();
	arm->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>(tr::one(), T {}, T {}), tr::from_milli(300))));
	quat<T> q;
	set_quat_from_axis_angle(q, vec3<T>(T {}, T {}, tr::one()), tr::from_milli(1571));
	arm->set_orientation_from_quat(q); // from +x round to +y
	sim.add_solid(arm);
	auto at_y = sim.add_body(rounded_box<T>::sphere(tr::from_milli(300)), { T {}, tr::one(), T {} }, T {}, body_static);
	auto at_x = sim.add_body(rounded_box<T>::sphere(tr::from_milli(300)), { tr::one(), T {}, T {} }, T {}, body_static);
	assert(sim.overlaps(arm, at_y) && sim.overlaps(at_y, arm));
	assert(!sim.overlaps(arm, at_x) && !sim.overlaps(at_x, arm));
	printf("OK\n");
}

// A body sunk into the seam of two floor tiles comes up to the floor, not as far again above it.
template <typename T> static void test_pushed_out_of_a_seam_once(const char * label) {
	using tr = scalar_traits<T>;
	printf("  pushed_out_of_a_seam_once[%s]: ", label);
	for (int kind = 0; kind < 2; ++kind) {
		simulator<T> sim;
		{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }
		for (int side = -1; side < 2; side += 2)
			sim.add_body(rounded_box<T>::box({ tr::from_int(2), tr::from_int(2), tr::one() }), { tr::from_int(2 * side), T {}, -tr::one() }, T {}, body_static);
		auto body = sim.add_body(kind ? rounded_box<T>::capsule(0, tr::half(), tr::from_milli(300)) : rounded_box<T>::sphere(tr::from_milli(300)),
		                         { T {}, T {}, tr::from_milli(250) }, tr::one());
		sim.update(tr::from_milli(10));
		const float z = tr::to_float(body->get_position().z);
		printf("%s z=%.3f ", kind ? "capsule" : "sphere", z);
		assert(z > 0.29f && z < 0.31f);
	}
	printf("OK\n");
}

// A body between a wall and another body, in both, is not pushed out of the other into the wall.
template <typename T> static void test_pinched_not_pushed_into_wall(const char * label) {
	using tr = scalar_traits<T>;
	printf("  pinched_not_pushed_into_wall[%s]: ", label);
	float worst = 0;
	for (int order = 0; order < 6; ++order) // whichever of the three is met first
		for (int off = -3; off < 4; ++off) {
			simulator<T> sim;
			{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }
			typename simulator<T>::solid_ptr body;
			static const int orders[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
			for (int which : orders[order]) {
				if (which == 0)
					sim.add_body(rounded_box<T>::box({ tr::from_milli(250), tr::from_int(5), tr::from_int(5) }), { -tr::from_milli(250), T {}, T {} }, T {}, body_static);
				else if (which == 1) // 5 cm into the wall
					body = sim.add_body(rounded_box<T>::sphere(tr::half()), { tr::from_milli(450), T {}, T {} }, tr::one());
				else // 30 cm into the body
					sim.add_body(rounded_box<T>::sphere(tr::half()), { tr::from_milli(1150), tr::from_milli(50 * off), T {} }, tr::one());
			}
			sim.update(tr::from_milli(10));
			worst = std::max(worst, 0.5f - tr::to_float(body->get_position().x));
		}
	printf("deepest %.3f ", worst);
	assert(worst < 0.055f); // no deeper than it began
	printf("OK\n");
}

// Test: two parallel capsules head-on
template <typename T> static void test_capsule_capsule_parallel(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_capsule_parallel[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto c1 = std::make_shared<solid<T>>();
	c1->set_mass(tr::one());
	c1->set_material(elastic<T>(tr::one()));
	c1->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, -tr::one()), vec3<T>(T {}, T {}, tr::from_int(2)), tr::half())));
	c1->set_position({ -tr::from_int(5), T {}, T {} });
	c1->set_velocity({ tr::from_int(3), T {}, T {} });
	sim.add_solid(c1);

	auto c2 = std::make_shared<solid<T>>();
	c2->set_mass(tr::one());
	c2->set_material(elastic<T>(tr::one()));
	c2->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, -tr::one()), vec3<T>(T {}, T {}, tr::from_int(2)), tr::half())));
	c2->set_position({ tr::from_int(5), T {}, T {} });
	c2->set_velocity({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(c2);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float v1x = tr::to_float(c1->get_velocity().x);
	float v2x = tr::to_float(c2->get_velocity().x);
	printf("v1x=%.2f v2x=%.2f ", v1x, v2x);
	assert(v1x < -1.0f);
	assert(v2x > 1.0f);
	printf("OK\n");
}

// Test: ray (segment trace) hits a convex_solid wall
template <typename T> static void test_ray_convex_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  ray_convex_solid[%s]: ", label);
	simulator<T> sim;

	make_convex_floor(sim);

	collision<T> result;
	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { T {}, T {}, -tr::from_int(10) };
	sim.trace_segment(result, seg);

	float time = tr::to_float(result.time);
	float pz = tr::to_float(result.point.z);
	float nz = tr::to_float(result.normal.z);
	printf("time=%.3f point.z=%.2f ", time, pz);
	assert(time < 1.0f);
	assert(approx(pz, 0.0f, 0.01f));
	assert(approx(nz, 1.0f, 0.01f));
	printf("OK\n");
}

// Test: ray misses a convex_solid (parallel to surface)
template <typename T> static void test_ray_convex_solid_miss(const char * label) {
	using tr = scalar_traits<T>;
	printf("  ray_convex_solid_miss[%s]: ", label);
	simulator<T> sim;

	make_convex_floor(sim);

	collision<T> result;
	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { tr::from_int(10), T {}, T {} };
	sim.trace_segment(result, seg);

	float time = tr::to_float(result.time);
	printf("time=%.3f ", time);
	assert(time >= 1.0f);
	printf("OK\n");
}

// Test: sphere drops onto convex_solid floor and bounces
template <typename T> static void test_sphere_convex_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_convex_solid[%s]: ", label);
	simulator<T> sim;

	make_convex_floor(sim);

	auto sph = make_bouncy_sphere(sim, tr::from_int(5));

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(sph->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.4f);
	printf("OK\n");
}

// Helper: regular octahedron with vertices at ±r on each axis. 8 faces, plane
// normals (±1, ±1, ±1)/√3 with distance r/√3.
template <typename T> static hop::convex_solid<T> make_convex_octahedron(T r) {
	using tr = scalar_traits<T>;
	T sqrt3_inv = tr::one() / tr::sqrt(tr::three());
	T d = r * sqrt3_inv;
	hop::convex_solid<T> cs;
	for (int sx = -1; sx <= 1; sx += 2)
		for (int sy = -1; sy <= 1; sy += 2)
			for (int sz = -1; sz <= 1; sz += 2)
				cs.planes.push_back(hop::plane<T>(tr::from_int(sx) * sqrt3_inv,
				                                  tr::from_int(sy) * sqrt3_inv,
				                                  tr::from_int(sz) * sqrt3_inv,
				                                  d));
	return cs;
}

// Test: capsule drops onto convex_solid floor
template <typename T> static void test_capsule_convex_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_convex_solid[%s]: ", label);
	simulator<T> sim;

	make_convex_floor(sim);

	auto cap = std::make_shared<solid<T>>();
	cap->set_mass(tr::one());
	cap->set_material(elastic<T>(tr::from_milli(800)));
	cap->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, T {}), vec3<T>(T {}, T {}, tr::one()), tr::from_milli(300))));
	cap->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(cap);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(cap->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.2f);
	printf("OK\n");
}

// Test: long thin capsule passing the cylinder-middle region of a small
// octahedron does not get permanently stuck inside. The Minkowski-sum
// inflation is conservative — it can over-detect near vertices/edges (wrong
// face-normal there) but never misses contacts, so the capsule should never
// settle inside the convex's AABB.
template <typename T> static void test_capsule_octahedron_no_passthrough(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_octahedron_no_passthrough[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto oct = std::make_shared<solid<T>>();
	oct->set_infinite_mass();
	oct->set_coefficient_of_gravity(T {});
	material<T> oct_mat;
	oct_mat.restitution = tr::one();
	oct->set_material(oct_mat);
	oct->add_shape(std::make_shared<shape<T>>(make_convex_octahedron(tr::from_milli(300))));
	sim.add_solid(oct);

	auto cap = std::make_shared<solid<T>>();
	cap->set_mass(tr::one());
	cap->set_coefficient_of_gravity(T {});
	cap->set_material(elastic<T>(tr::one()));
	// Length-2 vertical capsule, radius 0.1. Spine spans z ∈ [-1, 1] which is
	// much taller than the octahedron's z-extent of [-0.3, 0.3].
	cap->add_shape(std::make_shared<shape<T>>(hop::capsule<T>(
	    vec3<T>(T {}, T {}, -tr::one()),
	    vec3<T>(T {}, T {}, tr::from_int(2)),
	    tr::from_milli(100))));
	cap->set_position({ -tr::from_int(3), T {}, T {} });
	cap->set_velocity({ tr::from_int(5), T {}, T {} });
	sim.add_solid(cap);

	for (int i = 0; i < 250; ++i)
		sim.update(tr::from_milli(10));

	float x = tr::to_float(cap->get_position().x);
	float y = tr::to_float(cap->get_position().y);
	printf("x=%.2f y=%.2f ", x, y);
	// Capsule center must not be inside the octahedron's bounding region
	// (its xy-radius is 0.3, plus capsule radius 0.1 = 0.4).
	float r2 = x * x + y * y;
	assert(r2 > 0.16f);
	printf("OK\n");
}

// Test: aa_box drops onto convex_solid floor
template <typename T> static void test_box_convex_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  box_convex_solid[%s]: ", label);
	simulator<T> sim;

	make_convex_floor(sim);

	auto box = std::make_shared<solid<T>>();
	box->set_mass(tr::one());
	box->set_material(elastic<T>(tr::from_milli(800)));
	box->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	box->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(box);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(box->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.3f);
	printf("OK\n");
}

// Test: sphere hits an angled convex wall (wedge shape)
template <typename T> static void test_sphere_convex_wedge(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_convex_wedge[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	T one = tr::one();
	T zero = T {};
	T neg_one = -one;

	auto wedge = std::make_shared<solid<T>>();
	wedge->set_infinite_mass();
	wedge->set_coefficient_of_gravity(zero);
	material<T> wedge_mat;
	wedge_mat.restitution = one;
	wedge->set_material(wedge_mat);
	hop::convex_solid<T> cs;
	T n = tr::from_milli(707); // ~1/sqrt(2)
	cs.planes.push_back(hop::plane<T>(n, zero, n, zero));          // angled face through origin
	cs.planes.push_back(hop::plane<T>(neg_one, zero, zero, tr::from_int(5)));  // back
	cs.planes.push_back(hop::plane<T>(zero, zero, neg_one, tr::from_int(5)));  // bottom
	cs.planes.push_back(hop::plane<T>(zero, one, zero, tr::from_int(10)));     // +y
	cs.planes.push_back(hop::plane<T>(zero, neg_one, zero, tr::from_int(10))); // -y
	wedge->add_shape(std::make_shared<shape<T>>(cs));
	sim.add_solid(wedge);

	auto sph = std::make_shared<solid<T>>();
	sph->set_mass(one);
	material<T> sph_mat;
	sph_mat.restitution = one;
	sph_mat.combine = restitution_combine::minimum;
	sph_mat.static_friction = zero;
	sph_mat.dynamic_friction = zero;
	sph->set_material(sph_mat);
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(300))));
	sph->set_position({ tr::from_int(3), zero, tr::from_int(3) });
	sph->set_velocity({ -tr::from_int(5), zero, -tr::from_int(5) });
	sim.add_solid(sph);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float vx = tr::to_float(sph->get_velocity().x);
	float vz = tr::to_float(sph->get_velocity().z);
	printf("vx=%.2f vz=%.2f ", vx, vz);
	assert(vx > 1.0f || vz > 1.0f);
	printf("OK\n");
}

// Test: moving convex_solid drops onto a static aa_box floor
template <typename T> static void test_convex_solid_vs_box(const char * label) {
	using tr = scalar_traits<T>;
	printf("  convex_solid_vs_box[%s]: ", label);
	simulator<T> sim;

	make_floor(sim);

	auto conv = std::make_shared<solid<T>>();
	conv->set_mass(tr::one());
	conv->set_material(elastic<T>(tr::from_milli(800)));
	conv->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	conv->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(conv);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(conv->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.3f);
	printf("OK\n");
}

// Test: moving convex_solid hits a static sphere
template <typename T> static void test_convex_solid_vs_sphere(const char * label) {
	using tr = scalar_traits<T>;
	printf("  convex_solid_vs_sphere[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto sph = std::make_shared<solid<T>>();
	sph->set_infinite_mass();
	sph->set_coefficient_of_gravity(T {});
	material<T> sph_mat;
	sph_mat.restitution = tr::one();
	sph->set_material(sph_mat);
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::one())));
	sph->set_position({ T {}, T {}, T {} });
	sim.add_solid(sph);

	auto conv = std::make_shared<solid<T>>();
	conv->set_mass(tr::one());
	conv->set_material(elastic<T>(tr::one()));
	conv->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	conv->set_position({ tr::from_int(5), T {}, T {} });
	conv->set_velocity({ -tr::from_int(5), T {}, T {} });
	sim.add_solid(conv);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float vx = tr::to_float(conv->get_velocity().x);
	printf("vx=%.2f ", vx);
	assert(vx > 1.0f);
	printf("OK\n");
}

// Test: moving convex_solid hits a static capsule
template <typename T> static void test_convex_solid_vs_capsule(const char * label) {
	using tr = scalar_traits<T>;
	printf("  convex_solid_vs_capsule[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto cap = std::make_shared<solid<T>>();
	cap->set_infinite_mass();
	cap->set_coefficient_of_gravity(T {});
	material<T> cap_mat;
	cap_mat.restitution = tr::one();
	cap->set_material(cap_mat);
	cap->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, -tr::one()), vec3<T>(T {}, T {}, tr::from_int(2)), tr::half())));
	cap->set_position({ T {}, T {}, T {} });
	sim.add_solid(cap);

	auto conv = std::make_shared<solid<T>>();
	conv->set_mass(tr::one());
	conv->set_material(elastic<T>(tr::one()));
	conv->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	conv->set_position({ tr::from_int(5), T {}, T {} });
	conv->set_velocity({ -tr::from_int(5), T {}, T {} });
	sim.add_solid(conv);

	for (int i = 0; i < 100; ++i)
		sim.update(tr::from_milli(10));

	float vx = tr::to_float(conv->get_velocity().x);
	printf("vx=%.2f ", vx);
	assert(vx > 1.0f);
	printf("OK\n");
}

// Test: two convex solids colliding and bouncing apart
template <typename T> static void test_convex_solid_vs_convex_solid(const char * label) {
	using tr = scalar_traits<T>;
	printf("  convex_solid_vs_convex_solid[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto c1 = std::make_shared<solid<T>>();
	c1->set_mass(tr::one());
	c1->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	c1->set_position({ -tr::from_int(5), T {}, T {} });
	c1->set_velocity({ tr::from_int(3), T {}, T {} });
	sim.add_solid(c1);

	auto c2 = std::make_shared<solid<T>>();
	c2->set_mass(tr::one());
	c2->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	c2->set_position({ tr::from_int(5), T {}, T {} });
	c2->set_velocity({ -tr::from_int(3), T {}, T {} });
	sim.add_solid(c2);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float x1 = tr::to_float(c1->get_position().x);
	float x2 = tr::to_float(c2->get_position().x);
	printf("x1=%.2f x2=%.2f ", x1, x2);
	assert(x1 < x2);   // solids did not pass through each other
	assert(x2 > 0.0f); // c2 bounced to the right
	assert(x1 < 0.0f); // c1 bounced to the left
	printf("OK\n");
}

// Test: sphere drops onto a traceable floor and bounces
template <typename T> static void test_sphere_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sphere_traceable_floor[%s]: ", label);
	test_floor_traceable<T> traceable;
	simulator<T> sim;

	make_traceable_floor(sim, traceable);

	auto sph = make_bouncy_sphere(sim, tr::from_int(5));

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(sph->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.4f);
	printf("OK\n");
}

// Test: box drops onto a traceable floor and bounces
template <typename T> static void test_box_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  box_traceable_floor[%s]: ", label);
	test_floor_traceable<T> traceable;
	simulator<T> sim;

	make_traceable_floor(sim, traceable);

	auto box = std::make_shared<solid<T>>();
	box->set_mass(tr::one());
	box->set_material(elastic<T>(tr::one()));
	box->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	box->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(box);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(box->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.3f);
	printf("OK\n");
}

// Test: capsule drops onto a traceable floor and bounces
template <typename T> static void test_capsule_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  capsule_traceable_floor[%s]: ", label);
	test_floor_traceable<T> traceable;
	simulator<T> sim;

	make_traceable_floor(sim, traceable);

	auto cap = std::make_shared<solid<T>>();
	cap->set_mass(tr::one());
	cap->set_material(elastic<T>(tr::from_milli(800)));
	cap->add_shape(std::make_shared<shape<T>>(
	    hop::capsule<T>(vec3<T>(T {}, T {}, T {}), vec3<T>(T {}, T {}, tr::one()), tr::from_milli(300))));
	cap->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(cap);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(cap->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.2f);
	printf("OK\n");
}

// Test: convex_solid drops onto a traceable floor and bounces
template <typename T> static void test_convex_solid_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  convex_solid_traceable_floor[%s]: ", label);
	test_floor_traceable<T> traceable;
	simulator<T> sim;

	make_traceable_floor(sim, traceable);

	auto conv = std::make_shared<solid<T>>();
	conv->set_mass(tr::one());
	conv->set_material(elastic<T>(tr::from_milli(800)));
	conv->add_shape(std::make_shared<shape<T>>(make_convex_cube(tr::half())));
	conv->set_position({ T {}, T {}, tr::from_int(5) });
	sim.add_solid(conv);

	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(10));

	float z = tr::to_float(conv->get_position().z);
	printf("z=%.2f ", z);
	assert(z > 0.3f);
	printf("OK\n");
}

// Test: segment trace against a traceable floor
// A traceable floor rotated 45° about X: a sphere swept straight down must
// contact with the ROTATED floor normal (R·ẑ), proving solid.orientation flows
// through the traceable narrowphase path.
template <typename T> static void test_traceable_orientation(const char * label) {
	using tr = scalar_traits<T>;
	printf("  traceable_orientation[%s]: ", label);
	test_floor_traceable<T> traceable;

	mat3<T> Rx45;
	set_mat3_from_axis_angle(Rx45, vec3<T>(tr::one(), T {}, T {}), tr::pi() * tr::quarter());

	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->add_shape(std::make_shared<shape<T>>(&traceable));
	floor->set_position(vec3<T>(T {}, T {}, T {}));
	floor->set_orientation(Rx45);

	auto sph = std::make_shared<solid<T>>();
	sph->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(vec3<T>(T {}, T {}, T {}), tr::half())));
	sph->set_position(vec3<T>(T {}, T {}, tr::from_int(5)));

	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { T {}, T {}, -tr::from_int(6) };

	collision<T> r;
	r.time = tr::one();
	hop::test_solid(r, sph.get(), seg, floor.get(), tr::from_milli(1), T {}, true);

	vec3<T> expN; // expected normal = R·ẑ
	mul(expN, Rx45, vec3<T>(T {}, T {}, tr::one()));
	printf("t=%.3f n=(%.2f,%.2f,%.2f) exp=(%.2f,%.2f,%.2f) ", tr::to_float(r.time),
	       tr::to_float(r.normal.x), tr::to_float(r.normal.y), tr::to_float(r.normal.z),
	       tr::to_float(expN.x), tr::to_float(expN.y), tr::to_float(expN.z));
	assert(r.time < tr::one());
	assert(approx(tr::to_float(r.normal.x), tr::to_float(expN.x), 0.02f));
	assert(approx(tr::to_float(r.normal.y), tr::to_float(expN.y), 0.02f));
	assert(approx(tr::to_float(r.normal.z), tr::to_float(expN.z), 0.02f));
	printf("OK\n");
}

// A shape keeps its convex rotated for the orientation it was last swept at
// (shape::rotated_convex). Changing the convex must drop that: a rotated cube swept
// onto a box, grown with set_convex_solid and swept again, hits where a fresh shape
// of the grown cube does, bit for bit.
template <typename T> static void test_rotated_convex_cache(const char * label) {
	using tr = scalar_traits<T>;
	printf("  rotated_convex_cache[%s]: ", label);
	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_int(10), -tr::from_int(10), -tr::one()), vec3<T>(tr::from_int(10), tr::from_int(10), T {}))));

	mat3<T> Rz45;
	set_mat3_from_axis_angle(Rz45, vec3<T>(T {}, T {}, tr::one()), tr::pi() * tr::quarter());
	auto make_mover = [&](T half) {
		auto m = std::make_shared<solid<T>>();
		m->add_shape(std::make_shared<shape<T>>(make_convex_cube<T>(half)));
		m->set_position(vec3<T>(T {}, T {}, tr::from_int(5)));
		m->set_orientation(Rz45);
		return m;
	};
	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { T {}, T {}, -tr::from_int(6) };
	auto sweep = [&](solid<T> * m) {
		collision<T> r;
		r.time = tr::one();
		hop::test_solid(r, m, seg, floor.get(), tr::from_milli(1), T {}, true);
		return r;
	};

	auto mover = make_mover(tr::one());
	shape<T> * cube = mover->get_shapes()[0].get();
	const collision<T> small = sweep(mover.get());
	assert(cube->get_rotated_convex().valid); // the sweep took the cached path
	cube->set_convex_solid(make_convex_cube<T>(tr::from_int(2)));
	const collision<T> grown = sweep(mover.get());
	auto fresh = make_mover(tr::from_int(2));
	const collision<T> want = sweep(fresh.get());
	printf("t=%.3f then %.3f (fresh %.3f) ", tr::to_float(small.time), tr::to_float(grown.time), tr::to_float(want.time));
	assert(approx(tr::to_float(small.time), 4.0f / 6.0f, 0.01f));
	assert(grown.time == want.time);
	assert(grown.normal.x == want.normal.x && grown.normal.y == want.normal.y && grown.normal.z == want.normal.z);
	assert(approx(tr::to_float(grown.time), 3.0f / 6.0f, 0.01f));
	printf("OK\n");
}

template <typename T> static void test_ray_traceable_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  ray_traceable_floor[%s]: ", label);
	test_floor_traceable<T> traceable;
	simulator<T> sim;

	make_traceable_floor(sim, traceable);

	collision<T> result;
	segment<T> seg;
	seg.origin = { T {}, T {}, tr::from_int(5) };
	seg.direction = { T {}, T {}, -tr::from_int(10) };
	sim.trace_segment(result, seg);

	float time = tr::to_float(result.time);
	float pz = tr::to_float(result.point.z);
	printf("time=%.3f point.z=%.2f ", time, pz);
	assert(time < 1.0f);
	assert(approx(pz, 0.0f, 0.01f));
	printf("OK\n");
}

// Test: the solver holds a column of unit boxes as a stable resting stack — the
// stacking-force propagation Pass B exists for. Boxes start pre-stacked, so each
// box's weight must be transmitted down through the contacts to the floor or the
// tower sinks/collapses. Flat faces + friction give a true static rest, so it
// holds at ~1.0 spacing with ~zero KE and no lateral drift, in float and
// fixed-point. (Dynamically *dropping* boxes settles less precisely in fixed16 —
// a known contact-precision limitation — but a held stack stays put in both.)
template <typename T> static void test_box_stack(const char * label) {
	using tr = scalar_traits<T>;
	printf("  box_stack[%s]: ", label);
	simulator<T> sim;
	auto floor = make_floor(sim);
	auto floor_mat = floor->get_material();
	floor_mat.static_friction = tr::half();
	floor_mat.dynamic_friction = tr::half();
	floor->set_material(floor_mat);

	const T h = tr::half();  // unit (1x1x1) boxes
	const int N = 5;
	std::shared_ptr<solid<T>> boxes[N];
	for (int i = 0; i < N; ++i) {
		auto b = std::make_shared<solid<T>>();
		b->set_mass(tr::one());
		material<T> b_mat;
		b_mat.restitution = tr::from_milli(200);        // 0.2, low so it settles
		b_mat.combine = restitution_combine::minimum;      // pair COR = min(0.2, floor) = 0.2
		b->set_material(b_mat);
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-h, -h, -h), vec3<T>(h, h, h))));
		b->set_position({ T {}, T {}, tr::half() + tr::from_int(i) });  // pre-stacked, touching: 0.5,1.5,...
		sim.add_solid(b);
		boxes[i] = b;
	}

	for (int i = 0; i < 400; ++i)
		sim.update(tr::from_milli(16));

	float ke = 0, drift = 0;
	printf("z=[");
	for (int i = 0; i < N; ++i) {
		auto p = boxes[i]->get_position();
		auto v = boxes[i]->get_velocity();
		ke += 0.5f * (tr::to_float(v.x) * tr::to_float(v.x) + tr::to_float(v.y) * tr::to_float(v.y) +
		              tr::to_float(v.z) * tr::to_float(v.z));
		float ax = std::fabs(tr::to_float(p.x)), ay = std::fabs(tr::to_float(p.y));
		if (ax > drift) drift = ax;
		if (ay > drift) drift = ay;
		printf("%.3f ", tr::to_float(p.z));
	}
	printf("] KE=%.4f drift=%.4f ", ke, drift);
	for (int i = 0; i < N; ++i)
		assert(approx(tr::to_float(boxes[i]->get_position().z), 0.5f + i * 1.0f, 0.12f));
	// Must reach a true rest. This is the discriminating bound: the swept push-out
	// alone (no Pass B) holds the box positions but leaves the stack jittering
	// (KE ~0.65 in this scene) — only the contact solver settles it to ~0. Verified
	// against the pre-solver commit (ef460a5), which fails this.
	assert(ke < 0.1f);
	assert(drift < 0.05f);  // no lateral drift / topple
	printf("OK\n");
}

// A ray as long as in_trace_range allows still hits every shape type, segment and swept
// sphere alike, axis-aligned and rotated. Past it the quadratics square
// displacement x distance and overflow (sphere and capsule missed from 1e19 in float).
template <typename T> static void test_longest_trace(const char * label) {
	using tr = scalar_traits<T>;
	using V = vec3<T>;
	printf("  longest_trace[%s]: ", label);
	auto make = [](int i) {
		switch (i) {
		case 0: return std::make_shared<shape<T>>(aa_box<T>(V(-1, -1, -1), V(1, 1, 1)));
		case 1: return std::make_shared<shape<T>>(sphere<T>(V {}, 1));
		case 2: return std::make_shared<shape<T>>(capsule<T>(V(0, 0, -1), V(0, 0, 2), 1));
		default: return std::make_shared<shape<T>>(make_convex_cube<T>(1));
		}
	};
	for (int rotated = 0; rotated < 2; ++rotated) {
		for (int i = 0; i < 4; ++i) {
			simulator<T> sim;
			{ auto cfg = sim.get_config(); cfg.gravity = V {}; sim.set_config(cfg); }
			auto target = std::make_shared<solid<T>>();
			target->set_infinite_mass();
			target->set_position(V(1000, T(0.25), T(0.25)));
			if (rotated) {
				quat<T> q;
				set_quat_from_axis_angle(q, V(T(0.267), T(0.535), T(0.802)), T(0.6));
				mat3<T> m;
				set_mat3_from_quat(m, q);
				target->set_orientation(m);
			}
			target->add_shape(make(i));
			sim.add_solid(target);
			auto mover = std::make_shared<solid<T>>();
			mover->add_shape(std::make_shared<shape<T>>(sphere<T>(V {}, T(0.5))));
			mover->set_position(V(0, 500, 0));
			sim.add_solid(mover);

			segment<T> seg;
			seg.direction = V(tr::max_trace_component(), 0, 0);
			collision<T> r;
			sim.trace_segment(r, seg);
			assert(r.time < tr::one() && r.point.x > 997 && r.point.x < 1000);
			sim.trace_solid(r, mover.get(), seg);
			assert(r.time < tr::one() && r.point.x > 996 && r.point.x < 1000);
		}
	}
	printf("OK\n");
}

// Rounded shapes far from the ray origin. b² − a·c cancelled the radius away (a sphere
// 30000 out lost r = 1 entirely): hits landed 1-30 units short or missed.
template <typename T> static void test_far_rounded_trace(const char * label) {
	using V = vec3<T>;
	printf("  far_rounded_trace[%s]: ", label);
	for (T dist : { T(10), T(1000), T(30000), T(99000) }) {
		for (int i = 0; i < 2; ++i) {
			simulator<T> sim;
			{ auto cfg = sim.get_config(); cfg.gravity = V {}; sim.set_config(cfg); }
			auto target = std::make_shared<solid<T>>();
			target->set_infinite_mass();
			target->set_position(V(dist + 1, T(0.25), T(0.25)));
			if (i == 0)
				target->add_shape(std::make_shared<shape<T>>(sphere<T>(V {}, 1)));
			else
				target->add_shape(std::make_shared<shape<T>>(capsule<T>(V(0, 0, -1), V(0, 0, 2), 1)));
			sim.add_solid(target);
			auto ball = std::make_shared<solid<T>>();
			ball->add_shape(std::make_shared<shape<T>>(sphere<T>(V {}, T(0.5))));
			ball->set_position(V(0, 500, 0));
			sim.add_solid(ball);

			// The first hit's x, from the closest approach in y and z (0.125 for the
			// sphere's centre, 0.0625 for the capsule's z-axis spine).
			const double perp2 = i == 0 ? 0.125 : 0.0625;
			segment<T> seg;
			seg.direction = V(dist * 4, 0, 0);
			collision<T> r;
			sim.trace_segment(r, seg);
			assert(r.time < 1 && std::fabs(r.point.x - (dist + 1 - std::sqrt(1 - perp2))) < 0.02);
			sim.trace_solid(r, ball.get(), seg);
			assert(r.time < 1 && std::fabs(r.point.x - (dist + 1 - std::sqrt(2.25 - perp2))) < 0.02);
		}

		// Crossing spines: the capsule-capsule interior solve.
		simulator<T> sim;
		{ auto cfg = sim.get_config(); cfg.gravity = V {}; sim.set_config(cfg); }
		auto post = std::make_shared<solid<T>>();
		post->set_infinite_mass();
		post->set_position(V(dist, 0, 0));
		post->add_shape(std::make_shared<shape<T>>(capsule<T>(V(0, 0, -1), V(0, 0, 2), 1)));
		sim.add_solid(post);
		auto bar = std::make_shared<solid<T>>();
		bar->add_shape(std::make_shared<shape<T>>(capsule<T>(V(0, -1, 0), V(0, 2, 0), T(0.5))));
		bar->set_position(V(0, 500, 0));
		sim.add_solid(bar);
		segment<T> seg;
		seg.direction = V(dist * 2, 0, 0);
		collision<T> r;
		sim.trace_solid(r, bar.get(), seg);
		assert(r.time < 1 && std::fabs(r.point.x - (dist - T(1.5))) < 0.02);
	}
	printf("OK\n");
}

template <typename T> static void run_all_tests(const char * label) {
	printf(" [%s]\n", label);
	test_box_stack<T>(label);
	test_rotated_convex_cache<T>(label);
	test_sphere_floor_bounce<T>(label);
	test_bounce_energy_conservation<T>(label);
	test_corner_bounce_energy_conservation<T>(label);
	test_box_box_collision<T>(label);
	test_sphere_sphere_collision<T>(label);
	test_tilted_capsule_rounded_pairs<T>(label);
	test_capsule_end_deep_in_box<T>(label);
	test_capsule_wedged_in_corner<T>(label);
	test_crossed_capsules_collide<T>(label);
	test_capsule_side_contact_point<T>(label);
	test_offset_sphere_turned<T>(label);
	test_pushed_out_of_a_seam_once<T>(label);
	test_pinched_not_pushed_into_wall<T>(label);
	test_capsule_box_collision<T>(label);
	test_inelastic_collision<T>(label);
	test_deactivation<T>(label);
	test_scope_filtering<T>(label);
	test_constraint<T>(label);
	test_spring_constraint<T>(label);
	test_constraint_anchors<T>(label);
	test_spring_sleep_aware<T>(label);
	test_spring_holds_near_its_anchor<T>(label);
	test_light_body_friction<T>(label);
	test_rounded_onto_big_convex<T>(label);
	test_rope_slack_sleeps<T>(label);
	test_add_remove_solid<T>(label);
	test_impact_sphere_on_floor<T>(label);
	test_impact_segment_trace<T>(label);
	test_impact_box_on_floor<T>(label);
	test_impact_traceable_floor<T>(label);
	test_sphere_capsule_collision<T>(label);
	test_capsule_capsule_perpendicular<T>(label);
	test_capsule_capsule_parallel<T>(label);
	test_ray_convex_solid<T>(label);
	test_ray_convex_solid_miss<T>(label);
	test_sphere_convex_solid<T>(label);
	test_capsule_convex_solid<T>(label);
	test_capsule_octahedron_no_passthrough<T>(label);
	test_box_convex_solid<T>(label);
	test_sphere_convex_wedge<T>(label);
	test_convex_solid_vs_box<T>(label);
	test_convex_solid_vs_sphere<T>(label);
	test_convex_solid_vs_capsule<T>(label);
	test_convex_solid_vs_convex_solid<T>(label);
	test_sphere_traceable_floor<T>(label);
	test_box_traceable_floor<T>(label);
	test_capsule_traceable_floor<T>(label);
	test_convex_solid_traceable_floor<T>(label);
	test_ray_traceable_floor<T>(label);
	test_traceable_orientation<T>(label);
}

// Test: collision filter prevents two spheres from colliding
template <typename T> static void test_collision_filter(const char * label) {
	using tr = scalar_traits<T>;
	printf("  collision_filter[%s]: ", label);

	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	// Two spheres heading toward each other
	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	material<T> s1_mat;
	s1_mat.restitution = tr::one();
	s1->set_material(s1_mat);
	s1->add_shape(std::make_shared<shape<T>>(sphere<T>({ T {}, T {}, T {} }, tr::one())));
	s1->set_position({ -tr::from_int(3), T {}, T {} });
	s1->set_velocity({ tr::from_int(10), T {}, T {} });

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	material<T> s2_mat;
	s2_mat.restitution = tr::one();
	s2->set_material(s2_mat);
	s2->add_shape(std::make_shared<shape<T>>(sphere<T>({ T {}, T {}, T {} }, tr::one())));
	s2->set_position({ tr::from_int(3), T {}, T {} });
	s2->set_velocity({ -tr::from_int(10), T {}, T {} });

	// Set filter: s1 rejects s2
	auto * s2_raw = s2.get();
	s1->set_collision_filter([s2_raw](solid<T> * other) -> bool {
		return other != s2_raw;
	});

	sim.add_solid(s1);
	sim.add_solid(s2);

	// Step enough for them to pass through each other
	for (int i = 0; i < 20; ++i)
		sim.update(tr::from_milli(16));

	// Without filter they'd bounce apart. With filter, s1 passes through s2.
	// s1 started at x=-3 moving +10, after 320ms should be around x=-3+3.2=0.2
	// If they collided, s1 would be moving in -x direction.
	float v1x = tr::to_float(s1->get_velocity().x);
	printf("v1x=%.2f ", v1x);
	assert(v1x > 0.0f); // Still moving in +x, didn't bounce

	printf("OK\n");
}

// Test: collision filter is bidirectional (both must agree)
template <typename T> static void test_collision_filter_bidirectional(const char * label) {
	using tr = scalar_traits<T>;
	printf("  collision_filter_bidi[%s]: ", label);

	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = { T {}, T {}, T {} }; sim.set_config(cfg); }

	auto s1 = std::make_shared<solid<T>>();
	s1->set_mass(tr::one());
	material<T> s1_mat;
	s1_mat.restitution = tr::one();
	s1->set_material(s1_mat);
	s1->add_shape(std::make_shared<shape<T>>(sphere<T>({ T {}, T {}, T {} }, tr::one())));
	s1->set_position({ -tr::from_int(3), T {}, T {} });
	s1->set_velocity({ tr::from_int(10), T {}, T {} });

	auto s2 = std::make_shared<solid<T>>();
	s2->set_mass(tr::one());
	material<T> s2_mat;
	s2_mat.restitution = tr::one();
	s2->set_material(s2_mat);
	s2->add_shape(std::make_shared<shape<T>>(sphere<T>({ T {}, T {}, T {} }, tr::one())));
	s2->set_position({ tr::from_int(3), T {}, T {} });
	s2->set_velocity({ -tr::from_int(10), T {}, T {} });

	// Only s2 rejects s1 — should still prevent collision since both must agree
	auto * s1_raw = s1.get();
	s2->set_collision_filter([s1_raw](solid<T> * other) -> bool {
		return other != s1_raw;
	});

	sim.add_solid(s1);
	sim.add_solid(s2);

	for (int i = 0; i < 20; ++i)
		sim.update(tr::from_milli(16));

	float v1x = tr::to_float(s1->get_velocity().x);
	printf("v1x=%.2f ", v1x);
	assert(v1x > 0.0f); // Still moving in +x

	printf("OK\n");
}

template <typename T> static void run_filter_tests(const char * label) {
	test_collision_filter<T>(label);
	test_collision_filter_bidirectional<T>(label);
}

int main() {
	printf("test_collision:\n");
	run_all_tests<float>("float");
	run_all_tests<fixed16>("fixed16");
	test_longest_trace<float>("float");
	test_longest_trace<double>("double");
	test_far_rounded_trace<float>("float");
	test_far_rounded_trace<double>("double");
	printf("test_collision_filter:\n");
	run_filter_tests<float>("float");
	run_filter_tests<fixed16>("fixed16");
	printf("ALL PASSED\n");
	return 0;
}
