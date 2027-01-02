#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>
#include <hop/hop.h>

using namespace hop;

template <typename T> static void test_gravity_drop() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_milli(9810) }; sim->set_config(cfg); }

	// Create a solid with a sphere shape
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	s->set_position({ T {}, T {}, tr::from_int(10) });
	s->set_collide_with_scope(0); // No collision, pure freefall

	auto sh = std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() });
	s->add_shape(sh);

	sim->add_solid(s);

	// Update for 1 second (1000ms) in 10ms steps
	for (int i = 0; i < 100; ++i) {
		sim->update(tr::from_milli(10));
	}

	// Expected: z ≈ 10 - 0.5 * 9.81 * 1^2 = 10 - 4.905 = 5.095
	float z = tr::to_float(s->get_position().z);
	printf("  gravity drop: z = %.3f (expected ~5.1)\n", z);
	assert(z > 4.0f && z < 6.5f);
	printf("  gravity drop: OK\n");
}

template <typename T> static void test_trigger_scope() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, T {} }; sim->set_config(cfg); }

	// Damage zone: a sphere tagged with trigger bit 0x4. Has zero collide_with
	// so it's a pass-through volume — physics objects don't bounce off it.
	auto zone = std::make_shared<solid<T>>();
	zone->set_infinite_mass();
	zone->set_position({ T {}, T {}, T {} });
	zone->set_trigger_scope(0x4);
	zone->set_collide_with_scope(0); // pure trigger
	zone->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::from_int(2) }));
	sim->add_solid(zone);

	// Player: a small sphere we'll move into the zone.
	auto player = std::make_shared<solid<T>>();
	player->set_mass(tr::one());
	player->set_position({ tr::from_int(5), T {}, T {} });
	player->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::half() }));
	sim->add_solid(player);

	// Static overlap query: player at (5,0,0), zone at origin r=2 — no overlap.
	collision<T> r;
	segment<T> probe;
	probe.set_start_dir(player->get_position(), { T {}, T {}, T {} });
	sim->trace_solid(r, player.get(), probe);
	assert(r.trigger_scope == 0);
	printf("  trigger_scope outside: trigger_scope=0x%x (expected 0)\n", r.trigger_scope);

	// Move player to origin — now overlapping the zone.
	player->set_position({ T {}, T {}, T {} });
	r.reset();
	probe.set_start_dir(player->get_position(), { T {}, T {}, T {} });
	sim->trace_solid(r, player.get(), probe);
	assert(r.trigger_scope == 0x4);
	printf("  trigger_scope inside: trigger_scope=0x%x (expected 0x4)\n", r.trigger_scope);
	printf("  trigger_scope: OK\n");
}

// A manager that injects a static floor plane at world z=0 as EXTERNAL geometry
// (NOT a solid in the simulator's list). Exercises the speculative pipeline's
// manager-query discovery path: the discovered contact has no owning solid, so
// it can only be resolved against the simulator's immovable world anchor.
template <typename T> class manager_floor : public hop::manager<T> {
	using tr = scalar_traits<T>;

public:
	int find_solids_in_aa_box(const aa_box<T> &, solid<T> *[], int, int) override { return -1; }
	void trace_segment(collision<T> &, const segment<T> &, const trace_query &) override {}
	int trace_solid(collision<T> out[], int max_out, solid<T> * s, const segment<T> & seg, const trace_query &,
	                T margin) override {
		if (max_out < 1)
			return 0;
		out[0].reset();
		trace_one(out[0], s, seg, margin);
		return out[0].time < tr::one() || out[0].depth > T {} ? 1 : 0;
	}
	void trace_one(collision<T> & result, solid<T> * s, const segment<T> & seg, T margin) {
		// Floor plane at z=0, inflated upward by the speculative margin so a body
		// resting within the margin registers as an overlap. Mirrors the recipe in
		// test_collision's traceable floor, but reports through the manager path.
		T surface_z = margin;
		T lowest_z = T {};
		for (auto & shape : s->get_shapes()) {
			aa_box<T> bound;
			shape->get_bound(bound);
			if (bound.mins.z < lowest_z)
				lowest_z = bound.mins.z;
		}
		T start_z = seg.origin.z + lowest_z;
		if (start_z <= surface_z) {
			if (result.time > T {}) {
				result.time = T {};
				result.point.set(seg.origin);
				result.normal = { T {}, T {}, tr::one() };
				result.depth = surface_z - start_z;
			}
			return;
		}
		T dz = seg.direction.z;
		if (dz >= T {})
			return;
		T t = (surface_z - start_z) / dz;
		if (t >= T {} && t <= tr::one() && t < result.time) {
			result.time = t;
			mul(result.point, seg.direction, t);
			add(result.point, seg.origin);
			result.normal = { T {}, T {}, tr::one() };
		}
	}
	void pre_update(T) override {}
	void post_update(T) override {}
	void pre_update(solid<T> *, T) override {}
	void intra_update(solid<T> *, T) override {}
	bool collision_response(solid<T> *, vec3<T> &, vec3<T> &, collision<T> &) override { return false; }
	void post_update(solid<T> *, T) override {}
};

// Drop a sphere onto manager-injected (non-solid) floor geometry with the
// speculative pipeline on. The contact is discovered only via the manager query
// in integrate_and_discover and resolved against the world anchor — verifies the
// body rests on the surface (no tunnelling, no sink) and settles to sleep, which
// can only happen if the world-anchor touch counts as load-bearing support.
template <typename T> static void test_speculative_manager_floor(const char * label) {
	using tr = scalar_traits<T>;
	printf("  speculative_manager_floor[%s]: ", label);

	manager_floor<T> floor;
	auto sim = std::make_shared<simulator<T>>();
	auto config = sim->get_config();
	config.gravity = { T {}, T {}, -tr::from_milli(9810) };
	config.default_contact_mode = hop::contact_mode::speculative;
	sim->set_config(config);
	sim->set_manager(&floor);

	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ T {}, T {}, tr::from_int(5) });
	material<T> ball_mat;
	ball_mat.restitution = T {};  // no bounce: settle quickly
	ball->set_material(ball_mat);
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(ball);

	for (int i = 0; i < 300; ++i)
		sim->update(tr::from_milli(16));

	float z = tr::to_float(ball->get_position().z);
	float vz = tr::to_float(ball->get_velocity().z);
	bool asleep = !ball->active();
	printf("z=%.3f vz=%.4f asleep=%d (expected z~1.0)\n", z, vz, asleep ? 1 : 0);
	// Rests on the radius-1 sphere's contact with the z=0 plane: center near z=1.
	// Generous band to stay robust across float/fixed and the margin shell.
	assert(z > 0.9f && z < 1.15f);
	assert(std::fabs(vz) < 0.1f);
	assert(asleep);
	printf("  speculative_manager_floor[%s]: OK\n", label);
}

// A bouncy ball must run out of bounces. Gravity is integrated before the contact
// solve, so the tick's own g*dt rides inside the relative normal velocity the
// restitution target is built from — restitution then hands back cor*g*dt of velocity
// the ball never had, every bounce, forever. That converges on a fixed point at
// v = cor*g*dt/(1-cor): below cor ~0.86 (at 60Hz) it lands under the micro-collision
// threshold and the ball settles anyway, which is why this only ever showed up on the
// bounciest bodies. At cor 0.9 the fixed point is above the threshold and the ball
// hovers there forever, bouncing a couple of centimetres and never sleeping.
template <typename T> static void test_bouncy_ball_settles(const char * label) {
	using tr = scalar_traits<T>;
	printf("  bouncy_ball_settles[%s]: ", label);

	manager_floor<T> floor;
	auto sim = std::make_shared<simulator<T>>();
	auto config = sim->get_config();
	config.gravity = { T {}, T {}, -tr::from_milli(9810) };
	config.default_contact_mode = hop::contact_mode::speculative;
	sim->set_config(config);
	sim->set_manager(&floor);

	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ T {}, T {}, tr::from_int(5) });
	auto ball_mat = ball->get_material();
	ball_mat.restitution = tr::from_milli(900);
	// max, not the default average: the manager floor has no owning solid, so the
	// partner is the world anchor and its stock cor 0.5 would average this down to 0.7
	// — under the fixed point, where the ball settles either way and proves nothing.
	ball_mat.combine = hop::restitution_combine::maximum;
	ball->set_material(ball_mat);
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(ball);

	// Long enough for a cor 0.9 ball dropped 4m to bounce itself out. Each bounce
	// keeps 90% of its speed, so the ~21 bounces down to the micro-collision
	// threshold take ~19s of flight; the tail after that must be flat.
	// Amplitude, not height: the resting centre sits a slop gap above z=1, and it is
	// the OSCILLATION that says the ball never ran out of bounces.
	float hi = -1e9f, lo = 1e9f;
	for (int i = 0; i < 2400; ++i) {
		sim->update(tr::from_milli(16));
		if (i >= 1800) {
			float z_i = tr::to_float(ball->get_position().z);
			if (z_i > hi) hi = z_i;
			if (z_i < lo) lo = z_i;
		}
	}
	float peak_late = hi - lo;

	float z = tr::to_float(ball->get_position().z);
	bool asleep = !ball->active();
	printf("z=%.3f late_swing=%.5f asleep=%d\n", z, peak_late, asleep ? 1 : 0);
	assert(z > 0.9f && z < 1.15f);
	assert(peak_late < 0.002f);  // no perpetual hop
	assert(asleep);
	printf("  bouncy_ball_settles[%s]: OK\n", label);
}

// An infinite-mass body nobody drives (a wall) sleeps on its first rest check and is
// not woken by what hits it: an awake wall costs a body update every tick, which on a
// slow CPU was most of a small room's work. One the game drives slowly (a lift under
// deactivate_speed) must stay awake, or it would stop where it fell asleep.
template <typename T> static void test_fixture_sleeps_driven_does_not(const char * label) {
	using tr = scalar_traits<T>;
	printf("  fixture_sleeps_driven_does_not[%s]: ", label);

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_int(10) }; sim->set_config(cfg); }
	auto make_static = [&](const vec3<T> & at) {
		auto s = std::make_shared<solid<T>>();
		s->set_infinite_mass();
		s->set_coefficient_of_gravity(T {});
		s->set_position(at);
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(-tr::one(), -tr::one(), -tr::half(),
		                                                     tr::one(), tr::one(), tr::half())));
		sim->add_solid(s);
		return s;
	};
	auto floor_solid = make_static({ T {}, T {}, -tr::half() });
	auto lift = make_static({ tr::from_int(10), T {}, T {} });
	const T lift_speed = tr::from_milli(50); // a quarter of deactivate_speed
	lift->set_velocity({ T {}, T {}, lift_speed });

	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ T {}, T {}, tr::from_int(2) });
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::half() }));
	sim->add_solid(ball);

	bool floor_woke = false;
	for (int i = 0; i < 100; ++i) {
		sim->update(tr::from_milli(20));
		if (i > 0 && floor_solid->active())
			floor_woke = true; // asleep after its first check, and the ball's landing can't wake it
	}
	const float lift_z = tr::to_float(lift->get_position().z);
	const float want = tr::to_float(lift_speed) * 2.0f; // 100 ticks of 20 ms
	printf("floor_woke=%d lift_z=%.3f (want %.3f)\n", floor_woke, lift_z, want);
	assert(!floor_woke);
	assert(lift->active());
	assert(std::fabs(lift_z - want) < 0.01f);
	assert(tr::to_float(ball->get_position().z) > 0.3f); // and the floor still holds the ball
	printf("  fixture_sleeps_driven_does_not[%s]: OK\n", label);
}

// A body that comes to rest ON a real static solid must sleep, wherever in the
// resting band it stopped. Two things used to keep it awake, both traceable to the
// same g·dt: the wake rule read the closing speed gravity re-manufactures every tick
// (0.16 m/s here, over deactivate_speed_) as an impact and had the resting body and
// its floor wake each other in turn; and a body settling at exactly the slop gap
// reads a rounding-hair above it, so the gap-only support test called a contact
// bearing its full weight "thin air". Started at rest inside the band so the landing
// transient can't paper over either — a ball that bounces in lands deeper.
template <typename T> static void test_resting_body_sleeps(const char * label, float start_gap) {
	using tr = scalar_traits<T>;
	printf("  resting_body_sleeps[%s gap=%.4f]: ", label, start_gap);

	auto sim = std::make_shared<simulator<T>>();
	// 20 m/s2 (a game's gravity, and WizardWars' own) on purpose: g*dt is then 0.33 m/s
	// at this 16ms step, above deactivate_speed_, which is what turned the resting
	// body's re-manufactured closing speed into a wake-up. Under ~12.5 m/s2 the tick's
	// increment stays below the threshold and nothing here has anything to prove.
	auto config = sim->get_config();
	config.gravity = { T {}, T {}, -tr::from_int(20) };
	config.default_contact_mode = hop::contact_mode::speculative;
	sim->set_config(config);

	// Static floor, top face at z=0, asleep as a static body is.
	auto floor_solid = std::make_shared<solid<T>>();
	floor_solid->set_infinite_mass();
	floor_solid->set_coefficient_of_gravity(T {});
	floor_solid->set_position({ T {}, T {}, -tr::half() });
	floor_solid->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(-tr::from_int(20), -tr::from_int(20), -tr::half(),
	              tr::from_int(20), tr::from_int(20), tr::half())));
	sim->add_solid(floor_solid);
	floor_solid->deactivate();

	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ T {}, T {}, tr::one() + tr::from_milli((int)(start_gap * 1000.0f)) });
	material<T> ball_mat;
	ball_mat.restitution = T {};
	ball->set_material(ball_mat);
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(ball);

	int slept_at = -1;
	for (int i = 0; i < 400; ++i) {
		sim->update(tr::from_milli(16));
		if (slept_at < 0 && !ball->active())
			slept_at = i;
	}

	float z = tr::to_float(ball->get_position().z);
	printf("z=%.4f slept_at=%d\n", z, slept_at);
	assert(z > 0.95f && z < 1.05f);  // still sitting on the floor, not sunk or launched
	assert(slept_at >= 0);
	printf("  resting_body_sleeps[%s gap=%.4f]: OK\n", label, start_gap);
}

// A settled stack must sleep, top to bottom. The partner-wake test takes this tick's
// gravity back out of the approach, and it used to get that wrong in two ways that only
// a stack (a body with a body under it, not the floor) can show: it read the increment
// of a partner that hadn't integrated yet, which still held last tick's, and it clamped
// the approach at zero before correcting it. Either way a motionless box woke its
// neighbour with the full g·dt, the tick order flips every tick, and the pile never
// slept. Both contact modes, and 20 m/s² so g·dt is over deactivate_speed.
template <typename T> static void test_box_stack_sleeps(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	const char * mode_name = mode == contact_mode::speculative ? "speculative" : "sweep_slide";
	printf("  box_stack_sleeps[%s %s]: ", label, mode_name);

	simulator<T> sim;
	auto config = sim.get_config();
	config.gravity = { T {}, T {}, -tr::from_int(20) };
	config.default_contact_mode = mode;
	sim.set_config(config);

	auto floor_solid = std::make_shared<solid<T>>();
	floor_solid->set_infinite_mass();
	floor_solid->set_coefficient_of_gravity(T {});
	floor_solid->set_position({ T {}, T {}, -tr::half() });
	floor_solid->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(-tr::from_int(20), -tr::from_int(20), -tr::half(),
	              tr::from_int(20), tr::from_int(20), tr::half())));
	sim.add_solid(floor_solid);

	// 2x2 columns, three high: 0.4 m boxes on a 0.41 m lattice, as bench's pile.
	std::vector<std::shared_ptr<solid<T>>> boxes;
	for (int layer = 0; layer < 3; ++layer)
		for (int i = 0; i < 2; ++i)
			for (int j = 0; j < 2; ++j) {
				auto b = std::make_shared<solid<T>>();
				b->set_mass(tr::one());
				b->set_inertia({ tr::from_milli(27), tr::from_milli(27), tr::from_milli(27) });
				material<T> b_mat;
				b_mat.restitution = T {};
				b->set_material(b_mat);
				b->set_position({ tr::from_milli(410 * i - 205), tr::from_milli(410 * j - 205),
				                  tr::from_milli(210 + 430 * layer) });
				b->add_shape(std::make_shared<shape<T>>(aa_box<T>(tr::from_milli(200))));
				sim.add_solid(b);
				boxes.push_back(b);
			}

	int all_asleep_at = -1;
	for (int i = 0; i < 300; ++i) {
		sim.update(tr::from_milli(16));
		bool any_awake = false;
		for (auto & b : boxes)
			any_awake = any_awake || b->active();
		if (!any_awake && all_asleep_at < 0)
			all_asleep_at = i;
		assert(!(any_awake && all_asleep_at >= 0) && "a sleeping stack stays asleep");
	}
	float worst = 0.0f;
	for (size_t k = 0; k < boxes.size(); ++k) {
		const float want = 0.2f + 0.4f * (float)(k / 4);
		worst = std::max(worst, std::fabs(tr::to_float(boxes[k]->get_position().z) - want));
	}
	printf("all asleep at tick %d, worst height error %.4f m\n", all_asleep_at, worst);
	assert(all_asleep_at >= 0 && all_asleep_at < 150 && "a settled stack sleeps");
	assert(worst < 0.02f && "and sleeps where it settled, not mid-fall");
	printf("  box_stack_sleeps[%s %s]: OK\n", label, mode_name);
}

// Sleeping and waking must agree on what "at rest" means. They used to disagree about
// spin — the sleep test bounded length(w), the solver's wake test bounded each axis of w
// against the same number — so w = (0.15, 0.15, 0.15) rad/s, one body turning at 0.26
// rad/s, was moving to the sleep test and still to the wake test. A body handed that spin
// by the solver stayed asleep holding it, with nothing left to wake it and shed it. One
// simulator::at_rest now answers for both; this pins the disagreement case.
template <typename T> static void test_at_rest_is_one_shape(const char * label) {
	using tr = scalar_traits<T>;
	printf("  at_rest_is_one_shape[%s]: ", label);

	auto sim = std::make_shared<simulator<T>>();
	const T dt = tr::from_milli(16);
	const T speed = sim->get_config().deactivate_speed;
	const vec3<T> still {};

	auto spinner = std::make_shared<solid<T>>();
	spinner->set_mass(tr::one());
	spinner->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one())); // finite inertia: it spins
	auto slider = std::make_shared<solid<T>>();
	slider->set_mass(tr::one()); // no inertia: kinematic carry, w must not matter

	// Three axes at 3/4 of the bound each — under it per axis, over it as a magnitude.
	const T per_axis = (speed * tr::from_milli(750)) / tr::one();
	const vec3<T> diagonal_spin { per_axis, per_axis, per_axis };
	assert(!sim->at_rest(spinner.get(), still, diagonal_spin, dt));
	assert(sim->at_rest(slider.get(), still, diagonal_spin, dt));

	// Half the bound on one axis is genuinely still, whoever is asking.
	const vec3<T> slow_spin { speed / tr::from_int(2), T {}, T {} };
	assert(sim->at_rest(spinner.get(), still, slow_spin, dt));

	// The linear half reads the same whether the caller holds a tick's displacement
	// (try_deactivate) or a velocity it scales by dt (solve_contacts).
	vec3<T> disp;
	mul(disp, vec3<T> { speed / tr::from_int(2), T {}, T {} }, dt);
	assert(sim->at_rest(slider.get(), disp, still, dt));
	mul(disp, vec3<T> { speed * tr::from_int(2), T {}, T {} }, dt);
	assert(!sim->at_rest(slider.get(), disp, still, dt));

	printf("OK\n");
}

// Injects the same z=0 floor but CLAIMS every contact via collision_response.
// Verifies the speculative pipeline calls the hook and that a claimed contact is
// excluded from the solver: with no impulse applied, nothing stops the body.
template <typename T> class claiming_floor : public manager_floor<T> {
public:
	int response_calls = 0;
	bool collision_response(solid<T> *, vec3<T> &, vec3<T> &, collision<T> &) override {
		++response_calls;
		return true;  // claim it; do nothing, so the solver must not resolve it
	}
};

template <typename T> static void test_speculative_manager_response(const char * label) {
	using tr = scalar_traits<T>;
	printf("  speculative_manager_response[%s]: ", label);

	claiming_floor<T> floor;
	auto sim = std::make_shared<simulator<T>>();
	auto config = sim->get_config();
	config.gravity = { T {}, T {}, -tr::from_milli(9810) };
	config.default_contact_mode = hop::contact_mode::speculative;
	sim->set_config(config);
	sim->set_manager(&floor);

	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ T {}, T {}, tr::from_int(3) });
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(ball);

	for (int i = 0; i < 120; ++i)
		sim->update(tr::from_milli(16));

	float z = tr::to_float(ball->get_position().z);
	printf("response_calls=%d z=%.2f (expected hook fired, body fell through z<0)\n", floor.response_calls, z);
	assert(floor.response_calls > 0);  // the hook fires under the speculative pipeline
	assert(z < 0.0f);                  // claimed contact => no solver impulse => not stopped
	printf("  speculative_manager_response[%s]: OK\n", label);
}

// Mixed contact modes in one simulator: a finite-mass sweep_slide "character" is
// pushed by a speculative ball through the shared velocity solve. Verifies (a) the
// character is influenced by physics — it is shoved in +x from rest, the behavior a
// kinematic (inv_mass=0) character controller would NOT give — and (b) the ball
// does not tunnel through it. Exercises the per-body dispatch and the mixed-pair
// seam (sweep_slide owns its own position via the snap/slide; the impulse exchange
// still uses its real finite mass).
template <typename T> static void test_mixed_modes_push(const char * label) {
	using tr = scalar_traits<T>;
	printf("  mixed_modes_push[%s]: ", label);

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, T {} }; sim->set_config(cfg); }  // zero-g: isolate the push

	// Character: sweep_slide, finite mass, at rest at the origin.
	auto character = std::make_shared<solid<T>>();
	character->set_mass(tr::one());
	character->set_position({ T {}, T {}, T {} });
	material<T> character_mat;
	character_mat.restitution = T {};  // inelastic: clean momentum transfer
	character->set_material(character_mat);
	character->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(character);
	character->set_contact_mode(contact_mode::sweep_slide);

	// Ball: speculative, finite mass, approaching from -x.
	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position({ tr::from_int(-4), T {}, T {} });
	ball->set_velocity({ tr::from_int(5), T {}, T {} });
	material<T> ball_mat;
	ball_mat.restitution = T {};
	ball->set_material(ball_mat);
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::one() }));
	sim->add_solid(ball);
	ball->set_contact_mode(contact_mode::speculative);

	for (int i = 0; i < 120; ++i)
		sim->update(tr::from_milli(16));

	float cx  = tr::to_float(character->get_position().x);
	float cvx = tr::to_float(character->get_velocity().x);
	float bx  = tr::to_float(ball->get_position().x);
	printf("char x=%.2f vx=%.3f  ball x=%.2f (char shoved +x, ball stays behind)\n", cx, cvx, bx);
	assert(cx > 0.1f);    // the sweep_slide character was pushed by the speculative ball
	assert(cvx > 0.0f);   // ... and is still carrying that motion
	assert(bx < cx);      // the ball never tunnelled past the character
	printf("  mixed_modes_push[%s]: OK\n", label);
}

// Kinematic angular carry: a spinning infinite-mass platform must
// carry the rider resting on it. The platform spins about the vertical (z) axis;
// at the off-axis rider the surface velocity ω×r is tangential, so friction
// should drag the rider around the axis (ω×(r,0,·) = (0,ω·r,0) → +y first). The
// platform's spin is scripted carry only — an inertia-less body does not integrate
// orientation from ω, so the geometry stays put and the term is isolated.
//
// The platform here is a large sphere (its near-flat cap is the floor); the
// box-top version of this carry lives in test_angular_carry_box. Both stay seated
// under fixed16 now — the sphere×box top-face tunnel that once forced the sphere
// platform here has been fixed (analytic sphere×box closest point, see collide.h).
template <typename T> static void test_angular_carry(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_carry[%s]: ", label);

	auto run = [](const vec3<T> & omega) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_int(10) }; sim->set_config(cfg); }  // press the rider down for friction load

		// Platform: infinite mass, big sphere whose cap sits at z≈0, spun about z.
		// Inelastic + frictional so the rider settles and the surface can grip it.
		auto platform = std::make_shared<solid<T>>();
		platform->set_infinite_mass();
		platform->set_position({ T {}, T {}, -tr::from_int(40) });
		platform->set_coefficient_of_gravity(T {});
		material<T> platform_mat;
		platform_mat.restitution = T {};
		platform->set_material(platform_mat);
		platform->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::from_int(40) }));
		platform->set_angular_velocity(omega);
		sim->add_solid(platform);

		// Rider: finite-mass sphere resting on the cap, off-axis (lever arm ≈ +x).
		// Restitution 0 so it stays seated rather than bouncing off the spin.
		auto rider = std::make_shared<solid<T>>();
		rider->set_mass(tr::one());
		rider->set_position({ tr::from_int(3), T {}, tr::from_milli(600) });
		material<T> rider_mat;
		rider_mat.restitution = T {};
		rider->set_material(rider_mat);
		rider->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::half() }));
		sim->add_solid(rider);

		for (int i = 0; i < 100; ++i)
			sim->update(tr::from_milli(10));
		return rider->get_position();
	};

	// Spin about +z: ω×r at (3,0,·) points +y, so the rider is carried +y first.
	vec3<T> spun = run({ T {}, T {}, tr::one() });
	// Control: no spin → the rider stays put (no tangential drift).
	vec3<T> still = run({ T {}, T {}, T {} });

	float sx = tr::to_float(spun.x), sy = tr::to_float(spun.y), sz = tr::to_float(spun.z);
	float ty = tr::to_float(still.y), tz = tr::to_float(still.z);
	float r_spun = std::sqrt(sx * sx + sy * sy);
	printf("spun=(%.2f,%.2f,%.2f) r=%.2f  still_y=%.2f still_z=%.2f (carried +y, stays seated)\n",
	       sx, sy, sz, r_spun, ty, tz);

	assert(sy > 0.5f);             // the spinning platform dragged the rider tangentially (+y)
	assert(std::fabs(ty) < 0.2f);  // without spin it does not drift
	assert(sz > 0.2f);             // the rider stayed seated on the cap (did not tunnel through)
	assert(r_spun > 2.0f && r_spun < 4.0f);  // carried around the axis, still on the cap
	printf("  angular_carry[%s]: OK\n", label);
}

// Box-platform variant of the angular carry, and the regression for the fixed16
// sphere×box narrowphase bug: a finite-mass sphere rests on the flat top of a
// large, spinning, infinite-mass box and must be carried tangentially while
// staying seated. Pre-fix this tunnelled under fixed16 — the spin walks the
// contact point off the box's symmetry axes, where GJK's closest-point
// reconstruction lost the contact vector to fixed-point cancellation, so the
// resting contact vanished and the rider fell through. With the analytic
// sphere×box closest point it stays on the cap exactly as on a sphere platform.
template <typename T> static void test_angular_carry_box(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_carry_box[%s]: ", label);

	auto run = [](const vec3<T> & omega) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_int(10) }; sim->set_config(cfg); }

		// Platform: large box, top face at z=0 (centre z=-10, half-extent 10 thick,
		// 40 wide). Infinite mass, spun about z, inelastic + frictional.
		auto platform = std::make_shared<solid<T>>();
		platform->set_infinite_mass();
		platform->set_position({ T {}, T {}, -tr::from_int(10) });
		platform->set_coefficient_of_gravity(T {});
		material<T> platform_mat;
		platform_mat.restitution = T {};
		platform->set_material(platform_mat);
		platform->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(-tr::from_int(40), -tr::from_int(40), -tr::from_int(10),
		              tr::from_int(40), tr::from_int(40), tr::from_int(10))));
		platform->set_angular_velocity(omega);
		sim->add_solid(platform);

		auto rider = std::make_shared<solid<T>>();
		rider->set_mass(tr::one());
		rider->set_position({ tr::from_int(3), T {}, tr::from_milli(600) });
		material<T> rider_mat;
		rider_mat.restitution = T {};
		rider->set_material(rider_mat);
		rider->add_shape(std::make_shared<shape<T>>(hop::sphere<T> { vec3<T> {}, tr::half() }));
		sim->add_solid(rider);

		for (int i = 0; i < 100; ++i)
			sim->update(tr::from_milli(10));
		return rider->get_position();
	};

	vec3<T> spun = run({ T {}, T {}, tr::one() });
	vec3<T> still = run({ T {}, T {}, T {} });

	float sx = tr::to_float(spun.x), sy = tr::to_float(spun.y), sz = tr::to_float(spun.z);
	float ty = tr::to_float(still.y), tz = tr::to_float(still.z);
	float r_spun = std::sqrt(sx * sx + sy * sy);
	printf("spun=(%.2f,%.2f,%.2f) r=%.2f still_y=%.2f still_z=%.2f\n", sx, sy, sz, r_spun, ty, tz);

	assert(sy > 0.5f);            // dragged tangentially (+y) by the spinning box top
	assert(std::fabs(ty) < 0.2f); // no drift without spin
	assert(sz > 0.4f);            // stayed seated on the top face (did NOT tunnel)
	assert(std::fabs(tz - 0.5f) < 0.1f);     // rests at sphere radius above z=0
	assert(r_spun > 2.0f && r_spun < 4.0f);  // carried around the axis, still on top
	printf("  angular_carry_box[%s]: OK\n", label);
}

// Capsule-rider variant: an upright capsule on the spinning large box top. Exercises
// the analytic capsule×box (segment-vs-box) path end-to-end under fixed16 — it must
// keep the rider seated and carry it tangentially, just like the sphere rider.
template <typename T> static void test_angular_carry_box_capsule(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_carry_box_capsule[%s]: ", label);

	auto run = [](const vec3<T> & omega) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_int(10) }; sim->set_config(cfg); }

		auto platform = std::make_shared<solid<T>>();
		platform->set_infinite_mass();
		platform->set_position({ T {}, T {}, -tr::from_int(10) });
		platform->set_coefficient_of_gravity(T {});
		material<T> platform_mat;
		platform_mat.restitution = T {};
		platform->set_material(platform_mat);
		platform->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(-tr::from_int(40), -tr::from_int(40), -tr::from_int(10),
		              tr::from_int(40), tr::from_int(40), tr::from_int(10))));
		platform->set_angular_velocity(omega);
		sim->add_solid(platform);

		// Upright capsule: spine 0..0.5 in z, radius 0.4 — bottom cap rests on z=0.
		auto rider = std::make_shared<solid<T>>();
		rider->set_mass(tr::one());
		rider->set_position({ tr::from_int(3), T {}, tr::from_milli(600) });
		material<T> rider_mat;
		rider_mat.restitution = T {};
		rider->set_material(rider_mat);
		capsule<T> c;
		c.set({ T {}, T {}, T {} }, { T {}, T {}, tr::half() }, tr::from_milli(400));
		rider->add_shape(std::make_shared<shape<T>>(c));
		sim->add_solid(rider);

		for (int i = 0; i < 100; ++i)
			sim->update(tr::from_milli(10));
		return rider->get_position();
	};

	vec3<T> spun = run({ T {}, T {}, tr::one() });
	vec3<T> still = run({ T {}, T {}, T {} });
	float sx = tr::to_float(spun.x), sy = tr::to_float(spun.y), sz = tr::to_float(spun.z);
	float ty = tr::to_float(still.y), tz = tr::to_float(still.z);
	float r_spun = std::sqrt(sx * sx + sy * sy);
	printf("spun=(%.2f,%.2f,%.2f) r=%.2f still_y=%.2f still_z=%.2f\n", sx, sy, sz, r_spun, ty, tz);

	assert(sy > 0.5f);            // carried tangentially (+y) by the spinning box top
	assert(std::fabs(ty) < 0.2f); // no drift without spin
	assert(sz > 0.3f);            // bottom cap stayed on the top face (did NOT tunnel)
	assert(r_spun > 2.0f && r_spun < 4.0f);
	printf("  angular_carry_box_capsule[%s]: OK\n", label);
}

// Regression: a kinematic spinner must carry a rider that ALSO spins dynamically.
// The riders above are inertia-less (inv_inertia==0), so the pair takes the linear
// v_bias carry path. Give the rider finite inertia and it starts rotating
// dynamically — flipping the pair onto the angular vrel path, where the platform's
// ω×r was being dropped because it was gated on rotates_dynamically() (false for an
// infinite-mass platform) instead of "has angular velocity". The carry then
// vanished. This is exactly the demo_rotating_platform scenario (its riders have
// inertia so friction spins them up). The rider must still be carried +y AND, as
// the secondary angular effect, spin up about +z from that same friction.
template <typename T> static void test_angular_carry_finite_inertia_rider(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_carry_finite_inertia_rider[%s]: ", label);

	auto run = [](const vec3<T> & omega) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = { T {}, T {}, -tr::from_int(10) }; sim->set_config(cfg); }

		// Platform: wide, shallow box, top face at z=0, infinite mass, spun about z.
		// Kept shallow (centre z=-0.5) so the platform's lever arm to the contact has
		// no large z-component — a deep centre injects fixed16 rounding into ω×r.
		auto platform = std::make_shared<solid<T>>();
		platform->set_infinite_mass();
		platform->set_position({ T {}, T {}, -tr::half() });
		platform->set_coefficient_of_gravity(T {});
		material<T> platform_mat;
		platform_mat.restitution = T {};
		platform_mat.static_friction = tr::one();
		platform_mat.dynamic_friction = tr::one();
		platform->set_material(platform_mat);
		platform->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(-tr::from_int(20), -tr::from_int(20), -tr::half(),
		              tr::from_int(20), tr::from_int(20), tr::half())));
		platform->set_angular_velocity(omega);
		sim->add_solid(platform);

		// Rider: finite mass AND finite inertia → rotates_dynamically() is true, so the
		// pair uses the angular vrel path. High friction so the carry grips.
		auto rider = std::make_shared<solid<T>>();
		rider->set_mass(tr::one());
		rider->set_inertia({ tr::from_milli(167), tr::from_milli(167), tr::from_milli(167) });
		rider->set_position({ tr::from_int(3), T {}, tr::half() + tr::from_milli(20) });
		material<T> rider_mat;
		rider_mat.restitution = T {};
		rider_mat.static_friction = tr::one();
		rider_mat.dynamic_friction = tr::one();
		rider->set_material(rider_mat);
		rider->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(-tr::half(), -tr::half(), -tr::half(), tr::half(), tr::half(), tr::half())));
		sim->add_solid(rider);

		// dt=16ms matches demo_rotating_platform. (fixed16 carry of a box rider WITH
		// inertia rounds the friction impulse to zero at dt=10ms — a precision edge of
		// the small step, not of this carry path; the demo's step is well-behaved.)
		for (int i = 0; i < 100; ++i)
			sim->update(tr::from_milli(16));
		return std::make_pair(rider->get_position(), rider->get_angular_velocity());
	};

	auto spun = run({ T {}, T {}, tr::one() });
	auto still = run({ T {}, T {}, T {} });

	const vec3<T> & sp = spun.first;
	float sx = tr::to_float(sp.x), sy = tr::to_float(sp.y), sz = tr::to_float(sp.z);
	float ty = tr::to_float(still.first.y);
	float r_spun = std::sqrt(sx * sx + sy * sy);
	float wz_spun = tr::to_float(spun.second.z);
	float wz_still = tr::to_float(still.second.z);
	printf("spun=(%.2f,%.2f,%.2f) r=%.2f wz=%.3f  still_y=%.2f still_wz=%.3f\n",
	       sx, sy, sz, r_spun, wz_spun, ty, wz_still);

	assert(sy > 0.5f);                       // carried tangentially (+y) despite dynamic spin
	assert(sz > 0.3f);                       // stayed seated on the top face
	assert(r_spun > 2.0f && r_spun < 4.0f);  // carried around the axis, still on top
	assert(wz_spun > 0.05f);                 // friction spun the rider up about +z
	assert(std::fabs(ty) < 0.2f);            // no drift without platform spin
	assert(std::fabs(wz_still) < 0.05f);     // and no spin-up without it
	printf("  angular_carry_finite_inertia_rider[%s]: OK\n", label);
}

// Statically-rotated boxes dropped on a flat floor must settle on their true
// rotated geometry (the oriented polytope×polytope path), not their world AABB, and
// the infinite-mass floor must not move. TWO boxes are used deliberately: with a
// single oriented box the broad-phase bug below is masked, because the floor's own
// per-tick recovery keeps the lone box up; with two boxes the floor can only
// recover the closest one each tick, exposing the real defects. Regression for the
// coupled bugs the oriented narrowphase exposed:
//   (a) the per-step broad-phase query box was built from the *un-rotated*
//       local_bound_, so an oriented box (reaching √2·half past its AABB) queried a
//       box too small to reach the floor and tunnelled until it sank deep enough —
//       then snapped back with injected energy. Fixed by querying the cached
//       orientation-aware world_bound_.
//   (b) the oriented sweep used trace_convex_solid's per-face entry, which misses
//       an edge/vertex contact; rewritten onto conservative_advance with the CSO
//       deepest-face distance.
//   (c) update_solid's penetration recovery moved an infinite-mass MOVER (the floor
//       pushing itself out of a resting box); it now never relocates infinite mass.
// A box rotated 45° about Y rests balanced on its lower edge with its center at
// √2/2 ≈ 0.707 (vs 0.5 if it collided as an AABB).
template <typename T> static void test_oriented_box_rest(const char * label) {
	using tr = scalar_traits<T>;
	printf("  oriented_box_rest[%s]: ", label);
	simulator<T> sim;

	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_int(6), -tr::from_int(6), -tr::one()),
	              vec3<T>(tr::from_int(6), tr::from_int(6), T {}))));
	sim.add_solid(floor);

	mat3<T> r;
	set_mat3_from_axis_angle(r, vec3<T>(T {}, tr::one(), T {}), tr::from_milli(785)); // ~45° about Y
	auto make_box = [&](T x, bool rotated) {
		auto b = std::make_shared<solid<T>>();
		b->set_mass(tr::one());
		material<T> b_mat;
		b_mat.restitution = T {};
		b_mat.static_friction = tr::from_int(2);
		b_mat.dynamic_friction = tr::from_int(2);
		b->set_material(b_mat);
		b->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
		if (rotated)
			b->set_orientation(r);
		b->set_position(vec3<T>(x, T {}, tr::from_int(2)));
		sim.add_solid(b);
		return b;
	};
	// A second body 4 m away (never touching) removes the single-box floor-recovery
	// crutch; the rotated box must self-support.
	make_box(-tr::from_int(2), false);
	auto box = make_box(tr::from_int(2), true);

	// Run long enough to exercise deactivation; track steady-state amplitude. The
	// jitter bug rested near the right height but the box periodically lost the (edge)
	// contact, free-fell several frames, and snapped back (>10 cm swings) — invisible
	// to a final-position check, so assert a tight steady-state band.
	float zmin = 1e9f, zmax = -1e9f, fmin = 1e9f, fmax = -1e9f;
	for (int i = 0; i < 800; ++i) {
		sim.update(tr::from_milli(16));
		if (i >= 300) {
			float z = tr::to_float(box->get_position().z);
			float f = tr::to_float(floor->get_position().z);
			zmin = std::fmin(zmin, z); zmax = std::fmax(zmax, z);
			fmin = std::fmin(fmin, f); fmax = std::fmax(fmax, f);
		}
	}
	printf("box.z=[%.3f,%.3f] floor.z=[%.3f,%.3f] ", zmin, zmax, fmin, fmax);
	assert(std::fabs(zmax - 0.7071f) < 0.03f); // rests on the rotated edge, not the AABB 0.5
	assert((zmax - zmin) < 0.01f);             // no fall/snap jitter (was >0.16)
	assert(std::fabs(fmin) < 0.01f && std::fabs(fmax) < 0.01f); // infinite-mass floor never moves
	printf("OK\n");
}

// A finite-inertia body integrates orientation under torque and free spin,
// while a body with no inertia (inv_inertia == 0, the default) never rotates
// dynamically. No collision response yet — these bodies don't collide
// (collide_with_scope 0), they just spin.
template <typename T> static void test_dynamic_spin(const char * label) {
	using tr = scalar_traits<T>;
	printf("  dynamic_spin[%s]: ", label);
	const T z {};
	auto make = [&](const vec3<T> & inertia, const vec3<T> & w0) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>(z, z, z); sim->set_config(cfg); }
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		if (inertia.x > z) s->set_inertia(inertia);
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
		s->set_collide_with_scope(0);
		s->set_angular_velocity(w0);
		sim->add_solid(s);
		return std::make_pair(sim, s);
	};
	auto spin_z = [](const std::shared_ptr<solid<T>> & s) {
		const auto & R = s->get_orientation();
		return std::atan2(tr::to_float(R.at(1, 0)), tr::to_float(R.at(0, 0)));
	};

	// (1) Free spin: 2 rad/s about Z, no torque → ω constant, angle advances ω·t.
	{
		auto [sim, s] = make(vec3<T>(tr::one(), tr::one(), tr::one()), vec3<T>(z, z, tr::two()));
		for (int i = 0; i < 100; ++i) sim->update(tr::from_milli(16)); // 1.6 s → 3.2 rad ≡ -3.083
		float wz = tr::to_float(s->get_angular_velocity().z);
		printf("free wz=%.2f ang=%.2f ", wz, spin_z(s));
		assert(std::fabs(wz - 2.0f) < 0.1f);                 // ω unchanged (no torque)
		assert(std::fabs(spin_z(s) - (-3.083f)) < 0.2f);     // 3.2 rad wrapped
	}
	// (2) Spin-up: τ=4 about Z, I=2 → dω=2 rad/s² → ω≈3.2 after 1.6 s.
	{
		auto [sim, s] = make(vec3<T>(tr::two(), tr::two(), tr::two()), vec3<T>(z, z, z));
		for (int i = 0; i < 100; ++i) { s->add_torque(vec3<T>(z, z, tr::from_int(4))); sim->update(tr::from_milli(16)); }
		float wz = tr::to_float(s->get_angular_velocity().z);
		printf("spinup wz=%.2f ", wz);
		assert(std::fabs(wz - 3.2f) < 0.2f);
	}
	// (3) Opt-out: no inertia (inv_inertia 0) → never spins despite torque + set ω.
	{
		auto [sim, s] = make(vec3<T>(z, z, z), vec3<T>(z, z, tr::from_int(5)));
		for (int i = 0; i < 50; ++i) { s->add_torque(vec3<T>(z, z, tr::from_int(10))); s->set_angular_velocity(vec3<T>(z, z, tr::from_int(5))); sim->update(tr::from_milli(16)); }
		printf("optout ang=%.4f ", spin_z(s));
		assert(std::fabs(spin_z(s)) < 0.01f); // orientation never changed
	}
	// (4) Cap: runaway torque → |ω| clamped to default_max_angular_velocity_component.
	{
		auto [sim, s] = make(vec3<T>(tr::one(), tr::one(), tr::one()), vec3<T>(z, z, z));
		for (int i = 0; i < 100; ++i) { s->add_torque(vec3<T>(z, z, tr::from_int(1000))); sim->update(tr::from_milli(16)); }
		float wz = tr::to_float(s->get_angular_velocity().z);
		float cap = tr::to_float(tr::default_max_angular_velocity_component());
		printf("cap wz=%.1f ", wz);
		assert(std::fabs(wz - cap) < 1.0f);
	}
	printf("OK\n");
}

// An off-center impact transfers linear momentum into spin (lever arm),
// while a centered impact produces ~none. A projectile (no inertia, so it can't
// spin) strikes a free finite-inertia box; the +y-offset hit pushing +x torques the
// box clockwise about Z (ω.z < 0), and the box's linear speed is lower than the
// centered case because energy went into rotation.
// Angular damping: the rate a caller asks for, and nothing more. hop-godot used to run
// this itself in a post-step loop over every body, which it could only do through
// set_angular_velocity — and that activates the body, so a gib damped down to a
// standstill reset its deactivation counter every tick and could never sleep. Damping
// inside the integrator is a plain member write, so case (4) is the one that matters.
template <typename T> static void test_angular_damping(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_damping[%s]: ", label);
	const T z {};
	auto make = [&](T damping, const vec3<T> & w0) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>(z, z, z); sim->set_config(cfg); }
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		s->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one())); // isotropic: no precession to confuse |ω|
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
		s->set_collide_with_scope(0);
		s->set_coefficient_of_angular_damping(damping);
		s->set_angular_velocity(w0);
		sim->add_solid(s);
		return std::make_pair(sim, s);
	};
	const vec3<T> w0(z, z, tr::from_int(10));

	// (1) Undamped is the control: ω is untouched by the coefficient being there.
	{
		auto [sim, s] = make(z, w0);
		for (int i = 0; i < 60; ++i) sim->update(tr::from_milli(16));
		printf("free wz=%.2f ", tr::to_float(s->get_angular_velocity().z));
		assert(std::fabs(tr::to_float(s->get_angular_velocity().z) - 10.0f) < 0.2f);
	}
	// (2) c = 2 over 1 s: ω *= (1 - 2·dt) sixty times ≈ e⁻² → 10 rad/s becomes ~1.3.
	//     It decays, it never crosses zero, and it keeps its axis.
	{
		auto [sim, s] = make(tr::two(), w0);
		for (int i = 0; i < 60; ++i) {
			sim->update(tr::from_milli(16));
			assert(tr::to_float(s->get_angular_velocity().z) > 0.0f); // damping removes spin, never reverses it
		}
		const float wz = tr::to_float(s->get_angular_velocity().z);
		printf("damped wz=%.2f ", wz);
		assert(wz > 1.0f && wz < 1.8f);
	}
	// (3) A coefficient past 1/dt would flip the spin if it were applied blind. Clamped
	//     to a standstill instead.
	{
		auto [sim, s] = make(tr::from_int(200), w0);
		sim->update(tr::from_milli(16));
		printf("over wz=%.3f ", tr::to_float(s->get_angular_velocity().z));
		assert(std::fabs(tr::to_float(s->get_angular_velocity().z)) < 0.01f);
	}
	// (4) A damped body still goes to sleep. Needs deactivate_count consecutive still
	//     ticks, so anything that re-activates the body each step defeats it forever.
	{
		auto [sim, s] = make(tr::from_int(5), w0);
		int slept = -1;
		for (int i = 0; i < 600 && slept < 0; ++i) {
			sim->update(tr::from_milli(16));
			if (!s->active()) slept = i;
		}
		printf("slept@%d ", slept);
		assert(slept > 0);
	}
	printf("OK\n");
}

template <typename T> static void test_angular_impulse(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_impulse[%s]: ", label);
	const T z {};
	auto run = [&](T yoff) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>(z, z, z); sim->set_config(cfg); }
		auto A = std::make_shared<solid<T>>();
		A->set_mass(tr::one());
		A->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one()));
		A->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
		sim->add_solid(A);
		auto B = std::make_shared<solid<T>>(); // no inertia → B never spins
		B->set_mass(tr::one());
		B->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>(z, z, z), tr::from_milli(300))));
		B->set_position(vec3<T>(-tr::two(), yoff, z));
		B->set_velocity(vec3<T>(tr::from_int(8), z, z));
		sim->add_solid(B);
		for (int i = 0; i < 60; ++i) sim->update(tr::from_milli(16));
		return std::make_pair(tr::to_float(A->get_velocity().x), tr::to_float(A->get_angular_velocity().z));
	};
	auto c = run(z);                 // centered
	auto o = run(tr::from_milli(400)); // +0.4 in y
	printf("centered(vx=%.2f wz=%.3f) offcenter(vx=%.2f wz=%.3f) ", c.first, c.second, o.first, o.second);
	assert(c.first > 1.0f);              // box was pushed
	assert(std::fabs(c.second) < 0.15f); // centered → ~no spin
	assert(o.second < -0.5f);            // off-center → real clockwise spin about z
	assert(o.first < c.first);           // energy went into rotation → less linear speed
	printf("OK\n");
}

// Friction at a contact below the center of mass torques the body — a box
// sliding along the floor decelerates AND tips forward (acquires ω about the axis
// perpendicular to motion), the start of rolling. Exercises the angular friction
// (tangent effective-mass) path.
// Shock propagation must solve a contact at the same effective mass the main
// Gauss-Seidel sweep does. It used to pass the bare inverse-mass sum, which ignores
// the lever-arm term a rotating body contributes — for a flat slab contacted under a
// corner that is ~6x too small, so every shock pass over-relaxed the normal
// constraint by that factor and the residual error grew instead of shrinking. A
// landing then ran away by orders of magnitude (E30/E5 above 700x here) until the
// velocity cap caught it. Speculative only (shock propagation runs nowhere else) and
// rotating-body only (with inv_inertia == 0 the two masses are equal, so this is a
// no-op for every non-spinning body).
template <typename T> static void test_shock_angular_mass(const char * label) {
	using tr = scalar_traits<T>;
	printf("  shock_angular_mass[%s]: ", label);
	const T z {};
	const T grav = tr::from_int(20);
	// 12 x 3 x 12 cm, m = 0.2: a gib-sized slab, thin on Y.
	const T hx = tr::from_milli(60), hy = tr::from_milli(15), hz = tr::from_milli(60);
	const T mass = tr::from_milli(200);
	const T k = tr::from_int(1000);
	const vec3<T> inertia(tr::from_milli(255) / k, tr::from_milli(480) / k, tr::from_milli(255) / k);
	auto energy = [&](const std::shared_ptr<solid<T>> & b) {
		const vec3<T> v = b->get_velocity();
		mat3<T> Rt;
		transpose(Rt, b->get_orientation());
		vec3<T> wb;
		mul(wb, Rt, b->get_angular_velocity());   // body frame, where the inertia is diagonal
		const double m = tr::to_float(mass);
		return 0.5 * m * tr::to_float(dot(v, v)) +
		       0.5 * (tr::to_float(wb.x) * tr::to_float(wb.x) * tr::to_float(inertia.x) +
		              tr::to_float(wb.y) * tr::to_float(wb.y) * tr::to_float(inertia.y) +
		              tr::to_float(wb.z) * tr::to_float(wb.z) * tr::to_float(inertia.z)) +
		       m * tr::to_float(grav) * tr::to_float(b->get_position().y);
	};
	// Judge energy, never |w|: a small body rolling legitimately spins fast, so a |w|
	// threshold flags honest rolling and misses a body quietly doubling its energy.
	const vec3<T> spins[3] = { vec3<T>(tr::from_int(9), tr::from_int(3), tr::from_int(5)),
	                           vec3<T>(tr::from_int(2), tr::from_int(11), tr::from_int(4)),
	                           vec3<T>(tr::from_int(6), tr::from_int(6), tr::from_int(12)) };
	double worst = 0;
	for (int s = 0; s < 3; ++s) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, -grav, z);
		config.default_contact_mode = contact_mode::speculative;
		sim.set_config(config);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(z);
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(60), -tr::one(), -tr::from_int(60)),
		              vec3<T>(tr::from_int(60), z, tr::from_int(60)))));
		sim.add_solid(floor);
		auto b = std::make_shared<solid<T>>();
		b->set_mass(mass);
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-hx, -hy, -hz), vec3<T>(hx, hy, hz))));
		b->set_inertia(inertia);   // finite inertia IS rotation unlocked
		b->set_position(vec3<T>(z, tr::from_milli(900), z));
		b->set_velocity(vec3<T>(tr::from_milli(1200), tr::from_int(2), -tr::from_milli(800)));
		b->set_angular_velocity(spins[s]);
		sim.add_solid(b);
		// Energy at 30 s over energy at 5 s, so growth AFTER the landing transient.
		double landed = 0;
		for (int i = 0; i < 1800; ++i) {
			sim.update(tr::one() / tr::from_int(60));
			if (i == 300) landed = energy(b);
		}
		if (landed > 1e-6) worst = std::fmax(worst, energy(b) / landed);
	}
	printf("worst E30/E5 = %.2fx ", worst);
	assert(worst < 10.0);   // was 710x (double) / 2160x (float)
	printf("OK\n");
}

// A lever arm has to belong to the body it turns. When only one side of a pair
// discovers a contact, the other side's arm is fabricated from the discovering
// side's contact point — and support() cannot recover the tangential position of a
// FACE contact, so it collapses to the face CENTRE. For a floor that is the floor
// box's own centre, which is wherever the level author put it, and the arm it
// implies torques the partner about a point metres outside itself.
//
// The invariant: two floors that present the SAME plane under the body, differing
// only in where the box's centre sits, must produce the same landing. They used to
// produce different ones, which is how you can tell a fabricated arm is being used
// as if it were real.
template <typename T> static void test_contact_arm_not_face_centre(const char * label) {
	using tr = scalar_traits<T>;
	printf("  contact_arm_not_face_centre[%s]: ", label);
	const T z {};
	// `extra` grows the floor box in +x/+z only, moving its centre away from the
	// landing without changing the surface the body actually meets.
	auto land = [&](T extra, int spin_idx, vec3<T> & end_pos, T & end_speed) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, -tr::from_int(20), z);
		config.default_contact_mode = contact_mode::speculative;
		sim.set_config(config);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(z);
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(60), -tr::one(), -tr::from_int(60)),
		              vec3<T>(tr::from_int(60) + extra, z, tr::from_int(60) + extra))));
		sim.add_solid(floor);
		auto b = std::make_shared<solid<T>>();
		const T hx = tr::from_milli(60), hy = tr::from_milli(15), hz = tr::from_milli(60);
		const T k = tr::from_int(1000);
		b->set_mass(tr::from_milli(200));
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-hx, -hy, -hz), vec3<T>(hx, hy, hz))));
		b->set_inertia(vec3<T>(tr::from_milli(255) / k, tr::from_milli(480) / k, tr::from_milli(255) / k));
		b->set_position(vec3<T>(z, tr::from_milli(900), z));
		b->set_velocity(vec3<T>(tr::from_milli(1200), tr::from_int(2), -tr::from_milli(800)));
		const vec3<T> spins[3] = { vec3<T>(tr::from_int(9), tr::from_int(3), tr::from_int(5)),
		                           vec3<T>(tr::from_int(2), tr::from_int(11), tr::from_int(4)),
		                           vec3<T>(tr::from_int(6), tr::from_int(6), tr::from_int(12)) };
		b->set_angular_velocity(spins[spin_idx]);
		sim.add_solid(b);
		for (int i = 0; i < 1800; ++i)
			sim.update(tr::one() / tr::from_int(60));
		end_pos.set(b->get_position());
		end_speed = length(b->get_velocity());
	};
	float worst = 0;
	for (int s = 0; s < 3; ++s) {
		vec3<T> centred, offset;
		T v_centred, v_offset;
		land(z, s, centred, v_centred);                    // 120 m floor, centre under the landing
		land(tr::from_int(2000), s, offset, v_offset);     // same plane, centre 1 km away
		vec3<T> delta;
		sub(delta, offset, centred);
		worst = std::fmax(worst, tr::to_float(length(delta)));
		worst = std::fmax(worst, std::fabs(tr::to_float(v_offset) - tr::to_float(v_centred)));
	}
	printf("worst divergence = %.4f m ", worst);
	assert(worst < 0.01f);   // was 0.5-2 m: the landing followed the floor box's centre
	printf("OK\n");
}

template <typename T> static void test_friction_rolling(const char * label) {
	using tr = scalar_traits<T>;
	printf("  friction_rolling[%s]: ", label);
	simulator<T> sim; // default gravity −Z
	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	material<T> floor_mat;
	floor_mat.static_friction = tr::one();
	floor_mat.dynamic_friction = tr::one();
	floor->set_material(floor_mat);
	floor->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_int(6), -tr::from_int(6), -tr::one()), vec3<T>(tr::from_int(6), tr::from_int(6), T {}))));
	sim.add_solid(floor);
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	s->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one()));
	material<T> s_mat;
	s_mat.restitution = T {};
	s_mat.static_friction = tr::one();
	s_mat.dynamic_friction = tr::one();
	s->set_material(s_mat);
	s->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()), vec3<T>(tr::half(), tr::half(), tr::half()))));
	s->set_position(vec3<T>(T {}, T {}, tr::half()));
	s->set_velocity(vec3<T>(tr::from_int(5), T {}, T {})); // slide +x
	sim.add_solid(s);
	for (int i = 0; i < 30; ++i) sim.update(tr::from_milli(16));
	float vx = tr::to_float(s->get_velocity().x);
	float wy = tr::to_float(s->get_angular_velocity().y);
	printf("vx=%.2f wy=%.3f ", vx, wy);
	assert(vx < 4.0f);             // friction decelerated it
	assert(std::fabs(wy) < 0.05f); // and it stayed on its face
	// A cube sliding on its face tips only once mu passes half its width over half its
	// height, 1 here, so it should stop without rolling. It used to roll (wy≈0.18):
	// sweep_slide held it by one point under its middle, which nothing at the front
	// edge pushed back against. Its resting manifold now does, as the speculative
	// path's always has (wy 0 there too).
	printf("OK\n");
}

// A spring whose anchor sits off the body's center torques the body via
// its lever arm (τ = r × F). An off-center pull spins the body about +z; a centered
// pull (lever = 0) produces pure translation and no spin. Exercises rotated anchors
// + accumulate_constraint_torque, and the bit-identical center-anchor fast path.
// Friction's tangent effective mass is DIRECTION-dependent once a lever arm is in
// play, and the slip direction rotates during the solve. It used to be derived once
// from the pre-solve slip and reused for every iteration, which over-relaxes by the
// ratio between the two masses -- measured at 2.47x on a landing gib, and anything
// past 2 makes Gauss-Seidel diverge. The slip then grew ~1.47x per iteration and one
// tick handed a 5 cm chunk of debris several joules.
//
// The metric is the worst SINGLE-tick energy injection, not an end-to-end ratio: no
// physical contact adds joules in one frame, and a ratio averages a kick away against
// a chaotic tumble. A cube is the control -- its tangent mass is the same in every
// direction, so the frozen scalar was always right for it and it does not move.
template <typename T> static void test_friction_tangent_mass(const char * label) {
	using tr = scalar_traits<T>;
	printf("  friction_tangent_mass[%s]: ", label);
	const T z {};
	const T grav = tr::from_int(20);
	// 5 x 4 x 3 cm, m = 0.2: a rock gib, and the worst offender at 10.4 J a tick.
	const T hx = tr::from_milli(25), hy = tr::from_milli(20), hz = tr::from_milli(15);
	const T mass = tr::from_milli(200);
	// Godot's AABB inertia for that box at m = 0.2: 4.17e-5, 5.67e-5, 6.83e-5.
	const T k = tr::from_int(10000000);
	const vec3<T> inertia(tr::from_int(417) / k, tr::from_int(567) / k, tr::from_int(683) / k);
	auto energy = [&](const std::shared_ptr<solid<T>> & b) {
		const vec3<T> v = b->get_velocity();
		mat3<T> Rt;
		transpose(Rt, b->get_orientation());
		vec3<T> wb;
		mul(wb, Rt, b->get_angular_velocity());
		const double m = tr::to_float(mass);
		return 0.5 * m * tr::to_float(dot(v, v)) +
		       0.5 * (tr::to_float(wb.x) * tr::to_float(wb.x) * tr::to_float(inertia.x) +
		              tr::to_float(wb.y) * tr::to_float(wb.y) * tr::to_float(inertia.y) +
		              tr::to_float(wb.z) * tr::to_float(wb.z) * tr::to_float(inertia.z)) +
		       m * tr::to_float(grav) * tr::to_float(b->get_position().y);
	};
	const vec3<T> spins[3] = { vec3<T>(tr::from_int(9), tr::from_int(3), tr::from_int(5)),
	                           vec3<T>(tr::from_int(2), tr::from_int(11), tr::from_int(4)),
	                           vec3<T>(tr::from_int(6), tr::from_int(6), tr::from_int(12)) };
	double worst = 0;
	for (int s = 0; s < 3; ++s) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, -grav, z);
		config.default_contact_mode = contact_mode::speculative;
		sim.set_config(config);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(z);
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(60), -tr::one(), -tr::from_int(60)),
		              vec3<T>(tr::from_int(60), z, tr::from_int(60)))));
		sim.add_solid(floor);
		auto b = std::make_shared<solid<T>>();
		b->set_mass(mass);
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-hx, -hy, -hz), vec3<T>(hx, hy, hz))));
		b->set_inertia(inertia);
		b->set_position(vec3<T>(z, tr::from_milli(900), z));
		b->set_velocity(vec3<T>(tr::from_milli(1200), tr::from_int(2), -tr::from_milli(800)));
		b->set_angular_velocity(spins[s]);
		sim.add_solid(b);
		double prev = energy(b);
		for (int i = 0; i < 3600; ++i) {   // 60 s: the worst kick is not always early
			sim.update(tr::one() / tr::from_int(60));
			const double e = energy(b);
			if (i > 60)   // past the landing transient
				worst = std::fmax(worst, e - prev);
			prev = e;
		}
	}
	printf("worst single-tick injection = %.4f J ", worst);
	assert(worst < 0.5);   // was 10.4 J
	printf("OK\n");
}

template <typename T> static void test_constraint_anchor_torque(const char * label) {
	using tr = scalar_traits<T>;
	printf("  constraint_anchor_torque[%s]: ", label);
	const T z {};
	auto run = [&](T anchor_x) {
		auto sim = std::make_shared<simulator<T>>();
		{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>(z, z, z); sim->set_config(cfg); }
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		s->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one()));
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::one(), -tr::one(), -tr::half()), vec3<T>(tr::one(), tr::one(), tr::half()))));
		s->set_position(vec3<T>(z, z, z));
		sim->add_solid(s);
		// Spring pulls the anchor toward a point 1 unit in +y; rest length 0.5 keeps
		// it stretched (force ≈ +y at the anchor). end_point shares anchor_x so the
		// pull is purely +y in both cases — only the lever arm differs.
		auto c = std::make_shared<constraint<T>>(s, vec3<T>(anchor_x, tr::one(), z));
		c->set_type(constraint<T>::type::spring);
		c->set_local_anchor_a(vec3<T>(anchor_x, z, z));
		c->set_rest_length(tr::half());
		c->set_spring_constant(tr::from_int(20));
		c->set_damping_constant(z);
		sim->add_constraint(c);
		for (int i = 0; i < 12; ++i) sim->update(tr::from_milli(16));
		return tr::to_float(s->get_angular_velocity().z);
	};
	float centered = run(z);
	float offcenter = run(tr::from_milli(700)); // anchor at +0.7 x
	printf("centered(wz=%.3f) offcenter(wz=%.3f) ", centered, offcenter);
	assert(std::fabs(centered) < 0.05f); // centered pull through COM → no spin
	assert(offcenter > 0.2f);            // off-center pull → real spin about +z
	printf("OK\n");
}

// get_constraints lists what add_constraint added, once each and in order, and drops
// what remove_constraint removed.
template <typename T> static void test_constraint_list(const char * label) {
	printf("  constraint_list[%s]: ", label);
	simulator<T> sim;
	auto a = std::make_shared<solid<T>>(), b = std::make_shared<solid<T>>();
	sim.add_solid(a);
	sim.add_solid(b);
	auto ab = std::make_shared<constraint<T>>(a, b);
	auto a_point = std::make_shared<constraint<T>>(a, vec3<T>());
	assert(sim.get_constraints().empty());
	sim.add_constraint(ab);
	sim.add_constraint(a_point);
	sim.add_constraint(ab); // already there: no second entry
	assert(sim.get_constraints().size() == 2);
	assert(sim.get_constraints()[0] == ab && sim.get_constraints()[1] == a_point);
	sim.remove_constraint(ab);
	assert(sim.get_constraints().size() == 1 && sim.get_constraints()[0] == a_point);
	printf("OK\n");
}

// A constraint removed and then dropped by its last owner takes itself off its solids'
// lists, so stepping them reads no freed memory: the web playground's grab spring,
// made and dropped on every tap, once left the bodies it held a dangling pointer.
// Only a sanitizer (-DHOP_ASAN=ON) sees the read; the steps check the bodies still move.
template <typename T> static void test_dropped_constraint_detaches(const char * label) {
	printf("  dropped_constraint_detaches[%s]: ", label);
	using tr = scalar_traits<T>;
	simulator<T> sim;
	auto a = std::make_shared<solid<T>>(), b = std::make_shared<solid<T>>();
	b->set_position({ tr::from_int(2), T {}, T {} });
	sim.add_solid(a);
	sim.add_solid(b);
	for (int i = 0; i < 3; ++i) {
		auto held = std::make_shared<constraint<T>>(a, b);
		held->set_type(constraint<T>::type::spring);
		sim.add_constraint(held);
		sim.update(tr::from_milli(16));
		sim.remove_constraint(held);
	} // each one freed here
	auto pin = std::make_shared<constraint<T>>(b, vec3<T>());
	sim.remove_constraint(pin);
	pin.reset();
	const T z0 = a->get_position().z;
	for (int i = 0; i < 4; ++i)
		sim.update(tr::from_milli(16));
	assert(a->get_position().z < z0); // falls freely: nothing holds it now
	printf("OK\n");
}

// Angular hardening: a fast/thin spinner must not tunnel through a thin wall between
// orientation snapshots. A blade (±2 long) spinning at 40 rad/s sweeps a tip 1.28
// units/step against a 0.2-thick slab — classic angular-tunnel setup. The broad-phase
// inflation (|ω|·dt·r) + the oriented narrowphase + the angular response catch
// it: pinned at center so it can't recoil, the tip is still stopped at the near face
// and the spin is arrested. Guards against regressing any of those three mechanisms
// (the deferred end-of-step SAT recovery proved redundant against this case).
template <typename T> static void test_fast_spinner_no_tunnel(const char * label) {
	using tr = scalar_traits<T>;
	printf("  fast_spinner_no_tunnel[%s]: ", label);
	const T z {};
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, z, z); sim.set_config(cfg); }
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(tr::one(), -tr::from_int(3), -tr::from_int(3)),
	              vec3<T>(tr::from_milli(1200), tr::from_int(3), tr::from_int(3)))));
	sim.add_solid(wall);
	auto blade = std::make_shared<solid<T>>();
	blade->set_mass(tr::one());
	blade->set_inertia(vec3<T>(tr::one(), tr::one(), tr::from_milli(200)));
	blade->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_int(2), -tr::from_milli(50), -tr::half()),
	              vec3<T>(tr::from_int(2), tr::from_milli(50), tr::half()))));
	blade->set_angular_velocity(vec3<T>(z, z, tr::from_int(40)));
	sim.add_solid(blade);
	auto pin = std::make_shared<constraint<T>>(blade, vec3<T>(z, z, z)); // center pinned
	pin->set_type(constraint<T>::type::spring);
	pin->set_rest_length(z);
	pin->set_spring_constant(tr::from_int(200));
	pin->set_damping_constant(tr::from_int(5));
	sim.add_constraint(pin);
	float max_tipx = 0.0f;
	for (int i = 0; i < 200; ++i) {
		sim.update(tr::from_milli(16));
		vec3<T> tip;
		mul(tip, blade->get_orientation(), vec3<T>(tr::from_int(2), z, z));
		float tipx = tr::to_float(tip.x) + tr::to_float(blade->get_position().x);
		if (tipx > max_tipx) max_tipx = tipx;
	}
	float wz = tr::to_float(blade->get_angular_velocity().z);
	printf("max_tip_x=%.3f final_wz=%.2f ", max_tipx, wz);
	assert(max_tipx < 1.1f);        // tip stopped at the wall, never swept past it
	assert(std::fabs(wz) < 5.0f);   // spin arrested from 40 rad/s
	printf("OK\n");
}

// Angular substepping (opt-in CCD): a thin obstacle the single per-frame snapshot
// steps angularly *over* (clear before and after, swept through between) is the one
// case the snapshot model misses. A blade spinning at 80 rad/s (~73°/step) sweeps its
// tip past a small peg most frames without a snapshot landing on it.
// set_angular_substeps_max subdivides the frame at the spinner's tip speed, so every
// pass is traced.
//
// Measured as PASSES TRACED, not as how far the peg ends up. Displacement conflates
// detection with response, and a snapshot that happens to end a frame overlapping the
// peg still delivers a full strike — so the two configurations can knock the peg
// comparably far while differing entirely in how many passes they actually saw, which
// is the thing substepping exists to change. The peg is pinned immovable for that
// count so the measurement cannot drift as it gets knocked out of the blade's path.
// A second, moving run keeps the end-to-end check that a traced pass still transfers
// the blade's surface speed.
template <typename T> static void test_angular_substep_ccd(const char * label) {
	using tr = scalar_traits<T>;
	printf("  angular_substep_ccd[%s]: ", label);
	const T z {};
	auto run = [&](int substeps) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, z, z);
		config.angular_substeps_max = substeps;
		sim.set_config(config);
		auto blade = std::make_shared<solid<T>>(); // thin ±2 blade, pinned, spun fast about z
		blade->set_mass(tr::one());
		blade->set_inertia(vec3<T>(tr::one(), tr::one(), tr::from_milli(200)));
		blade->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(2), -tr::from_milli(40), -tr::from_milli(40)),
		              vec3<T>(tr::from_int(2), tr::from_milli(40), tr::from_milli(40)))));
		blade->set_angular_velocity(vec3<T>(z, z, tr::from_int(80)));
		sim.add_solid(blade);
		auto pin = std::make_shared<constraint<T>>(blade, vec3<T>(z, z, z));
		pin->set_type(constraint<T>::type::spring);
		pin->set_rest_length(z);
		pin->set_spring_constant(tr::from_int(400));
		pin->set_damping_constant(tr::from_int(8));
		sim.add_constraint(pin);
		auto peg = std::make_shared<solid<T>>(); // small free sphere at the blade-tip radius
		peg->set_mass(tr::from_milli(200));
		peg->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>(z, z, z), tr::from_milli(120))));
		peg->set_position(vec3<T>(tr::from_milli(1700), z, z));
		sim.add_solid(peg);
		const T dt = tr::from_milli(16);
		T ang = z;
		const vec3<T> p0 = peg->get_position();
		float maxd = 0.0f;
		for (int i = 0; i < 200; ++i) {
			ang = ang + tr::from_int(80) * dt;
			mat3<T> R;
			set_mat3_from_axis_angle(R, vec3<T>(z, z, tr::one()), ang);
			blade->set_orientation(R);
			blade->set_angular_velocity(vec3<T>(z, z, tr::from_int(80)));
			sim.update(dt);
			vec3<T> d;
			sub(d, peg->get_position(), p0);
			float dist = std::sqrt(tr::to_float(d.x) * tr::to_float(d.x) + tr::to_float(d.y) * tr::to_float(d.y));
			if (dist > maxd) maxd = dist;
		}
		return maxd;
	};

	// Passes traced, with the peg held still so only detection varies. Identical to the
	// run above except the peg is immovable, so the count cannot drift as it is knocked
	// out of the blade's path.
	auto passes = [&](int substeps) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, z, z);
		config.angular_substeps_max = substeps;
		sim.set_config(config);
		auto blade = std::make_shared<solid<T>>();
		blade->set_mass(tr::one());
		blade->set_inertia(vec3<T>(tr::one(), tr::one(), tr::from_milli(200)));
		blade->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(2), -tr::from_milli(40), -tr::from_milli(40)),
		              vec3<T>(tr::from_int(2), tr::from_milli(40), tr::from_milli(40)))));
		blade->set_angular_velocity(vec3<T>(z, z, tr::from_int(80)));
		sim.add_solid(blade);
		auto pin = std::make_shared<constraint<T>>(blade, vec3<T>(z, z, z));
		pin->set_type(constraint<T>::type::spring);
		pin->set_rest_length(z);
		pin->set_spring_constant(tr::from_int(400));
		pin->set_damping_constant(tr::from_int(8));
		sim.add_constraint(pin);
		auto peg = std::make_shared<solid<T>>();
		peg->set_infinite_mass(); // immovable: the count must not depend on being knocked clear
		peg->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>(z, z, z), tr::from_milli(120))));
		peg->set_position(vec3<T>(tr::from_milli(1700), z, z));
		sim.add_solid(peg);
		int seen = 0;
		peg->set_collision_callback([&](const collision<T> &) { ++seen; });
		const T dt = tr::from_milli(16);
		T ang = z;
		for (int i = 0; i < 200; ++i) {
			ang = ang + tr::from_int(80) * dt;
			mat3<T> R;
			set_mat3_from_axis_angle(R, vec3<T>(z, z, tr::one()), ang);
			blade->set_orientation(R);
			blade->set_angular_velocity(vec3<T>(z, z, tr::from_int(80)));
			sim.update(dt);
		}
		return seen;
	};

	int seen_off = passes(1);
	int seen_on = passes(8);
	float on = run(8);
	printf("passes traced off=%d on=%d | peg displacement on=%.2f ", seen_off, seen_on, on);
	// The blade crosses the peg ~81 times in 200 frames (two ends, ~73°/frame). A single
	// snapshot only sees the crossings a frame boundary happens to land inside, which is
	// the narrow angular window the peg subtends; subdividing traces the sweep itself.
	assert(seen_on > seen_off * 3);
	// And a traced pass still knocks the peg well away: far past the 2 m blade. How far
	// is chaotic, falling at about 33 m or 75 to 95 m by the angle of the first strike;
	// over 21 peg positions from 1.6 to 1.8 m, two land at 33 m in fixed16 (which two
	// moves with fixed16's sqrt). A peg no strike answered would stay where it began.
	assert(on > 10.0f);
	printf("OK\n");
}

// A rigid pin HOLDS. Two links hang off a world point under gravity; a force
// spring at any stiffness sags (it needs a stretch to produce force at all), while the
// rigid solve drives the anchor pair together at both the velocity and position level.
// A body a rigid joint can hang off, at (0, y, 0). The speculative mode has to be set AFTER
// add_solid stamps the space default: a rigid joint solves in Pass B, so its bodies must not
// have committed their position in Pass A. Scopes are the caller's.
template <typename T>
static std::shared_ptr<solid<T>> joint_body(simulator<T> & sim, T half_xz, T half_y, T y) {
	using tr = scalar_traits<T>;
	const T z {};
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	s->set_inertia(vec3<T>(tr::one(), tr::one(), tr::one()));
	s->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-half_xz, -half_y, -half_xz), vec3<T>(half_xz, half_y, half_xz))));
	s->set_position(vec3<T>(z, y, z));
	sim.add_solid(s);
	s->set_contact_mode(contact_mode::speculative);
	return s;
}

// How far apart a joint is holding its anchors — zero for a satisfied pin.
template <typename T> static float joint_error(const constraint<T> & c) {
	using tr = scalar_traits<T>;
	auto anchor_of = [](const solid<T> * s, const vec3<T> & local) {
		vec3<T> lever, out;
		mul(lever, s->get_orientation(), local);
		add(out, s->get_position(), lever);
		return out;
	};
	const vec3<T> a = anchor_of(c.get_start_solid(), c.get_local_anchor_a());
	const vec3<T> b = c.get_end_solid() ? anchor_of(c.get_end_solid(), c.get_local_anchor_b())
	                                    : c.get_end_point();
	return std::sqrt(tr::to_float(length_squared(a, b)));
}

// The assertion is on the joint error, not the position: a chain is allowed to swing.
template <typename T> static void test_rigid_joint_chain(const char * label) {
	using tr = scalar_traits<T>;
	printf("  rigid_joint_chain[%s]: ", label);
	const T z {};
	const T half = tr::half();
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, -tr::from_int(20), z); sim.set_config(cfg); }  // hang along -y, not hop's default -z
	auto link = [&](T y) {
		auto s = joint_body(sim, tr::from_milli(100), half, y);
		s->set_collide_with_scope(0);  // a hanging chain, nothing to hit
		return s;
	};
	// Anchors at (0,0,0) and (0,-1,0): link 1 hangs off the world, link 2 off link 1.
	auto s1 = link(-half);
	auto s2 = link(-half - tr::one());
	auto top = std::make_shared<constraint<T>>(s1, vec3<T>(z, z, z));
	top->set_type(constraint<T>::type::rigid);
	top->set_local_anchor_a(vec3<T>(z, half, z));
	sim.add_constraint(top);
	auto mid = std::make_shared<constraint<T>>(s1, s2);
	mid->set_type(constraint<T>::type::rigid);
	mid->set_local_anchor_a(vec3<T>(z, -half, z));
	mid->set_local_anchor_b(vec3<T>(z, half, z));
	sim.add_constraint(mid);

	float worst_top = 0.0f;
	float worst_mid = 0.0f;
	for (int i = 0; i < 300; ++i) {
		sim.update(tr::from_milli(16));
		const float e_top = joint_error(*top);
		const float e_mid = joint_error(*mid);
		if (i > 30) {  // the first few ticks are the chain taking up its own weight
			if (e_top > worst_top) worst_top = e_top;
			if (e_mid > worst_mid) worst_mid = e_mid;
		}
	}
	float span = tr::to_float(s2->get_position().y);
	printf("top_err=%.4f mid_err=%.4f tail_y=%.3f ", worst_top, worst_mid, span);
	assert(worst_top < 0.02f);   // the chain hangs where it is pinned
	assert(worst_mid < 0.02f);
	assert(span > -2.2f);        // and did not stretch or fall away
	printf("OK\n");
}

// Both ends held: one bone seized (infinite-mass, carried down into the slab the corpse is
// lying on) and the other held up by that same slab. The velocity sweep is refused by the
// contact and the position pass can give its correction to neither end, so the error stands
// — and a skinned bone's length is only the distance between two bodies. Projection chooses
// which to break: it moves the free end into the floor. Same scene both runs.
template <typename T> static void test_joint_projection_bounds_carry(const char * label) {
	using tr = scalar_traits<T>;
	printf("  joint_projection_bounds_carry[%s]: ", label);
	const T z {};
	const T half = tr::from_milli(100);  // a bone, 0.2 m end to end
	auto carry = [&](T projection, float & penetration_out) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, -tr::from_int(20), z);
		config.joint_projection = projection;
		sim.set_config(config);
		// The slab the corpse is lying on: top face at y = 0.
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(z);
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(10), -tr::from_int(10), -tr::from_int(10)),
		              vec3<T>(tr::from_int(10), z, tr::from_int(10)))));
		floor->set_position(vec3<T>(z, z, z));
		sim.add_solid(floor);
		floor->set_collision_scope(1);
		floor->set_collide_with_scope(0);

		auto body = [&](T y) {
			auto s = joint_body(sim, tr::from_milli(40), half, y);
			s->set_collision_scope(0);
			s->set_collide_with_scope(1);  // hears the floor, like a ragdoll bone
			return s;
		};
		// The free bone rests on the slab; the seized one is carried down through it at 1 m/s.
		auto rests = body(half);
		auto seized = body(-half);
		seized->set_infinite_mass();
		seized->set_coefficient_of_gravity(z);
		seized->set_collide_with_scope(0);  // a swallowed bone is already inside the brush
		auto pin = std::make_shared<constraint<T>>(seized, rests);
		pin->set_type(constraint<T>::type::rigid);
		pin->set_local_anchor_a(vec3<T>(z, half, z));
		pin->set_local_anchor_b(vec3<T>(z, -half, z));
		sim.add_constraint(pin);

		float worst = 0.0f;
		penetration_out = 0.0f;
		for (int i = 0; i < 120; ++i) {
			vec3<T> p(seized->get_position());
			p.y -= tr::from_milli(16);
			seized->set_position(p);
			sim.update(tr::from_milli(16));
			const float e = joint_error(*pin);
			if (e > worst)
				worst = e;
			// How far the free bone is inside the slab it was resting on — what the bound
			// above is bought with.
			const float sunk = -tr::to_float(rests->get_position().y - half);
			if (sunk > penetration_out)
				penetration_out = sunk;
		}
		return worst;
	};

	float pen_off = 0.0f, pen_on = 0.0f;
	const float loose = carry(z, pen_off);            // projection off: today's behaviour
	const float bounded = carry(tr::one(), pen_on);   // and on, at the shipping default
	// What the default asks for: one anchor span, half a body either side of the joint.
	const float tolerance = tr::to_float(half + half);
	printf("off=%.3f on=%.3f tol=%.3f sunk=%.3f ", loose, bounded, tolerance, pen_on);
	// Worth having only if what it replaces was big enough to see.
	assert(loose > tolerance * 1.5f);
	// The slack is the tick the carry moves within, before the commit projection rides on.
	assert(bounded <= tolerance * 1.2f);
	assert(bounded < loose * 0.5f);
	// And paid for in penetration: the free bone is dragged into the slab.
	assert(pen_on > 0.0f);
	assert(pen_off <= pen_on);
	printf("OK\n");
}

// A rig that went quiet while a joint was open. hop normally refuses to let that happen
// (constraint::is_loaded keeps a loaded pin awake), but sleep is settable from outside —
// hop-godot routes RigidBody3D.sleeping straight to solid::deactivate — and no pass of the
// tick looks at a sleeping body again. So projection has to wake what it means to move.
template <typename T> static void test_joint_projection_wakes_a_quiet_rig(const char * label) {
	using tr = scalar_traits<T>;
	printf("  joint_projection_wakes_a_quiet_rig[%s]: ", label);
	const T z {};
	const T half = tr::from_milli(100);
	auto run = [&](T projection) {
		simulator<T> sim;
		{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, z, z); sim.set_config(cfg); }  // nothing to fall: this is about the pass alone
		auto config = sim.get_config();
		config.joint_projection = projection;
		sim.set_config(config);
		auto body = [&](T y) {
			auto s = joint_body(sim, tr::from_milli(40), half, y);
			s->set_collide_with_scope(0);
			return s;
		};
		auto parent = body(half);
		auto child = body(-half);
		auto pin = std::make_shared<constraint<T>>(parent, child);
		pin->set_type(constraint<T>::type::rigid);
		pin->set_local_anchor_a(vec3<T>(z, -half, z));
		pin->set_local_anchor_b(vec3<T>(z, half, z));
		sim.add_constraint(pin);
		// Pry it open, then sleep the rig on the spot — the one order that reaches the state.
		child->set_position(vec3<T>(z, -tr::one(), z));
		parent->deactivate();
		child->deactivate();
		for (int i = 0; i < 20; ++i)
			sim.update(tr::from_milli(16));
		return joint_error(*pin);
	};
	const float asleep = run(z);
	const float woken = run(tr::one());
	printf("off=%.3f on=%.3f ", asleep, woken);
	// Nothing reaches a sleeping pair, so untouched it stays as broken as it was left.
	assert(asleep > 0.5f);
	// And with it: woken, and closed to the tolerance it is allowed.
	assert(woken <= tr::to_float(half + half) * 1.2f);
	printf("OK\n");
}

// A satisfied joint must not be able to tell projection is on. Same scene twice, and the
// positions have to match EXACTLY, or the pass is participating in ordinary play.
template <typename T> static void test_joint_projection_silent_when_satisfied(const char * label) {
	using tr = scalar_traits<T>;
	printf("  joint_projection_silent_when_satisfied[%s]: ", label);
	const T z {};
	const T half = tr::half();
	auto run = [&](T projection, vec3<T> & tail_out) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, -tr::from_int(20), z);
		config.joint_projection = projection;
		sim.set_config(config);
		std::vector<std::shared_ptr<solid<T>>> links;
		for (int i = 0; i < 4; ++i) {
			auto s = joint_body(sim, tr::from_milli(100), half, -half - tr::from_int(i));
			s->set_collide_with_scope(0);
			links.push_back(s);
		}
		auto top = std::make_shared<constraint<T>>(links[0], vec3<T>(z, z, z));
		top->set_type(constraint<T>::type::rigid);
		top->set_local_anchor_a(vec3<T>(z, half, z));
		sim.add_constraint(top);
		for (int i = 1; i < 4; ++i) {
			auto c = std::make_shared<constraint<T>>(links[i - 1], links[i]);
			c->set_type(constraint<T>::type::rigid);
			c->set_local_anchor_a(vec3<T>(z, -half, z));
			c->set_local_anchor_b(vec3<T>(z, half, z));
			sim.add_constraint(c);
		}
		// Swung sideways so the chain actually works for its living.
		links[3]->set_velocity(vec3<T>(tr::from_int(3), z, z));
		for (int i = 0; i < 300; ++i)
			sim.update(tr::from_milli(16));
		tail_out = links[3]->get_position();
	};
	vec3<T> off, on;
	run(z, off);
	run(tr::one(), on);
	printf("tail_off=(%.5f,%.5f,%.5f) ", tr::to_float(off.x), tr::to_float(off.y), tr::to_float(off.z));
	assert(off.x == on.x && off.y == on.y && off.z == on.z);
	printf("OK\n");
}

// A satisfied rigid pin reads UNLOADED, so the body it holds can sleep. This is not a
// nicety: a soft spring holding a limb up against gravity is loaded by definition — it
// needs a nonzero stretch to produce any force — so a spring ragdoll never deactivates,
// and 21 bodies per corpse stay awake for the corpse's whole lifetime.
template <typename T> static void test_rigid_joint_sleeps(const char * label) {
	using tr = scalar_traits<T>;
	printf("  rigid_joint_sleeps[%s]: ", label);
	const T z {};
	auto hang = [&](typename constraint<T>::type kind) {
		simulator<T> sim;
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		s->set_collide_with_scope(0);
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::half(), -tr::half()),
		              vec3<T>(tr::half(), tr::half(), tr::half()))));
		s->set_position(vec3<T>(z, z, z));
		sim.add_solid(s);
		s->set_contact_mode(contact_mode::speculative);  // after add_solid; see above
		auto c = std::make_shared<constraint<T>>(s, vec3<T>(z, z, z));
		c->set_type(kind);
		c->set_rest_length(z);
		c->set_spring_constant(tr::from_int(200));
		c->set_damping_constant(kind == constraint<T>::type::rigid ? tr::one() : tr::from_int(20));
		sim.add_constraint(c);
		for (int i = 0; i < 400; ++i)
			sim.update(tr::from_milli(16));
		return s->active();
	};
	bool spring_awake = hang(constraint<T>::type::spring);
	bool rigid_awake = hang(constraint<T>::type::rigid);
	printf("spring_awake=%d rigid_awake=%d ", spring_awake ? 1 : 0, rigid_awake ? 1 : 0);
	assert(spring_awake);   // a loaded spring can never go quiet — the contrast is the point
	assert(!rigid_awake);   // the pin holds it exactly, so it has nothing left to do
	printf("OK\n");
}

// ── Angular limits ──────────────────────────────────────────────────────────
//
// A horizontal arm pinned to a fixed post at its inboard end. Gravity folds it down, and
// the whole question is where it stops: a plain pin lets it hang straight down (90 degrees
// of swing, which on a corpse is a neck folded to the knees), and a cone limit must catch
// it at its span. `span` negative builds the unlimited pin for comparison.
//
// Reports the settled swing, the worst swing seen, and the worst PIN error — that last one
// is the assertion that matters most: a limit's impulse is pure torque, so hanging a limit
// off a pin must not open the pin.
template <typename T> struct limit_arm_result {
	float settled_swing = 0.0f;
	float worst_swing = 0.0f;
	float worst_pin = 0.0f;
	float final_x = 0.0f;
	float final_y = 0.0f;
	float late_spin = 0.0f;   // mean |w| over the last quarter of the run
	bool asleep = false;
};

template <typename T>
static limit_arm_result<T> run_limit_arm(T swing_span, T twist_span, int ticks) {
	using tr = scalar_traits<T>;
	const T z {};
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, -tr::from_int(20), z); sim.set_config(cfg); }
	// The post: immovable, and the frame every angle below is measured against.
	auto post = std::make_shared<solid<T>>();
	post->set_infinite_mass();
	post->set_coefficient_of_gravity(z);
	post->set_collide_with_scope(0);
	post->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_milli(50), -tr::from_milli(50), -tr::from_milli(50)),
	              vec3<T>(tr::from_milli(50), tr::from_milli(50), tr::from_milli(50)))));
	post->set_position(vec3<T>(z, z, z));
	sim.add_solid(post);
	post->set_contact_mode(contact_mode::speculative);
	// The arm: 1 m long down its own +X, which is the twist axis, so the cone points
	// along the arm exactly as it does down a GoldSrc bone.
	const T half_len = tr::half();
	const T half_thick = tr::from_milli(100);
	auto arm = std::make_shared<solid<T>>();
	arm->set_mass(tr::one());
	arm->set_inertia(vec3<T>(tr::from_milli(7), tr::from_milli(87), tr::from_milli(87)));
	arm->set_collide_with_scope(0);
	arm->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-half_len, -half_thick, -half_thick),
	              vec3<T>(half_len, half_thick, half_thick))));
	arm->set_position(vec3<T>(half_len, z, z));
	sim.add_solid(arm);
	arm->set_contact_mode(contact_mode::speculative);

	auto c = std::make_shared<constraint<T>>(post, arm);
	c->set_type(constraint<T>::type::rigid);
	c->set_local_anchor_a(vec3<T>(z, z, z));
	c->set_local_anchor_b(vec3<T>(-half_len, z, z));
	c->set_swing_span(swing_span);
	c->set_twist_span(twist_span);
	sim.add_constraint(c);

	const T eps = tr::from_milli(1);
	limit_arm_result<T> out;
	const int late_from = ticks - ticks / 4;
	int late_ticks = 0;
	for (int i = 0; i < ticks; ++i) {
		sim.update(tr::from_milli(16));
		T swing {}, twist {};
		c->measure_limits(swing, twist, eps);
		vec3<T> lever, anchor;
		mul(lever, arm->get_orientation(), vec3<T>(-half_len, z, z));
		add(anchor, arm->get_position(), lever);
		float pin = std::sqrt(tr::to_float(length_squared(anchor, vec3<T>(z, z, z))));
		if (i > 30) {  // the first few ticks are the arm taking up its own weight
			float sw = tr::to_float(swing);
			if (sw > out.worst_swing) out.worst_swing = sw;
			if (pin > out.worst_pin) out.worst_pin = pin;
		}
		if (i >= late_from) {
			out.late_spin += std::sqrt(tr::to_float(length_squared(arm->get_angular_velocity())));
			++late_ticks;
		}
		out.settled_swing = tr::to_float(swing);
	}
	if (late_ticks > 0)
		out.late_spin /= static_cast<float>(late_ticks);
	out.asleep = !arm->active();
	out.final_x = tr::to_float(arm->get_position().x);
	out.final_y = tr::to_float(arm->get_position().y);
	return out;
}

// The cone catches the arm where it says it will, and the pin underneath it still holds.
template <typename T> static void test_cone_limit_holds(const char * label) {
	using tr = scalar_traits<T>;
	printf("  cone_limit_holds[%s]: ", label);
	const T span = tr::from_milli(524);  // 30 degrees
	auto limited = run_limit_arm<T>(span, -tr::one(), 300);
	auto free_pin = run_limit_arm<T>(-tr::one(), -tr::one(), 300);
	printf("limited=%.1f deg (worst %.1f, pin_err %.4f) free=%.1f deg (pin_err %.4f) ",
	       limited.settled_swing * 57.2958f, limited.worst_swing * 57.2958f, limited.worst_pin,
	       free_pin.settled_swing * 57.2958f, free_pin.worst_pin);
	// The unlimited arm hangs straight down. Without this the test would pass on a limit
	// that does nothing because nothing ever pushed on it.
	assert(free_pin.settled_swing > 1.4f);
	// The limited one stops at its span. The slack is the overshoot one tick of gravity
	// buys before the velocity sweep sees it, which the position pass then unwinds.
	assert(limited.worst_swing < tr::to_float(span) + 0.10f);
	assert(limited.settled_swing < tr::to_float(span) + 0.05f);
	assert(limited.settled_swing > tr::to_float(span) - 0.15f);  // it did reach its stop
	// The point of item 1: a limit is pure torque, so carrying load on one must not open
	// the pin it rides on. Same bound as the plain pin, not a looser one.
	assert(limited.worst_pin < 0.02f);
	assert(limited.worst_pin < free_pin.worst_pin + 0.005f);
	printf("OK\n");
}

// Spin the arm about its own length and the twist limit stops it there.
template <typename T> static void test_twist_limit_holds(const char * label) {
	using tr = scalar_traits<T>;
	printf("  twist_limit_holds[%s]: ", label);
	const T z {};
	const T span = tr::from_milli(524);  // 30 degrees
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, z, z); sim.set_config(cfg); }  // gravity is the swing's business, not the twist's
	auto post = std::make_shared<solid<T>>();
	post->set_infinite_mass();
	post->set_coefficient_of_gravity(z);
	post->set_collide_with_scope(0);
	post->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_milli(50), -tr::from_milli(50), -tr::from_milli(50)),
	              vec3<T>(tr::from_milli(50), tr::from_milli(50), tr::from_milli(50)))));
	sim.add_solid(post);
	post->set_contact_mode(contact_mode::speculative);
	auto arm = std::make_shared<solid<T>>();
	arm->set_mass(tr::one());
	arm->set_inertia(vec3<T>(tr::from_milli(7), tr::from_milli(87), tr::from_milli(87)));
	arm->set_collide_with_scope(0);
	arm->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::half(), -tr::from_milli(100), -tr::from_milli(100)),
	              vec3<T>(tr::half(), tr::from_milli(100), tr::from_milli(100)))));
	arm->set_position(vec3<T>(tr::half(), z, z));
	sim.add_solid(arm);
	arm->set_contact_mode(contact_mode::speculative);
	// About +X, which is the twist axis: the pin sees none of this, so whatever stops it
	// is the twist limit and nothing else.
	arm->set_angular_velocity(vec3<T>(tr::from_int(5), z, z));

	auto c = std::make_shared<constraint<T>>(post, arm);
	c->set_type(constraint<T>::type::rigid);
	c->set_local_anchor_a(vec3<T>(z, z, z));
	c->set_local_anchor_b(vec3<T>(-tr::half(), z, z));
	c->set_swing_span(-tr::one());  // cone free; only the twist is under test
	c->set_twist_span(span);
	sim.add_constraint(c);

	const T eps = tr::from_milli(1);
	float worst = 0.0f;
	T swing {}, twist {};
	for (int i = 0; i < 200; ++i) {
		sim.update(tr::from_milli(16));
		c->measure_limits(swing, twist, eps);
		float t = std::fabs(tr::to_float(twist));
		if (t > worst)
			worst = t;
	}
	printf("twist=%.1f deg worst=%.1f deg swing=%.2f deg ",
	       tr::to_float(twist) * 57.2958f, worst * 57.2958f, tr::to_float(swing) * 57.2958f);
	assert(worst < tr::to_float(span) + 0.15f);          // it stopped at its span
	assert(std::fabs(tr::to_float(twist)) > 0.2f);       // and it did wind up to it
	assert(tr::to_float(swing) < 0.05f);                 // the twist row is not a cone row
	printf("OK\n");
}

// A limit that is not engaged must cost nothing and CHANGE nothing. Bit-identical is the
// bar, because anything less means a cone-twist is a different joint from a pin even in
// the middle of its range, and every tuned number in the game's table would then be
// covering for a solver that moved.
template <typename T> static void test_limit_is_unilateral(const char * label) {
	using tr = scalar_traits<T>;
	printf("  limit_is_unilateral[%s]: ", label);
	// A swing angle is at most pi by construction and a twist at most pi, so a span of
	// 229 degrees cannot be engaged even at the far end of its soft band. The arm below
	// swings all the way through vertical and up the other side, which is most of that
	// range, and still never touches these.
	const T wide = tr::from_milli(4000);  // 229 degrees
	auto plain = run_limit_arm<T>(-tr::one(), -tr::one(), 200);
	auto wide_cone = run_limit_arm<T>(wide, wide, 200);
	printf("plain=(%.6f,%.6f) wide=(%.6f,%.6f) swing=%.1f deg ",
	       plain.final_x, plain.final_y, wide_cone.final_x, wide_cone.final_y,
	       wide_cone.settled_swing * 57.2958f);
	assert(wide_cone.final_x == plain.final_x);
	assert(wide_cone.final_y == plain.final_y);
	assert(wide_cone.settled_swing == plain.settled_swing);
	printf("OK\n");
}

// Item 6, and the one most likely to be got wrong. A joint RESTING on its limit is a body
// resting on a floor: held, but not working, and it has to be allowed to sleep. The
// counter-test is in the same run — while the limit is still being violated the joint IS
// loaded and nothing may sleep, or the pair freezes in a pose the limit forbids.
template <typename T> static void test_joint_on_its_limit_sleeps(const char * label) {
	using tr = scalar_traits<T>;
	printf("  joint_on_its_limit_sleeps[%s]: ", label);
	const T z {};
	const T span = tr::from_milli(524);  // 30 degrees
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, z, z); sim.set_config(cfg); }
	auto make = [&](T x) {
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		s->set_inertia(vec3<T>(tr::from_milli(7), tr::from_milli(87), tr::from_milli(87)));
		s->set_collide_with_scope(0);
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::half(), -tr::from_milli(100), -tr::from_milli(100)),
		              vec3<T>(tr::half(), tr::from_milli(100), tr::from_milli(100)))));
		s->set_position(vec3<T>(x, z, z));
		sim.add_solid(s);
		s->set_contact_mode(contact_mode::speculative);
		return s;
	};
	auto parent = make(-tr::half());
	auto child = make(tr::half());
	// Start the child folded 60 degrees into a 30-degree cone, at rest. Nothing but the
	// limit's own recovery can unwind this, and until it has, nothing may sleep.
	mat3<T> folded;
	set_mat3_from_axis_angle(folded, vec3<T>(z, z, tr::one()), tr::from_milli(1047));
	child->set_orientation(folded);

	auto c = std::make_shared<constraint<T>>(parent, child);
	c->set_type(constraint<T>::type::rigid);
	c->set_local_anchor_a(vec3<T>(tr::half(), z, z));
	c->set_local_anchor_b(vec3<T>(-tr::half(), z, z));
	c->set_swing_span(span);
	c->set_twist_span(-tr::one());
	// BIAS sets the recovery rate, so a small one is a deliberately slow unwind: "still
	// violating" and "resting on the limit" land dozens of ticks apart and the test can
	// look at both.
	c->set_limit_bias(tr::from_milli(20));
	sim.add_constraint(c);

	const T eps = tr::from_milli(1);
	T swing {}, twist {};
	bool awake_while_violating = false;
	for (int i = 0; i < 600; ++i) {
		sim.update(tr::from_milli(16));
		if (i == 5) {
			c->measure_limits(swing, twist, eps);
			awake_while_violating = child->active() && swing > span + tr::from_milli(17);
		}
	}
	c->measure_limits(swing, twist, eps);
	printf("swing=%.1f deg awake_at_5=%d asleep=%d ", tr::to_float(swing) * 57.2958f,
	       awake_while_violating ? 1 : 0, (!child->active() && !parent->active()) ? 1 : 0);
	assert(awake_while_violating);        // a violated limit is load, and load stays awake
	assert(tr::to_float(swing) < tr::to_float(span) + 0.03f);  // it unwound to its stop
	assert(!child->active());             // and then, resting on it, went quiet
	assert(!parent->active());
	printf("OK\n");
}

// A limit whose way
// back into its cone is BLOCKED — which is where a corpse spends its whole life. The joint's
// rest frame is tipped 60 degrees into the floor,
// so the only pose that satisfies the cone is one the ground will not allow — which is a
// wizard's spine, built standing and asked to lie down. The limit cannot win, and before the
// standoff rule it did not stop trying: it shoved against the floor at up to the recovery
// cap every tick for as long as the corpse existed, and nothing in the pair ever slept.
template <typename T> static void test_blocked_limit_gives_up(const char * label) {
	using tr = scalar_traits<T>;
	printf("  blocked_limit_gives_up[%s]: ", label);
	const T z {};

	struct outcome {
		float late_spin = 0.0f;
		bool asleep = false;
		bool standoff = false;
		bool loaded = true;
		float swing = 0.0f;
	};
	// The sleep gate reads the pin a commit before the bodies stop, at the simulator's
	// epsilon, so a rig that sleeps the tick the pin closes to it can come to rest a
	// hair past. Twice the gate is still a closed pin.
	const T closed = tr::from_milli(2);
	auto run = [&](int standoff_ticks) {
		simulator<T> sim;
		{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(z, -tr::from_int(20), z); sim.set_config(cfg); }
		auto ground = std::make_shared<solid<T>>();
		ground->set_infinite_mass();
		ground->set_coefficient_of_gravity(z);
		ground->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(20), -tr::one(), -tr::from_int(20)),
		              vec3<T>(tr::from_int(20), z, tr::from_int(20)))));
		sim.add_solid(ground);

		const T half_len = tr::from_milli(150);
		const T half_thick = tr::from_milli(60);
		auto make = [&](T x) {
			auto s = std::make_shared<solid<T>>();
			s->set_mass(tr::from_int(2));
			s->set_inertia(vec3<T>(tr::from_milli(5), tr::from_milli(20), tr::from_milli(20)));
			s->add_shape(std::make_shared<shape<T>>(
			    aa_box<T>(vec3<T>(-half_len, -half_thick, -half_thick),
			              vec3<T>(half_len, half_thick, half_thick))));
			s->set_position(vec3<T>(x, half_thick, z));
			sim.add_solid(s);
			s->set_contact_mode(contact_mode::speculative);
			return s;
		};
		auto parent = make(z);
		auto child = make(half_len + half_len);

		auto c = std::make_shared<constraint<T>>(parent, child);
		c->set_type(constraint<T>::type::rigid);
		c->set_rest_length(z);
		c->set_local_anchor_a(vec3<T>(half_len, z, z));
		c->set_local_anchor_b(vec3<T>(-half_len, z, z));
		c->set_swing_span(tr::from_milli(87));   // 5 degrees
		c->set_twist_span(tr::from_milli(87));
		c->set_settle_ticks(standoff_ticks);
		quat<T> frame;  // the cone, aimed 60 degrees into the ground
		set_quat_from_axis_angle(frame, vec3<T>(z, z, tr::one()), -tr::from_milli(1047));
		c->set_frame_a(frame);
		sim.add_constraint(c);

		outcome out;
		int late_ticks = 0;
		for (int i = 0; i < 900; ++i) {
			sim.update(tr::from_milli(16));
			if (i >= 675) {
				out.late_spin += std::sqrt(tr::to_float(length_squared(child->get_angular_velocity())));
				++late_ticks;
			}
		}
		if (late_ticks > 0)
			out.late_spin /= static_cast<float>(late_ticks);
		T swing {}, twist {};
		c->measure_limits(swing, twist, tr::from_milli(1));
		out.swing = tr::to_float(swing);
		out.asleep = !child->active() && !parent->active();
		out.standoff = c->limit_settled();
		out.loaded = c->is_loaded(closed);
		return out;
	};

	auto forever = run(0);   // the rule off: hop's behaviour before this existed
	auto gives_up = run(30);
	printf("pushing_forever(spin=%.3f asleep=%d) gives_up(spin=%.4f asleep=%d standoff=%d loaded=%d swing=%.0f deg) ",
	       forever.late_spin, forever.asleep ? 1 : 0, gives_up.late_spin,
	       gives_up.asleep ? 1 : 0, gives_up.standoff ? 1 : 0, gives_up.loaded ? 1 : 0,
	       gives_up.swing * 57.2958f);
	fflush(stdout);
	// The contrast is the point: the same rig, the same blocked limit, and only the rule
	// differs. Without it the pair never stops working and never sleeps.
	assert(forever.late_spin > 0.5f);
	assert(!forever.asleep);
	assert(gives_up.standoff);
	assert(gives_up.late_spin < 0.05f);   // against ~1 rad/s (5.4 in fixed16) of shoving
	assert(gives_up.asleep);
	assert(!gives_up.loaded);   // furniture, not work — this is what lets it sleep
	printf("OK\n");
}


// Two awake bodies each find the contact between them, and every record is delivered to
// both listeners: one impact must still arrive once per listener, not once per finder.
template <typename T> static void test_impact_reported_once(const char * label) {
	using tr = scalar_traits<T>;
	printf("  impact_reported_once[%s]: ", label);
	const T z {};
	for (contact_mode mode : { contact_mode::speculative, contact_mode::sweep_slide }) {
		simulator<T> sim;
		auto config = sim.get_config();
		config.gravity = vec3<T>(z, z, z);
		config.default_contact_mode = mode;
		sim.set_config(config);
		auto make = [&](T x, T vx) {
			auto s = std::make_shared<solid<T>>();
			s->set_mass(tr::one());
			material<T> s_mat;
			s_mat.restitution = tr::one();
			s->set_material(s_mat);
			s->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>(z, z, z), tr::half())));
			s->set_position(vec3<T>(x, z, z));
			s->set_velocity(vec3<T>(vx, z, z));
			sim.add_solid(s);
			return s;
		};
		auto a = make(-tr::from_int(2), tr::from_int(5));
		auto b = make(tr::from_int(2), -tr::from_int(5));
		int seen_a = 0, seen_b = 0, total_a = 0, total_b = 0, worst = 0;
		a->set_collision_callback([&](const collision<T> &) { ++seen_a; });
		b->set_collision_callback([&](const collision<T> &) { ++seen_b; });
		for (int i = 0; i < 100; ++i) {
			seen_a = seen_b = 0;
			sim.update(tr::from_milli(16));
			total_a += seen_a;
			total_b += seen_b;
			worst = std::max(worst, std::max(seen_a, seen_b));
		}
		printf("%s a=%d b=%d worst_tick=%d ", mode == contact_mode::speculative ? "speculative" : "sweep_slide",
		       total_a, total_b, worst);
		assert(total_a >= 1 && total_b >= 1);
		assert(worst == 1);
	}
	printf("OK\n");
}

// The big block sweeps first and stops against the small one, which then leaves for the
// wall. That stale contact must not eat the wall bounce, nor hide the blocks' next hit.
template <typename T> static void test_sweep_contact_left_behind(const char * label) {
	using tr = scalar_traits<T>;
	printf("  sweep_contact_left_behind[%s]: ", label);
	const T z {};
	simulator<T> sim;
	auto config = sim.get_config();
	config.gravity = vec3<T>(z, z, z);
	config.default_contact_mode = contact_mode::sweep_slide;
	sim.set_config(config);
	auto make = [&](T mass, T x, T half, T vx) {
		auto s = std::make_shared<solid<T>>();
		if (mass > z)
			s->set_mass(mass);
		else
			s->set_infinite_mass();
		s->set_coefficient_of_gravity(z);
		material<T> s_mat;
		s_mat.restitution = tr::one();
		s_mat.static_friction = z;
		s_mat.dynamic_friction = z;
		s->set_material(s_mat);
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-half, -half, -half), vec3<T>(half, half, half))));
		s->set_position(vec3<T>(x, z, z));
		s->set_velocity(vec3<T>(vx, z, z));
		sim.add_solid(s);
		return s;
	};
	// Added wall, small, big: the first tick runs the list reversed, so big sweeps first.
	auto wall = make(z, -tr::one(), tr::one(), z);
	auto small = make(tr::one(), tr::half(), tr::from_milli(250), -tr::from_int(20));
	auto big = make(tr::from_int(100), tr::from_milli(1250), tr::half(), -tr::from_int(5));
	int wall_hits = 0, block_hits = 0;
	small->set_collision_callback([&](const collision<T> & c) { ++(c.collider == wall.get() ? wall_hits : block_hits); });

	sim.update(tr::from_milli(16));
	float bounced = tr::to_float(small->get_velocity().x);
	int wall_first = wall_hits;
	int blocks_before = block_hits;
	for (int i = 0; i < 10; ++i)
		sim.update(tr::from_milli(16));
	printf("small v after wall %.2f, wall hits %d, later block hits %d ", bounced, wall_first, block_hits - blocks_before);
	assert(wall_first == 1);
	assert(bounced > 15.0f);                  // the bounce kept, not lost to the big block
	assert(block_hits - blocks_before >= 1);  // and the blocks' next hit is reported
	printf("OK\n");
}

template <typename T> static void test_dual_instantiation() {
	// Just verify both can be instantiated in the same TU
	simulator<T> sim;
	solid<T> s;
	shape<T> sh;
	constraint<T> c;
	collision<T> col;
	printf("  dual instantiation: OK\n");
}

// A body's own contact mode holds on whichever side of add_solid it is set; only a body that
// never chose one takes the simulator's default.
template <typename T> static void test_contact_mode_survives_add_solid(const char * label) {
	printf("  contact_mode_survives_add_solid[%s]: ", label);
	simulator<T> sim;  // default sweep_slide
	auto chose = std::make_shared<solid<T>>();
	auto left = std::make_shared<solid<T>>();
	assert(left->get_contact_mode() == contact_mode::inherit);
	assert(!left->uses_speculative_solve());
	chose->set_contact_mode(contact_mode::speculative);
	sim.add_solid(chose);
	sim.add_solid(left);
	assert(chose->get_contact_mode() == contact_mode::speculative);
	assert(left->get_contact_mode() == contact_mode::sweep_slide);

	// inherit on a body already added means that simulator's default, now.
	chose->set_contact_mode(contact_mode::inherit);
	assert(chose->get_contact_mode() == contact_mode::sweep_slide);

	// A body moved to another simulator keeps its mode; a new one takes that default.
	simulator<T> other;
	auto config = other.get_config();
	config.default_contact_mode = contact_mode::speculative;
	other.set_config(config);
	sim.remove_solid(left);
	other.add_solid(left);
	assert(left->get_contact_mode() == contact_mode::sweep_slide);
	auto fresh = std::make_shared<solid<T>>();
	other.add_solid(fresh);
	assert(fresh->get_contact_mode() == contact_mode::speculative);

	// reset forgets the choice along with everything else.
	auto pooled = std::make_shared<solid<T>>();
	pooled->set_contact_mode(contact_mode::speculative);
	pooled->reset();
	assert(pooled->get_contact_mode() == contact_mode::inherit);
	printf("OK\n");
}

// The case the API used to get wrong: a tumbling box made speculative BEFORE add_solid,
// in a sweep_slide scene. It has to land on the speculative path, get its manifold and
// sleep; dropped to sweep_slide by add_solid, it rocked on one point forever.
template <typename T> static void test_mode_set_before_add_settles(const char * label) {
	using tr = scalar_traits<T>;
	printf("  mode_set_before_add_settles[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(T {}, T {}, -tr::from_milli(9810)); sim.set_config(cfg); }

	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(vec3<T>(-tr::from_int(6), -tr::from_int(6), -tr::one()),
	              vec3<T>(tr::from_int(6), tr::from_int(6), T {}))));
	sim.add_solid(floor);

	auto box = std::make_shared<solid<T>>();
	box->set_mass(tr::one());
	const T i = tr::from_milli(60);  // (0.6 m)^2 / 6
	box->set_inertia(vec3<T>(i, i, i));
	material<T> box_mat;
	box_mat.restitution = tr::from_milli(200);
	box_mat.static_friction = tr::from_milli(600);
	box_mat.dynamic_friction = tr::from_milli(450);
	box->set_material(box_mat);
	const T h = tr::from_milli(300);
	box->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-h, -h, -h), vec3<T>(h, h, h))));
	box->set_position(vec3<T>(-tr::from_int(3), tr::from_int(3), tr::from_milli(2500)));
	box->set_velocity(vec3<T>(tr::from_int(4), tr::one(), tr::from_int(2)));
	box->set_angular_velocity(vec3<T>(tr::from_milli(400), -tr::from_milli(1600), T {}));
	box->set_contact_mode(contact_mode::speculative);
	sim.add_solid(box);
	assert(box->uses_speculative_solve());

	int slept_at = -1;
	for (int t = 0; t < 12 * 60 && slept_at < 0; ++t) {
		sim.update(tr::one() / tr::from_int(60));
		if (!box->active())
			slept_at = t;
	}
	printf("slept at tick %d ", slept_at);
	assert(slept_at >= 0);
	printf("OK\n");
}

// A contact's accumulated impulse is this tick's, so the friction it allows is this
// tick's too: a body that has rested a while still slides when pushed past mu*N.
template <typename T> static void test_rested_body_still_slides(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	printf("  rested_body_still_slides[%s, %s]: ", label, mode == contact_mode::speculative ? "speculative" : "sweep_slide");
	simulator<T> sim;
	auto config = sim.get_config();
	config.default_contact_mode = mode;
	config.deactivate_count = 0;  // stay awake: the question is the solve, not sleep
	sim.set_config(config);
	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::from_int(20), -tr::from_int(20), -tr::one()), vec3<T>(tr::from_int(20), tr::from_int(20), T {}))));
	sim.add_solid(floor);
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	material<T> s_mat;
	s_mat.restitution = T {};
	s->set_material(s_mat);
	s->add_shape(std::make_shared<shape<T>>(sphere<T>(tr::half())));
	s->set_position(vec3<T>(T {}, T {}, tr::half()));
	sim.add_solid(s);
	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(16));
	// mu*N = 0.5 * 9.81 = 4.9 N. 8 N leaves 3.1 m/s^2: about 1.5 m in a second.
	for (int i = 0; i < 62; ++i) {
		s->add_force(vec3<T>(tr::from_int(8), T {}, T {}));
		sim.update(tr::from_milli(16));
	}
	float x = tr::to_float(s->get_position().x);
	printf("x = %.3f after 1 s of 8 N (expected ~1.5)\n", x);
	assert(x > 1.0f && x < 2.0f);
}

// A speculative body that lands comes to rest on the surface, not on the discovery
// shell a margin above it.
template <typename T> static void test_landed_body_rests_on_surface(const char * label) {
	using tr = scalar_traits<T>;
	printf("  landed_body_rests_on_surface[%s]: ", label);
	simulator<T> sim;
	auto config = sim.get_config();
	config.default_contact_mode = contact_mode::speculative;
	sim.set_config(config);
	auto floor = std::make_shared<solid<T>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::from_int(5), -tr::from_int(5), -tr::one()), vec3<T>(tr::from_int(5), tr::from_int(5), T {}))));
	sim.add_solid(floor);
	auto s = std::make_shared<solid<T>>();
	s->set_mass(tr::one());
	material<T> s_mat;
	s_mat.restitution = T {};
	s->set_material(s_mat);
	s->add_shape(std::make_shared<shape<T>>(sphere<T>(tr::half())));
	s->set_position(vec3<T>(T {}, T {}, tr::one()));
	sim.add_solid(s);
	for (int i = 0; i < 200; ++i)
		sim.update(tr::from_milli(16));
	float gap = tr::to_float(s->get_position().z) - 0.5f;
	float margin = tr::to_float(sim.get_config().speculative_margin);
	printf("gap %.4f (margin %.4f)\n", gap, margin);
	assert(!s->active());
	assert(gap > -margin * 0.25f && gap < margin * 0.5f);
}

// Shared by the sleeper tests: a floor, and balls with friction that can roll.
template <typename T> struct sleeper_scene {
	using tr = scalar_traits<T>;
	simulator<T> sim;
	T radius = tr::from_milli(280);
	sleeper_scene(contact_mode mode) {
		auto config = sim.get_config();
		config.default_contact_mode = mode;
		sim.set_config(config);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T {});
		floor->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-tr::from_int(20), -tr::from_int(20), -tr::one()), vec3<T>(tr::from_int(20), tr::from_int(20), T {}))));
		sim.add_solid(floor);
	}
	std::shared_ptr<solid<T>> ball(float x, float z) {
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		material<T> s_mat;
		s_mat.restitution = T {};
		s->set_material(s_mat);
		s->add_shape(std::make_shared<shape<T>>(sphere<T>(radius)));
		T inertia = tr::from_milli(31);  // 2/5 m r^2
		s->set_inertia(vec3<T>(inertia, inertia, inertia));
		s->set_position(vec3<T>(tr::from_milli((int)(x * 1000)), T {}, tr::from_milli((int)(z * 1000))));
		sim.add_solid(s);
		return s;
	}
	void run(int ticks) {
		for (int i = 0; i < ticks; ++i)
			sim.update(tr::from_milli(16));
	}
};

// A sleeper holds what rests on it, and stays asleep doing so.
template <typename T> static void test_sleeper_holds_a_resting_body(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	printf("  sleeper_holds_a_resting_body[%s, %s]: ", label, mode == contact_mode::speculative ? "speculative" : "sweep_slide");
	sleeper_scene<T> scene(mode);
	auto lower = scene.ball(0.0f, 0.28f);
	scene.run(100);
	assert(!lower->active());
	auto upper = scene.ball(0.0f, 0.841f);  // set down, not dropped: a knock would rightly wake it
	int woke = 0;
	for (int i = 0; i < 200; ++i) {
		scene.run(1);
		if (lower->active())
			++woke;
	}
	float lz = tr::to_float(lower->get_position().z), uz = tr::to_float(upper->get_position().z);
	printf("lower z %.4f, upper z %.4f, lower awake for %d ticks\n", lz, uz, woke);
	assert(woke == 0);
	assert(std::fabs(lz - 0.28f) < 0.004f);
	assert(std::fabs(uz - 0.84f) < 0.01f);
	assert(!upper->active());
}

// A steady push too gentle to wake a sleeper in one tick still wakes it.
template <typename T> static void test_steady_push_wakes_a_sleeper(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	printf("  steady_push_wakes_a_sleeper[%s, %s]: ", label, mode == contact_mode::speculative ? "speculative" : "sweep_slide");
	sleeper_scene<T> scene(mode);
	auto sleeper = scene.ball(0.0f, 0.28f);
	scene.run(100);
	assert(!sleeper->active());
	auto pusher = scene.ball(-0.57f, 0.28f);
	for (int i = 0; i < 200; ++i) {
		pusher->add_force(vec3<T>(tr::from_int(2), T {}, T {}));  // 0.03 m/s a tick, under deactivate_speed
		scene.run(1);
	}
	float x = tr::to_float(sleeper->get_position().x);
	printf("sleeper moved %.3f m\n", x);
	assert(x > 0.5f);
}

// Removing what a sleeper rested on wakes it.
template <typename T> static void test_sleeper_falls_when_support_is_removed(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	printf("  sleeper_falls_when_support_is_removed[%s, %s]: ", label, mode == contact_mode::speculative ? "speculative" : "sweep_slide");
	sleeper_scene<T> scene(mode);
	auto lower = scene.ball(0.0f, 0.28f);
	auto upper = scene.ball(0.0f, 0.84f), apart = scene.ball(3.0f, 0.28f);
	scene.run(150);
	assert(!lower->active() && !upper->active() && !apart->active());
	scene.sim.remove_solid(lower);
	assert(upper->active() && !apart->active()); // not all that sleeps on the same floor
	scene.run(150);
	float z = tr::to_float(upper->get_position().z);
	printf("upper z %.3f\n", z);
	assert(z < 0.3f);
}

// Moving an immovable solid leaves what slept on it asleep, in mid-air, until the game wakes it.
template <typename T> static void test_sleepers_wake_when_told_support_moved(const char * label, contact_mode mode) {
	using tr = scalar_traits<T>;
	printf("  sleepers_wake_when_told_support_moved[%s, %s]: ", label, mode == contact_mode::speculative ? "speculative" : "sweep_slide");
	sleeper_scene<T> scene(mode);
	auto shelf = scene.ball(0.0f, 0.28f);
	shelf->set_infinite_mass();
	shelf->set_coefficient_of_gravity(T {});
	auto lower = scene.ball(0.0f, 0.84f), apart = scene.ball(3.0f, 0.28f);
	// Of two contacts at once a sweep records one, so only the solve has a stack here.
	auto upper = mode == contact_mode::speculative ? scene.ball(0.0f, 1.40f) : nullptr;
	scene.run(150);
	assert(!lower->active() && !apart->active() && !(upper && upper->active()));
	shelf->set_position(vec3<T>(tr::from_int(-3), T {}, tr::from_milli(280)));
	scene.sim.wake_touching(shelf.get());
	assert(lower->active() && !apart->active());
	scene.run(150);
	float lz = tr::to_float(lower->get_position().z), uz = upper ? tr::to_float(upper->get_position().z) : 0.0f;
	printf("lower z %.3f, upper z %.3f\n", lz, uz);
	assert(lz < 0.3f && uz < 0.86f);
}

// An awake body pressed against a sleeper it is not heading toward still collides with
// it. Its own predicted motion is gravity's, straight down and away from a sleeper
// above, so only the discovery re-test finds the pair.
template <typename T> static void test_awake_body_collides_with_sleeper_above(const char * label) {
	using tr = scalar_traits<T>;
	printf("  awake_body_collides_with_sleeper_above[%s]: ", label);
	sleeper_scene<T> scene(contact_mode::speculative);
	auto lower = scene.ball(0.0f, 0.28f);
	auto upper = scene.ball(0.3f, 0.725f);  // 0.537 apart: 23 mm into each other
	upper->set_coefficient_of_gravity(T {});
	upper->deactivate();
	scene.run(4);
	vec3<T> d;
	sub(d, upper->get_position(), lower->get_position());
	float overlap = 0.56f - tr::to_float(length(d));
	printf("overlap %.4f after 4 ticks\n", overlap);
	assert(overlap < 0.004f);
}

// A pile dropped into a pit comes to rest and stays there: asleep, not sinking, and
// not frozen inside one another.
template <typename T> static void test_pile_comes_to_rest(const char * label) {
	using tr = scalar_traits<T>;
	printf("  pile_comes_to_rest[%s]: ", label);
	sleeper_scene<T> scene(contact_mode::speculative);
	auto wall = [&](float x0, float y0, float x1, float y1) {
		auto w = std::make_shared<solid<T>>();
		w->set_infinite_mass();
		w->set_coefficient_of_gravity(T {});
		w->add_shape(std::make_shared<shape<T>>(aa_box<T>(
		    vec3<T>(tr::from_milli((int)(x0 * 1000)), tr::from_milli((int)(y0 * 1000)), T {}),
		    vec3<T>(tr::from_milli((int)(x1 * 1000)), tr::from_milli((int)(y1 * 1000)), tr::from_int(20)))));
		scene.sim.add_solid(w);
	};
	wall(-2.5f, -1.5f, -1.5f, 1.5f);
	wall(1.5f, -1.5f, 2.5f, 1.5f);
	wall(-1.5f, -2.5f, 1.5f, -1.5f);
	wall(-1.5f, 1.5f, 1.5f, 2.5f);
	std::vector<std::shared_ptr<solid<T>>> balls;
	const int cols = 4, layers = 12;
	for (int i = 0; i < cols * cols * layers; ++i) {
		int layer = i / (cols * cols), col = i % cols, row = (i / cols) % cols;
		auto s = scene.ball(0.0f, 0.0f);
		// Jittered off the grid so the pile has to find its own packing.
		float x = (col - 1.5f) * 0.62f + ((i * 7) % 5 - 2) * 0.01f;
		float y = (row - 1.5f) * 0.62f + ((i * 13) % 5 - 2) * 0.01f;
		s->set_position(vec3<T>(tr::from_milli((int)(x * 1000)), tr::from_milli((int)(y * 1000)), tr::from_milli(400 + layer * 620)));
		balls.push_back(s);
	}
	auto mean_z = [&] {
		float z = 0;
		for (auto & s : balls)
			z += tr::to_float(s->get_position().z);
		return z / balls.size();
	};
	scene.run(500);
	float settled = mean_z();
	int asleep = 0;
	for (auto & s : balls)
		if (!s->active())
			++asleep;
	scene.run(250);
	float later = mean_z();
	float deepest = 0;
	for (size_t i = 0; i < balls.size(); ++i)
		for (size_t j = i + 1; j < balls.size(); ++j) {
			vec3<T> d;
			sub(d, balls[i]->get_position(), balls[j]->get_position());
			float overlap = 0.56f - tr::to_float(length(d));
			if (overlap > deepest)
				deepest = overlap;
		}
	printf("%d/%d asleep after 8 s, mean height %.4f then %.4f, deepest overlap %.4f\n",
	       asleep, (int)balls.size(), settled, later, deepest);
	assert(asleep >= (int)balls.size() * 9 / 10);
	assert(std::fabs(later - settled) < 0.005f);
	assert(deepest < 0.008f);
}

// A Jenga tower stands on what is left of a layer only while its centre of mass is over
// it. Asleep, it once stood on anything: take the middle and one side plank out of its
// second layer, whether removed or slid out, and the tower stayed up on the one plank
// left. The layer above that plank, asleep, was held only by force (the plank can bear its
// weight, so it counted as held), and when it did wake, the sleeping layer above held it
// level.
template <typename T> static void test_tower_tips_off_one_plank(const char * label, bool slide) {
	using tr = scalar_traits<T>;
	printf("  tower_tips_off_one_plank[%s, %s]: ", label, slide ? "slid out" : "removed");
	auto num = [](double v) { return tr::from_milli(static_cast<int>(std::lround(v * 1000))); };
	sleeper_scene<T> scene(contact_mode::speculative);
	material<T> m;
	m.restitution = num(0.1);
	m.static_friction = num(0.6);
	m.dynamic_friction = num(0.5);
	const int layers = 6;
	const double len = 1.5, wide = 0.5, thick = 0.3, gap = 0.001;
	std::vector<std::shared_ptr<solid<T>>> planks;
	for (int L = 0; L < layers; ++L) {
		const bool along_x = L % 2 == 0;
		const double hx = (along_x ? len : wide) / 2, hy = (along_x ? wide : len) / 2, hz = thick / 2;
		for (int i = -1; i <= 1; ++i) {
			auto s = std::make_shared<solid<T>>();
			s->set_mass(tr::one());
			s->set_material(m);
			s->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-num(hx), -num(hy), -num(hz)), vec3<T>(num(hx), num(hy), num(hz)))));
			s->set_inertia(vec3<T>(num((4 * hy * hy + 4 * hz * hz) / 12), num((4 * hx * hx + 4 * hz * hz) / 12),
			                       num((4 * hx * hx + 4 * hy * hy) / 12)));
			const double across = i * (wide + gap);
			s->set_position(vec3<T>(num(along_x ? 0 : across), num(along_x ? across : 0), num(hz + gap + L * (thick + gap))));
			scene.sim.add_solid(s);
			planks.push_back(s);
		}
	}
	auto tick = [&] { scene.sim.update(tr::from_milli(16)); };
	for (int i = 0; i < 640; ++i)
		tick();
	int awake = 0;
	for (auto & p : planks)
		awake += p->active() ? 1 : 0;
	const float top = tr::to_float(planks.back()->get_position().z);
	// The second layer runs along y: out goes its middle plank and the one at -x, leaving
	// the one at +x, a quarter of a plank's length off the tower's centre.
	auto & middle = planks[4];
	auto & side = planks[3];
	if (slide) {
		for (auto * p : { &middle, &side })
			for (int i = 0; i < 64; ++i) {
				(*p)->set_velocity(vec3<T>(T {}, num(3), T {}));
				(*p)->set_angular_velocity(vec3<T>());
				tick();
			}
	} else {
		scene.sim.remove_solid(middle);
		scene.sim.remove_solid(side);
	}
	for (int i = 0; i < 256; ++i)
		tick();
	// The third layer's middle plank, which lay on all three: tipped off the one left, it
	// comes to rest leaning down onto the bottom layer, some 20 degrees, as it does with
	// sleeping off. Held up, it stays level.
	const auto q = planks[7]->get_orientation_quat();
	const float qx = scalar_cast<float>(q.x), qy = scalar_cast<float>(q.y);
	const float tilt = std::acos(std::fmin(1.0f, 1 - 2 * (qx * qx + qy * qy))) * 57.29578f;
	const float later = tr::to_float(planks.back()->get_position().z);
	printf("%d awake when settled; then tilted %.1f deg, top plank %.3f -> %.3f\n", awake, tilt, top, later);
	assert(awake == 0);
	assert(tilt > 10);
}

// The playground's Jenga tower, 13 layers of three planks, left alone in sweep_slide must
// stand and go to sleep. It fell within two seconds: the sweep gave each plank one contact
// point a tick, against whichever plank below it stopped on first, at a corner of the
// overlap, so the solve spun it rather than held it, and its speed grew by g·dt a tick
// while the sweep held its position, until it tipped off with all of it at once. Kinetic
// energy passed 300 J in half a second. It now rests on its clipped manifold (#193).
template <typename T> static void test_tower_stands_in_sweep_slide(const char * label) {
	using tr = scalar_traits<T>;
	printf("  tower_stands_in_sweep_slide[%s]: ", label);
	auto num = [](double v) { return tr::from_milli(static_cast<int>(std::lround(v * 1000))); };
	sleeper_scene<T> scene(contact_mode::sweep_slide);
	material<T> m;
	m.restitution = num(0.1);
	m.static_friction = num(0.6);
	m.dynamic_friction = num(0.5);
	const int layers = 13;
	const double len = 1.5, wide = 0.5, thick = 0.3, gap = 0.001;
	std::vector<std::shared_ptr<solid<T>>> planks;
	std::vector<vec3<T>> start;
	for (int L = 0; L < layers; ++L) {
		const bool along_x = L % 2 == 0;
		const double hx = (along_x ? len : wide) / 2, hy = (along_x ? wide : len) / 2, hz = thick / 2;
		for (int i = -1; i <= 1; ++i) {
			auto s = std::make_shared<solid<T>>();
			s->set_mass(tr::one());
			s->set_material(m);
			s->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-num(hx), -num(hy), -num(hz)), vec3<T>(num(hx), num(hy), num(hz)))));
			s->set_inertia(vec3<T>(num((4 * hy * hy + 4 * hz * hz) / 12), num((4 * hx * hx + 4 * hz * hz) / 12),
			                       num((4 * hx * hx + 4 * hy * hy) / 12)));
			const double across = i * (wide + gap);
			s->set_position(vec3<T>(num(along_x ? 0 : across), num(along_x ? across : 0), num(hz + gap + L * (thick + gap))));
			scene.sim.add_solid(s);
			planks.push_back(s);
			start.push_back(s->get_position());
		}
	}
	// Kinetic energy, linear and rotational, in double (inertia is diagonal and the
	// planks turn little while they stand, so the body-frame split doesn't matter here).
	auto kinetic = [&] {
		double e = 0;
		for (auto & p : planks) {
			const auto v = vec3_cast<double>(p->get_velocity());
			const auto w = vec3_cast<double>(p->get_angular_velocity());
			const auto I = vec3_cast<double>(p->get_inertia());
			e += 0.5 * dot(v, v) + 0.5 * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
		}
		return e;
	};
	const T dt = tr::one() / tr::from_int(64);
	double most = 0;
	for (int i = 0; i < 64 * 8; ++i) {
		scene.sim.update(dt);
		most = std::fmax(most, kinetic());
	}
	int awake = 0;
	double drift = 0, tilt = 0;
	for (size_t i = 0; i < planks.size(); ++i) {
		awake += planks[i]->active() ? 1 : 0;
		const auto d = vec3_cast<double>(planks[i]->get_position()) - vec3_cast<double>(start[i]);
		drift = std::fmax(drift, std::sqrt(d.x * d.x + d.y * d.y));
		const auto q = planks[i]->get_orientation_quat();
		const double qx = scalar_cast<double>(q.x), qy = scalar_cast<double>(q.y);
		tilt = std::fmax(tilt, std::acos(std::fmin(1.0, 1 - 2 * (qx * qx + qy * qy))) * 57.29578);
	}
	printf("%d awake after 8 s, most KE %.3f J, drift %.3f m, tilt %.2f deg ", awake, most, drift, tilt);
	assert(awake == 0);
	// The planks start a millimetre apart, so settling frees about 2.7 J at most.
	assert(most < 5);       // was over 3,000 J
	assert(drift < 0.05);   // was metres: the tower fell
	assert(tilt < 3);
	printf("OK\n");
}

// A sweep_slide sphere or capsule touching a neighbour must be free to slide along it
// (blocked only by motion INTO the contact, as trace_aa_box already does), and an
// overlapping capsule pair must report its depth so the push-out can separate it.
// Before #117's fix the first re-traced the same t=0 hit until max_collision_iterations
// and never moved, and the second reported depth 0.
template <typename T> static void test_touching_rounded_slides(const char * label) {
	using tr = scalar_traits<T>;
	for (int kind = 0; kind < 2; ++kind) {
		simulator<T> sim;
		auto make = [&](const vec3<T> & p) {
			auto b = std::make_shared<solid<T>>();
			b->set_mass(tr::one());
			if (kind == 0)
				b->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::from_milli(400))));
			else
				b->add_shape(std::make_shared<shape<T>>(
				    hop::capsule<T>({ T {}, T {}, tr::from_milli(400) }, { T {}, T {}, tr::from_milli(600) }, tr::from_milli(400))));
			b->set_position(p);
			sim.add_solid(b);
			return b;
		};
		auto a = make({ T {}, T {}, T {} });
		auto b = make({ tr::from_milli(800), T {}, T {} }); // exactly touching

		collision<T> c;
		segment<T> seg;
		seg.set_start_dir(a->get_position(), { T {}, tr::from_milli(100), T {} }); // tangent
		sim.test_solid(c, a.get(), seg, b.get());
		const bool slides = c.time == tr::one();
		c.reset();
		seg.set_start_dir(a->get_position(), { tr::from_milli(10), tr::from_milli(100), T {} }); // into
		sim.test_solid(c, a.get(), seg, b.get());
		const bool blocks = c.time == T {};

		b->set_position({ tr::from_milli(790), T {}, T {} }); // 1 cm overlap
		c.reset();
		seg.set_start_dir(a->get_position(), {});
		sim.test_solid(c, a.get(), seg, b.get());
		const float depth = tr::to_float(c.depth);
		printf("  touching_rounded_slides[%s %s]: tangent_slides=%d into_blocks=%d overlap_depth=%.4f\n", label,
		       kind ? "capsule" : "sphere", slides, blocks, depth);
		assert(slides && blocks);
		assert(depth > 0.005f && depth < 0.015f);
	}
	printf("  touching_rounded_slides[%s]: OK\n", label);
}

// Speculative discovery inflates both shapes by speculative_margin, so a body anywhere
// inside the margin of a wall must get a contact from a zero-length discovery query, at
// depth = margin - gap. conservative_advance used to need the inflated shapes to overlap
// by its 1 mm tolerance, so the outer 1 mm of the margin went undiscovered: half of
// fixed-point's 1.95 mm margin (#124). Each mover kind here takes a different pair path:
// sphere/capsule x box (analytic closest point), sphere x rotated box (oriented GJK),
// box x rotated box (oriented polytope CSO). The wall is rotated about x, which keeps
// its near face at x = 0.4 + gap.
template <typename T> static void test_discovery_reaches_margin_edge(const char * label) {
	using tr = scalar_traits<T>;
	const char * names[] = { "sphere", "capsule", "sphere_rot", "box_rot" };
	for (int kind = 0; kind < 4; ++kind) {
		const T m = simulator<T>().get_config().speculative_margin;
		const T half = tr::from_milli(400);
		const bool rotated = kind >= 2;
		bool ok = true;
		float worst = 0;
		for (int pct : { 50, 75, 90 }) {
			simulator<T> sim;
			const T gap = m * tr::from_int(pct) / tr::from_int(100);
			auto wall = std::make_shared<solid<T>>();
			wall->set_infinite_mass();
			wall->add_shape(std::make_shared<shape<T>>(
			    aa_box<T>(vec3<T>(-half, -tr::from_int(5), -tr::from_int(5)), vec3<T>(half, tr::from_int(5), tr::from_int(5)))));
			wall->set_position(vec3<T>(half + gap + half, T {}, T {}));
			if (rotated) {
				mat3<T> r;
				set_mat3_from_axis_angle(r, vec3<T>(tr::one(), T {}, T {}), tr::from_milli(500));
				wall->set_orientation(r);
			}
			sim.add_solid(wall);
			auto b = std::make_shared<solid<T>>();
			b->set_mass(tr::one());
			if (kind == 1)
				b->add_shape(std::make_shared<shape<T>>(hop::capsule<T>({ T {}, T {}, -tr::from_milli(300) }, { T {}, T {}, tr::from_milli(600) }, half)));
			else if (kind == 3)
				b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-half, -half, -half), vec3<T>(half, half, half))));
			else
				b->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(half)));
			sim.add_solid(b);
			collision<T> c;
			segment<T> seg;
			seg.set_start_end(vec3<T>(), vec3<T>());
			const auto & cfg = sim.get_config();
			hop::test_solid(c, b.get(), seg, wall.get(), cfg.epsilon, m, cfg.accurate_narrowphase, intra_merge::average,
			                /*discovery=*/true);
			const float want = tr::to_float(m - gap), got = tr::to_float(c.depth);
			// The depth is the margin left over (fixed16 rounds it by ~20 um).
			const bool hit = c.time == T {} && got > 0;
			worst = std::max(worst, std::fabs(got - want));
			ok = ok && hit && std::fabs(got - want) < tr::to_float(m) / 16;
		}
		printf("  discovery_reaches_margin_edge[%s %s]: worst_depth_err=%.5f %s\n", label, names[kind], worst, ok ? "OK" : "FAIL");
		assert(ok);
	}
}

// A body touching a wall and more neighbours than its contact table holds must keep
// the wall. A dynamic neighbour holds the same contact in its own table and the solve
// builds the pair from either side, but the wall runs no discovery: evict its slot
// and the contact is gone, and a crowd presses the body through. The old eviction
// ranked only by gravity support, and in a crowd every side contact scores ~0.
template <typename T> static void test_full_contact_table_keeps_the_wall(const char * label) {
	using tr = scalar_traits<T>;
	printf("  full_contact_table_keeps_the_wall[%s]: ", label);
	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = vec3<T>(); sim.set_config(cfg); }
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_coefficient_of_gravity(T {});
	wall->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(tr::from_milli(400) + tr::from_milli(1) / tr::from_int(4), -tr::from_int(5), -tr::from_int(5)),
	                                                      vec3<T>(tr::from_int(2), tr::from_int(5), tr::from_int(5)))));
	sim.add_solid(wall);
	auto ball = [&](const vec3<T> & p, T r) {
		auto b = std::make_shared<solid<T>>();
		b->set_mass(tr::one());
		b->set_contact_mode(contact_mode::speculative);
		b->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(r)));
		b->set_position(p);
		sim.add_solid(b);
		return b;
	};
	auto centre = ball(vec3<T>(), tr::from_milli(400)); // 0.25 mm off the wall
	// Small neighbours on a shell 1 mm off the centre ball, away from the wall side:
	// more of them than max_touches, all within the speculative margin.
	std::vector<std::shared_ptr<solid<T>>> keep;
	const float golden = 2.39996323f;
	for (int i = 0, placed = 0; placed < solid<T>::max_touches + 4 && i < 64; ++i) {
		const float z = 1.0f - 2.0f * (i + 0.5f) / 64.0f, rr = sqrtf(1.0f - z * z), a = golden * i;
		const float x = rr * cosf(a), y = rr * sinf(a);
		if (x > 0.2f)
			continue; // leave the wall side clear
		const float d = 0.501f;
		keep.push_back(ball(vec3<T>(tr::from_milli((int)lroundf(x * d * 1000)), tr::from_milli((int)lroundf(y * d * 1000)),
		                            tr::from_milli((int)lroundf(z * d * 1000))),
		                    tr::from_milli(100)));
		++placed;
	}
	bool kept = true;
	for (int tick = 0; tick < 5; ++tick) {
		centre->set_velocity(vec3<T>()); // held still, so every contact stays in range
		for (auto & k : keep)
			k->set_velocity(vec3<T>());
		sim.update(tr::from_milli(16));
		bool has_wall = false;
		for (int i = 0; i < centre->get_touch_count(); ++i)
			if (centre->get_touch(i).partner == wall.get())
				has_wall = true;
		kept = kept && has_wall;
	}
	printf("touches=%d wall_kept=%d ", centre->get_touch_count(), kept);
	assert(centre->get_touch_count() == solid<T>::max_touches); // the table really is full
	assert(kept);
	printf("OK\n");
}

// Galperin's billiard (examples/demo_pi_blocks.cpp): a 100 kg block slides into a 1 kg one
// resting against a wall, all elastic and frictionless, and they collide 31 times. At
// 240 Hz the small block often bounces off the big one and reaches the wall in the same
// tick, a wall its discovery never saw because its predicted path pointed the other way.
// #121's commit sweep stops that move at the wall, and it used to also remove the
// velocity into the wall: a perfectly inelastic hit, which drained the energy in 14
// collisions. The sweep only bounds the position; the solver bounces the contact next tick.
template <typename T> static void test_commit_sweep_keeps_an_elastic_bounce(const char * label) {
	using tr = scalar_traits<T>;
	printf("  commit_sweep_keeps_an_elastic_bounce[%s]: ", label);
	simulator<T> sim;
	auto config = sim.get_config();
	config.gravity = vec3<T>();
	config.default_contact_mode = contact_mode::speculative;
	config.micro_collision_threshold = T {};
	sim.set_config(config);
	auto block = [&](int mass_kg, int x_milli, int half_milli) {
		auto s = std::make_shared<solid<T>>();
		if (mass_kg > 0)
			s->set_mass(tr::from_int(mass_kg));
		else
			s->set_infinite_mass();
		s->set_coefficient_of_gravity(T {});
		material<T> s_mat;
		s_mat.restitution = tr::one();
		s_mat.static_friction = T {};
		s_mat.dynamic_friction = T {};
		s->set_material(s_mat);
		const T h = tr::from_milli(half_milli);
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-h, -h, -h), vec3<T>(h, h, h))));
		s->set_position(vec3<T>(tr::from_milli(x_milli), T {}, T {}));
		sim.add_solid(s);
		s->set_stay_active(true);
		return s;
	};
	block(0, -1000, 1000); // the wall, face at x = 0
	auto small = block(1, 1000, 250);
	auto big = block(100, 3000, 500);
	big->set_velocity(vec3<T>(-tr::from_int(5), T {}, T {}));
	int collisions = 0;
	small->set_collision_callback([&](const collision<T> &) { ++collisions; });
	const T dt = tr::one() / tr::from_int(240);
	for (int tick = 0; tick < 240 * 10; ++tick)
		sim.update(dt);
	const float vs = tr::to_float(small->get_velocity().x), vb = tr::to_float(big->get_velocity().x);
	const float energy = (vs * vs + 100 * vb * vb) / (100 * 25.0f);
	printf("collisions=%d (exact 31) energy=%.3f ", collisions, energy);
	assert(collisions == 31);
	assert(energy > 0.99f);
	printf("OK\n");
}

// A room of manager-owned planes (floor z = 0, walls x = ±H, y = ±H): external world
// geometry like a BSP level, not solids. It follows the traceable contract — a body
// already inside a plane is reported only if it is heading further in, or for a
// zero-length query — so a body whose own motion points off a wall gets no contact
// from its sweep, which is exactly the case speculative discovery has to ask about.
template <typename T> class manager_room : public hop::manager<T> {
	using tr = scalar_traits<T>;

public:
	T half;
	explicit manager_room(T h) : half(h) {}

	// Each plane as (outward normal n, how far the body's leading face is past it at the
	// segment start, and the closing speed along -n). True for a zero-length segment.
	struct pl { vec3<T> n; T past; T closing; };
	bool room_planes(solid<T> * s, const segment<T> & seg, T margin, pl planes[5]) const {
		const T zero {};
		aa_box<T> b;
		b.mins = b.maxs = vec3<T>();
		bool first = true;
		for (auto & shape : s->get_shapes()) {
			aa_box<T> sb;
			shape->get_bound(sb);
			if (first) {
				b = sb;
				first = false;
			} else {
				b.mins.x = tr::min_val(b.mins.x, sb.mins.x); b.mins.y = tr::min_val(b.mins.y, sb.mins.y);
				b.mins.z = tr::min_val(b.mins.z, sb.mins.z); b.maxs.x = tr::max_val(b.maxs.x, sb.maxs.x);
				b.maxs.y = tr::max_val(b.maxs.y, sb.maxs.y); b.maxs.z = tr::max_val(b.maxs.z, sb.maxs.z);
			}
		}
		const T one = tr::one();
		planes[0] = { { zero, zero, one }, (margin - (seg.origin.z + b.mins.z)), -seg.direction.z };
		planes[1] = { { -one, zero, zero }, (seg.origin.x + b.maxs.x) - (half - margin), seg.direction.x };
		planes[2] = { { one, zero, zero }, (-half + margin) - (seg.origin.x + b.mins.x), -seg.direction.x };
		planes[3] = { { zero, -one, zero }, (seg.origin.y + b.maxs.y) - (half - margin), seg.direction.y };
		planes[4] = { { zero, one, zero }, (-half + margin) - (seg.origin.y + b.mins.y), -seg.direction.y };
		return seg.direction.x == zero && seg.direction.y == zero && seg.direction.z == zero;
	}
	int find_solids_in_aa_box(const aa_box<T> &, solid<T> *[], int, int) override { return -1; }
	void trace_segment(collision<T> &, const segment<T> &, const trace_query &) override {}
	// The blocking hit first, then every other plane the body starts inside (the
	// several-surface contract in traceable.h); with no blocking hit, the deepest of
	// those leads.
	int trace_solid(collision<T> out[], int max_out, solid<T> * s, const segment<T> & seg, const trace_query &,
	                T margin) override {
		const T zero {};
		if (max_out < 1)
			return 0;
		pl planes[5];
		const bool still = room_planes(s, seg, margin, planes);
		collision<T> & result = out[0];
		result.reset();
		for (const pl & p : planes) {
			if (p.past >= zero) { // starts inside the inflated plane
				if ((still || p.closing > zero) && (result.time > zero || p.past > result.depth)) {
					result.time = zero;
					result.point.set(seg.origin);
					result.normal = p.n;
					result.depth = p.past;
					result.started_inside = true;
				}
			} else if (p.closing > zero && -p.past <= p.closing) { // reached within the segment
				const T t = (-p.past) / p.closing; // in [0, 1]: no fixed-point overflow
				if (t < result.time) {
					result.time = t;
					mul(result.point, seg.direction, t);
					add(result.point, seg.origin);
					result.normal = p.n;
				}
			}
		}
		const bool hit = result.time < tr::one() || result.depth > zero;
		int n = hit ? 1 : 0;
		for (const pl & p : planes) {
			if (p.past < zero || n >= max_out || (hit && p.n == out[0].normal))
				continue;
			collision<T> & c = out[n++];
			c.reset();
			c.time = zero;
			c.point.set(seg.origin);
			c.normal = p.n;
			c.depth = p.past;
			c.started_inside = true;
		}
		for (int k = 1; !hit && k < n; ++k)
			if (out[k].depth > out[0].depth)
				std::swap(out[0], out[k]);
		return n;
	}
	void pre_update(T) override {}
	void post_update(T) override {}
	void pre_update(solid<T> *, T) override {}
	void intra_update(solid<T> *, T) override {}
	bool collision_response(solid<T> *, vec3<T> &, vec3<T> &, collision<T> &) override { return false; }
	void post_update(solid<T> *, T) override {}
};

// #121 against manager geometry: the speculative crowd of test_crowd_stays_out_of_walls,
// in a room whose walls belong to the manager. Penetration is read off each body's
// world bound, which is exact for these axis-aligned planes and shapes.
template <typename T> static void test_crowd_stays_out_of_manager_walls(const char * label, int kind, float limit) {
	using tr = scalar_traits<T>;
	const T H = tr::from_int(4), one = tr::one(), r = tr::from_milli(400);
	simulator<T> sim;
	manager_room<T> room(H);
	sim.set_manager(&room);
	std::vector<std::shared_ptr<solid<T>>> actors;
	for (int i = 0; i < 30; ++i) {
		auto a = std::make_shared<solid<T>>();
		a->set_mass(one);
		material<T> a_mat;
		a_mat.restitution = T {};
		a->set_material(a_mat);
		a->set_contact_mode(contact_mode::speculative);
		if (kind == 0)
			a->add_shape(std::make_shared<shape<T>>(aa_box<T>({ -r, -r, T {} }, { r, r, tr::from_milli(1400) })));
		else
			a->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(r)));
		a->set_position({ tr::from_milli(-3400 + (i % 6) * 1200), tr::from_milli(-3400 + (i / 6) * 1200),
		                  kind == 1 ? tr::from_milli(410) : tr::from_milli(10) });
		sim.add_solid(a);
		actors.push_back(a);
	}
	const vec3<T> goal(H - tr::half(), H - tr::half(), T {});
	float worst = 0;
	for (int tick = 0; tick < 400; ++tick) {
		for (auto & a : actors) {
			const vec3<T> p = a->get_position();
			vec3<T> d(goal.x - p.x, goal.y - p.y, T {});
			T l = length(d);
			if (l > tr::from_milli(10))
				mul(d, tr::from_int(6) / l);
			a->set_velocity({ d.x, d.y, a->get_velocity().z });
			a->activate();
		}
		sim.update(tr::from_milli(25));
		const float h = tr::to_float(H);
		for (auto & a : actors) {
			const auto & b = a->get_world_bound();
			const float pen[5] = { -tr::to_float(b.mins.z), tr::to_float(b.maxs.x) - h, -h - tr::to_float(b.mins.x),
			                       tr::to_float(b.maxs.y) - h, -h - tr::to_float(b.mins.y) };
			for (float d : pen)
				worst = std::max(worst, d);
		}
	}
	printf("  crowd_stays_out_of_manager_walls[%s %s]: worst wall penetration %.5f (limit %.4f)\n", label,
	       kind ? "sphere" : "box", worst, limit);
	assert(worst < limit);
}

// The #117 piling scene: a crowd of sweep_slide actors whose velocity the game
// overwrites every tick to drive them into a room corner. Every actor must stay out of
// the static walls. Before the fix, a body wedged between a wall and a neighbour
// ping-ponged between the two planes until max_collision_iterations, then took an
// untraced nudge into the wall; the frame-start push-out shoved partners into walls
// without a trace; and a slide that turned back past the start swept into a wall the
// broadphase (centred on the integrated end) never gathered.
template <typename T>
static void test_crowd_stays_out_of_walls(const char * label, int kind, float limit,
                                          contact_mode mode = contact_mode::sweep_slide) {
	using tr = scalar_traits<T>;
	enum { WORLD = 1, ACTOR = 2 };
	simulator<T> sim;
	std::vector<std::shared_ptr<solid<T>>> keep;
	const T H = tr::from_int(4), one = tr::one(), tall = tr::from_int(20);
	auto wall = [&](const aa_box<T> & b) {
		auto w = std::make_shared<solid<T>>();
		w->set_infinite_mass();
		w->set_coefficient_of_gravity(T {});
		w->set_collision_scope(WORLD);
		w->add_shape(std::make_shared<shape<T>>(b));
		sim.add_solid(w);
		keep.push_back(w);
	};
	wall(aa_box<T>({ -H - one, -H - one, -one }, { H + one, H + one, T {} }));
	wall(aa_box<T>({ -H - one, -H, T {} }, { -H, H, tall }));
	wall(aa_box<T>({ H, -H, T {} }, { H + one, H, tall }));
	wall(aa_box<T>({ -H, -H - one, T {} }, { H, -H, tall }));
	wall(aa_box<T>({ -H, H, T {} }, { H, H + one, tall }));

	const T r = tr::from_milli(400);
	std::vector<std::shared_ptr<solid<T>>> actors;
	for (int i = 0; i < 30; ++i) {
		auto a = std::make_shared<solid<T>>();
		a->set_mass(one);
		material<T> a_mat;
		a_mat.restitution = T {};
		a->set_material(a_mat);
		a->set_collision_scope(ACTOR);
		a->set_contact_mode(mode);
		if (kind == 0)
			a->add_shape(std::make_shared<shape<T>>(aa_box<T>({ -r, -r, T {} }, { r, r, tr::from_milli(1400) })));
		else if (kind == 1)
			a->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(r)));
		else
			a->add_shape(std::make_shared<shape<T>>(hop::capsule<T>({ T {}, T {}, r }, { T {}, T {}, tr::from_milli(600) }, r)));
		a->set_position({ tr::from_milli(-3400 + (i % 6) * 1200), tr::from_milli(-3400 + (i / 6) * 1200),
		                  kind == 1 ? tr::from_milli(410) : tr::from_milli(10) });
		sim.add_solid(a);
		actors.push_back(a);
	}
	const vec3<T> goal(H - tr::half(), H - tr::half(), T {});
	const T speed = tr::from_int(6), dt = tr::from_milli(25);
	float worst = 0;
	for (int tick = 0; tick < 400; ++tick) {
		for (auto & a : actors) {
			const vec3<T> p = a->get_position();
			vec3<T> d(goal.x - p.x, goal.y - p.y, T {});
			T l = length(d);
			if (l > tr::from_milli(10))
				mul(d, speed / l);
			a->set_velocity({ d.x, d.y, a->get_velocity().z });
			a->activate();
		}
		sim.update(dt);
		for (auto & a : actors) {
			collision<T> c;
			segment<T> seg;
			seg.set_start_dir(a->get_position(), {});
			sim.trace_solid(c, a.get(), seg, {WORLD});
			if (c.time == T {})
				worst = std::max(worst, tr::to_float(c.depth));
		}
	}
	const char * names[] = { "box", "sphere", "capsule" };
	printf("  crowd_stays_out_of_walls[%s %s %s]: worst wall penetration %.5f (limit %.4f)\n", label,
	       mode == contact_mode::speculative ? "speculative" : "sweep_slide", names[kind], worst, limit);
	assert(worst < limit);
}

// A material is a body's five surface coefficients as one value: a new solid's
// material is the default one, and set_material stores every field.
template <typename T> static void test_material(const char * label) {
	using tr = scalar_traits<T>;
	printf("  material[%s]: ", label);
	auto same = [](const material<T> & x, const material<T> & y) {
		return x.restitution == y.restitution && x.combine == y.combine && x.static_friction == y.static_friction &&
		       x.dynamic_friction == y.dynamic_friction && x.rolling_friction == y.rolling_friction;
	};
	solid<T> body;
	assert(same(body.get_material(), material<T> {}));

	material<T> rubber;
	rubber.restitution = tr::from_milli(800);
	rubber.combine = restitution_combine::maximum;
	rubber.static_friction = tr::from_milli(900);
	rubber.dynamic_friction = tr::from_milli(700);
	rubber.rolling_friction = tr::from_milli(50);
	body.set_material(rubber);
	assert(same(body.get_material(), rubber));
	printf("OK\n");
}

int main() {
	printf("test_simulator (float):\n");
	test_gravity_drop<float>();
	test_trigger_scope<float>();
	test_speculative_manager_floor<float>("float");
	test_bouncy_ball_settles<float>("float");
	test_resting_body_sleeps<float>("float", 0.001f);
	test_resting_body_sleeps<float>("float", 0.005f);
	test_fixture_sleeps_driven_does_not<float>("float");
	test_box_stack_sleeps<float>("float", contact_mode::speculative);
	test_box_stack_sleeps<float>("float", contact_mode::sweep_slide);
	test_at_rest_is_one_shape<float>("float");
	test_speculative_manager_response<float>("float");
	test_mixed_modes_push<float>("float");
	test_material<float>("float");
	test_angular_carry<float>("float");
	test_angular_carry_box<float>("float");
	test_angular_carry_box_capsule<float>("float");
	test_angular_carry_finite_inertia_rider<float>("float");
	test_oriented_box_rest<float>("float");
	test_dynamic_spin<float>("float");
	test_angular_impulse<float>("float");
	test_angular_damping<float>("float");
	test_friction_rolling<float>("float");
	test_shock_angular_mass<float>("float");
	test_contact_arm_not_face_centre<float>("float");
	test_friction_tangent_mass<float>("float");
	test_constraint_anchor_torque<float>("float");
	test_constraint_list<float>("float");
	test_dropped_constraint_detaches<float>("float");
	test_rigid_joint_chain<float>("float");
	test_rigid_joint_sleeps<float>("float");
	test_joint_projection_bounds_carry<float>("float");
	test_joint_projection_bounds_carry<fixed32>("fixed32");
	test_joint_projection_wakes_a_quiet_rig<float>("float");
	test_joint_projection_silent_when_satisfied<float>("float");
	test_cone_limit_holds<float>("float");
	test_twist_limit_holds<float>("float");
	test_limit_is_unilateral<float>("float");
	test_joint_on_its_limit_sleeps<float>("float");
	test_blocked_limit_gives_up<float>("float");
	test_fast_spinner_no_tunnel<float>("float");
	test_angular_substep_ccd<float>("float");
	test_impact_reported_once<float>("float");
	test_sweep_contact_left_behind<float>("float");
	test_contact_mode_survives_add_solid<float>("float");
	test_mode_set_before_add_settles<float>("float");
	test_dual_instantiation<float>();

	for (auto mode : { contact_mode::speculative, contact_mode::sweep_slide }) {
		test_rested_body_still_slides<float>("float", mode);
		test_sleeper_holds_a_resting_body<float>("float", mode);
		test_steady_push_wakes_a_sleeper<float>("float", mode);
		test_sleeper_falls_when_support_is_removed<float>("float", mode);
		test_sleepers_wake_when_told_support_moved<float>("float", mode);
	}
	test_landed_body_rests_on_surface<float>("float");
	test_awake_body_collides_with_sleeper_above<float>("float");
	test_pile_comes_to_rest<float>("float");
	test_tower_tips_off_one_plank<float>("float", false);
	test_tower_tips_off_one_plank<float>("float", true);
	test_tower_stands_in_sweep_slide<float>("float");
	test_touching_rounded_slides<float>("float");
	for (int kind = 0; kind < 3; ++kind)
		test_crowd_stays_out_of_walls<float>("float", kind, 0.0005f);
	test_touching_rounded_slides<fixed32>("fixed32");
	for (int kind = 0; kind < 3; ++kind)
		test_crowd_stays_out_of_walls<fixed32>("fixed32", kind, 0.0005f);
	// #121: the same crowd in speculative mode went up to 0.9 m into the walls (a box
	// ended up through one). Speculative contacts rest within a slop and the solve is
	// iterative, so the limit is looser than sweep_slide's exact sweep.
	for (int kind = 0; kind < 3; ++kind) {
		test_crowd_stays_out_of_walls<float>("float", kind, 0.015f, contact_mode::speculative);
		test_crowd_stays_out_of_walls<fixed32>("fixed32", kind, 0.015f, contact_mode::speculative);
	}
	test_full_contact_table_keeps_the_wall<float>("float");
	test_full_contact_table_keeps_the_wall<fixed32>("fixed32");
	test_commit_sweep_keeps_an_elastic_bounce<float>("float");
	test_commit_sweep_keeps_an_elastic_bounce<double>("double");
	test_commit_sweep_keeps_an_elastic_bounce<fixed32>("fixed32");
	test_discovery_reaches_margin_edge<float>("float");
	test_discovery_reaches_margin_edge<fixed32>("fixed32");
	// ...and against manager-owned walls (a BSP level's case), which on main the crowd
	// went 2 m through.
	for (int kind = 0; kind < 2; ++kind) {
		test_crowd_stays_out_of_manager_walls<float>("float", kind, 0.015f);
		test_crowd_stays_out_of_manager_walls<fixed32>("fixed32", kind, 0.015f);
	}

	printf("test_simulator (fixed16):\n");
	test_dual_instantiation<fixed16>();
	test_discovery_reaches_margin_edge<fixed16>("fixed16");
	// Note: fixed16 gravity drop is more sensitive to overflow
	// with large position values, so we test it carefully
	{
		using tr = scalar_traits<fixed16>;
		auto sim = std::make_shared<simulator<fixed16>>();
		auto s = std::make_shared<solid<fixed16>>();
		s->set_mass(tr::one());
		s->set_position({ fixed16 {}, fixed16 {}, tr::from_int(10) });
		s->set_collide_with_scope(0);

		auto sh = std::make_shared<shape<fixed16>>(hop::sphere<fixed16> { vec3<fixed16> {}, tr::one() });
		s->add_shape(sh);
		sim->add_solid(s);

		for (int i = 0; i < 100; ++i) {
			sim->update(tr::from_milli(10));
		}
		float z = tr::to_float(s->get_position().z);
		printf("  fixed16 gravity drop: z = %.3f (expected ~5.1)\n", z);
		assert(z > 3.0f && z < 7.0f); // More relaxed bounds for fixed16
	}
	test_speculative_manager_floor<fixed16>("fixed16");
	test_bouncy_ball_settles<fixed16>("fixed16");
	test_resting_body_sleeps<fixed16>("fixed16", 0.005f);
	test_fixture_sleeps_driven_does_not<fixed16>("fixed16");
	test_box_stack_sleeps<fixed16>("fixed16", contact_mode::speculative);
	test_box_stack_sleeps<fixed16>("fixed16", contact_mode::sweep_slide);
	test_at_rest_is_one_shape<fixed16>("fixed16");
	test_speculative_manager_response<fixed16>("fixed16");
	test_mixed_modes_push<fixed16>("fixed16");
	test_material<fixed16>("fixed16");
	test_angular_carry<fixed16>("fixed16");
	test_angular_carry_box<fixed16>("fixed16");
	test_angular_carry_box_capsule<fixed16>("fixed16");
	test_angular_carry_finite_inertia_rider<fixed16>("fixed16");
	test_oriented_box_rest<fixed16>("fixed16");
	test_dynamic_spin<fixed16>("fixed16");
	test_angular_impulse<fixed16>("fixed16");
	test_angular_damping<fixed16>("fixed16");
	test_friction_rolling<fixed16>("fixed16");
	test_constraint_anchor_torque<fixed16>("fixed16");
	test_constraint_list<fixed16>("fixed16");
	test_dropped_constraint_detaches<fixed16>("fixed16");
	// The decomposition is more trig than hop does anywhere else, and asin/acos/atan2 are
	// polynomials in fixed point. The game's space is float, so this is a
	// correctness-of-the-port question, not a shipping one — instantiated, not tuned on.
	test_cone_limit_holds<fixed16>("fixed16");
	test_twist_limit_holds<fixed16>("fixed16");
	test_blocked_limit_gives_up<fixed16>("fixed16");
	test_fast_spinner_no_tunnel<fixed16>("fixed16");
	test_angular_substep_ccd<fixed16>("fixed16");
	test_impact_reported_once<fixed16>("fixed16");
	test_sweep_contact_left_behind<fixed16>("fixed16");
	test_contact_mode_survives_add_solid<fixed16>("fixed16");

	for (auto mode : { contact_mode::speculative, contact_mode::sweep_slide }) {
		test_rested_body_still_slides<fixed16>("fixed16", mode);
		test_steady_push_wakes_a_sleeper<fixed16>("fixed16", mode);
		test_sleeper_falls_when_support_is_removed<fixed16>("fixed16", mode);
		test_sleepers_wake_when_told_support_moved<fixed16>("fixed16", mode);
	}
	test_sleeper_holds_a_resting_body<fixed16>("fixed16", contact_mode::speculative);
	test_landed_body_rests_on_surface<fixed16>("fixed16");
	test_awake_body_collides_with_sleeper_above<fixed16>("fixed16");
	test_pile_comes_to_rest<fixed16>("fixed16");
	test_tower_tips_off_one_plank<fixed16>("fixed16", false);
	test_tower_tips_off_one_plank<fixed16>("fixed16", true);
	test_tower_stands_in_sweep_slide<fixed16>("fixed16");
	test_touching_rounded_slides<fixed16>("fixed16");
	// fixed16's default epsilon is 1/4096 (~0.24 mm) and its sphere crowd still settles
	// up to ~1.8 mm into the walls. The limit is ~12 epsilons, against 27.8 mm on main.
	for (int kind = 0; kind < 3; ++kind)
		test_crowd_stays_out_of_walls<fixed16>("fixed16", kind, 0.003f);
	for (int kind = 0; kind < 3; ++kind)
		test_crowd_stays_out_of_walls<fixed16>("fixed16", kind, 0.015f, contact_mode::speculative);
	test_full_contact_table_keeps_the_wall<fixed16>("fixed16");
	for (int kind = 0; kind < 2; ++kind)
		test_crowd_stays_out_of_manager_walls<fixed16>("fixed16", kind, 0.015f);

	printf("ALL PASSED\n");
	return 0;
}
