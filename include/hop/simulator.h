#pragma once

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <hop/body_flags.h>
#include <hop/collide.h>
#include <hop/force_inline.h>
#include <hop/collision.h>
#include <hop/constraint.h>
#include <hop/manager.h>
#include <hop/math/bounding.h>
#include <hop/math/intersect.h>
#include <hop/math/support.h>
#include <hop/math/project.h>
#include <hop/math/wide.h>
#include <hop/solid.h>
#include <hop/traceables/simple_traceable_adapter.h>
#include <type_traits>
#include <vector>


namespace hop {

enum class integrator_type {
	euler,
	improved,
	heun,
	runge_kutta,
};

// The order the contact solver's sweeps visit contacts in (simulator_config::contact_order).
enum class solver_order {
	// Every contact in turn: Gauss–Seidel, each visit seeing the one before. The
	// default in fixed point, where it is the faster of the two.
	sequential,
	// Contacts are coloured so no two of a colour share a body the solve moves, and a
	// colour's contacts are solved together: in float, 4 or 8 at a time on x86 (see
	// hop/math/wide.h), a rotating pair's manifold in one lane. It converges as the
	// sequential order does. Where the solver is the cost (a deep float pile, many
	// iterations) its solve runs 2-3x faster with AVX2; elsewhere it gains a little or
	// nothing. Its results do not depend on the SIMD width, or on
	// whether there is any, while multiplies and adds are not fused (-ffp-contract=off).
	// The default in floating point.
	coloured,
};

// Simulator settings, gravity among them. Every field carries its default; most scenes
// change only the first group. Hand it to the constructor or to simulator::set_config;
// to change one field, take get_config(), change it and set_config() it back.
// lite::simulator_config holds the same names for the settings lite has.
// Q is the rotation scalar (see simulator<T, Q>): the one field it types is the
// angular-velocity cap, whose default suits the type angular velocity is held in.
template <typename T, typename Q = T> struct simulator_config {
	using tr = scalar_traits<T>;

	// --- The ones people change ---

	// Every body's acceleration but those with no gravity (body_no_gravity, or a zero
	// solid::set_coefficient_of_gravity). Changing it wakes every body.
	vec3<T> gravity { T {}, T {}, -tr::from_milli(9810) };
	// The contact_mode add_solid gives a body still on contact_mode::inherit. A scene
	// that wants one strategy throughout sets it here; mixed scenes set bodies
	// individually (solid::set_contact_mode).
	contact_mode default_contact_mode = contact_mode::sweep_slide;
	// Gauss–Seidel sweeps of the contact solver per tick. Deep sweep_slide stacks need
	// the full count; lowering it is not a speed-up, since an unsettled pile keeps more
	// bodies awake.
	int solver_iterations = 16;
	// The order those sweeps take the contacts in (see solver_order). A different order
	// is a different simulation: changing this changes a scene, not just its speed.
	// coloured in floating point, where it is faster; sequential in fixed point, where
	// it is.
	solver_order contact_order = std::is_floating_point_v<T> ? solver_order::coloured : solver_order::sequential;
	// A body sleeps after deactivate_count consecutive ticks slower than
	// deactivate_speed. Raising the speed or lowering the count sleeps more of a pile,
	// and past a point freezes bodies mid-motion.
	T deactivate_speed = tr::from_milli(200);
	int deactivate_count = 32;
	// Closing speeds along the normal at or below this get no restitution bounce.
	T micro_collision_threshold = tr::one();
	// Rounded-vs-polytope narrowphase: true is the GJK closest-point sweep (correct
	// edge and vertex normals), false the cheaper plane-inflation path (face normals
	// only). Zero-radius polytope pairs always take the cheap path.
	bool accurate_narrowphase = true;
	// Angular continuous collision for fast spinners: a sweep_slide body's frame is
	// split into up to this many fixed-orientation sub-traces, more the faster it
	// spins. 1 is one orientation snapshot per frame.
	int angular_substeps_max = 1;
	// Tip travel per angular substep: N ≈ ceil(|ω|·dt·r_max / clearance).
	T angular_substep_clearance = tr::from_milli(250);
	// How far a rigid joint may open, as a fraction of its own anchor span, before one
	// end is moved to close the excess. A tolerance, not a stiffness: set it past the
	// error normal play leaves. Bounded error is bought with penetration. 0 disables it.
	T joint_projection = tr::one();

	// --- Integration ---

	integrator_type integrator = integrator_type::heun;
	// Scene-wide switch for dynamic rotation. Bodies with zero inverse inertia already
	// skip it; this turns spin off for everything.
	bool angular_integration = true;
	// Distance tolerance of the traces and contact tests. Fixed-point types take it as
	// tr::make_epsilon(bits). speculative_margin and speculative_slop below default to
	// multiples of the default epsilon; set them too when changing it.
	T epsilon = tr::default_epsilon();
	// Blend the normals of several simultaneous colliders into one contact normal.
	bool average_normals = true;

	// --- Per-component clamps (0 disables the angular one) ---

	T max_position_component = tr::default_max_position_component();
	T max_velocity_component = tr::default_max_velocity_component();
	Q max_angular_velocity_component = scalar_traits<Q>::default_max_angular_velocity_component();

	// --- Solver budgets ---

	// Swept sub-steps per body per tick in sweep_slide. Too low lets a fast body in a
	// dense scene slip through geometry it never traced against.
	int max_collision_iterations = 16;
	// Shock-propagation passes after the speculative velocity solve, so a deep pile
	// carries its load to the floor without solver_iterations ≈ depth. 0 disables them.
	int shock_iterations = 2;
	// Speculative position solver iterations per tick. 0 disables it.
	int position_iterations = 8;
	// Fraction of remaining penetration each position iteration removes.
	T position_baumgarte = tr::from_milli(800);
	// Contacts are discovered this far past a speculative body's predicted motion.
	T speculative_margin = tr::default_epsilon() * tr::from_int(8);
	// Penetration tolerated without correction (the resting-jitter band).
	T speculative_slop = tr::default_epsilon();
	// Ceiling in rad/s on how fast a violated angular joint limit winds back in.
	T limit_recovery_max = tr::from_int(16);
};

template <typename T, typename Q> class simulator {
public:
	using tr = scalar_traits<T>;
	using scalar_type = T;   // positions, velocities, masses: needs range
	using rotation_type = Q; // orientation (quat, matrix) and angular velocity: needs fraction bits
	// Both false in hop::lite::simulator, which takes the calls for them and ignores them.
	static constexpr bool has_rotation = true;
	static constexpr bool has_friction = true;
	using solid_class = solid<T, Q>;
	using solid_ptr = std::shared_ptr<solid<T, Q>>; // what add_body gives
	using constraint_ptr = typename constraint<T, Q>::ptr; // what add_spring and the rest give
	using constraint_type = typename constraint<T, Q>::type; // spring, rope or rigid
	using shape_class = shape<T, Q>;
	// Called for each new impact: the body whose motion found it (a), what it hit (b), their
	// closing speed along the normal, and the normal (out of b, toward a).
	using hit_callback = void (*)(void * user, const solid_ptr & a, const solid_ptr & b, T speed, const vec3<T> & normal);

	simulator(const simulator_config<T, Q> & config = {}) {
		set_config(config);
		collisions_.resize(64);
		// Immovable world anchor: the partner for speculative contacts against
		// manager-injected geometry that has no owning solid. solve_id 0 sorts it
		// before every real solid (which start at 1) in the canonical pair order.
		static_world_.set_infinite_mass();
		static_world_.solve_id_ = 0;
	}

	~simulator() = default;

	// Takes effect from the next update. Counts are clamped to their valid range. A new
	// gravity wakes every body, so none sleeps on through it.
	void set_config(const simulator_config<T, Q> & config) {
		const bool new_gravity = config.gravity != config_.gravity;
		config_ = config;
		if (new_gravity)
			for (auto & s : solids_)
				s->activate();
		config_.solver_iterations = std::max(config_.solver_iterations, 1);
		config_.max_collision_iterations = std::max(config_.max_collision_iterations, 1);
		config_.angular_substeps_max = std::max(config_.angular_substeps_max, 1);
		config_.shock_iterations = std::max(config_.shock_iterations, 0);
		config_.position_iterations = std::max(config_.position_iterations, 0);
		config_.joint_projection = std::max(config_.joint_projection, T {});
	}
	const simulator_config<T, Q> & get_config() const { return config_; }

	// Attaching a manager tells it about every solid already added (manager::solid_added),
	// and detaching one tells it they are gone, so the order of set_manager and
	// add_solid doesn't matter.
	void set_manager(manager<T, Q> * m) {
		if (m == manager_)
			return;
		if (manager_) // newest first: the order a manager's own lists hold them, so each removal is at the back
			for (auto it = solids_.rbegin(); it != solids_.rend(); ++it)
				manager_->solid_removed(it->get());
		manager_ = m;
		if (manager_)
			for (auto & s : solids_)
				manager_->solid_added(s.get());
	}
	manager<T, Q> * get_manager() const { return manager_; }

	// Solid management
	void add_solid(solid_ptr s) {
		for (auto & existing : solids_) {
			if (existing == s)
				return;
		}
		solids_.push_back(s);
		s->internal_set_simulator(this);
		s->solve_id_ = next_solve_id_++;  // stable canonical-ordering key (see solid::solve_id_)
		if (s->get_contact_mode() == contact_mode::inherit)
			s->set_contact_mode(config_.default_contact_mode);
		s->activate();
		spacial_collection_.resize(solids_.size());
		pushout_collection_.resize(solids_.size());
		anchors_tick_ = -1; // regather (see find_anchors_in_aa_box)
		if (s->trigger_)
			zones_.push_back({ s.get(), {} });
		if (manager_)
			manager_->solid_added(s.get());
	}

	// Wake whatever was touching s, and what rests on that. For a game that moves or
	// reshapes a solid others may be asleep on: a sleeper does not look at what holds it.
	void wake_touching(const solid<T, Q> * s) {
		for (auto & other : solids_)
			for (int i = 0; i < other->touch_count_; ++i)
				if (other->touches_[i].partner == s) {
					wake_with_load(other.get());
					break;
				}
	}

	void remove_solid(solid_ptr s) {
		// Purge any cached references to this solid from every other body's
		// contact cache so the solver doesn't dereference a dead partner.
		auto * dead = s.get();
		anchors_tick_ = -1; // nor clamp_to_static a dead anchor, if removed mid-tick
		std::vector<solid<T, Q> *> touched;
		for (auto & other : solids_) {
			if (other.get() == dead)
				continue;
			int w = 0;
			for (int r = 0; r < other->touch_count_; ++r) {
				if (other->touches_[r].partner != dead) {
					if (w != r)
						other->touches_[w] = other->touches_[r];
					++w;
				}
			}
			if (w != other->touch_count_)
				touched.push_back(other.get());
			other->touch_count_ = w;
		}
		s->touch_count_ = 0;
		zones_.erase(std::remove_if(zones_.begin(), zones_.end(), [&](const trigger_zone & z) { return z.trigger == dead; }),
		             zones_.end());
		for (auto & z : zones_)
			z.touched.erase(std::remove(z.touched.begin(), z.touched.end(), dead), z.touched.end());
		// A body that was touching it may have been resting on it, and a sleeper would go
		// on resting on nothing; and what rests on that body wakes with it, or holds it
		// where it was (wake_with_load). Woken only now that no slot names the dead body,
		// so that the walk cannot reach it.
		for (auto * other : touched)
			wake_with_load(other);

		if (reporting_collisions_) {
			for (int i = 0; i < num_collisions_; ++i) {
				auto & c = collisions_[i].c;
				// Both, so no listener is told of an impact with one of its bodies gone.
				if (c.collider == dead || c.collidee == dead)
					c.collider = c.collidee = nullptr;
			}
		}

		if (manager_)
			manager_->solid_removed(s.get());
		s->internal_set_simulator(nullptr);
		solids_.erase(std::remove(solids_.begin(), solids_.end(), s), solids_.end());
	}

	const std::vector<solid_ptr> & get_solids() const { return solids_; }

	// The level, as hop::lite::simulator::set_traceable gives it: static geometry, here a static solid
	// holding it (make_traceable), with a lite body's surface. Traces name it traceable_solid().
	// nullptr takes it away. The simulator keeps the pointer: t must outlive it, or be cleared.
	void set_traceable(simple_traceable<T> * t) {
		if (traceable_solid_)
			remove_solid(traceable_solid_);
		traceable_solid_ = nullptr;
		if (!t)
			return;
		auto s = std::make_shared<solid<T, Q>>();
		s->add_shape(std::make_shared<shape<T, Q>>(make_traceable<Q>(t)));
		s->set_infinite_mass();
		s->set_coefficient_of_gravity(T {});
		s->set_material(lite_material());
		add_solid(s);
		traceable_solid_ = std::move(s);
	}
	// The solid set_traceable made, or none: what a trace that met the level gives.
	const solid_ptr & traceable_solid() const { return traceable_solid_; }

	// Traces as hop::lite::simulator's, so a game's build against either. What mover, a solid of the
	// simulator, would meet moving from seg.origin along seg.direction, leaving itself out; or a
	// point, leaving out ignore. The solid met (traceable_solid() for the level), or none; the
	// hit into hit. (A hit on geometry a manager gives, which has no solid, gives none.)
	solid_ptr trace_solid(simple_trace_hit<T> & hit, const solid_ptr & mover, const segment<T> & seg) {
		collision<T, Q> c;
		trace_solid(c, mover.get(), seg);
		return to_trace_hit(hit, c);
	}
	solid_ptr trace_segment(simple_trace_hit<T> & hit, const segment<T> & seg, const solid_ptr & ignore = nullptr) {
		collision<T, Q> c;
		trace_segment(c, seg, default_trace_query, ignore.get());
		return to_trace_hit(hit, c);
	}

private:
	// A hop::lite body's surface: restitution 1, combined by the minimum, and no friction.
	static material<T> lite_material() {
		material<T> m;
		m.restitution = tr::one();
		m.combine = restitution_combine::minimum;
		m.static_friction = m.dynamic_friction = T {};
		return m;
	}
	// A collision as a lite trace's hit, and the solid it met. weak_from_this, as lock() doesn't
	// throw: a build without exceptions needn't bring bad_weak_ptr.
	static solid_ptr to_trace_hit(simple_trace_hit<T> & hit, const collision<T, Q> & c) {
		hit = simple_trace_hit<T> {};
		if (c.time >= tr::one())
			return nullptr;
		hit.hit = true;
		hit.time = c.time;
		hit.normal = c.normal;
		hit.depth = c.depth;
		hit.user_id = c.user_id;
		return c.collider ? c.collider->weak_from_this().lock() : nullptr;
	}

	constraint_ptr add_link(constraint_ptr c, constraint_type type, T rest_length, T stiffness, T damping) {
		if (type == constraint_type::rope && stiffness <= T {})
			rope_defaults(stiffness, damping, c->get_start_solid(), c->get_end_solid());
		c->set_type(type);
		c->set_rest_length(rest_length);
		c->set_spring_constant(stiffness);
		c->set_damping_constant(damping);
		add_constraint(c);
		return c;
	}
	// See add_rope: with m the reduced mass of its ends and ω = 20 rad/s, stiffness ω²·m and
	// damping 2·ζ·ω·m, ζ = 0.1: so the damping is a hundredth of the stiffness. In fixed point
	// the stiffness is held to what T holds (fixed8's ~127: ω² alone doesn't fit), worked out
	// so that no step overflows: ω²/w fits when w·(cap/ω²) ≥ 1, and then ω/w does too.
	static void rope_defaults(T & stiffness, T & damping, const solid<T, Q> * a, const solid<T, Q> * b) {
		const T omega = tr::from_int(20);
		T w = (a ? a->inv_mass_ : T {}) + (b ? b->inv_mass_ : T {});
		if (w <= T {})
			w = tr::one(); // both ends immovable: nothing for it to do
		bool fits = true;
		if constexpr (is_fixed_scalar_v<T>)
			fits = w * (tr::default_max_position_component() / omega / omega) >= tr::one();
		stiffness = fits ? (omega / w) * omega : tr::default_max_position_component();
		damping = stiffness / tr::from_int(100);
	}

public:

	// A body made and added in one call, as hop::lite::simulator::add_body makes one, so a game
	// written for lite builds against a simulator: shape c centred on position, mass ≤ 0 or
	// body_static for an immovable body, body_no_gravity for one gravity doesn't pull, and
	// body_trigger for one that collides with nothing (nor moves). It gets lite's surface
	// too: restitution 1 (set_restitution), combined by the minimum, and no friction; and no
	// inertia, so it doesn't spin. set_material and set_inertia on what it gives change that.
	//
	// A sphere, a box or a capsule along an axis is a shape hop has; a rounded box with more
	// than one half extent (a rounded cube, say) isn't, and gives no body (nullptr).
	//
	// What differs from a lite body: an immovable body given a velocity is moved by it here
	// (a lift); in lite the game moves it, and the velocity is only what bounces off it see.
	solid_ptr add_body(const rounded_box<T> & c, const vec3<T> & position, T mass, uint8_t flags = 0) {
		auto sh = make_shape<T, Q>(c);
		return sh ? add_body(std::move(sh), position, mass, flags) : nullptr;
	}
	// The same of a convex solid, its planes about position. (lite takes one as a sphere.)
	solid_ptr add_body(const convex_solid<T> & cs, const vec3<T> & position, T mass, uint8_t flags = 0) {
		return add_body(std::make_shared<shape<T, Q>>(cs), position, mass, flags);
	}
	// The same of any shape, which only this simulator has.
	solid_ptr add_body(typename shape<T, Q>::ptr sh, const vec3<T> & position, T mass, uint8_t flags = 0) {
		const T zero {};
		auto s = std::make_shared<solid<T, Q>>();
		s->add_shape(std::move(sh));
		s->set_position(position);
		// Immovable is infinite mass and no gravity: gravity would move it (as a lift's velocity).
		const bool immovable = mass <= zero || (flags & (body_static | body_trigger));
		if (immovable)
			s->set_infinite_mass();
		else
			s->set_mass(mass);
		s->set_material(lite_material());
		if (immovable || (flags & body_no_gravity))
			s->set_coefficient_of_gravity(zero);
		if (flags & body_trigger) {
			s->set_collision_scope(0);
			s->set_collide_with_scope(0);
			s->trigger_ = true;
		}
		add_solid(s);
		return s;
	}
	// An immovable box spanning [mins, maxs], as hop::lite::simulator::add_static_box.
	solid_ptr add_static_box(const vec3<T> & mins, const vec3<T> & maxs) {
		rounded_box<T> c;
		vec3<T> centre;
		to_rounded_box(c, centre, aa_box<T>(mins, maxs));
		return add_body(c, centre, T {}, body_static);
	}

	// Links made and added in one call, as hop::lite::simulator makes them: between two bodies'
	// centres, or from one's centre to a fixed point. A spring is the same law in both
	// (stiffness·stretch, plus damping times the ends' relative speed, along the link).
	//
	// A rope is not: lite's is a hard length limit, and hop's a stiff spring that pulls only
	// when stretched. Unless a stiffness is given, it gets the one that sets its ends bouncing
	// on it at 20 rad/s (so a body hanging still on one stretches it g/400, 2.5 cm, and a tick
	// of 1/60 s is a sixth of the swing's period), and a tenth of critical damping: without it
	// a chain of them sways on for good where lite's holds still; with it a fast snap taut
	// still comes back at 3/4 of its speed. Worked out from the masses now: one changed later
	// keeps them. A stiffness given comes with the damping given, none unless one is.
	constraint_ptr add_spring(const solid_ptr & a, const solid_ptr & b, T rest_length, T stiffness, T damping = T {}) {
		return add_link(std::make_shared<constraint<T, Q>>(a, b), constraint_type::spring, rest_length, stiffness, damping);
	}
	constraint_ptr add_anchor_spring(const solid_ptr & a, const vec3<T> & anchor, T rest_length, T stiffness, T damping = T {}) {
		return add_link(std::make_shared<constraint<T, Q>>(a, anchor), constraint_type::spring, rest_length, stiffness, damping);
	}
	constraint_ptr add_rope(const solid_ptr & a, const solid_ptr & b, T length, T stiffness = T {}, T damping = T {}) {
		return add_link(std::make_shared<constraint<T, Q>>(a, b), constraint_type::rope, length, stiffness, damping);
	}
	constraint_ptr add_anchor_rope(const solid_ptr & a, const vec3<T> & anchor, T length, T stiffness = T {}, T damping = T {}) {
		return add_link(std::make_shared<constraint<T, Q>>(a, anchor), constraint_type::rope, length, stiffness, damping);
	}

	// Constraint management
	//
	// Order is a CONTRACT for one thing: joint projection walks constraints as they were
	// added, so a chain must be added parent-before-child (which a ragdoll builder does
	// anyway). Tail-first still bounds every joint, but repairs one joint per tick.
	void add_constraint(constraint_ptr c) {
		for (auto & existing : constraints_) {
			if (existing == c)
				return;
		}
		constraints_.push_back(c);
		c->internal_set_simulator(this);
	}

	void remove_constraint(constraint_ptr c) {
		c->internal_set_simulator(nullptr);
		constraints_.erase(std::remove(constraints_.begin(), constraints_.end(), c), constraints_.end());
	}

	// In the order they were added (see add_constraint).
	const std::vector<constraint_ptr> & get_constraints() const { return constraints_; }

	// Triggers and hits, as hop::lite::simulator's.

	// Did body b touch trigger t (made with body_trigger) during the last update? Tested where
	// b ended the tick, and at each impact a sweep_slide body stopped at on the way; so one that
	// crosses a trigger without stopping in it, within one tick, did not. A body asleep in one
	// touches it still. An immovable body never does: ask overlaps.
	bool touched(const solid_ptr & t, const solid_ptr & b) const {
		for (auto & z : zones_)
			if (z.trigger == t.get())
				return std::find(z.touched.begin(), z.touched.end(), b.get()) != z.touched.end();
		return false;
	}
	// Do bodies a and b overlap (or touch, within epsilon) now? For any two; ignores their
	// flags and scopes.
	bool overlaps(const solid_ptr & a, const solid_ptr & b) const {
		return overlaps_at(a.get(), a->position_, b.get());
	}
	// One callback for the simulator, nullptr for none: called at the end of an update for each
	// new impact in it: each hit faster than micro_collision_threshold, unless the two were
	// already in contact, and a slower one if they hadn't met lately, so not for a body lying on
	// another, nor when it wakes. b is traceable_solid() for the level, and none for geometry a
	// manager gives. It may add and remove bodies.
	void set_hit_callback(hit_callback cb, void * user) {
		hit_cb_ = cb;
		hit_user_ = user;
	}

	// Main update
	void update(T dt, int scope = 0, solid<T, Q> * target = nullptr) {
		num_collisions_ = 0;
		++current_tick_;
		for (auto & z : zones_)
			z.touched.clear();
		if (manager_)
			manager_->pre_update(dt);

		// Build the iteration list. When a target is given we update just that
		// one solid. Otherwise the manager may suggest a spatial-locality
		// iteration order; contract: when non-null, it must contain every solid
		// the simulator should update — anything in solids_ but absent from the
		// order is skipped. With no manager order, iterate solids_ directly.
		const std::vector<solid<T, Q> *> * order =
		    (target == nullptr && manager_) ? manager_->get_iteration_order() : nullptr;
		// The manager's order is a spatial-locality *hint*, not a contract. If a
		// manager desync or a mid-tick add/remove leaves it out of sync with
		// solids_, ignore it for this tick and iterate solids_ directly. A stale
		// order would otherwise skip bodies (release) or dereference a dangling
		// solid pointer (use-after-free) — both far worse than losing locality
		// for one tick.
		if (order && order->size() != solids_.size())
			order = nullptr;

		const size_t num = target ? 1 : (order ? order->size() : solids_.size());
		const bool flip = !target && (current_tick_ & 1);

		// Resolve the solid for iteration index ii (applying the per-tick flip),
		// or nullptr if it should be skipped this tick. Shared by both pipelines.
		auto select = [&](size_t ii) -> solid<T, Q> * {
			size_t i = flip ? num - 1 - ii : ii;
			solid<T, Q> * s = target ? target : (order ? (*order)[i] : solids_[i].get());
			if (!s->active_ || (scope != 0 && (s->scope_ & scope) == 0))
				return nullptr;
			return s;
		};

		// The integrate pass: integrate every body, dispatching on its contact mode. A
		// sweep_slide body resolves and commits its position now (integrate -> sweep
		// -> snap -> slide); a speculative body integrates velocity and discovers
		// contacts at its frame-start position without moving — its position is
		// committed in the commit pass. `any_speculative` records whether the NGS position
		// pass and shock propagation have work to do; a scene with no speculative
		// body skips both.
		bool any_speculative = false;
		// Each integration path accumulates into ext_dv_ (the angular-CCD loop below
		// calls update_solid several times), so it starts the tick at zero — and for
		// every body BEFORE any of them integrates, not one at a time as each comes up.
		// The integrate pass's wake test reads a partner's ext_dv_ to take this tick's gravity back
		// out of the approach. A partner later in the order hasn't integrated yet: its
		// velocity_ is last tick's solved one, so its share of the increment is zero.
		// Reset lazily, it still held last tick's g·dt, which cancelled the caller's own,
		// and the full g·dt read as an impact. The order flips every tick, so in any
		// stack the upper body came first every other tick and woke the one under it —
		// a speculative box pile never slept at all.
		for (size_t ii = 0; ii < num; ++ii) {
			solid<T, Q> * s = select(ii);
			if (!s) continue;
			s->ext_dv_.reset();
			s->ext_dv_unearned_ = tr::one(); // until the sweep proves travel; see update_solid
			if (!s->woke_seen_) {
				s->woke_seen_ = true;
				s->woke_tick_ = current_tick_;
			}
		}
		for (size_t ii = 0; ii < num; ++ii) {
			solid<T, Q> * s = select(ii);
			if (!s) continue;
			if (manager_) manager_->pre_update(s, dt);
			if (s->uses_speculative_solve()) {
				any_speculative = true;
				integrate_and_discover(s, dt);
			} else {
				int nsub = angular_substeps(s, dt);
				if (nsub == 1) {
					update_solid(s, dt); // the common, bit-identical path
				} else {
					// Angular CCD: re-run the integrate+trace at dt/N, so the body is
					// traced at N interpolated orientations. update_solid clears force_
					// and torque_ each call (and integrate_angular clears torque_), so
					// re-apply the frame's external force/torque before each sub-step —
					// each then acts over dt/N and they sum to the full-frame impulse.
					// Gravity, drag, and constraints recompute per sub-step already.
					const vec3<T> ext_force = s->force_;
					const vec3<T> ext_torque = s->torque_;
					const T sub = dt / tr::from_int(nsub);
					for (int k = 0; k < nsub && s->active_; ++k) {
						if (k > 0) {
							s->force_ = ext_force;
							s->torque_ = ext_torque;
						}
						update_solid(s, sub, /*whole_tick*/ false);
					}
				}
				if (manager_) manager_->post_update(s, dt);
			}
		}

		// A sweep_slide contact was found where the partner stood then, and a partner that
		// swept later may have left. Expire a pair that has opened past slop and isn't
		// closing, so the solve doesn't hold the two together and their next hit is new.
		for (size_t ii = 0; ii < num; ++ii) {
			solid<T, Q> * s = select(ii);
			if (!s || s->uses_speculative_solve()) continue;
			for (int i = 0; i < s->touch_count_; ++i) {
				auto & slot = s->touches_[i];
				if (slot.last_tick != current_tick_ || slot.point_count == 0) continue;
				const auto & pt = slot.points[0];
				solid<T, Q> * partner = slot.partner;
				vec3<T> moved;
				sub(moved, s->position_, partner->position_);
				sub(moved, slot.offset);
				if (pt.separation + dot(moved, slot.normal) <= config_.speculative_slop)
					continue;
				// Surface velocities at the contact, so a spinning body's tip counts.
				vec3<T> v_self, v_partner, r_partner, spin;
				cross(spin, s->angular_velocity_, pt.lever);
				add(v_self, s->velocity_, spin);
				sub(r_partner, pt.impact, partner->position_);
				cross(spin, partner->angular_velocity_, r_partner);
				add(v_partner, partner->velocity_, spin);
				sub(v_self, v_partner);
				if (dot(v_self, slot.normal) >= T {})
					slot.last_tick = -1;
			}
		}

		// Global velocity solve over the touched-pair graph: stacking force
		// propagates here and impulses are exchanged at each body's real mass —
		// including between a sweep_slide body and speculative bodies, so a
		// sweep_slide character is pushed by speculative balls normally. The target
		// is unified (see solve_contacts); the flag gates only its speculative-only
		// shock-propagation phase.
		solve_contacts(dt, any_speculative);

		if (any_speculative) {
			// Remove residual penetration the velocity solve leaves under load as a
			// pseudo-position correction (no velocity change → no energy added). Acts
			// on speculative bodies only — sweep_slide bodies placed themselves in
			// the integrate pass — so a speculative body takes the whole correction against a
			// sweep_slide partner. commit_solid folds the correction into the move.
			correct_positions();
		}
		// ...and then the one thing that pass cannot do: close a joint whose ends are both
		// held. Outside the any_speculative gate on purpose — the integrate pass skips sleeping bodies,
		// so an all-asleep scene never sets the flag, and waking a rig that went quiet
		// stretched is the one useful thing to do there. Nothing is written in that case:
		// a body that can take a correction is a body that integrated.
		project_joints();
		if (any_speculative) {
			// The commit pass: commit each speculative body's position; sweep_slide bodies
			// already committed (and ran post_update) in the integrate pass.
			for (size_t ii = 0; ii < num; ++ii) {
				solid<T, Q> * s = select(ii);
				if (!s || !s->uses_speculative_solve()) continue;
				commit_solid(s, dt);
				if (manager_) manager_->post_update(s, dt);
			}
		}

		if (!zones_.empty())
			touch_zones();
		report_collisions();
		if (manager_)
			manager_->post_update(dt);
	}

private:
	// whole_tick: does this call span the entire tick? ext_dv_unearned_ records the share
	// of ext_dv_ the body has NOT earned by travelling, and ext_dv_ spans the tick — so
	// only a call that owns the whole tick can measure that share. The
	// angular-CCD loop calls this N times at dt/N and keeps sub-stepping AFTER a contact
	// is recorded, adding increments and motion no single sub-step's fraction accounts
	// for; crediting there injects energy (float grows unboundedly, 2.5x over 425 bounces).
	// Those bodies leave the share at 1 and pay the full, conservative subtraction.
	// Crediting them properly needs the integrate pass to accumulate the earned increment itself.
	void update_solid(solid<T, Q> * body, T dt, bool whole_tick = true);
	// sweep_slide: the contacts a body rests on where its sweep left it, one clipped
	// manifold per partner (see the definition).
	void rest_contacts(solid<T, Q> * body, const vec3<T> & at);
	// Speculative path (contact_mode::speculative). The integrate pass integrates velocity and
	// discovers contacts without moving the body; the commit pass commits the position from
	// the solved velocity and handles deactivation.
	void integrate_and_discover(solid<T, Q> * body, T dt);
	void commit_solid(solid<T, Q> * body, T dt);
	static bool surrounds(const contact_point<T> * points, int count, const vec3<T> & middle, const vec3<T> & normal);
	// Adds a body's core (core_point_id) to the points it was found to have against a
	// partner, if this tick's motion could put its middle through that partner.
	void add_core_point(contact_point<T> * points, int & count, const solid<T, Q> * body, solid<T, Q> * partner,
	                    const vec3<T> & middle, const vec3<T> & delta, const collision<T, Q> & col,
	                    const trace_query & query) const;
	// Dynamic rotation step: integrate angular_velocity from torque/inertia and
	// orientation from angular_velocity. Exact no-op for the default body
	// (inv_inertia == 0). Called in the integrate pass by both contact modes, after the linear
	// integration.
	void integrate_angular(solid<T, Q> * body, T dt);
	// The integrate pass's tail, shared by update_solid and integrate_and_discover: cap and store the
	// integrated velocity v (capped in place), record what external acceleration added
	// (measured after the cap, so it is the real change; solve_contacts subtracts it
	// back out of its restitution target), then spin the body and refresh its
	// world_bound_ and manager entry so the broad phase that follows sees the new pose.
	HOP_FORCE_INLINE void store_integrated_velocity(solid<T, Q> * body, vec3<T> & v, T dt) {
		cap_vec3(v, config_.max_velocity_component);
		accumulate_ext_dv(body, v);
		body->velocity_.set(v);
		body->clear_force();
		integrate_angular(body, dt);
		if (manager_)
			manager_->intra_update(body, dt);
	}
	// Iterative non-linear Gauss–Seidel position solver (speculative pipeline):
	// removes residual penetration as a pseudo-position correction, re-deriving
	// each contact's separation from the running correction so multi-contact
	// corrections converge instead of summing. Velocity is never touched.
	void correct_positions();
	// This tick's pseudo-rotation as a real quaternion, false when there is none worth
	// applying. Shared so the commit and the pass that predicts it cannot drift apart.
	bool correction_quat(const solid<T, Q> * s, quat<Q> & dq) const;
	// Moves one end of an over-stretched rigid joint by the excess, after
	// correct_positions and into the same correction. See simulator_config::joint_projection.
	void project_joints();
	// Shared deactivation/sleep logic: given the body's about-to-be-committed
	// position, decide whether it qualifies to sleep this tick. Used by both the
	// default and speculative pipelines.
	void try_deactivate(solid<T, Q> * body, const vec3<T> & new_pos, T dt);
	bool joints_allow_sleep(const solid<T, Q> * s) const;
	void sleep_with_partners(solid<T, Q> * s);

public:
	// The one "is this body at rest?" test, asked by both the sleep decision
	// (try_deactivate) and the solver's wake decision (solve_contacts). Both must
	// phrase it the same way: were sleep to bound length(ω) and wake each axis of ω
	// against the same number, ω = (0.15, 0.15, 0.15) would be still to one and moving
	// to the other, and a body could fall asleep holding a spin nothing would wake it
	// to shed.
	//
	// disp is the body's translation over one tick, so a caller holding a velocity
	// passes v · dt. deactivate_speed is a speed, so the displacement it permits
	// scales with dt. Comparing a raw displacement against deactivate_speed directly
	// would make the effective velocity threshold 1/dt times too large — at dt = 16 ms
	// a body drifting at ~12 m/s would count as "still" and could be frozen in mid-air
	// the instant it brushed a neighbour (the classic "ball hanging in the air").
	bool at_rest(const solid<T, Q> * s, const vec3<T> & disp, const vec3<Q> & w, T dt) const {
		const T deactivate_disp = config_.deactivate_speed * dt;
		if (tr::abs(disp.x) >= deactivate_disp || tr::abs(disp.y) >= deactivate_disp ||
		    tr::abs(disp.z) >= deactivate_disp)
			return false;
		// Spin is judged by magnitude: three axes at 0.15 rad/s is one body turning at
		// 0.26 rad/s, and no per-axis reading of it says so. A dynamically-spinning
		// body must not sleep while it is still turning, even if its center
		// isn't translating — otherwise a freely spinning solid would freeze
		// mid-rotation. Kinematic-carry bodies (inv_inertia == 0, game-driven) are
		// unaffected: their ω never keeps them awake here.
		return !s->rotates_dynamically() || length(w) < scalar_cast<Q>(config_.deactivate_speed);
	}

	// Find solids in box. collide_with_bits filters the result to solids whose
	// collision_scope shares a bit with it (the same test trace_segment applies); -1,
	// the default, reports every overlap. Filtering inside the broad phase rather than
	// in the caller afterwards keeps solids the caller would discard from consuming
	// slots in its fixed-capacity result buffer. See manager::find_solids_in_aa_box.
	int find_solids_in_aa_box(const aa_box<T> & box, solid<T, Q> * solids[], int max_solids,
	                          int collide_with_bits = -1) const {
		aa_box<T> expanded(box);
		grow(expanded, config_.epsilon);

		int amount = -1;
		if (manager_) {
			amount = manager_->find_solids_in_aa_box(expanded, solids, max_solids, collide_with_bits);
			// A manager reports in whatever order its structure walks (bvh_manager: the
			// tree's depth-first leaf order), and the contacts a body finds are
			// order-dependent. That order is a function of the tree's topology, which is a
			// function of when it was last rebuilt, so without this one rebuild_dynamic()
			// between two ticks was a different simulation. Sort by solve_id_, the order the
			// scan below reports in, so a manager decides what is found and never in what
			// order. Insertion sort: a few to a few dozen candidates, nearly always.
			const int n = amount < max_solids ? amount : max_solids;
			for (int i = 1; i < n; ++i) {
				solid<T, Q> * s = solids[i];
				int j = i;
				for (; j > 0 && solids[j - 1]->solve_id_ > s->solve_id_; --j)
					solids[j] = solids[j - 1];
				solids[j] = s;
			}
		}

		if (amount == -1) {
			amount = 0;
			for (auto & s : solids_) {
				// -1 means "no filter", not "all bits": a bitwise test against it would
				// drop scope-0 solids, which the unfiltered scan has always reported.
				if (collide_with_bits != -1 && (collide_with_bits & s->collision_scope_) == 0)
					continue;
				if (test_intersection(expanded, s->world_bound_)) {
					if (amount < max_solids)
						solids[amount] = s.get();
					amount++;
				}
			}
		}
		if (amount > max_solids)
			amount = max_solids;
		return amount;
	}

	// Trace / test
	// `query` picks what the trace meets: its collide_with_bits filter whole solids by
	// collision_scope, and the whole query reaches every traceable (see trace_query.h).
	// `seg` must be in_trace_range (segment.h): clip "infinite" rays to the world bounds.
	// hop doesn't clip for you, since time is a fraction of the segment you passed.
	void trace_segment(collision<T, Q> & result,
	                   const segment<T> & seg,
	                   const trace_query & query = default_trace_query,
	                   solid<T, Q> * ignore = nullptr);
	void trace_solid(collision<T, Q> & result, solid<T, Q> * s, const segment<T> & seg,
	                 const trace_query & query = default_trace_query) {
		trace_solid(result, s, seg, query, config_.average_normals);
	}
	// average_normals overrides the config for this query alone.
	void trace_solid(collision<T, Q> & result, solid<T, Q> * s, const segment<T> & seg, const trace_query & query,
	                 bool average_normals);
	void test_segment(collision<T, Q> & result, const segment<T> & seg, solid<T, Q> * s,
	                  const trace_query & query = default_trace_query) {
		hop::test_segment(result, seg, s, config_.epsilon, query);
	}
	// Sweep s1 along seg against s2 alone: the narrowphase for one pair, with the
	// simulator's epsilon and narrowphase accuracy. The full set of knobs (margin,
	// intra_merge, speculative discovery, extra contacts) stays on hop::test_solid.
	void test_solid(collision<T, Q> & result, solid<T, Q> * s1, const segment<T> & seg, solid<T, Q> * s2,
	                const trace_query & query = default_trace_query) {
		hop::test_solid(result, s1, seg, s2, config_.epsilon, T {}, config_.accurate_narrowphase, intra_merge::average,
		                false, query);
	}

	int count_active_solids() const {
		int n = 0;
		for (auto & s : solids_)
			if (s->active_)
				n++;
		return n;
	}

private:
	// A trigger, and what touched it during the last update.
	struct trigger_zone {
		solid<T, Q> * trigger;
		std::vector<solid<T, Q> *> touched;
	};
	bool overlaps_at(solid<T, Q> * a, const vec3<T> & at, solid<T, Q> * b) const {
		collision<T, Q> c;
		segment<T> still;
		still.origin = at;
		hop::test_solid(c, a, still, b, config_.epsilon, config_.epsilon, config_.accurate_narrowphase, intra_merge::deepest);
		return c.time <= T {} || capsules_cross(a, at, b, config_.epsilon);
	}
	// Notes that s, at `at`, touches z, if it does.
	void touch(trigger_zone & z, solid<T, Q> * s, const vec3<T> & at) {
		if (std::find(z.touched.begin(), z.touched.end(), s) == z.touched.end() && overlaps_at(s, at, z.trigger))
			z.touched.push_back(s);
	}
	// s stopped at `at` on its way through a tick.
	void touch_zones_at(solid<T, Q> * s, const vec3<T> & at) {
		if (s->has_infinite_mass())
			return;
		for (auto & z : zones_)
			touch(z, s, at);
	}
	// Where every body, awake or not, ended the tick.
	void touch_zones() {
		for (auto & z : zones_) {
			const int n = find_solids_in_aa_box(z.trigger->world_bound_, spacial_collection_.data(),
			                                    static_cast<int>(spacial_collection_.size()));
			for (int i = 0; i < n; ++i) {
				solid<T, Q> * s = spacial_collection_[i];
				if (!s->has_infinite_mass())
					touch(z, s, s->position_);
			}
		}
	}

	// Speculative contact discovery for one pair: test_solid swept with the
	// speculative margin shell (see hop::test_solid's `discovery`).
	void discovery_test(collision<T, Q> & result, solid<T, Q> * s1, const segment<T> & seg, solid<T, Q> * s2,
	                    const trace_query & query, contact_list<T, Q> * extras = nullptr) {
		hop::test_solid(result, s1, seg, s2, config_.epsilon, config_.speculative_margin, config_.accurate_narrowphase,
		                intra_merge::average, true, query, extras);
	}

	// A spin slowed till no component is over ±value, about the same axis: cut component by
	// component it would turn toward an axis the body is harder to spin about, and a thin
	// plate gains energy by it.
	static void cap_spin(vec3<Q> & w, Q value) {
		using qr = scalar_traits<Q>;
		const Q top = qr::max_val(qr::abs(w.x), qr::max_val(qr::abs(w.y), qr::abs(w.z)));
		if (top > value)
			mul(w, value / top);
	}

	// Each component of v clamped to ±value.
	static void cap_vec3(vec3<T> & v, T value) {
		v.x = tr::cap(v.x, value);
		v.y = tr::cap(v.y, value);
		v.z = tr::cap(v.z, value);
	}

	// Extra broad-phase reach for a spinning body. A surface point can sweep
	// |ω|·dt·r past the body's resting bound within one per-frame orientation
	// snapshot, so a fast spinner would miss contacts its swept surface should find.
	// r is world_bound_'s max half-extent. Zero for a non-spinning body.
	T spin_broadphase_reach(const solid<T, Q> * s, T dt) const {
		// Hot path: runs for every solid every step. The common case is a non-spinning
		// body (ω == 0), so test that with a cheap dot product and skip the sqrt — only
		// an actual spinner pays for length().
		const vec3<Q> & w = s->angular_velocity_;
		if (is_zero(w) || dot(w, w) <= Q {})
			return T {};
		Q sp = length(w);
		const aa_box<T> & b = s->world_bound_;
		T hx = (b.maxs.x - b.mins.x) * tr::half();
		T hy = (b.maxs.y - b.mins.y) * tr::half();
		T hz = (b.maxs.z - b.mins.z) * tr::half();
		T r = tr::max_val(hx, tr::max_val(hy, hz));
		return mul_as<T>(sp, dt) * r;
	}

	// How many fixed-orientation sub-traces to split a frame into so a fast spinner
	// doesn't step angularly over a thin obstacle. 1 (no subdivision) unless the
	// feature is enabled (angular_substeps_max > 1) and the body actually spins
	// far enough this frame. spin_broadphase_reach is the tip's swept distance |ω|·dt·r;
	// one substep per clearance-length of that, capped. Deterministic (fixed-point
	// compare + reciprocal + to_int), so fixed16 replays identically.
	int angular_substeps(const solid<T, Q> * s, T dt) const {
		if (config_.angular_substeps_max <= 1 || !s->rotates_dynamically())
			return 1;
		T reach = spin_broadphase_reach(s, dt);
		if (reach <= config_.angular_substep_clearance)
			return 1;
		int n = 1 + tr::to_int(reach / config_.angular_substep_clearance);
		return n < config_.angular_substeps_max ? n : config_.angular_substeps_max;
	}

	void calculate_epsilon_offset(vec3<T> & result, const vec3<T> & direction) const {
		T len = length(direction);
		if (len > config_.epsilon) {
			result.x = (-direction.x / len) * config_.epsilon;
			result.y = (-direction.y / len) * config_.epsilon;
			result.z = (-direction.z / len) * config_.epsilon;
		} else {
			result.reset();
		}
	}

	// Whether every component of v is inside (-config_.epsilon, config_.epsilon).
	bool too_small(const vec3<T> & v) const {
		const T epsilon = config_.epsilon;
		T x = v.x, y = v.y, z = v.z;
		return x < epsilon && x > -epsilon && y < epsilon && y > -epsilon && z < epsilon && z > -epsilon;
	}

	void report_collisions();
	void trace_segment_with_current_spacials(collision<T, Q> & result,
	                                         const segment<T> & seg,
	                                         const trace_query & query,
	                                         solid<T, Q> * ignore);
	void trace_solid_with_current_spacials(collision<T, Q> & result,
	                                       solid<T, Q> * s,
	                                       const segment<T> & seg,
	                                       const trace_query & query,
	                                       bool average_normals, solid<T, Q> * ignore = nullptr,
	                                       solid<T, Q> * ignore2 = nullptr);

	void constraint_link(vec3<T> & result, solid<T, Q> * s, const vec3<T> & solid_pos, const vec3<T> & solid_vel);
	// Force one active constraint exerts on `s` at the given trial pos/vel, plus the
	// world-space lever arm from s's center to its anchor. Returns false if `s` is
	// not an active endpoint of `c`. Shared by constraint_link (linear) and the
	// anchor torque (angular).
	bool constraint_force_on(constraint<T, Q> * c, solid<T, Q> * s, const vec3<T> & solid_pos,
	                         const vec3<T> & solid_vel, vec3<T> & force, vec3<T> & lever);
	// Sum τ = r × F over s's off-center constraint anchors into s->torque_.
	void accumulate_constraint_torque(solid<T, Q> * s);
	// World lever arm from s's center to a local anchor (orientation-rotated).
	void anchor_lever(vec3<T> & out, const solid<T, Q> * s, const vec3<T> & local_anchor) {
		if (!s->oriented_)
			out.set(local_anchor); // the identity's product, exactly, without its nine multiplies
		else
			mul(out, s->orientation_, local_anchor);
	}
	// Rigid-body velocity of the point at world lever `lever` on s: body_vel + ω×lever.
	void anchor_velocity(vec3<T> & out, const solid<T, Q> * s, const vec3<T> & body_vel, const vec3<T> & lever) {
		if (is_zero(s->angular_velocity_)) {
			out.set(body_vel); // ω×lever is zero: a body that isn't turning
			return;
		}
		cross(out, s->angular_velocity_, lever);
		add(out, body_vel);
	}
	void update_acceleration(vec3<T> & result, solid<T, Q> * s, const vec3<T> & x, const vec3<T> & v);

	// Record the velocity an integration step added from external acceleration, for the
	// restitution reference in solve_contacts.
	void accumulate_ext_dv(solid<T, Q> * s, const vec3<T> & new_v);

	// Insert or refresh a partner's slot in s's persistent touch cache, storing this
	// tick's freshly-generated MANIFOLD (`pts`, `count` points) in it. Points are
	// matched to last tick's by feature ID and inherit their accum_n / accum_t for
	// warm-starting; an ID that is new starts at zero. Nothing geometric is carried
	// across — the manifold is regenerated every tick, so there is no cached point to
	// go stale under rotation. When the cache is full and the
	// partner is new, evict the slot contributing least to gravity-aligned support
	// (smallest dot(n, -g)), tie-breaking by oldest last_tick.
	typename solid<T, Q>::touch * add_or_refresh_manifold(uint32_t surface, solid<T, Q> * s,
	                                                   solid<T, Q> * partner,
	                                                   const contact_point<T> * pts,
	                                                   int count,
	                                                   const vec3<T> & swept_center);
	// Find an existing cache slot for (s, partner) or nullptr.
	// The first slot `s` holds for `partner`, whichever surface.
	typename solid<T, Q>::touch * find_touch(solid<T, Q> * s, solid<T, Q> * partner);
	typename solid<T, Q>::touch * find_touch(solid<T, Q> * s, solid<T, Q> * partner, uint32_t surface);
	// The slot key for a contact against `partner` with normal `n`: the key of a slot not
	// yet refreshed this tick whose normal matches (it keeps its warm start if it was
	// refreshed last tick), else a lapsed slot's, else one no slot for `partner` uses.
	uint32_t surface_key(solid<T, Q> * s, solid<T, Q> * partner, const vec3<T> & n) const;
	// Queue a new contact for report_collisions, if anyone listens for it, and once per pair per
	// tick: both bodies of an awake pair find it, and each record already reaches both listeners.
	void record_collision(solid<T, Q> * self, collision<T, Q> & c) {
		solid<T, Q> * partner = c.collider;
		const bool hit = new_impact(self, c);
		if (!hit && self->collision_callback_ == nullptr && (!partner || partner->collision_callback_ == nullptr))
			return;
		// Queued already only if both are in some record of this tick's: seldom, so the many
		// that land on one floor at once needn't each search them all.
		if (partner && self->queued_tick_ == current_tick_ && partner->queued_tick_ == current_tick_)
			for (int i = 0; i < num_collisions_; ++i) {
				const auto & r = collisions_[i].c;
				if ((r.collidee == self && r.collider == partner) || (r.collidee == partner && r.collider == self))
					return;
			}
		self->queued_tick_ = current_tick_;
		if (partner)
			partner->queued_tick_ = current_tick_;
		c.collidee = self;
		if (num_collisions_ == static_cast<int>(collisions_.size()))
			collisions_.resize(collisions_.size() * 2);
		collisions_[num_collisions_].c.set(c);
		collisions_[num_collisions_++].hit = hit;
	}
	// Is a contact s found, not sustained, an impact for the hit callback? One fast enough to
	// bounce is (c.velocity less this tick's own gravity, which a body at rest has too). A slow
	// one is only if the two hadn't met lately: a body at rest may miss a tick of what it rests
	// on, in a coarse T above all, and one that wakes meets everything it slept on afresh.
	bool new_impact(solid<T, Q> * s, const collision<T, Q> & c) {
		if (!hit_cb_)
			return false;
		solid<T, Q> * partner = c.collider;
		vec3<T> v(c.velocity);
		sub(v, s->ext_dv_);
		if (partner)
			add(v, partner->ext_dv_);
		if (-dot(v, c.normal) > config_.micro_collision_threshold)
			return true;
		constexpr int lately = 32; // ticks
		const auto met = [&](solid<T, Q> * a, solid<T, Q> * b) {
			const auto * slot = find_touch(a, b);
			return slot && (current_tick_ - slot->last_tick <= lately || current_tick_ - a->woke_tick_ <= lately ||
			                current_tick_ - b->woke_tick_ <= lately);
		};
		return !(met(s, partner ? partner : &static_world_) || (partner && met(partner, s)));
	}

	// has_speculative gates the speculative-only shock-propagation phase (true when
	// any body resolved this tick uses the speculative solve).
	void solve_contacts(T dt, bool has_speculative);

	// Rigid joints. Rebuild the per-tick row for every constraint<T, Q> of
	// type::rigid (solver body indices, lever arms, and the 3x3 effective mass), then
	// one Gauss-Seidel visit per row, interleaved with the contact sweeps so a pinned
	// limb whose parent rests on a floor solves against that floor instead of fighting
	// it. correct_positions runs the matching position pass.
	void build_joint_rows(int nsolids, T dt);
	void solve_joints();

	void integration_step(solid<T, Q> * s,
	                      const vec3<T> & x,
	                      const vec3<T> & v,
	                      const vec3<T> & dx,
	                      const vec3<T> & dv,
	                      T dt,
	                      vec3<T> & result_x,
	                      vec3<T> & result_v);

	simulator_config<T, Q> config_;
	// Set by trace_solid_with_current_spacials: the un-blended normal of the
	// contact's first collider (c.collider). When average_normals blends several
	// colliders into c.normal, this still carries c.collider's true normal, which
	// the contact solver needs to avoid the settling drift (see update_solid).
	vec3<T> solid_trace_pair_normal_;
	struct queued_collision {
		collision<T, Q> c;
		bool hit = false; // one for the hit callback too
	};
	std::vector<queued_collision> collisions_;
	int num_collisions_ = 0;
	hit_callback hit_cb_ = nullptr; // set_hit_callback's
	void * hit_user_ = nullptr;
	std::vector<trigger_zone> zones_; // the solids with trigger_ set
	std::vector<solid_ptr> solids_;
	solid_ptr traceable_solid_; // set_traceable's
	std::vector<constraint_ptr> constraints_;
	std::vector<solid<T, Q> *> spacial_collection_;
	int num_spacial_collection_ = 0;

	// The infinite-mass solids, in solids_ (= solve_id) order, gathered at most once a
	// tick and only by a tick that needs them (see find_anchors_in_aa_box), and again
	// after an add or a remove, which a manager's post_update may make between commits.
	std::vector<solid<T, Q> *> anchors_;
	int anchors_tick_ = -1;
	// Up to this many, a scan of anchors_ beats a broad-phase query, which walks the
	// manager's dynamic tree too only for clamp_to_static to discard everything in it.
	static constexpr int anchor_scan_limit = 32;

	// find_solids_in_aa_box for a caller that keeps only infinite-mass solids. Same
	// solids in the same order as filtering that query's result, so long as no solid's
	// mass changes mid-tick: one that becomes infinite after the gather is not an anchor
	// here until the next tick (a caller still re-tests inv_mass_ for the other way).
	int find_anchors_in_aa_box(const aa_box<T> & box, solid<T, Q> * solids[], int max_solids) {
		if (anchors_tick_ != current_tick_) {
			anchors_tick_ = current_tick_;
			anchors_.clear();
			for (auto & s : solids_)
				if (s->inv_mass_ <= T {} && !s->get_shapes().empty())
					anchors_.push_back(s.get());
		}
		if (manager_ && static_cast<int>(anchors_.size()) > anchor_scan_limit)
			return find_solids_in_aa_box(box, solids, max_solids);
		aa_box<T> expanded(box); // as find_solids_in_aa_box expands it
		grow(expanded, config_.epsilon);
		int amount = 0;
		for (auto * s : anchors_)
			if (amount < max_solids && test_intersection(expanded, s->world_bound_))
				solids[amount++] = s;
		return amount;
	}

	// Speculative commit: move `body` from `from` toward `to` against immovable
	// solids and the manager's static geometry only, sliding along what it meets the
	// way sweep_slide does, and remove the velocity into each surface it is stopped by.
	// A surface the body starts inside is the position pass's to push it out of, so it
	// does not stop the move — the move just may not go deeper into it. Dynamic
	// partners are the solve's business, not this clamp's. `to` comes back as the
	// committed position.
	void clamp_to_static(solid<T, Q> * body, const vec3<T> & from, vec3<T> & to) {
		const T zero = T {};
		const T one = tr::one();
		vec3<T> rem;
		sub(rem, to, from);
		// One gather covers every sub-sweep: sliding only shortens the remaining move.
		aa_box<T> box(body->world_bound_);
		sub(box, body->position_);
		add(box, from);
		const T m = tr::max_val(tr::abs(rem.x), tr::max_val(tr::abs(rem.y), tr::abs(rem.z))) + config_.epsilon;
		grow(box, m);
		num_spacial_collection_ =
		    find_anchors_in_aa_box(box, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));
		const int bits = body->collide_with_scope_;
		const trace_query query {bits};

		auto stop_into = [&](const vec3<T> & n) { // remove the velocity into n
			const T vn = dot(body->velocity_, n);
			if (vn < zero) {
				vec3<T> cut;
				mul(cut, n, vn);
				sub(body->velocity_, cut);
			}
		};
		// Every plane met so far; the remaining move is clipped against all of them, and
		// stops if it can't satisfy them all (as update_solid's slide does).
		constexpr int max_planes = 5;
		vec3<T> planes[max_planes];
		int num_planes = 0;
		auto add_plane = [&](const vec3<T> & n, bool stop) -> bool {
			if (num_planes == max_planes)
				return false;
			planes[num_planes++] = n;
			const T dn = dot(rem, n);
			if (dn < zero) {
				vec3<T> cut;
				mul(cut, n, dn);
				sub(rem, cut);
			}
			if (stop)
				stop_into(n);
			for (int j = 0; j < num_planes - 1; ++j)
				if (dot(rem, planes[j]) < -config_.epsilon)
					return false;
			return true;
		};

		vec3<T> pos(from);
		for (int iter = 0; iter < max_planes && !too_small(rem); ++iter) {
			segment<T> path;
			vec3<T> end;
			add(end, pos, rem);
			path.set_start_end(pos, end);
			collision<T, Q> best, col;
			best.time = one;
			bool clipped = false, blocked = false;
			auto consider = [&](const collision<T, Q> & c) {
				if (c.time >= one && c.depth <= zero)
					return;
				if (c.started_inside || c.depth > zero) {
					if (dot(rem, c.normal) < zero) { // heading deeper in
						clipped = true;
						if (!add_plane(c.normal, true))
							blocked = true;
					}
				} else if (c.time < best.time) {
					best = c;
				}
			};
			for (int i = 0; i < num_spacial_collection_ && !blocked; ++i) {
				solid<T, Q> * s2 = spacial_collection_[i];
				if (s2 == body || s2->inv_mass_ > zero || (bits & s2->collision_scope_) == 0)
					continue;
				if (!body->should_collide(s2) || !s2->should_collide(body))
					continue;
				col.reset();
				col.time = one;
				test_solid(col, body, path, s2, query);
				consider(col);
			}
			if (manager_ && !blocked) {
				col.reset();
				manager_->trace_solid(&col, 1, body, path, query, zero);
				consider(col);
			}
			if (blocked) {
				rem.reset();
				break;
			}
			if (clipped)
				continue; // re-sweep the move with its inward part removed
			if (best.time >= one) {
				add(pos, rem);
				rem.reset();
				break;
			}
			// Stop epsilon short of the hit and slide the rest along it.
			vec3<T> back, left;
			calculate_epsilon_offset(back, rem);
			mul(left, rem, one - best.time);
			add(pos, best.point, back);
			rem = left;
			if (!add_plane(best.normal, false)) {
				rem.reset();
				break;
			}
		}
		to = pos;
	}

	// Scratch gather for traced_push when it moves a partner, so the mover's own
	// spacial_collection_ survives for the rest of its sweep. Sized with it in add_solid.
	std::vector<solid<T, Q> *> pushout_collection_;

	// Move `mover` from `pos` by `delta`, but only as far as a trace allows — the
	// frame-start push-out used to teleport both bodies, which shoves a partner into
	// whatever is behind it (a wall, in a crowd). `ignore` is the body being separated
	// from: the trace starts inside it, and a convex reports an inside start whatever the
	// heading. `own_gather` gathers around the mover first, since a partner's far side
	// isn't covered by the current mover's spacials. Returns the fraction of `delta` it
	// moved: one when nothing was in the way, zero when blocked from the start (as a
	// partner already overlapping a third body always is; the mover is taken out of both).
	T traced_push(solid<T, Q> * mover, vec3<T> & pos, const vec3<T> & delta, bool own_gather, solid<T, Q> * ignore) {
		segment<T> seg;
		vec3<T> end;
		add(end, pos, delta);
		seg.set_start_end(pos, end);
		collision<T, Q> pc;
		const vec3<T> saved_normal(solid_trace_pair_normal_);
		if (own_gather) {
			std::swap(spacial_collection_, pushout_collection_);
			const int saved = num_spacial_collection_;
			aa_box<T> box(mover->world_bound_);
			sub(box, mover->position_);
			add(box, pos);
			T m = length(delta) + config_.epsilon;
			grow(box, m);
			num_spacial_collection_ =
			    find_solids_in_aa_box(box, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));
			trace_solid_with_current_spacials(pc, mover, seg, trace_query {mover->collide_with_scope_}, false, ignore);
			std::swap(spacial_collection_, pushout_collection_);
			num_spacial_collection_ = saved;
		} else {
			trace_solid_with_current_spacials(pc, mover, seg, trace_query {mover->collide_with_scope_}, false, ignore);
		}
		solid_trace_pair_normal_ = saved_normal; // the caller holds a reference to it
		if (pc.time >= tr::one()) {
			pos.set(end);
			return tr::one();
		}
		if (pc.time > T {}) {
			vec3<T> off;
			calculate_epsilon_offset(off, delta);
			add(pos, pc.point, off);
			return pc.time;
		}
		// Blocked from the start because the mover is inside a third body too: a body in a
		// corner, pushed out of the floor while it is also in the wall. Staying put left it
		// in both, a spinning one turning deeper into them tick after tick, until it was far
		// enough in that the nearest way out was the wall's far side. Take it out of both
		// at once, traced past both: the push, and what it leaves of the third body's overlap.
		// (What it leaves, as the two can face the same way, two tiles of one floor, where the
		// whole of each would throw it clear off the surface.)
		//
		// Where out of one is into the other, a body that can't move comes first: pinched
		// between a wall and another body, the mover leaves the wall, and the other body makes
		// room. Between two alike there is no telling, and it stays.
		if (!own_gather && pc.collider && pc.collider != ignore && pc.depth > T {}) {
			solid<T, Q> * third = pc.collider;
			const bool third_fixed = third->has_infinite_mass();
			const bool ignore_fixed = ignore && ignore->has_infinite_mass();
			const T along = dot(delta, pc.normal);
			const bool opposed = along < -length(delta) * tr::from_milli(100);
			vec3<T> both(delta);
			if (third_fixed || !ignore_fixed) { // else the third can move: its own contact sees to it
				if (opposed && third_fixed == ignore_fixed)
					return T {};
				vec3<T> out;
				mul(out, pc.normal, tr::max_val(T {}, pc.depth - along)); // un-blended: this trace doesn't average normals
				add(both, out);
			}
			add(end, pos, both);
			seg.set_start_end(pos, end);
			collision<T, Q> pc2;
			trace_solid_with_current_spacials(pc2, mover, seg, trace_query {mover->collide_with_scope_}, false, ignore, third);
			solid_trace_pair_normal_ = saved_normal;
			if (pc2.time >= tr::one()) {
				pos.set(end);
				if (!opposed || ignore_fixed)
					return tr::one();
				// Out of the wall cost it some of its push: the partner takes what it fell short.
				vec3<T> dir(delta);
				const T len = length(delta);
				if (!normalize_carefully(dir, config_.epsilon))
					return T {};
				return tr::max_val(T {}, tr::min_val(tr::one(), dot(both, dir) / len));
			}
		}
		return T {}; // blocked from the start: stay put
	}
	bool reporting_collisions_ = false;
	manager<T, Q> * manager_ = nullptr;
	int current_tick_ = 0;  // increments per update(); also stamps touch slot refresh
	std::size_t next_solve_id_ = 1;  // monotonic; assigned to each solid at add (see solid::solve_id_)
	// Immovable world anchor for manager-injected geometry contacts (see ctor and
	// integrate_and_discover). Never integrated, never added to solids_; used only
	// as a touch partner so the speculative solver can resolve a body against
	// external static geometry with no owning solid.
	solid<T, Q> static_world_;

	// Contact-solve (solve_contacts) working set. The pair list is
	// rebuilt every tick from the union of all active solids' touch caches,
	// canonicalized so each (a,b) appears once with a < b. Allocations amortize
	// after the first tick since the vector is cleared, not destroyed.
	struct contact_pair {
		solid<T, Q> * a;                // canonical: indexed earlier in solids_/iteration order
		solid<T, Q> * b;
		int index_a {};
		int index_b {};
		vec3<T> normal;              // points from a's free side toward b
		vec3<T> v_bias;              // angular surface-velocity bias added to (v_b - v_a): ω_b×r_b - ω_a×r_a (kinematic carry; zero when neither body spins)
		T accum_n {};                // accumulated normal impulse magnitude (>= 0)
		vec3<T> accum_t;             // accumulated friction impulse (a-side convention)
		T separation {};             // signed gap along normal (0 touching, <0 penetrating); for the speculative target
		T cor {};                    // combined restitution
		T mu_s {};                   // combined static friction (cone limit while sticking)
		T mu_d {};                   // combined dynamic friction (cone limit while sliding)
		T mu_roll {};                // combined rolling friction; 0 (the default) skips the rolling pass entirely
		T inv_ma {};
		T inv_mb {};
		T inv_m_sum {};              // inv_ma + inv_mb, precomputed once at build
		T target {};                 // restitution target normal velocity, precomputed once
		T friction_scale {};         // -1 / inv_m_sum: the linear path's friction λ scale
		// Angular friction rows (built only for a rotating pair with friction): a fixed
		// tangent basis, the inverse of the 2x2 tangent effective mass in it, and each
		// body's angular response I⁻¹(r×t) per row.
		vec3<T> t1, t2;
		T kt11 {}, kt12 {}, kt22 {};
		T at1 {}, at2 {};            // accum_t in the rows; accum_t itself is synced after the sweeps
		bool friction_rows = false;
		bool core = false;           // the middle of a body, held from passing through (core_point_id)
		vec3<T> ang_t1_a, ang_t2_a, ang_t1_b, ang_t2_b;
		// Angular response (only used when has_angular). Lever arms from each
		// body's center to the contact point, and the effective normal mass including
		// the angular term. has_angular gates the whole angular path: when false the
		// pair takes the purely linear + v_bias solve.
		bool has_angular = false;    // a or b spins dynamically (inv_inertia != 0)
		bool a_rotates = false;      // cached a->rotates_dynamically() (the per-body gate)
		bool b_rotates = false;      // cached b->rotates_dynamically(); has_angular == a_rotates || b_rotates
		// Infinite-mass kinematic spinner (ω!=0, inv_inertia==0 — a func_rotating
		// platform). Takes no angular impulse, but its ω×r must still bias the rider's
		// surface velocity, or the carry is lost once the rider gains dynamic spin.
		bool a_kinematic_carry = false;
		bool b_kinematic_carry = false;
		bool a_asleep = false;       // a finite-mass body solved as an anchor because it is asleep
		bool b_asleep = false;
		// Rows this contact was split into: the authoritative slot's point_count, the
		// same for every row of one manifold. Read by the shock phase — see the walk
		// for why it wants single-point contacts. At most max_manifold_points (4 by default, 8 at most),
		// and placed here so it lands in the flags' existing padding.
		uint8_t manifold_rows = 1;
		vec3<T> r_a, r_b;            // contact point − body position (impact lever arm)
		T eff_n {};                  // effective normal mass: inv_m_sum (+ angular terms when has_angular)
		vec3<T> ang_n_a, ang_n_b;    // precomputed I⁻¹(r×n) per body: the normal-sweep angular response, scaled by λ each visit
		// Writeback targets: the MANIFOLD POINT each side holds for this contact, not
		// the slot. A resting box under four rows warm-starts four independent
		// accumulators, which is what keeps them from trading impulses and buzzing.
		// Either may be null if that side never observed the partner.
		typename solid<T, Q>::touch::point * slot_a = nullptr;
		typename solid<T, Q>::touch::point * slot_b = nullptr;
	};
	std::vector<contact_pair> contact_pairs_;
	std::vector<solid<T, Q> *> pushed_sleepers_;  // solve_contacts scratch: sleeping bodies an awake partner pressed on this tick
	struct solver_body {
		vec3<T> velocity;
		vec3<Q> angular_velocity;
	};
	std::vector<solver_body> solver_bodies_;
	// Set by every write the Gauss–Seidel sweeps make to the solver state (a body's
	// velocities, a pair's accumulators). A sequential sweep that leaves it clear changed
	// nothing, so every later sweep would repeat it exactly, and iterate_contacts stops.
	bool solver_changed_ = false;
	// update_solid's Heun step: dt/4 and 2dt/3, for the dt they were made from.
	T heun_dt_ {}, heun_qdt_ {}, heun_ttdt_ {};
	std::vector<solid<T, Q> *> sleep_group_; // sleep_with_partners' scratch
	std::vector<solid<T, Q> *> wake_queue_;  // wake_with_load's scratch
	unsigned wake_stamp_ = 0;                // wake_with_load: last walk's stamp (solid::wake_stamp_)

	// solver_order::coloured's working set, rebuilt each tick, reused across ticks.
	// Colour colour_overflow holds the contacts no colour had room for; they are
	// solved one at a time, in pair order, after the others.
	static constexpr int colour_overflow = 63;
	// The lane type the rotating manifolds of an ordinary colour are solved with: float's
	// SIMD lanes where there are any, otherwise one lane of the simulator's own types.
#if HOP_WIDE_LANES > 0
	using rot_lanes = std::conditional_t<std::is_same_v<T, float> && std::is_same_v<Q, float>, wide::lanes, wide::one<T, Q>>;
#else
	using rot_lanes = wide::one<T, Q>;
#endif
	struct colouring {
		std::vector<uint8_t> written;       // per solver body: does any contact write it
		std::vector<uint64_t> taken;        // per solver body: the colours its contacts hold
		std::vector<int> colour;            // per contact: colour, +64 if wide; -1 if not here (eff_n <= 0, or in a manifold)
		std::vector<int> scalar_start;      // per colour, + 1: into scalar_pairs
		std::vector<int> scalar_pairs;      // contacts solved one at a time, by colour
		std::vector<contact_pair> ordered;  // ...and copies of them in that order (see iterate_contacts_coloured)
		std::vector<int> wide_start;        // per colour, + 1: into the wide rows, each run padded to 8
		std::vector<int> wide_pair;         // per wide row: its contact, or -1 for padding
		std::vector<int> wide_off_a;        // per wide row: byte offset of each body's solver state
		std::vector<int> wide_off_b;
		std::vector<float> wide;            // per wide row, one run per wide_field
		std::vector<int> fill;              // build scratch
		int rows = 0;
		// Contacts with a rotating body are solved as MANIFOLDS: the up to four rows of
		// one pair that share a normal take one colour and one lane, which solves them in
		// turn. A block is a lane width of manifolds with the same number of points (k),
		// every field of it contiguous (see rot_field). A colour below colour_overflow has
		// a run of blocks for each k, as wide as the lane type that solves them
		// (rot_lanes); the overflow colour's manifolds may share bodies, so each is a
		// one-lane run, in pair order, solved one at a time.
		struct rot_manifold {
			int first, k, colour; // rows [first, first + k) of contact_pairs_
		};
		struct rot_run {
			int k, n, blocks;     // manifold size; manifolds, then padding lanes to whole blocks
			int data;             // start of the first block in rot_data, from rot_origin
			int lane;             // ...and its first lane: in rot_first, and x4 in rot_offs
		};
		std::vector<rot_manifold> rot;
		std::vector<rot_run> rot_runs;
		std::vector<int> rot_run_start; // per colour, + 1: into rot_runs
		std::vector<T> rot_data;        // blocks, from rot_data[rot_origin] (64-byte aligned where the type allows)
		size_t rot_origin = 0;
		std::vector<int> rot_offs;      // per block, 4 x width body byte offsets: load a, load b, store a, store b
		std::vector<int> rot_first;     // per lane: its manifold's first row (padding lanes unset)
	} colouring_;
	// A rotating manifold's block layout: a lane width of values per field. The normal
	// sweep reads the header and each point's normal fields; the friction sweep the
	// friction header, each point's friction fields, and the point's rn_acc. A field a
	// side does not use (it neither moves nor spins) is zero, which takes the place of
	// a branch.
	enum rot_field {
		// normal header
		rh_nx, rh_ny, rh_nz, rh_ima, rh_imb, rh_count,
		// per point, normal: r×n per body, I⁻¹(r×n) per body, 1/k (or k), target, accumulator
		rn_cax = 0, rn_cay, rn_caz, rn_cbx, rn_cby, rn_cbz, rn_iax, rn_iay, rn_iaz, rn_ibx, rn_iby, rn_ibz,
		rn_m, rn_target, rn_acc, rn_count,
		// friction header
		rfh_t1x = 0, rfh_t1y, rfh_t1z, rfh_t2x, rfh_t2y, rfh_t2z, rfh_mus, rfh_mud, rfh_count,
		// per point, friction: lever arms, I⁻¹(r×t) per row per body, K⁻¹, the rows' accumulators
		rf_rax = 0, rf_ray, rf_raz, rf_rbx, rf_rby, rf_rbz, rf_1ax, rf_1ay, rf_1az, rf_2ax, rf_2ay, rf_2az,
		rf_1bx, rf_1by, rf_1bz, rf_2bx, rf_2by, rf_2bz, rf_k11, rf_k12, rf_k22, rf_at1, rf_at2, rf_count,
	};
	static constexpr int rot_normal_at(int q) { return rh_count + rn_count * q; }
	static constexpr int rot_friction_header(int k) { return rh_count + rn_count * k; }
	static constexpr int rot_friction_at(int k, int q) { return rh_count + rn_count * k + rfh_count + rf_count * q; }
	static constexpr int rot_stride(int k) { return rh_count + rfh_count + (rn_count + rf_count) * k; }
	void build_rot_blocks();
	template <int W> void rot_fill(const typename colouring::rot_manifold & m, T * d, int * o, int sink_off) const;
	void rot_sweep(bool friction, int colour, bool flip);
	template <typename L> void rot_run_sweep(bool friction, const typename colouring::rot_run & run, bool flip);
	template <typename L, int K, bool Flip> void rot_normal_blocks(const typename colouring::rot_run & run);
	template <typename L, int K, bool Flip> void rot_friction_blocks(const typename colouring::rot_run & run);
	template <typename L> void rot_load_body(const char * base, const int * off, typename L::vec (&v)[3], typename L::svec (&w)[3]) const;
	template <typename L> void rot_store_body(char * base, const int * off, const typename L::vec (&v)[3], const typename L::svec (&w)[3]);
	enum wide_field { wf_nx, wf_ny, wf_nz, wf_bx, wf_by, wf_bz, wf_acc, wf_target, wf_eff, wf_ima, wf_imb,
		wf_tx, wf_ty, wf_tz, wf_fs, wf_mus, wf_mud, wf_count };
	void iterate_contacts_coloured();
	void build_colouring(bool wide_rows);
	void wide_normal_rows(int begin, int end);
	void wide_friction_rows(int begin, int end);
#if HOP_WIDE_LANES > 0
	// apply_linear's add, v += d·scale, for the lanes in `mask`; every other lane writes
	// back the velocity it read, which is the same as not writing it: a body another
	// lane of this colour writes is in no other lane of it (see build_colouring), and
	// one no lane writes reads the same in all of them. So the stores need no branch.
	template <typename L>
	static void write_lanes(char * base, const int * off, typename L::vec mask, typename L::vec vx, typename L::vec vy,
	                        typename L::vec vz, typename L::vec dx, typename L::vec dy, typename L::vec dz,
	                        typename L::vec scale) {
		float X[L::width], Y[L::width], Z[L::width];
		L::store(X, L::select(mask, L::add(vx, L::mul(dx, scale)), vx));
		L::store(Y, L::select(mask, L::add(vy, L::mul(dy, scale)), vy));
		L::store(Z, L::select(mask, L::add(vz, L::mul(dz, scale)), vz));
		for (int l = 0; l < L::width; ++l) {
			float * v = reinterpret_cast<float *>(base + off[l]);
			v[0] = X[l];
			v[1] = Y[l];
			v[2] = Z[l];
		}
	}
#endif
	// solve_contacts' phases, in the order it runs them (see its definition).
	void build_contact_pairs(int nsolids);
	void prepare_contact_pairs(T dt);
	void warm_start_contacts();
	void iterate_contacts();
	void apply_rolling_resistance();
	void propagate_shock();
	void write_back_contacts();
	void wake_pushed_sleepers(T dt);
	bool centre_over_support(const vec3<T> & c, const vec3<T> * pts, int n) const;
	bool partner_at(const typename solid<T, Q>::touch & slot, const vec3<T> & at) const;
	bool partner_left(const typename solid<T, Q>::touch & slot) const;
	void wake_with_load(solid<T, Q> * s);
	void finalize_solver_velocities(int nsolids);
	// The per-row impulse steps the phases share.
	void contact_point_vrel(const contact_pair & p, vec3<T> & vrel) const;
	static void apply_linear(solver_body & sa, solver_body & sb, const vec3<T> & delta, T inv_a, T inv_b);
	void apply_pair_impulse(contact_pair & p, const vec3<T> & delta);
	void apply_normal_impulse(contact_pair & p, T effective, T inv_a, T inv_b);
	void apply_friction_rows(contact_pair & p, T d1, T d2);
	void solve_normal(contact_pair & p, T inv_a, T inv_b, T inv_sum);
	void solve_friction_rows(contact_pair & p, const vec3<T> & vrel);
	void normal_visit(contact_pair & p);    // one pair's normal row, as each sweep visits it
	void friction_visit(contact_pair & p);  // ...and its friction
	struct position_body {          // correct_positions' working copy of a body
		vec3<T> pos;                // pos_correction_
		vec3<T> rot;                // rot_correction_
		bool free = false;          // awake and speculative: takes correction
	};
	std::vector<position_body> position_bodies_;
	// Contact-solve rigid-joint working set, rebuilt each tick from constraints_.
	// A row is a ball-socket between two anchors: all 3 DOF, no accumulator — the
	// impulse clamp is per-iteration, so there is nothing to carry across ticks, and
	// hop bodies already hold last tick's impulses in their velocity.
	struct joint_row {
		solid<T, Q> * a = nullptr;
		solid<T, Q> * b = nullptr;      // null when the far end is a fixed world point
		int index_a {};
		int index_b {};              // static_world_'s immutable slot when b is null
		vec3<T> r_a, r_b;            // world lever arms: orientation-rotated local anchors
		vec3<T> anchor_b;            // world far anchor; the constraint's end_point when b is null
		bool a_rotates = false;
		bool b_rotates = false;
		T inv_ma {};
		T inv_mb {};
		mat3<T> eff_inv;             // K^-1, where K = (1/ma + 1/mb)I - [r_a]x Ia^-1 [r_a]x - [r_b]x Ib^-1 [r_b]x
		T damping {};                // fraction of the residual anchor velocity removed per iteration
		T bias {};                   // fraction of the residual separation removed per position iteration
		T impulse_clamp {};          // per-iteration impulse magnitude cap; 0 = uncapped
		// Angular limits, which turn the pin into a cone-twist. A limit is a
		// CONTACT, not a second joint: silent inside the cone, unilateral at the
		// boundary, clamped accumulator so it never pulls.
		//
		// It is solved ONLY at the velocity level, and that is the whole difference
		// between a corpse that settles and one that writhes. A position pass — a
		// pseudo-rotation into rot_correction_, the way the pin has one — cannot be
		// argued with: a limb pinned under a torso against the floor is outside its cone
		// and CANNOT get back in, so the pass would re-correct it every tick forever and
		// teleport the corpse a couple of centimetres a tick. Measured over 32 thrown
		// corpses, such a pass gives 0.20 m of crawl per half-second and two in twelve
		// ever come to rest; without it the crawl is 0.025 m, below a pin-only corpse's
		// 0.035 m, and the joints are no worse held: an impulse can be refused by the
		// contact that is in the way, and that is exactly the property wanted.
		struct limit_row {
			bool on = false;
			// World, and pointing the way the violation is RELIEVED — the same convention
			// as a contact normal, which is what makes `accum >= 0` mean the same thing
			// here: a restoring impulse is positive, and the clamp that stops a contact
			// becoming sticky stops this becoming a hinge. Point it the other way (the
			// way the violation grows, which reads more natural and is a trap) and every
			// restoring impulse is negative, the clamp eats all of them, and the limit
			// silently does nothing at the velocity level at all.
			vec3<T> axis;
			T recover {};      // rad/s the velocity sweep drives it back in at; zero inside
			T soft {};         // velocity engagement: 0 at softness*span, 1 at the span
			T eff_spin {};     // 1 / (axis . (Ia^-1 + Ib^-1) . axis): the torque mass about it
			T accum {};
		};
		limit_row swing;
		limit_row twist;
		T limit_relax {};
		// Held out of its cone by something that will not move: the stop stands, the
		// wind-back stops. See constraint::set_settle_ticks.
		bool limit_settled = false;
	};
	std::vector<joint_row> joint_rows_;
	// Shock-propagation scratch, all reused per tick (no steady-state alloc — the
	// order is cleared and refilled, so it keeps its capacity): shock_order_ is the
	// eligible pair indices (single-point contacts) sorted support-end-first;
	// shock_key_[k] is pair k's gravity-depth sort key; shock_lo_[k] is its deeper
	// (anchor) body. Both are indexed by pair and only filled for eligible pairs.
	// Depths are computed once per tick since positions don't move during the solve.
	std::vector<int> shock_order_;
	std::vector<T> shock_key_;
	std::vector<solid<T, Q> *> shock_lo_;
};

// ============================================================================
// Implementation
// ============================================================================

// World-space I⁻¹·v for a principal-axis (body-frame diagonal) inertia: rotate v
// into the body frame by Rᵀ, divide component-wise by the diagonal inertia, rotate
// back by R. Zero for an inv_inertia == 0 body (infinite inertia → no Δω). The
// lever-arm primitive for the angular impulse response.
// `out` may be in T (an effective-mass term) or in Q (a change in ω, rounded once).
template <typename T, typename Q, typename O>
inline void apply_inv_inertia_world(const solid<T, Q> * s, const vec3<T> & v, vec3<O> & out) {
	// out = I_world⁻¹·v = R·diag(inv_inertia)·Rᵀ·v. Orientation is fixed for the
	// duration of the contact solve, so the tensor is cached on the body (rebuilt
	// once per tick by the orientation writers) and this hot path — called per
	// angular pair × solver iterations, plus on every angular impulse — is a single
	// mat3×vec3 rather than a transpose and two matrix multiplies. With the same
	// inverse inertia about every axis it is a scale, the same bits as that mat3×vec3
	// (whose other products are exact zeros) in three multiplies instead of nine.
	if (s->isotropic_inertia()) {
		const T d = s->get_inv_inertia().x;
		out.x = mul_as<O>(d, v.x);
		out.y = mul_as<O>(d, v.y);
		out.z = mul_as<O>(d, v.z);
		return;
	}
	mul(out, s->get_inv_inertia_world(), v);
}

// The inverse angular mass s presents about a unit axis: axis · I⁻¹·axis, in T.
template <typename T, typename Q>
HOP_FORCE_INLINE T inv_inertia_along(const solid<T, Q> * s, const vec3<T> & axis) {
	vec3<T> t;
	apply_inv_inertia_world(s, axis, t);
	return dot(axis, t);
}

// The change in s's spin from impulse j at world lever r: I⁻¹·(r × j), in the rotation
// scalar Q. The joint and contact solvers subtract it from one body and add it to the other.
template <typename T, typename Q>
inline vec3<Q> spin_change(const solid<T, Q> * s, const vec3<T> & r, const vec3<T> & j) {
	vec3<T> rxj;
	cross(rxj, r, j);
	vec3<Q> dw;
	apply_inv_inertia_world(s, rxj, dw);
	return dw;
}

// Skew-symmetric cross-product matrix: skew(r)*v == r x v. The building block of a
// ball-socket's effective mass, where each body's angular contribution to the motion of
// its anchor is -[r]x I^-1 [r]x.
template <typename T> inline void set_skew(mat3<T> & m, const vec3<T> & r) {
	m.set_at(0, 0, T {});  m.set_at(0, 1, -r.z);  m.set_at(0, 2,  r.y);
	m.set_at(1, 0,  r.z);  m.set_at(1, 1, T {});  m.set_at(1, 2, -r.x);
	m.set_at(2, 0, -r.y);  m.set_at(2, 1,  r.x);  m.set_at(2, 2, T {});
}

// A rotating pair's friction rows, fixed for the tick: a tangent basis, the inverse of
// the 2x2 tangent effective mass K in it, and each body's I⁻¹(r×t) per row. The exact
// inverse solves the slip in one step whatever direction it takes, so nothing has to be
// re-derived per visit. K is inverted normalized by its larger diagonal so fixed-point
// keeps the determinant of a heavy pair; a near-singular K falls back to its diagonal,
// which for a 2x2 cannot over-relax.
template <typename T, typename Q, typename Pair>
inline void build_friction_rows(Pair & p) {
	using tr = scalar_traits<T>;
	const T zero {};
	const vec3<T> & n = p.normal;
	if (tr::abs(n.x) < tr::from_milli(700))
		p.t1.set(zero, n.z, -n.y);
	else
		p.t1.set(-n.z, zero, n.x);
	normalize(p.t1);
	cross(p.t2, n, p.t1);
	T k11 = p.inv_m_sum, k12 = zero, k22 = p.inv_m_sum;
	auto body = [&](const solid<T, Q> * s, bool rotates, const vec3<T> & r, vec3<T> & ang1, vec3<T> & ang2) {
		if (!rotates) {
			ang1.reset();
			ang2.reset();
			return;
		}
		vec3<T> rxt1, rxt2;
		cross(rxt1, r, p.t1);
		cross(rxt2, r, p.t2);
		apply_inv_inertia_world(s, rxt1, ang1);
		apply_inv_inertia_world(s, rxt2, ang2);
		k11 += dot(rxt1, ang1);
		k12 += dot(rxt1, ang2);
		k22 += dot(rxt2, ang2);
	};
	body(p.a, p.a_rotates, p.r_a, p.ang_t1_a, p.ang_t2_a);
	body(p.b, p.b_rotates, p.r_b, p.ang_t1_b, p.ang_t2_b);
	p.kt11 = p.kt12 = p.kt22 = zero;
	const T s = k11 > k22 ? k11 : k22;
	if (s <= zero)
		return;
	const T a = k11 / s, b = k12 / s, d = k22 / s;
	const T det = a * d - b * b;
	if (det > tr::from_milli(10)) {
		const T inv = tr::one() / (det * s);
		p.kt11 = d * inv;
		p.kt12 = -b * inv;
		p.kt22 = a * inv;
	} else {
		if (k11 > zero) p.kt11 = tr::one() / k11;
		if (k22 > zero) p.kt22 = tr::one() / k22;
	}
}

// accum_t from the rows' scalar accumulators.
template <typename T, typename Pair>
inline void sync_friction_rows(Pair & p) {
	vec3<T> c;
	mul(p.accum_t, p.t1, p.at1);
	mul(c, p.t2, p.at2);
	add(p.accum_t, c);
}

// Integrate angular velocity (Euler's equation, body frame) and orientation
// (exponential step, world frame). Exact no-op when inv_inertia == 0 (the default)
// or when global angular integration is off.
template <typename T, typename Q> void simulator<T, Q>::integrate_angular(solid<T, Q> * body, T dt) {
	if (!config_.angular_integration || !body->rotates_dynamically())
		return;

	// Off-center constraint anchors torque the body via their lever arm.
	// Added to torque_ here (once per step) alongside any game-applied torque, then
	// consumed below. Center anchors contribute zero, so this is inert without them.
	accumulate_constraint_torque(body);

	// Euler's equation in the body frame, where the principal-axis inertia is
	// diagonal: ω̇_b = I⁻¹·(τ_b − ω_b × (I·ω_b)). ω is stored world-frame (matching
	// the kinematic ω×r carry), so rotate it in by Rᵀ and the result back by R.
	//
	// ω is in the rotation scalar Q, and so is this step: the per-tick change it makes
	// (a precession, a gentle torque) is often far below a coarse position scalar's
	// resolution. Inertias and torque stay in T; their products with a spin round once
	// into Q.
	using qtr = scalar_traits<Q>;
	const mat3<Q> & R = body->orientation_;
	const Q qdt = scalar_cast<Q>(dt);
	const vec3<T> & I = body->inertia_;
	const vec3<T> & inv_I = body->inv_inertia_;
	vec3<Q> wb;
	mul_transposed(wb, R, body->angular_velocity_);

	// The two halves are stepped apart because they answer to different invariants.
	//
	// The gyroscopic term does exactly zero work: d/dt(½ω·Iω) = ω·(−ω×Iω) = 0, since
	// ω×Iω ⊥ ω. So it only carries ω around the energy ellipsoid ½ω·Iω = const, and a
	// forward step goes along the TANGENT — always landing outside, gaining energy
	// every tick without bound. That is unbounded on anisotropic bodies (a thin rod
	// gained 65x in 30 s) and identically zero on isotropic ones, where ω×Iω vanishes,
	// which is why only a spinning cube ever looked right. Rescaling ω back onto the
	// ellipsoid restores the invariant exactly and keeps the precession the term is
	// there for. Isotropic bodies take the same path and hit the e1 == e0 early-out.
	vec3<Q> Iw, gyro, dwb;
	mul_as(Iw, I, wb);        // I·ω (component-wise, body frame)
	const Q e0 = dot(wb, Iw); // 2·E; the ½ cancels in the ratio below
	cross(gyro, wb, Iw);
	mul_as(dwb, inv_I, gyro); // I⁻¹·(ω×Iω)
	mul(dwb, qdt);
	sub(wb, dwb);
	vec3<Q> Iw1;
	mul_as(Iw1, I, wb);
	const Q e1 = dot(wb, Iw1);
	if (e1 > Q {} && e1 != e0)
		mul(wb, qtr::sqrt(e0 / e1));

	// Applied torque is the half that genuinely changes energy, so it is added after
	// the projection rather than through it. (None, the usual case without off-center
	// anchors, would only add a zero.)
	if (body->torque_ != vec3<T>()) {
		vec3<T> tb;
		mul_transposed(tb, R, body->torque_);
		vec3<Q> dwt;
		mul_as(dwt, inv_I, tb); // I⁻¹·τ
		mul(dwt, qdt);
		add(wb, dwt);
	}

	// Angular damping, the caller's own "shed this tumble" rate (see
	// set_coefficient_of_angular_damping). It scales ω, so the body frame is as good as
	// the world one, and it is applied after the projection above rather than folded
	// into it: that projection restores an energy invariant exactly, and this removes
	// energy on purpose. Writing angular_velocity_ below is a plain member write, so a
	// body damped down to a standstill still accumulates deactivation ticks.
	if (body->coefficient_of_angular_damping_ > T {}) {
		const T fade = tr::one() - body->coefficient_of_angular_damping_ * dt;
		if (fade > T {})
			mul(wb, scalar_cast<Q>(fade));
		else
			wb.reset();
	}

	vec3<Q> w;
	mul(w, R, wb);
	if (config_.max_angular_velocity_component > Q {})
		cap_spin(w, config_.max_angular_velocity_component);
	body->angular_velocity_.set(w);

	// Exponential orientation step (drift-free for constant ω): q ← dq · q, with dq
	// built from the world-frame axis/angle. set_orientation_from_quat renormalizes,
	// syncs the queried mat3, and refreshes the oriented world AABB as one unit.
	const Q speed = detail::guard_length(w); // a guard: w/speed is the spin axis
	if (speed > rotation_epsilon<Q>(config_.epsilon)) {
		// The angle goes straight into the rotation scalar, rounded once: in a fixed8
		// world with a fixed16 rotation the small per-tick angle keeps 16 fraction bits.
		quat<Q> dq;
		set_quat_from_axis_angle(dq, unit_as<Q>(w, speed), mul_as<Q>(speed, dt));
		quat<Q> q;
		mul(q, dq, body->orientation_q_);
		normalize(q);
		body->set_orientation_from_quat(q);
	}
	body->clear_torque();
}

template <typename T, typename Q> void simulator<T, Q>::update_solid(solid<T, Q> * body, T dt, bool whole_tick) {
	vec3<T> old_pos;
	vec3<T> new_pos;
	vec3<T> vel;
	vec3<T> temp;
	vec3<T> left_over;
	vec3<T> dx1, dx2, dv1, dv2;
	segment<T> path;
	int loop = 0;
	solid<T, Q> * hit_solid = nullptr;
	collision<T, Q> c;

	const vec3<T> zero_vec;
	const T one = tr::one();
	const T two = tr::two();
	const T three = tr::three();

	old_pos.set(body->position_);

	// Integration. Every integrator's first stage is the same Euler step from old_pos.
	integration_step(body, old_pos, body->velocity_, zero_vec, zero_vec, dt, dx1, dv1);
	if (config_.integrator == integrator_type::euler) {
		mul(new_pos, dx1, dt);
		add(new_pos, old_pos);
		mul(vel, dv1, dt);
		add(vel, body->velocity_);
	} else if (config_.integrator == integrator_type::improved) {
		T hdt = dt / two;
		new_pos.set(dx1);
		vel.set(dv1);
		integration_step(body, old_pos, body->velocity_, dx1, dv1, dt, dx2, dv2);
		add(new_pos, dx2);
		mul(new_pos, hdt);
		add(new_pos, old_pos);
		add(vel, dv2);
		mul(vel, hdt);
		add(vel, body->velocity_);
	} else if (config_.integrator == integrator_type::heun) {
		if (dt != heun_dt_) {
			// Every body steps by the same dt: divide once, not once a body.
			heun_dt_ = dt;
			heun_qdt_ = dt / tr::four();
			heun_ttdt_ = dt * two / three;
		}
		const T qdt = heun_qdt_;
		const T ttdt = heun_ttdt_;
		new_pos.set(dx1);
		vel.set(dv1);
		integration_step(body, old_pos, body->velocity_, dx1, dv1, ttdt, dx2, dv2);
		mul(dx2, three);
		add(new_pos, dx2);
		mul(new_pos, qdt);
		add(new_pos, old_pos);
		mul(dv2, three);
		add(vel, dv2);
		mul(vel, qdt);
		add(vel, body->velocity_);
	} else if (config_.integrator == integrator_type::runge_kutta) {
		T hdt = dt / two;
		T sdt = dt / tr::from_int(6);
		new_pos.set(dx1);
		vel.set(dv1);
		integration_step(body, old_pos, body->velocity_, dx1, dv1, hdt, dx2, dv2);
		mul(temp, dx2, two);
		add(new_pos, temp);
		mul(temp, dv2, two);
		add(vel, temp);
		integration_step(body, old_pos, body->velocity_, dx2, dv2, hdt, dx1, dv1);
		mul(temp, dx1, two);
		add(new_pos, temp);
		mul(temp, dv1, two);
		add(vel, temp);
		integration_step(body, old_pos, body->velocity_, dx1, dv1, dt, dx2, dv2);
		add(new_pos, dx2);
		mul(new_pos, sdt);
		add(new_pos, old_pos);
		add(vel, dv2);
		mul(vel, sdt);
		add(vel, body->velocity_);
	}

	store_integrated_velocity(body, vel, dt);

	bool first = true;

	cap_vec3(old_pos, config_.max_position_component);
	cap_vec3(new_pos, config_.max_position_component);

	// Collect spacials
	if (body->collide_with_scope_ != 0) {
		sub(temp, new_pos, old_pos);
		// Inflate by the motion's full magnitude, not its max axis component. The
		// substep loop only ever shrinks the remaining motion (each slide projects
		// left_over onto the contact tangent), so every position the body visits is
		// within length(temp) of old_pos. A diagonal motion redirected onto a single
		// axis by a slide can travel up to length(temp) (= up to sqrt(3)x the max
		// component) along that axis — more than a max-component inflation covers — so
		// a neighbor only reachable after the redirect would be missed this tick.
		// length(temp) bounds the whole reachable envelope, making the one gather valid
		// for every substep that reuses it.
		//
		// Any bound on that length will do, as long as it isn't short: a larger box only
		// gathers solids the motion can't reach, and the trace finds it doesn't. So, rather
		// than length()'s square root, the largest component plus half the other two
		// (a + (b + c)/2 ≥ √(a² + b² + c²) when a is the largest), and an epsilon more for
		// the halving's rounding. It is at most 1.225 × the length (at b = c = a/2).
		const T ax = tr::abs(temp.x), ay = tr::abs(temp.y), az = tr::abs(temp.z);
		const T top = ax > ay ? (ax > az ? ax : az) : (ay > az ? ay : az);
		T m = (ax + ay + az + top) * tr::half() + config_.epsilon + config_.epsilon;
		m += spin_broadphase_reach(body, dt); // cover a spinner's swept surface (0 if not spinning)

		// Use the cached world AABB (world_bound_ = rotate_aabb(local_bound_,
		// orientation_) + position_, refreshed on every move/reorient), centred on
		// old_pos — NOT shifted to new_pos. The reachable envelope is a ball of radius
		// length(temp) about the START: a slide can turn the motion back past old_pos
		// (a body heading away from a wall, deflected toward it by a neighbour), and a
		// box about new_pos stops exactly at old_pos on that side, so the wall was never
		// gathered and the body swept into it. The un-rotated local_bound_ does NOT
		// include the solid's orientation, so an oriented solid (e.g. a box balanced on
		// a rotated edge, reaching √2·half past its AABB) would query a box too small to
		// reach the geometry its oriented narrowphase collides against, and tunnel until
		// it sank far enough for the un-rotated box to reach.
		aa_box<T> box(body->world_bound_);
		grow(box, m);

		num_spacial_collection_ =
		    find_solids_in_aa_box(box, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));
	}

	// Collision loop. Each iteration sweeps the body's integrated trajectory,
	// snaps to the earliest TOI, refreshes the per-body touch cache (consumed
	// later this tick by solve_contacts), and slides the leftover motion along
	// the contact tangent. Velocities are *not* mutated here — the contact solve owns all
	// contact-driven velocity changes, which is what lets a stack transmit
	// force through all support contacts in a single tick.
	//
	// slide_vel is a working copy of the body's velocity used only to pick
	// the slide direction for sub-step continuation. After each contact we
	// zero its component along the contact normal, so a body in a 2- or
	// 3-wall corner accumulates the constraints from every wall it has hit
	// this tick and slides along their intersection rather than diving back
	// into a previously-hit wall. body->velocity_ is left untouched so
	// solve_contacts still sees the true pre-impact velocity for restitution.
	vec3<T> slide_vel(body->velocity_);
	// Fraction of this call's path already behind us. Each trace below covers only the
	// motion left after the previous contact, so c.time is a fraction of the remainder;
	// composing it here keeps the recorded share a fraction of the whole tick.
	T consumed {};
	bool first_contact = true;
	// Contact normals hit so far this call, for clipping left_over against all of them.
	constexpr int max_slide_planes = 5;
	vec3<T> slide_planes[max_slide_planes];
	int num_slide_planes = 0;
	while (true) {
		if (!first) {
			sub(temp, new_pos, old_pos);
			if (too_small(temp)) {
				new_pos.set(old_pos);
				break;
			}
		}

		path.set_start_end(old_pos, new_pos);
		const vec3<T> traced_from(old_pos), traced_to(new_pos);
		bool partner_moved = false;
		trace_solid_with_current_spacials(c, body, path, trace_query {body->collide_with_scope_},
		                                  config_.average_normals);

		if (c.time < one) {
			sub(left_over, c.point, old_pos);
			// Use c.collider's UN-blended normal (captured during the trace; see
			// solid_trace_pair_normal_) for BOTH the push-out and the solver cache, so
			// position and velocity corrections share one direction — a mismatch
			// injects energy. c.depth/c.point are already the first collider's (only the
			// normal is blended); c.normal/c.point still drive the TOI slide below.
			const vec3<T> & pair_normal = c.collider ? solid_trace_pair_normal_ : c.normal;
			if (c.time == T {} && c.depth > T {}) {
				// Penetration at frame start: separate along the contact normal by
				// the full overlap depth. Against a dynamic partner the correction is
				// applied to BOTH bodies here, in one shot, rather than each body
				// pushing only itself by half during its own update. A self-only split
				// is order dependent: the body updated second sees an already-reduced
				// overlap and pushes less, so the pair's center of mass creeps toward
				// whichever body updated first. Over a grid of contacts that fixed
				// iteration order sums into a steady lateral drift (a settling pile
				// sliding into one corner).
				//
				// Each movable body takes its share: half each when both can move
				// (center-of-mass preserving, order-independent), the full depth when
				// only one can. An immovable side is skipped — an infinite-mass body is
				// never relocated by recovery, the mover included: a static floor
				// pushing itself out of a resting oriented box sinks the whole world.
				const bool self_movable = !body->has_infinite_mass();
				const bool partner_movable = c.collider && !c.collider->has_infinite_mass() && c.collider->active_;
				// A share one side can't take goes to the other. A body wedged against a
				// third one can't be pushed at all (its trace starts inside that one), and
				// leaving its half undone only halved the overlap: the loop found it again,
				// half as deep, five or six times a tick, each time with a full trace and
				// the pushes' own. A wedged body stands for this as an immovable one does.
				const T push = (self_movable && partner_movable) ? c.depth * tr::half() : c.depth;
				vec3<T> correction;
				mul(correction, pair_normal, push);
				T self_done = tr::one();
				T partner_done {};
				if (self_movable)
					self_done = traced_push(body, old_pos, correction, false, c.collider);
				if (partner_movable) {
					vec3<T> partner_pos(c.collider->position_);
					vec3<T> back;
					neg(back, correction);
					if (self_done < tr::one())
						mul(back, tr::two() - self_done); // its half, and what the mover left
					partner_done = traced_push(c.collider, partner_pos, back, true, body);
					c.collider->set_position_direct(partner_pos);
					if (self_movable && self_done == tr::one() && partner_done < tr::one()) {
						vec3<T> rest;
						mul(rest, correction, tr::one() - partner_done);
						traced_push(body, old_pos, rest, false, c.collider);
					}
				}
				partner_moved = partner_done > T {};
			} else {
				calculate_epsilon_offset(old_pos, left_over);
				add(old_pos, c.point);
			}
			sub(left_over, new_pos, old_pos);
			if (!zones_.empty())
				touch_zones_at(body, old_pos);

			hit_solid = c.collider;

			// Relative velocity at contact (self - partner), for callback reporting.
			if (hit_solid) {
				sub(c.velocity, body->velocity_, hit_solid->velocity_);
			} else {
				c.velocity.set(body->velocity_);
			}
			// Collision callback recording. Suppress on sustained contact
			// (partner was already touched last tick) so callbacks fire on
			// the impact, not on every refresh frame of a resting pile.
			typename solid<T, Q>::touch * existing = hit_solid ? find_touch(body, hit_solid) : nullptr;
			bool sustained = (existing != nullptr && existing->last_tick == current_tick_ - 1);
			if (!sustained)
				record_collision(body, c);

			// Manager-driven custom response (e.g., destroy on impact). When
			// the manager owns the response, the contact is not added to the
			// solver's cache — the contact solve would otherwise apply a redundant impulse.
			bool responded = false;
			if (manager_) {
				responded = manager_->collision_response(body, old_pos, left_over, c);
			}

			if (hit_solid && !responded) {
				// Signed gap along the contact normal. The sweep_slide body has
				// already been snapped/pushed to the contact, so this is 0 at a clean
				// TOI touch and -depth when separating an existing overlap. Because
				// gap <= slop, the unified velocity target in solve_contacts reduces to
				// the plain restitution response for this contact (the speculative
				// gap-clamp branch only fires on a positive, margin-discovered gap).
				T separation = (c.time == T{} && c.depth > T{}) ? -c.depth : T{};
				consumed += (one - consumed) * c.time;
				// First contact only: the body earned `consumed` of this tick's external
				// increment by travelling here, so the rest is what restitution must
				// subtract. Taking the first (smallest) of several contacts keeps the
				// subtraction largest, i.e. dissipative, and it is exact in the
				// one-contact case that matters. Only a call owning the whole tick can
				// measure this — see the whole_tick contract on update_solid.
				if (whole_tick && first_contact) {
					body->ext_dv_unearned_ = one - consumed;
					first_contact = false;
				}
				// The swept path resolves one contact at a time by construction — it
				// snaps to the earliest TOI and slides — so its manifold is the one point
				// it just stopped against. A sweep_slide body positions itself
				// geometrically and has no settling problem to fix.
				contact_point<T> cp;
				cp.impact.set(c.impact);
				cp.normal.set(pair_normal);
				cp.separation = separation;
				cp.id = 0;  // the swept path has one contact per partner; no feature to name
				auto * slot = add_or_refresh_manifold(0, body, hit_solid, &cp, 1, c.point);
				sub(slot->offset, old_pos, hit_solid->position_);
				// Wake the partner if it was sleeping — the contact solve needs it
				// participating in the solver to redistribute force properly. On the
				// approach the pair actually had: this tick's own gravity increment is
				// not an impact, and it comes out before the clamp, not after (see the
				// speculative path's copy of this rule).
				// An infinite-mass partner is not woken: nothing an impact does can move
				// it, and awake it would run its own (empty) update every tick, tracing
				// against whatever it touches. A static wall in a busy room never slept.
				vec3<T> wake_dv(body->ext_dv_);
				sub(wake_dv, hit_solid->ext_dv_);
				if (!hit_solid->has_infinite_mass() &&
				    (hit_solid->collide_with_scope_ & body->collision_scope_) != 0 &&
				    hit_solid->should_collide(body) &&
				    dot(wake_dv, pair_normal) - dot(c.velocity, pair_normal) > config_.deactivate_speed) {
					hit_solid->activate();
				}
			}

			// Project the inward component of slide_vel along this contact's
			// normal out. After multiple sub-steps slide_vel converges toward
			// the projection of the body's velocity onto the intersection of
			// all contact planes hit this tick — the right direction for a
			// body wedged in a corner to keep moving along.
			T sn = dot(slide_vel, c.normal);
			if (sn < T {}) {
				mul(temp, c.normal, sn);
				sub(slide_vel, temp);
			}

			// Project leftover motion onto the tangent plane as well.
			// Conserving the full magnitude of left_over injects energy during
			// angled hits.
			T dn = dot(left_over, c.normal);
			if (dn < T {}) {
				mul(temp, c.normal, dn);
				sub(left_over, temp);
			}

			// Clipping only against the newest normal lets left_over turn back into a
			// plane hit one sub-step earlier, so a body wedged between two surfaces (a
			// wall and a neighbour) ping-pongs until max_collision_iterations. Keep every
			// plane hit this call: if the clipped motion re-enters an earlier one, slide
			// along the crease of the two; if a third still blocks, stop (Quake's
			// SV_FlyMove). One contact takes exactly the old path. A full list stops the
			// body too: the newest plane couldn't be recorded, so the clip below would
			// build creases from a stale "newest" and never check this contact.
			if (num_slide_planes == max_slide_planes) {
				new_pos.set(old_pos);
				break;
			}
			slide_planes[num_slide_planes++] = c.normal;
			bool clear = true;
			for (int j = 0; j < num_slide_planes - 1; ++j)
				if (dot(left_over, slide_planes[j]) < -config_.epsilon) {
					clear = false;
					break;
				}
			if (!clear) {
				bool found = false;
				for (int j = 0; j < num_slide_planes - 1 && !found; ++j) {
					vec3<T> dir;
					cross(dir, slide_planes[num_slide_planes - 1], slide_planes[j]);
					if (!normalize_carefully(dir, config_.epsilon))
						continue;
					vec3<T> cand;
					mul(cand, dir, dot(left_over, dir));
					bool good = true;
					for (int k = 0; k < num_slide_planes; ++k)
						if (dot(cand, slide_planes[k]) < -config_.epsilon) {
							good = false;
							break;
						}
					if (good) {
						left_over = cand;
						found = true;
					}
				}
				if (!found)
					left_over.reset();
			}

			if (too_small(left_over)) {
				new_pos.set(old_pos);
				break;
			} else if (loop >= config_.max_collision_iterations) {
				// Hit the sub-step budget for resolving this body's motion this
				// tick. Each iteration snaps to one contact and slides the
				// remainder on, so a body crossing many colliders in a single
				// step (a long path through a crowded scene, e.g. a fast body)
				// needs more iterations to resolve them all; running out here can
				// leave it lodged in — or past — geometry it never got to trace
				// against. Push out along the last contact normal rather than
				// zeroing motion (zeroing causes permanent overlap when two
				// dynamic bodies collide at the limit) and give up for this tick.
				mul(temp, c.normal, config_.epsilon * tr::four());
				add(new_pos, old_pos, temp);
				// Trace the nudge: untraced, it can put the body into whatever is
				// behind it (a wall, with a neighbour in front), which the next tick
				// then reports as a start-overlap.
				path.set_start_end(old_pos, new_pos);
				collision<T, Q> nudge;
				trace_solid_with_current_spacials(nudge, body, path, trace_query {body->collide_with_scope_}, false);
				if (nudge.time < one)
					new_pos.set(old_pos);
				break;
			} else {
				add(new_pos, old_pos, left_over);
				first = false;
				// A pass that moved nothing, neither this body (its start and its move
				// came out as they went in) nor the partner: the next pass would trace
				// the same path through the same world and repeat this one, again and
				// again until the slide-plane list filled. It happens to a body wedged
				// between two others, whose push-out is blocked from the start (an
				// inside start reports t=0 whatever the heading) or which only touches
				// the first in spacial order: a stack did five such passes a body a
				// tick, each a full trace plus the pushes' own. Stop now as that would,
				// unless the iteration budget would have run out first.
				if (!partner_moved && !responded && old_pos == traced_from && new_pos == traced_to &&
				    loop + max_slide_planes - num_slide_planes < config_.max_collision_iterations) {
					new_pos.set(old_pos);
					break;
				}
			}
		} else {
			break;
		}
		loop++;
	}

	try_deactivate(body, new_pos, dt);

	body->set_position_direct(new_pos);

	// Only a body that met something this tick, and only on a whole-tick call (the
	// angular-CCD sub-steps share one gather, and the last of them places the body).
	if (whole_tick && !first_contact && body->active_ && body->collide_with_scope_ != 0)
		rest_contacts(body, new_pos);
}

// The sweep records one point against the first partner it stops on, and slides on.
// That is right for a fast body, and wrong for one at rest: a plank across three
// others touches only one of them per tick, at a corner of the overlap, so the solve
// can't stop its fall (the impulse there mostly spins it) and the other two never
// carry it. It keeps its position, because the sweep stops it, and gathers g·dt of
// velocity a tick until it tips off, with all of that at once: a tower stood for
// about two seconds and gained kinetic energy throughout.
//
// So, once the body is placed, every partner it touches there gets the manifold the
// speculative path clips (hop::manifold_for_solids), replacing the sweep's single
// point. Positions are not touched; only what the velocity solve sees changes.
// Spheres keep the sweep's point, which is their whole contact, and traceables keep
// theirs (their surfaces are keyed per face; see record_surfaces).
template <typename T, typename Q> void simulator<T, Q>::rest_contacts(solid<T, Q> * body, const vec3<T> & at) {
	// A sphere touches anything at one point, which the sweep already found.
	auto only_spheres = [](const solid<T, Q> * s) {
		for (const auto & sh : s->get_shapes())
			if (sh->get_type() != shape_type::sphere)
				return false;
		return true;
	};
	if (only_spheres(body))
		return;
	const trace_query query {body->collide_with_scope_};
	segment<T> here;
	here.set_start_end(at, at);
	collision<T, Q> col;
	contact_point<T> manifold[max_manifold_points];
	for (int i = 0; i < num_spacial_collection_; ++i) {
		auto * s2 = spacial_collection_[i];
		if (s2 == body || (body->collide_with_scope_ & s2->collision_scope_) == 0)
			continue;
		if (!body->should_collide(s2) || !s2->should_collide(body))
			continue;
		bool traceable = false;
		for (const auto & sh : s2->get_shapes())
			traceable = traceable || sh->get_type() == shape_type::traceable;
		if (traceable || only_spheres(s2))
			continue;
		col.reset();
		col.time = tr::one();
		discovery_test(col, body, here, s2, query);
		if (col.time >= tr::one() && col.depth <= T {})
			continue;
		int n = hop::manifold_for_solids(manifold, max_manifold_points, col, body, s2, config_.speculative_margin,
		                                 config_.epsilon, query);
		if (n == 0)
			continue; // keep whatever the sweep recorded
		// The sweep stops an epsilon short of what it hits, and will never close that
		// last epsilon: that gap is touching. Left in, the solve read a resting body
		// as still approaching and let it keep a closing speed it never used.
		for (int k = 0; k < n; ++k)
			manifold[k].separation -= config_.epsilon;
		auto * slot = add_or_refresh_manifold(0, body, s2, manifold, n, at);
		slot->manifold_tick = current_tick_;
		sub(slot->offset, at, s2->position_);
	}
}

// Deactivation/sleep decision, shared by update_solid and commit_solid.
template <typename T, typename Q> void simulator<T, Q>::try_deactivate(solid<T, Q> * body, const vec3<T> & new_pos, T dt) {
	if (config_.deactivate_count > 0 && body->deactivate_count_ >= 0) {
		// The motion this tick is what the rest test judges, not velocity_: the
		// swept-collision snap can leave a residual velocity in a body whose
		// position never drifts.
		vec3<T> disp;
		sub(disp, new_pos, body->position_);
		if (at_rest(body, disp, body->angular_velocity_, dt)) {

			// If gravity is non-zero, we only increment the deactivation count if
			// we are actually supported by something (contact or constraint).
			// An infinite-mass body the game isn't driving (no velocity, no spin) is a
			// fixture: a wall or a floor. Nothing in the simulation can move it, and
			// the game wakes it when it does (set_velocity, set_position), so it can
			// sleep at once and needs no support. A driven one, such as a slow lift
			// or a fan turning in place, must stay awake to keep moving: at_rest
			// lets slow motion and kinematic spin through.
			const bool fixture = body->has_infinite_mass() && is_zero(body->velocity_) &&
			                     is_zero(body->angular_velocity_);
			bool supported = false;
			if (is_zero(config_.gravity) || fixture) {
				supported = true; // nothing to fall under, or nothing that can fall
			} else {
				for (int k = 0; k < body->touch_count_; ++k) {
					// Only a genuinely load-bearing contact counts as support, not
					// mere proximity. Margin-shell discovery (speculative pipeline)
					// records touches for neighbours up to speculative_margin away; without
					// this gap check a body merely *near* another would be deemed
					// supported and sleep mid-air. Default-pipeline touches always
					// have separation <= 0 (post-push-out), so they still qualify.
					//
					// accum_n is the second half of the question, and the honest half: a
					// contact the solver had to push on is bearing load whatever its gap
					// reads. A speculative body settles at exactly the slop gap, and the
					// trace math that measures it rounds — 0.001000047 against a slop of
					// 0.001 is the same contact, but the gap test alone calls it thin air
					// and the body never sleeps. Proximity touches carry no impulse, so
					// this admits nothing the gap test was written to exclude.
					const auto & slot = body->touches_[k];
					if (slot.last_tick != current_tick_)
						continue;
					// A body is supported if ANY point of a fresh slot is load-bearing.
					// One corner of a manifold under load holds the body up just as a
					// single contact does.
					for (int q = 0; q < slot.point_count; ++q) {
						if (slot.points[q].separation <= config_.speculative_slop || slot.points[q].accum_n > T {}) {
							supported = true;
							break;
						}
					}
					if (supported)
						break;
				}
				if (!supported && !body->constraints_.empty()) {
					supported = true; // joints_allow_sleep checks whether they are loaded
				}
			}

			if (supported) {
				body->deactivate_count_++;
				// A fixture needn't wait out the count; see above.
				const bool still_long_enough = body->deactivate_count_ > config_.deactivate_count || fixture;
				if (still_long_enough && joints_allow_sleep(body))
					sleep_with_partners(body);
			} else {
				body->deactivate_count_ = 0;
			}
		} else {
			body->deactivate_count_ = 0;
		}
	}
}

// Whether s's constraints let it sleep. Not while one is loaded, or otherwise both
// endpoints can sleep at non-equilibrium and freeze the system. (is_loaded's argument is
// a distance tolerance, how far the constraint may sit from rest and still count as
// unloaded, so it is epsilon, not deactivate_speed: that is a velocity, and fed here it
// let a spring freeze a full deactivate_speed away from rest, 0.2 m past a 2 m rest
// length, before its endpoints went to sleep.) Never when constrained to an
// infinite-mass body: the constraint is a persistent external force, a spring anchored
// to the world. And only when each partner is asleep or has itself been at rest for
// deactivate_count ticks.
template <typename T, typename Q> bool simulator<T, Q>::joints_allow_sleep(const solid<T, Q> * s) const {
	for (const auto * con : s->constraints_) {
		if (con->is_loaded(config_.epsilon))
			return false;
		const solid<T, Q> * other = con->start_solid_.get() != s ? con->start_solid_.get() : con->end_solid_.get();
		if (!other)
			continue;
		if (other->has_infinite_mass())
			return false;
		if (other->active_ && other->deactivate_count_ <= config_.deactivate_count)
			return false;
	}
	return true;
}

// Put s to sleep together with every awake body its constraints join it to, directly or
// through others, as they wake together (solid::activate) — or, if any of them is not
// ready, none of them yet. A body that slept alone would hold its awake partner to a
// frozen one, and the partner, pressed between that and whatever it rests on, can rock
// against it for ever.
template <typename T, typename Q> void simulator<T, Q>::sleep_with_partners(solid<T, Q> * s) {
	auto & group = sleep_group_;
	group.clear();
	group.push_back(s);
	for (size_t i = 0; i < group.size(); ++i) {
		for (auto * con : group[i]->constraints_) {
			solid<T, Q> * other = con->start_solid_.get() != group[i] ? con->start_solid_.get() : con->end_solid_.get();
			if (!other || !other->active_ || std::find(group.begin(), group.end(), other) != group.end())
				continue;
			if (other->deactivate_count_ <= config_.deactivate_count || !joints_allow_sleep(other))
				return;
			group.push_back(other);
		}
	}
	for (auto * b : group)
		b->deactivate();
}

// Whether contact points lie all round a middle, seen along a normal, rather than all to one
// side of it. (centre_over_support looks along gravity, and lets a middle be a margin out.)
template <typename T, typename Q>
bool simulator<T, Q>::surrounds(const contact_point<T> * points, int count, const vec3<T> & middle, const vec3<T> & normal) {
	for (int i = 0; i < count; ++i) {
		vec3<T> out, across, other;
		sub(out, points[i].impact, middle);
		cross(across, normal, out);
		bool left = false, right = false;
		for (int j = 0; j < count; ++j) {
			if (j == i)
				continue;
			sub(other, points[j].impact, middle);
			const T side = dot(across, other);
			left = left || side > T {};
			right = right || side < T {};
		}
		if (!(left && right))
			return false;
	}
	return true;
}

// What stops a landing body is the corner that gets there first, and the body is spun about
// that corner while its middle goes on down. A thick body's middle is still above the
// surface when its other corners land. A thin one's goes through, and from there a mesh or a
// heightfield pushes it out of its far side, if it pushes at all.
//
// Holding the other corners ahead of their landing keeps it up too, but it is the wrong
// landing: they are not down yet, and a tilted box held at all four loses its bounce or
// tips over, which it does not at a fine time step. The core holds nothing but the middle,
// and only when that is about to go through, so other landings are left as they were.
//
// Only an immovable partner is worth it: two free bodies push each other out either way.
// Geometry a manager traces itself, with no solid to it, gets none.
template <typename T, typename Q>
void simulator<T, Q>::add_core_point(contact_point<T> * points, int & count, const solid<T, Q> * body,
                                     solid<T, Q> * partner, const vec3<T> & middle, const vec3<T> & delta,
                                     const collision<T, Q> & col, const trace_query & query) const {
	const T zero {};
	const T closing = -dot(delta, col.normal);
	if (max_manifold_points <= 1 || closing <= zero || !partner || !partner->has_infinite_mass() ||
	    !body->rotates_dynamically())
		return;
	// Half of its thinnest half: as near as its middle may come.
	const aa_box<T> & b = body->local_bound_;
	const T keep = tr::half() * tr::min_val(tr::min_val(tr::min_val(b.maxs.x, -b.mins.x), tr::min_val(b.maxs.y, -b.mins.y)),
	                                        tr::min_val(b.maxs.z, -b.mins.z));
	if (keep <= zero)
		return;
	const T reach = keep + closing;
	segment<T> down;
	down.origin.set(middle);
	mul(down.direction, col.normal, -reach);
	collision<T, Q> under;
	under.reset();
	under.time = tr::one();
	hop::test_segment(under, down, partner, config_.epsilon, query);
	const T facing = dot(under.normal, col.normal);
	if (under.time >= tr::one() || facing <= zero)
		return;

	int at = 0;
	if (count < max_manifold_points) {
		at = count++;
	} else {
		// No room. Points all round the middle hold it up already. If they are all to one
		// side of it, as those at the landed end of a plank are, it takes the place of the
		// one furthest from landing.
		if (surrounds(points, count, middle, col.normal))
			return;
		for (int i = 1; i < count; ++i)
			if (points[i].separation > points[at].separation)
				at = i;
	}
	points[at].impact.set(col.point); // the body's own middle as it lands: no lever, so no turning
	points[at].normal.set(under.normal);
	points[at].separation = under.time * reach * facing - keep;
	points[at].id = core_point_id;
}

// Speculative integrate pass: integrate velocity (semi-implicit Euler) and discover
// contacts along the predicted motion WITHOUT moving the body. Each contact is
// recorded in the touch cache with its signed gap (separation), which
// solve_contacts' speculative target consumes. Covers solid-vs-solid contacts
// found via the broad phase plus manager-injected external geometry (queried at
// the end, recorded against the world anchor). Each partner's primary contact
// passes through the manager's collision_response hook, which can claim it
// (excluding it from the solver) exactly as in update_solid.
template <typename T, typename Q> void simulator<T, Q>::integrate_and_discover(solid<T, Q> * body, T dt) {
	const T zero = T {};
	const T one = tr::one();

	// Reset this tick's NGS position correction (commit_solid folds it in for every
	// body, so it must start at zero whether or not the body gets contacts).
	body->pos_correction_.reset();
	body->rot_correction_.reset();
	body->joint_shift_.reset();

	// Semi-implicit (symplectic) Euler: v += a(x, v)·dt, committed now; position
	// is integrated in the commit pass from the *solved* velocity. The high-order
	// integrators (Heun/RK) target accurate ballistic free flight; a contact
	// solver wants the symplectic step so the post-solve velocity is what moves
	// the body.
	vec3<T> accel;
	update_acceleration(accel, body, body->position_, body->velocity_);
	vec3<T> v(body->velocity_);
	vec3<T> dv;
	mul(dv, accel, dt);
	add(v, dv);
	store_integrated_velocity(body, v, dt);

	if (body->collide_with_scope_ == 0)
		return;

	// Predicted motion this frame (pre-solve), used only to aim the discovery
	// sweep — the body is NOT moved here.
	vec3<T> old_pos(body->position_);
	cap_vec3(old_pos, config_.max_position_component);
	vec3<T> delta;
	mul(delta, v, dt);
	body->discovery_delta_ = delta;

	// Broad phase over the swept motion plus the speculative margin. Use the cached
	// world AABB (already rotate_aabb(local_bound_, orientation_) + position_, and
	// position_ == old_pos here) — the un-rotated local_bound_ omits
	// the solid's orientation and underspans an oriented solid's true extent, missing
	// contacts under its rotated faces.
	T reach = tr::max_val(tr::abs(delta.x), tr::max_val(tr::abs(delta.y), tr::abs(delta.z))) + config_.speculative_margin + config_.epsilon;
	reach += spin_broadphase_reach(body, dt); // cover a spinner's swept surface (0 if not spinning)
	aa_box<T> box(body->world_bound_);
	grow(box, reach);
	num_spacial_collection_ =
	    find_solids_in_aa_box(box, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));

	// Sweep the predicted motion. The speculative margin is applied as a uniform
	// shape inflation in the test below (margin-shell discovery), not as a
	// directional path extension — that is what catches the lateral/omnidirectional
	// resting contacts a bare directional sweep misses. The swept path still spans
	// the full predicted motion, preserving anti-tunneling for fast bodies.
	vec3<T> sweep_end;
	add(sweep_end, old_pos, delta);
	segment<T> path;
	path.set_start_end(old_pos, sweep_end);

	const int bits = body->collide_with_scope_;
	const trace_query query {bits};
	collision<T, Q> col;
	// This tick's manifold against the partner currently being tested. Regenerated per
	// partner (nothing here persists across ticks — see add_or_refresh_manifold).
	contact_point<T> manifold[max_manifold_points];
	int manifold_count = 0;
	bool manifold_is_shared = false;  // clipped, so the partner may mirror it

	// Turn the narrowphase's report of `col` against `partner` into manifold points.
	// The signed gap along the normal is recovered per point: shapes were inflated by
	// speculative_margin, so an overlap of the inflated shapes (time == 0) means the true
	// surfaces are within the margin and the real gap is (margin - inflated_depth) — 0
	// when touching, negative when truly penetrating, positive within the shell. A
	// contact reached only by sweeping this tick (time > 0) is a fast approach; its gap
	// is the distance still to cover to the surface, and a swept hit is one TOI and therefore
	// one point (see the manifold contract in traceable.h).
	auto build_manifold = [&](solid<T, Q> * partner, uint32_t surface) {
		// Attempted for every contact, swept or resting, rather than only for a
		// reported overlap: whether a traceable answers a near-resting query as an
		// overlap or as a short sweep is its own business (they differ), and gating on
		// that silently left one of them on a single point forever.
		//
		// What IS worth gating on is travel. A contact the body has to cross real
		// distance to reach cannot have a witness within the contact margin, so the
		// generator would build support faces — and, against a traceable, fire a probe
		// per face corner — only to discard every one of them. Rejecting on the distance
		// first costs three multiplies and a dot.
		manifold_count = 0;
		manifold_is_shared = false;
		bool worth_clipping = true;
		if (col.depth <= zero && col.time > zero) {
			vec3<T> travel;
			mul(travel, delta, col.time);
			const T reach = config_.speculative_margin + config_.epsilon;
			worth_clipping = length_squared(travel) <= reach * reach;
		}
		// The partner may already have clipped this pair's manifold this tick, and it is
		// the same contact, so mirror it rather than spend a second clip. Both sides then
		// hold the same points in the same order under the same ids, which is what lets
		// the solver pair rows to partner points by ID. Levers stay per-side: each is
		// measured from its own body's swept centre (see add_or_refresh_manifold).
		if (worth_clipping && partner) {
			const typename solid<T, Q>::touch * twin = find_touch(partner, body, surface);
			if (twin && twin->manifold_tick == current_tick_) {
				manifold_count = twin->point_count;
				for (int i = 0; i < manifold_count; ++i) {
					manifold[i].impact.set(twin->points[i].impact);
					neg(manifold[i].normal, twin->points[i].normal);
					manifold[i].separation = twin->points[i].separation;
					manifold[i].id = twin->points[i].id;
				}
				manifold_is_shared = manifold_count > 0;
			}
		}
		if (manifold_count == 0 && worth_clipping) {
			manifold_count = hop::manifold_for_solids(manifold, max_manifold_points, col,
			                                          body, partner, config_.speculative_margin, config_.epsilon,
			                                          query);
			// Only a clipped manifold may be mirrored: the fallback below carries this
			// body's own closing distance, which means nothing to the partner.
			manifold_is_shared = manifold_count > 0 && partner != nullptr;
		}
		if (manifold_count == 0) {
			// Swept contact, or a pair the manifold generator declines: the single point
			// the trace reported.
			manifold[0].impact.set(col.impact);
			manifold[0].normal.set(col.normal);
			manifold[0].id = 0;  // one contact against this partner; nothing to distinguish
			if (col.time <= zero) {
				manifold[0].separation = config_.speculative_margin - col.depth;
			} else {
				vec3<T> to_contact;
				sub(to_contact, col.point, old_pos);
				// col.point is where the path meets the INFLATED shape, so the surface
				// itself lies a margin beyond it. Without that the body is stopped at the
				// shell and comes to rest a margin clear of everything it lands on.
				T gap = -dot(to_contact, col.normal);
				manifold[0].separation = (gap < zero ? zero : gap) + config_.speculative_margin;
			}
			manifold_count = 1;
		}
		add_core_point(manifold, manifold_count, body, partner, old_pos, delta, col, query);
	};

	// Record one discovered contact, or hand it to the manager's custom response.
	// Shared by the broad-phase loop and the manager-geometry query so the signed-gap
	// recovery, collision_response hook, callback recording, touch refresh and wake
	// logic are identical on both. `col` must already hold the hit (time/depth/
	// normal/collider/point); `partner` is the touch partner — a real solid, or
	// static_world_ for manager geometry with no owning solid.
	//
	// collision_response mirrors the update_solid hook: when the manager
	// claims the contact it is NOT recorded, so the contact solve applies no impulse — the
	// manager has taken responsibility and may mutate the solid's velocity/position
	// directly. The `position` out-param is honored as a relocation (commit_solid
	// integrates from it); `remainder` is the predicted motion this tick, which is
	// informational here — the speculative path derives the committed position from
	// the *solved* velocity, so there is no slide remainder to consume. (A manager
	// that relocates the body this way should zero its velocity too if it wants it
	// to stay put. Contacts discovered later this tick are not re-traced from the
	// new position, unlike update_solid's slide loop, so claim-and-relocate is intended
	// for the destroy / single-contact cases.)
	//
	// `primary` is the contact a single-result trace would have given. Only it reaches
	// callbacks and collision_response; the other surfaces of the same partner (a mesh
	// corner's walls) only refresh their slots, so handlers see one contact per partner.
	auto record_contact = [&](solid<T, Q> * partner, uint32_t surface, bool primary) {
		const vec3<T> & n = col.normal;
		const bool partner_is_world = (partner == &static_world_);

		// Relative velocity at contact (self - partner), for callback + wake logic.
		if (col.collider)
			sub(col.velocity, body->velocity_, col.collider->velocity_);
		else
			col.velocity.set(body->velocity_);

		// Callback recording, suppressed on sustained contact (as update_solid).
		typename solid<T, Q>::touch * existing = find_touch(body, partner);
		bool sustained = (existing != nullptr && existing->last_tick == current_tick_ - 1);
		if (primary && !sustained)
			record_collision(body, col);

		// Manager-owned custom response (destroy on impact, character controller,
		// bounce pad, ...). A claimed contact is excluded from the solver.
		if (primary && manager_) {
			vec3<T> position(old_pos);
			vec3<T> remainder(delta);
			if (manager_->collision_response(body, position, remainder, col)) {
				if (position != old_pos) {
					old_pos.set(position);
					body->set_position_direct(position);
				}
				return;  // claimed: no solver touch, no wake
			}
		}

		// ext_dv_unearned_ stays 1 on this path: it discovers contacts without moving, so
		// none of the tick's external increment has been earned by travel.
		auto * refreshed = add_or_refresh_manifold(surface, body, partner, manifold, manifold_count,
		                                           col.point);
		if (manifold_is_shared) // never null: a slot is always found, appended or evicted
			refreshed->manifold_tick = current_tick_;

		// Wake a real sleeping partner so it participates in the solve (the world
		// anchor never sleeps).
		//
		// On the approach the bodies actually had, not the one this tick's gravity
		// just manufactured. A body resting on a floor re-acquires g·dt of closing
		// speed every single tick — 0.33 m/s at 60Hz and 20 m/s², well over
		// deactivate_speed — so a settled body and the floor under it woke each
		// other forever and neither could ever sleep. (n runs partner→solid, so the
		// external increment's contribution to the approach is -dot(ext_dv, n).)
		//
		// From the raw approach, unclamped: a clamp at zero must come after the
		// increment is taken out. A body under its partner separates from it by
		// exactly its own g·dt; clamped first, that reads as 0, the correction then
		// adds g·dt back, and a still stack wakes itself.
		vec3<T> wake_dv(body->ext_dv_);
		if (!partner_is_world)
			sub(wake_dv, partner->ext_dv_);
		const T wake_speed = dot(wake_dv, n) - dot(col.velocity, n);
		if (!partner_is_world && !partner->has_infinite_mass() && // see update_solid's copy
		    (partner->collide_with_scope_ & body->collision_scope_) != 0 &&
		    partner->should_collide(body) && wake_speed > config_.deactivate_speed) {
			partner->activate();
		}
	};

	// A traceable or manager reports the other surfaces it touches beside the blocking
	// hit (traceable.h). Each gets a slot of its own against the same partner, so a body
	// in a corner of one mesh holds the floor and both walls. The primary contact comes
	// first and keys its slot first; any further report of the same surface is skipped.
	contact_list<T, Q> extras;
	const T same_surface = tr::from_milli(950);
	auto record_surfaces = [&](solid<T, Q> * partner, bool keyed) {
		const collision<T, Q> primary = col;
		solid<T, Q> * clip_against = partner == &static_world_ ? nullptr : partner;
		const uint32_t key = keyed ? surface_key(body, partner, col.normal) : 0;
		build_manifold(clip_against, key);
		record_contact(partner, key, true);
		for (int k = 0; k < extras.count; ++k) {
			const collision<T, Q> & e = extras.items[k];
			bool seen = dot(e.normal, primary.normal) > same_surface;
			for (int m = 0; m < k && !seen; ++m)
				seen = dot(e.normal, extras.items[m].normal) > same_surface;
			if (seen)
				continue;
			col = e;
			const uint32_t ekey = surface_key(body, partner, col.normal);
			build_manifold(clip_against, ekey);
			record_contact(partner, ekey, false);
		}
		col = primary;
	};

	for (int i = 0; i < num_spacial_collection_; ++i) {
		auto * s2 = spacial_collection_[i];
		if (s2 == body)
			continue;
		if ((bits & s2->collision_scope_) == 0)
			continue;
		if (!body->should_collide(s2) || !s2->should_collide(body))
			continue;

		// A traceable already reports what the body touches at the start alongside the
		// sweep, so only a partner made of primitives needs asking again (below).
		bool traceable = false;
		for (const auto & sh : s2->get_shapes())
			traceable = traceable || sh->get_type() == shape_type::traceable;

		col.reset();
		col.time = one;
		extras.count = 0;
		discovery_test(col, body, path, s2, query, traceable ? &extras : nullptr);
		if (!traceable && col.time >= one && col.depth <= zero && (s2->inv_mass_ <= zero || !s2->active_)) {
			// The narrowphase does not report an overlap the mover is heading out of,
			// and between two awake bodies that loses nothing: the one heading in
			// reports it. A partner that runs no discovery of its own reports nothing:
			// a sleeper, or an immovable solid (a wall). A body resting under a sleeper
			// — its own predicted motion is gravity's, away — or one whose own velocity
			// points off a wall while the crowd behind it pushes it in, would have no
			// contact at all and could be pressed through without limit. Ask again where
			// it stands; a zero-length path is reported whichever way it faces.
			segment<T> here;
			here.set_start_end(old_pos, old_pos);
			col.reset();
			col.time = one;
			discovery_test(col, body, here, s2, query);
		}
		if (col.time >= one && col.depth <= zero)
			continue; // not within the inflated shell and not swept into this tick

		record_surfaces(s2, traceable);
	}

	// --- Manager-injected geometry ---
	// External static geometry the manager owns (level BSP / heightfield / trimesh
	// registered outside hop) is not in solids_, so the broad-phase loop above
	// can't reach it. Query the manager along the same swept path with the
	// speculative margin and fold its contacts into the solver the same way. With no
	// owning solid the partner is the immovable world anchor; if the manager attaches
	// a real collider we use it.
	if (manager_) {
		collision<T, Q> out[1 + contact_list<T, Q>::capacity];
		const int n = manager_->trace_solid(out, 1 + contact_list<T, Q>::capacity, body, path, query,
		                                    config_.speculative_margin);
		if (n > 0) {
			col = out[0];
			extras.count = 0;
			for (int k = 1; k < n; ++k)
				if (out[k].collider == out[0].collider)
					extras.items[extras.count++] = out[k];
			record_surfaces(col.collider ? col.collider : &static_world_, true);
		}
	}
}

template <typename T, typename Q> bool simulator<T, Q>::correction_quat(const solid<T, Q> * s, quat<Q> & dq) const {
	const T angle = detail::guard_length(s->rot_correction_); // a guard: the axis divides by it
	if (angle <= config_.epsilon)
		return false;
	set_quat_from_axis_angle(dq, unit_as<Q>(s->rot_correction_, angle), scalar_cast<Q>(angle));
	return true;
}

// Speculative commit pass: commit position from the solved velocity plus the NGS
// position correction, then run the shared deactivation logic. The correction is
// a pseudo-position (velocity is untouched), so it removes penetration without
// adding energy.
template <typename T, typename Q> void simulator<T, Q>::commit_solid(solid<T, Q> * body, T dt) {
	vec3<T> old_pos(body->position_);
	cap_vec3(old_pos, config_.max_position_component);
	vec3<T> delta;
	mul(delta, body->velocity_, dt);
	vec3<T> new_pos;
	add(new_pos, old_pos, delta);
	add(new_pos, body->pos_correction_);  // NGS pseudo-position correction
	cap_vec3(new_pos, config_.max_position_component);

	// Discovery only knows the contacts within speculative_margin of the body's OWN
	// predicted path. The solve can carry it well off that path — the crowd behind
	// pushes a body whose own velocity pointed away from a wall — and nothing then
	// stops it at geometry it never discovered. When the committed move leaves the
	// region discovery covered, sweep it against immovable geometry and stop at the
	// first hit. A move inside that region (the usual case) is committed as before.
	//
	// A joint's projection is exempt: it moves an end into geometry on purpose when
	// both ends are held (see project_joints), so its share is set aside, the rest is
	// checked, and the share is added back.
	if (body->collide_with_scope_ != 0) {
		sub(new_pos, body->joint_shift_);
		vec3<T> rel, closest, off;
		sub(rel, new_pos, old_pos);
		const vec3<T> & pred = body->discovery_delta_;
		const T den = length_squared(pred);
		closest.reset();
		if (den > tr::epsilon_squared(config_.epsilon))
			mul(closest, pred, project_unit_ratio(dot(pred, rel), den)); // clamped before dividing
		sub(off, rel, closest);
		const T reach = config_.speculative_margin;
		if (length_squared(off) > reach * reach)
			clamp_to_static(body, old_pos, new_pos);
		add(new_pos, body->joint_shift_);
		cap_vec3(new_pos, config_.max_position_component);
	}

	try_deactivate(body, new_pos, dt);
	body->set_position_direct(new_pos);

	// The angular half of the same pseudo-correction (rigid joints only — nothing
	// else writes it). Pure geometry, like the translation: the body is turned, its
	// angular velocity is not, so nothing here hands the solve energy back.
	quat<Q> dq;
	if (correction_quat(body, dq)) {
		quat<Q> q;
		mul(q, dq, body->orientation_q_);
		normalize(q);
		body->set_orientation_from_quat(q);
	}
}

// Iterative non-linear Gauss–Seidel position solver. Accumulates a per-body
// pseudo-position correction (solid::pos_correction_, zeroed in the integrate pass and folded
// into the commit), never touching velocity — so it removes penetration without
// adding energy, unlike a velocity-level Baumgarte term. "Non-linear" because each
// pair's separation is re-derived from the running correction every visit, so the
// corrections from a body's several contacts converge (a floor pushing up and a
// neighbour pushing down see each other) instead of blindly summing — the failure
// mode of a one-shot projection, which over-displaced and ejected bodies.
template <typename T, typename Q> void simulator<T, Q>::correct_positions() {
	const T zero = T {};
	// Start every participating body from a zero correction. Active bodies were
	// already zeroed in the integrate pass; this additionally clears sleeping partners (skipped
	// in the integrate pass) whose stale correction would otherwise corrupt the re-derivation.
	// The pass runs on a dense copy indexed like solver_bodies_, not on the solids
	// themselves (4 KB apiece), and is written back once at the end.
	position_bodies_.resize(solver_bodies_.size());
	auto start = [this](int i, const solid<T, Q> * s) {
		position_body & pb = position_bodies_[i];
		pb.pos.reset();
		pb.rot.reset();
		pb.free = s->active_ && s->uses_speculative_solve();
	};
	for (auto & p : contact_pairs_) {
		start(p.index_a, p.a);
		start(p.index_b, p.b);
	}
	for (auto & r : joint_rows_) {
		start(r.index_a, r.a);
		if (r.b)
			start(r.index_b, r.b);
	}
	for (int iter = 0; iter < config_.position_iterations; ++iter) {
		// With unchanged pseudo-positions, a later NGS pass would visit the
		// exact same separations. Once a full pass applies no correction, the
		// remaining iterations cannot make progress.
		bool corrected = false;
		for (auto & p : contact_pairs_) {
			// Only an awake speculative body absorbs correction here: sleeping/static
			// bodies and sweep_slide bodies are immovable supports (a sweep_slide body
			// never folds pos_correction_ — it placed itself in the integrate pass — so giving it a
			// share would silently drop that correction). Zero their inverse mass so a
			// speculative body takes the whole correction against such a partner.
			position_body & pa = position_bodies_[p.index_a];
			position_body & pb = position_bodies_[p.index_b];
			const bool a_free = pa.free;
			const bool b_free = pb.free;
			T inv_a = a_free ? p.inv_ma : zero;
			T inv_b = b_free ? p.inv_mb : zero;
			T inv_sum = inv_a + inv_b;
			if (inv_sum <= zero)
				continue;
			// A manifold's points sit at the CORNERS of a face, and a corner that is
			// 3 mm deep while the opposite one is 8 mm clear is asking to be TURNED out
			// of the surface, not shoved. Correcting it by translation alone lifts the
			// clear corner with it, so the body never levels — it rides up bodily,
			// re-penetrates on the next tick, and the velocity solve is left fighting a
			// position pass that keeps recreating the tilt. Sandwich such a body between
			// two others and the fight compounds into a rocking that grows until the
			// stack falls through itself. (The joint rows below carry the angular half
			// for the same reason.)
			const bool spin_a = a_free && p.a_rotates;
			const bool spin_b = b_free && p.b_rotates;
			const bool angular = spin_a || spin_b;
			// Where the contact has been pushed to so far this pass. For the small angles
			// at stake, R(d)*r ~ r + d x r.
			vec3<T> rel;
			sub(rel, pb.pos, pa.pos);
			if (angular) {
				vec3<T> twist;
				if (spin_b) {
					cross(twist, pb.rot, p.r_b);
					add(rel, twist);
				}
				if (spin_a) {
					cross(twist, pa.rot, p.r_a);
					sub(rel, twist);
				}
			}
			T cur_sep = p.separation + dot(rel, p.normal);
			// Only penetration beyond the slop band is corrected.
			T pen = -cur_sep - config_.speculative_slop;
			if (pen <= zero)
				continue;
			T corr = pen * config_.position_baumgarte;
			if (corr <= zero)
				continue;
			corrected = true;
			if (!angular) {
				// p.normal points from a toward b: push b along +normal and a along
				// -normal, each by its share of the inverse mass. Bit-identical to the
				// translation-only pass for every non-rotating body.
				if (inv_b > zero) {
					vec3<T> d;
					mul(d, p.normal, corr * (inv_b / inv_sum));
					add(pb.pos, d);
				}
				if (inv_a > zero) {
					vec3<T> d;
					mul(d, p.normal, corr * (inv_a / inv_sum));
					sub(pa.pos, d);
				}
				continue;
			}
			// Angular: a pseudo-impulse along the normal at the contact's lever arms,
			// read as displacement. The effective mass is the same one the velocity
			// sweep uses — the response of the contact to an impulse IS its response to a
			// push — minus the linear share of any end that cannot move.
			T eff = p.eff_n - p.inv_m_sum + inv_sum;
			// I⁻¹(r×n) is cached as ang_n_a/ang_n_b for every rotating end.
			if (!spin_a && p.a_rotates) {
				vec3<T> rxn;
				cross(rxn, p.r_a, p.normal);
				eff -= dot(rxn, p.ang_n_a);
			}
			if (!spin_b && p.b_rotates) {
				vec3<T> rxn;
				cross(rxn, p.r_b, p.normal);
				eff -= dot(rxn, p.ang_n_b);
			}
			if (eff <= zero)
				continue;
			const T lambda = corr / eff;
			if (inv_b > zero) {
				vec3<T> d;
				mul(d, p.normal, lambda * inv_b);
				add(pb.pos, d);
			}
			if (inv_a > zero) {
				vec3<T> d;
				mul(d, p.normal, lambda * inv_a);
				sub(pa.pos, d);
			}
			if (spin_b) {
				vec3<T> dw;
				mul(dw, p.ang_n_b, lambda);
				add(pb.rot, dw);
			}
			if (spin_a) {
				vec3<T> dw;
				mul(dw, p.ang_n_a, lambda);
				sub(pa.rot, dw);
			}
		}
		// Rigid joints, in the same sweep and against the same running corrections, so a
		// bone a floor has just pushed up drags its neighbours with it.
		//
		// This is a full pseudo-impulse, angular half included, and that is not
		// optional: a pin's error is mostly ROTATIONAL. The integrate pass steps a body's
		// orientation with the ω it held BEFORE the solve, so a bone the contact solver
		// is about to spin has already turned by the wrong amount and its anchor has
		// walked off its partner's by roughly Δω·|r|·dt. Sliding the bone sideways to
		// close that gap only opens the next joint along — measured, a translation-only
		// pass left a corpse sagging 25 cm at the wrists. Turning the body instead costs
		// one extra vec3 of scratch and closes it exactly.
		//
		// Why here and not as a velocity bias: a Baumgarte term in the velocity sweep
		// would do the same job and hand the chain real energy for it, and a corpse
		// lying on a floor is a machine for converting that into a permanent shiver —
		// each bone's single corner contact torques it, the bias answers, and 21 bones
		// buzz at 7 rad/s forever and never sleep. A pseudo-impulse moves the geometry
		// and leaves the velocities alone, so there is nothing to feed back.
		for (auto & r : joint_rows_) {
			// Only an awake speculative body absorbs correction, exactly as above.
			position_body & ja = position_bodies_[r.index_a];
			position_body * jb = r.b ? &position_bodies_[r.index_b] : nullptr;
			const bool a_free = ja.free;
			const bool b_free = jb && jb->free;
			if (!a_free && !b_free)
				continue;
			const T inv_a = a_free ? r.inv_ma : zero;
			const T inv_b = b_free ? r.inv_mb : zero;
			const bool spin_a = a_free && r.a_rotates;
			const bool spin_b = b_free && r.b_rotates;
			// Where each anchor has been pushed to so far this pass. The lever turns
			// with the running angular correction: for the small angles at stake,
			// R(δ)·r ≈ r + δ × r.
			vec3<T> anchor_a, anchor_b, twist, err;
			add(anchor_a, r.a->position_, r.r_a);
			add(anchor_a, ja.pos);
			if (spin_a) {
				cross(twist, ja.rot, r.r_a);
				add(anchor_a, twist);
			}
			anchor_b = r.anchor_b;
			if (jb) {
				add(anchor_b, jb->pos);
				if (spin_b) {
					cross(twist, jb->rot, r.r_b);
					add(anchor_b, twist);
				}
			}
			sub(err, anchor_b, anchor_a);
			if (length_squared(err) <= config_.epsilon * config_.epsilon)
				continue;
			// The same K the velocity sweep uses — the response of the anchor pair to a
			// push is the response to an impulse, read as displacement. Full-strength
			// bodies only: freezing an anchor mid-pass by zeroing its inverse mass would
			// need K rebuilt, so a row with an immovable end simply over-corrects the
			// free one slightly and the next iteration takes up the rest.
			mul(err, -r.bias);
			vec3<T> lambda;
			mul(lambda, r.eff_inv, err);
			corrected = true;
			if (inv_a > zero) {
				vec3<T> d;
				mul(d, lambda, -inv_a);
				add(ja.pos, d);
			}
			if (inv_b > zero) {
				vec3<T> d;
				mul(d, lambda, inv_b);
				add(jb->pos, d);
			}
			if (spin_a) {
				vec3<T> rxj, dw;
				cross(rxj, r.r_a, lambda);
				apply_inv_inertia_world(r.a, rxj, dw);
				sub(ja.rot, dw);
			}
			if (spin_b) {
				vec3<T> rxj, dw;
				cross(rxj, r.r_b, lambda);
				apply_inv_inertia_world(r.b, rxj, dw);
				add(jb->rot, dw);
			}
		}
		if (!corrected)
			break;
	}
	auto finish = [this](int i, solid<T, Q> * s) {
		s->pos_correction_.set(position_bodies_[i].pos);
		s->rot_correction_.set(position_bodies_[i].rot);
	};
	for (auto & p : contact_pairs_) {
		finish(p.index_a, p.a);
		finish(p.index_b, p.b);
	}
	for (auto & r : joint_rows_) {
		finish(r.index_a, r.a);
		if (r.b)
			finish(r.index_b, r.b);
	}
}

// Joint projection; see simulator_config::joint_projection for what it is for. Over constraints_ rather
// than joint_rows_, because build_joint_rows drops a row with both ends asleep and a rig
// that settled stretched and went quiet is one of the states this repairs.
//
// Two passes, and the order is the content: first the joints with a HELD end (a world
// point, an infinite-mass mover, a sleeping body), moving the free end onto it; then the
// rest, parent-before-child, moving whichever end the first pass did not place. One body
// moves once a tick. A single sweep does nothing at all on a chain held at its far end —
// the joint nearest the hold moves the next bone in and the next joint moves it straight
// back, same tick (1.351 m of open pin, the no-projection number, which is what
// test_joint_projection_bounds_carry measures with the held pass taken out).
//
// A constraint's start is the parent and its end the child, and insertion order follows
// the tree: see add_constraint. A joint inside its tolerance is skipped, so a satisfied
// rig cannot tell this exists — asserted as bit equality in test_simulator.cpp.
template <typename T, typename Q> void simulator<T, Q>::project_joints() {
	const T zero = T {};
	if (config_.joint_projection <= zero)
		return;
	// An end this pass can move now. A sweep_slide body placed itself in the integrate pass and never
	// folds pos_correction_, an infinite-mass body is the scene rather than a thing in it,
	// and a sleeping body is skipped by the whole tick — anchors, all three, which is how
	// correct_positions reads them too.
	auto settable = [](const solid<T, Q> & s) {
		return s.active_ && s.uses_speculative_solve() && !s.has_infinite_mass();
	};
	// The anchor where the commit will leave it, which needs the pseudo-rotation as a real
	// quaternion and NOT as correct_positions' r + d×r. That linearisation asks for
	// rotations that cannot exist once a pin's error is large against its lever arm — 2.5
	// to 3.4 radians, measured — and reads as if the anchor had arrived, so this pass
	// would see 0.14 m on a joint 0.49 m open and do nothing at all.
	auto anchor_now = [this](const solid<T, Q> * s, const vec3<T> & local, vec3<T> & out) {
		vec3<T> lever;
		anchor_lever(lever, s, local);
		quat<Q> dq;
		if (correction_quat(s, dq)) {
			vec3<T> turned;
			mul(turned, dq, lever);
			lever = turned;
		}
		add(out, s->position_, lever);
		add(out, s->pos_correction_);
	};
	for (int pass = 0; pass < 2; ++pass) {
		const bool held_pass = pass == 0;  // held ends first; see the header
		for (auto & held : constraints_) {
			constraint<T, Q> * c = held.get();
			if (!c || !c->is_active() || c->type_ != constraint<T, Q>::type::rigid)
				continue;
			solid<T, Q> * start = c->start_solid_.get();
			if (!start)
				continue;
			solid<T, Q> * end = c->end_solid_.get();
			if (end == start)
				continue;  // pinned to itself: no relative error to remove

			const bool start_free = settable(*start);
			const bool end_free = end && settable(*end);
			// A world point counts as a held end. Decided before anything is measured: each
			// constraint is visited twice and handled once, so measuring first would throw
			// half of every tick's spans and anchors away.
			const bool anchored = !start_free || !end_free;
			if (anchored != held_pass)
				continue;

			// Local vectors, so the span is orientation-invariant and constant for the
			// life of the joint.
			T span = length(c->local_anchor_a_);
			if (end)
				span += length(c->local_anchor_b_);
			const T tolerance = span * config_.joint_projection;
			if (tolerance <= zero)
				continue;  // no length to measure a stretch against; see simulator_config::joint_projection

			vec3<T> a_world, b_world, err;
			anchor_now(start, c->local_anchor_a_, a_world);
			if (end)
				anchor_now(end, c->local_anchor_b_, b_world);
			else
				b_world = c->end_point_;
			sub(err, a_world, b_world);
			// Squared: in ordinary play every joint fails this and the sqrt is pure loss.
			if (length_squared(err) <= tolerance * tolerance)
				continue;
			const T error = length(err);

			// A pin this far open is not a body at rest. hop holds that rule the other way
			// round already (constraint::is_loaded keeps a loaded pin awake); the sleep test
			// just never re-examines a joint pried open AFTER the bodies slept. Waking is
			// also the only way to move them — see settable — and without it a rig that went
			// quiet stretched stays stretched (test_joint_projection_wakes_a_quiet_rig).
			if (!start->active_ && !start->has_infinite_mass())
				start->activate();
			if (end && !end->active_ && !end->has_infinite_mass())
				end->activate();

			// Held pass: the free end. Otherwise the child — unless the held pass already
			// placed it, and moving the parent to IT is what walks a drag up a limb.
			if (held_pass && !start_free && !end_free)
				continue;  // held at both ends: nothing this pass is allowed to move
			const bool mover_is_start = held_pass ? start_free
			                                      : end->projected_tick_ == current_tick_;
			solid<T, Q> * mover = mover_is_start ? start : end;
			if (mover->projected_tick_ == current_tick_)
				continue;  // moved once already — see the header

			// By the excess only, so the joint is left at the tolerance rather than snapped
			// shut and has nothing to fight the position solver for. `err` runs start to
			// end, so the start end closes it along -err.
			vec3<T> fix;
			mul(fix, err, (error - tolerance) / error);
			if (mover_is_start) {
				sub(mover->pos_correction_, fix);
				sub(mover->joint_shift_, fix);
			} else {
				add(mover->pos_correction_, fix);
				add(mover->joint_shift_, fix);
			}
			mover->projected_tick_ = current_tick_;
		}
	}
}

template <typename T, typename Q> void simulator<T, Q>::report_collisions() {
	reporting_collisions_ = true;
	for (int i = 0; i < num_collisions_; ++i) {
		auto & col = collisions_[i].c;
		// Closing only, as lite: speculative discovery also finds a neighbour being left.
		const T speed = -dot(col.velocity, col.normal);
		if (collisions_[i].hit && hit_cb_ && col.collidee && speed > T {})
			hit_cb_(hit_user_, col.collidee->weak_from_this().lock(),
			        col.collider ? col.collider->weak_from_this().lock() : nullptr, speed, col.normal);
		if (col.collidee) {
			auto & listener = col.collidee->collision_callback_;
			if (listener && col.collider && (col.collidee->collide_with_scope_ & col.collider->collision_scope_) != 0) {
				listener(col);
			}
		}
		if (col.collider) {
			auto & listener = col.collider->collision_callback_;
			if (listener && col.collidee && (col.collider->collide_with_scope_ & col.collidee->collision_scope_) != 0) {
				collision<T, Q> inverted;
				inverted.set(col);
				inverted.invert();
				listener(inverted);
			}
		}
	}
	num_collisions_ = 0;
	reporting_collisions_ = false;
}

template <typename T, typename Q>
void simulator<T, Q>::trace_segment(collision<T, Q> & result,
                                 const segment<T> & seg,
                                 const trace_query & query,
                                 solid<T, Q> * ignore) {
	assert(in_trace_range(seg) && "trace out of range for T; clip rays to the world bounds");
	vec3<T> ep;
	seg.get_end_point(ep);
	aa_box<T> total;
	total.set(seg.origin, seg.origin);
	total.merge(ep);
	num_spacial_collection_ =
	    find_solids_in_aa_box(total, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));
	trace_segment_with_current_spacials(result, seg, query, ignore);
}

template <typename T, typename Q>
void simulator<T, Q>::trace_solid(collision<T, Q> & result, solid<T, Q> * s, const segment<T> & seg, const trace_query & query,
                               bool average_normals) {
	assert(in_trace_range(seg) && "trace out of range for T; clip rays to the world bounds");
	vec3<T> end;
	seg.get_end_point(end);
	aa_box<T> box;
	box.set(seg.origin, seg.origin);
	box.merge(end);
	// Grow by the mover's ORIENTED extent. Adding local_bound_ raw gives a
	// rotated solid a box too small and pointing the wrong way, so a shape whose contact
	// sits away from the trace origin is rejected before the oriented narrowphase ever
	// sees it — the same mistake the per-tick sweep above already avoids.
	aa_box<T> lb;
	s->get_bound_about_position(lb);
	add(box.mins, lb.mins);
	add(box.maxs, lb.maxs);
	num_spacial_collection_ =
	    find_solids_in_aa_box(box, spacial_collection_.data(), static_cast<int>(spacial_collection_.size()));
	trace_solid_with_current_spacials(result, s, seg, query, average_normals);
}


template <typename T, typename Q>
void simulator<T, Q>::trace_segment_with_current_spacials(collision<T, Q> & result,
                                                       const segment<T> & seg,
                                                       const trace_query & query,
                                                       solid<T, Q> * ignore) {
	result.reset();

	collision<T, Q> col;
	for (int i = 0; i < num_spacial_collection_; ++i) {
		auto * s2 = spacial_collection_[i];
		if (s2 != ignore && query.meets(s2->collision_scope_)) {
			col.time = tr::one();
			test_segment(col, seg, s2, query);
			hop::merge_collision(result, col, config_.epsilon, config_.average_normals);
		}
	}

	if (manager_) {
		col.time = tr::one();
		manager_->trace_segment(col, seg, query);
		hop::merge_collision(result, col, config_.epsilon, config_.average_normals);
	}

	if (result.time == tr::one()) {
		seg.get_end_point(result.point);
		result.impact.set(result.point);
	}
}

template <typename T, typename Q>
void simulator<T, Q>::trace_solid_with_current_spacials(collision<T, Q> & result,
                                                     solid<T, Q> * s,
                                                     const segment<T> & seg,
                                                     const trace_query & query,
                                                     bool average_normals,
                                                     solid<T, Q> * ignore,
                                                     solid<T, Q> * ignore2) {
	result.reset();
	if (query.collide_with_bits == 0)
		return;

	collision<T, Q> col;
	for (int i = 0; i < num_spacial_collection_; ++i) {
		auto * s2 = spacial_collection_[i];
		if (s != s2 && s2 != ignore && s2 != ignore2 && query.meets(s2->collision_scope_) && s->should_collide(s2) &&
		    s2->should_collide(s)) {
			col.time = tr::one();
			test_solid(col, s, seg, s2, query);
			hop::merge_collision(result, col, config_.epsilon, average_normals, &solid_trace_pair_normal_);
		}
	}

	if (manager_) {
		col.reset();
		manager_->trace_solid(&col, 1, s, seg, query, T {});  // exact: swept query / public API
		hop::merge_collision(result, col, config_.epsilon, average_normals, &solid_trace_pair_normal_);
	}

	if (result.time == tr::one()) {
		seg.get_end_point(result.point);
		result.impact.set(result.point);
	}
}

template <typename T, typename Q>
bool simulator<T, Q>::constraint_force_on(constraint<T, Q> * c,
                                       solid<T, Q> * s,
                                       const vec3<T> & solid_pos,
                                       const vec3<T> & solid_vel,
                                       vec3<T> & force,
                                       vec3<T> & lever) {
	if (!c->is_active())
		return false;
	// A rigid pin is not a force. It is solved as an impulse in the contact solve (solve_joints)
	// and as a pseudo-position correction in correct_positions, so it contributes
	// nothing to the integrator's acceleration or to the anchor torque.
	if (c->type_ == constraint<T, Q>::type::rigid)
		return false;

	// Lever arm = orientation-rotated local anchor (zero anchor → zero lever, so a
	// center-anchored constraint applies no torque). The endpoint's world
	// position and rigid velocity (v + ω×r) follow from it. `other` is the far end.
	solid<T, Q> * other = nullptr;
	const vec3<T> * other_local = nullptr;
	if (s == c->start_solid_.get()) {
		anchor_lever(lever, s, c->local_anchor_a_);
		other = c->end_solid_.get();
		other_local = &c->local_anchor_b_;
	} else if (s == c->end_solid_.get()) {
		anchor_lever(lever, s, c->local_anchor_b_);
		other = c->start_solid_.get();
		other_local = &c->local_anchor_a_;
	} else {
		return false;
	}

	vec3<T> start_world, self_anchor_vel;
	add(start_world, solid_pos, lever);
	anchor_velocity(self_anchor_vel, s, solid_vel, lever);

	// Far end: another solid's rotating anchor, or a fixed world point (zero velocity,
	// so the relative anchor velocity is just −self).
	vec3<T> end_world, tv;
	if (other) {
		vec3<T> other_lever, other_anchor_vel;
		anchor_lever(other_lever, other, *other_local);
		add(end_world, other->position_, other_lever);
		anchor_velocity(other_anchor_vel, other, other->velocity_, other_lever);
		sub(tv, other_anchor_vel, self_anchor_vel);
	} else {
		end_world = c->end_point_;
		neg(tv, self_anchor_vel);
	}

	vec3<T> tx;
	sub(tx, end_world, start_world);

	T dist = length(tx);
	// Spring: any nonzero displacement engages force (the dist > 0 guard
	// just protects the divide). Rope: only stretched past rest engages.
	T gate = (c->type_ == constraint<T, Q>::type::spring) ? T {} : c->rest_length_;
	if (dist > gate) {
		T scale = (dist - c->rest_length_) / dist;
		mul(tx, scale);
	} else {
		tx.reset();
	}

	mul(tx, c->spring_constant_);
	if (c->damping_constant_ != T {}) {
		mul(tv, c->damping_constant_);
		add(force, tx, tv);
	} else {
		force.set(tx); // an undamped spring or rope
	}
	return true;
}

template <typename T, typename Q>
void simulator<T, Q>::constraint_link(vec3<T> & result,
                                   solid<T, Q> * s,
                                   const vec3<T> & solid_pos,
                                   const vec3<T> & solid_vel) {
	vec3<T> force;
	vec3<T> lever;
	result.reset();
	for (auto * c : s->constraints_) {
		if (constraint_force_on(c, s, solid_pos, solid_vel, force, lever))
			add(result, force);
	}
}

template <typename T, typename Q>
void simulator<T, Q>::accumulate_constraint_torque(solid<T, Q> * s) {
	vec3<T> force;
	vec3<T> lever;
	vec3<T> torque;
	for (auto * c : s->constraints_) {
		// Force evaluated at the start-of-step geometry; the lever × force torque
		// is zero for a center anchor, so only off-center anchors spin the body.
		if (constraint_force_on(c, s, s->position_, s->velocity_, force, lever)) {
			cross(torque, lever, force);
			s->add_torque(torque);
		}
	}
}

// Fold this integration step's external velocity change into s->ext_dv_. `new_v` is the
// body's velocity after the step, before it is committed, so the delta is measured
// against what the body still holds. Additive because the angular-CCD path integrates
// several sub-steps per tick and the whole tick's worth is what solve_contacts wants.
template <typename T, typename Q>
void simulator<T, Q>::accumulate_ext_dv(solid<T, Q> * s, const vec3<T> & new_v) {
	vec3<T> d;
	sub(d, new_v, s->velocity_);
	add(s->ext_dv_, d);
}

template <typename T, typename Q>
void simulator<T, Q>::update_acceleration(vec3<T> & result, solid<T, Q> * s, const vec3<T> & x, const vec3<T> & v) {
	vec3<T> constraint_force;
	vec3<T> fluid_force;
	T zero_val {};

	mul(result, config_.gravity, s->coefficient_of_gravity_);

	if (s->mass_ != zero_val) {
		constraint_link(constraint_force, s, x, v);
		add(constraint_force, s->force_);
		// Contact friction is not a force here; it is a velocity-level
		// constraint with Coulomb cone clamping in solve_contacts.
		if (s->coefficient_of_effective_drag_ != zero_val) { // no drag: the force is zero
			sub(fluid_force, vec3<T> {}, v); // drag against still air: 0 - v, as before (not -v, which flips a +0)
			mul(fluid_force, s->coefficient_of_effective_drag_);
			add(constraint_force, fluid_force);
		}
		mul(constraint_force, s->inv_mass_);
		add(result, constraint_force);
	}
}

template <typename T, typename Q>
typename solid<T, Q>::touch * simulator<T, Q>::find_touch(solid<T, Q> * s, solid<T, Q> * partner) {
	for (int i = 0; i < s->touch_count_; ++i) {
		if (s->touches_[i].partner == partner)
			return &s->touches_[i];
	}
	return nullptr;
}

template <typename T, typename Q>
typename solid<T, Q>::touch * simulator<T, Q>::find_touch(solid<T, Q> * s, solid<T, Q> * partner, uint32_t surface) {
	for (int i = 0; i < s->touch_count_; ++i) {
		if (s->touches_[i].partner == partner && s->touches_[i].surface == surface)
			return &s->touches_[i];
	}
	return nullptr;
}

template <typename T, typename Q>
uint32_t simulator<T, Q>::surface_key(solid<T, Q> * s, solid<T, Q> * partner, const vec3<T> & n) const {
	const T same_surface = tr::from_milli(950);
	uint32_t unused = 0;
	int stale = -1;
	for (int i = 0; i < s->touch_count_; ++i) {
		const auto & t = s->touches_[i];
		if (t.partner != partner)
			continue;
		if (t.surface >= unused)
			unused = t.surface + 1;
		if (t.last_tick == current_tick_)
			continue;  // already this tick's, for another surface
		if (dot(t.normal, n) > same_surface)
			return t.surface;
		if (t.last_tick < current_tick_ - 1 && stale < 0)
			stale = i;
	}
	// A lapsed slot for this partner before a new one, so the table doesn't fill with
	// them. Its accumulators are not carried (add_or_refresh_manifold).
	return stale >= 0 ? s->touches_[stale].surface : unused;
}

template <typename T, typename Q>
typename solid<T, Q>::touch * simulator<T, Q>::add_or_refresh_manifold(
    uint32_t surface, solid<T, Q> * s, solid<T, Q> * partner, const contact_point<T> * pts, int count,
    const vec3<T> & swept_center) {
	const int tick = current_tick_;
	const T zero_val {};
	if (count > max_manifold_points)
		count = max_manifold_points;

	// Locate the slot for this surface of the partner, or make one.
	typename solid<T, Q>::touch * found = find_touch(s, partner, surface);
	bool fresh_slot = false;
	if (!found) {
		if (s->touch_count_ < solid<T, Q>::max_touches) {
			found = &s->touches_[s->touch_count_++];
		} else {
			// Cache full. Evict, in order of preference:
			//  1. a stale slot — not refreshed this tick or last, so no longer a contact;
			//  2. a dynamic partner's slot before an immovable one's: a dynamic partner
			//     holds the same contact in its own table and the solve builds the pair
			//     from either side, but a wall, floor or the manager's world runs no
			//     discovery, so this slot is the only record of that contact. Losing it
			//     let a crowd press a body through a wall it was touching;
			//  3. the slot contributing least to gravity-aligned support (smallest
			//     dot(normal, -gravity)), tie-broken by oldest last_tick. For zero-gravity
			//     scenes every score is zero so this falls back to age.
			auto rank = [&](const typename solid<T, Q>::touch & t) {
				if (t.last_tick < tick - 1)
					return 0;
				return (t.partner && t.partner->inv_mass_ <= zero_val) ? 2 : 1;
			};
			int evict = 0;
			int best_rank = rank(s->touches_[0]);
			T best_score = -dot(s->touches_[0].normal, config_.gravity);
			for (int i = 1; i < solid<T, Q>::max_touches; ++i) {
				const int r = rank(s->touches_[i]);
				T score = -dot(s->touches_[i].normal, config_.gravity);
				if (r < best_rank || (r == best_rank && score < best_score) ||
				    (r == best_rank && score == best_score && s->touches_[i].last_tick < s->touches_[evict].last_tick)) {
					evict = i;
					best_score = score;
					best_rank = r;
				}
			}
			found = &s->touches_[evict];
		}
		fresh_slot = true;
		// A slot claimed by eviction carries the previous partner's dedup marker; left
		// alone it can read as "already built this tick" and silently drop the new
		// partner's pairs from the solve; its manifold marker would likewise offer the
		// new partner points clipped against the old one.
		found->pair_built_tick = -1;
		found->manifold_tick = -1;
	}
	auto & slot = *found;

	// A slot whose last refresh predates the previous tick describes a contact that has
	// since been broken, so its accumulated impulses no longer correspond to anything
	// continuous — warm-starting from them would be unsound. Carrying is also skipped
	// for a slot we just claimed for a different partner.
	const bool carry = !fresh_slot && (slot.last_tick == tick || slot.last_tick == tick - 1);
	const int prev_count = carry ? slot.point_count : 0;

	// Build the new point set into scratch first: matching reads the old points while
	// we write the new ones, and in-place would clobber a source it has yet to read.
	typename solid<T, Q>::touch::point next[max_manifold_points];
	for (int i = 0; i < count; ++i) {
		auto & np = next[i];
		np.impact.set(pts[i].impact);
		np.normal.set(pts[i].normal);
		np.separation = pts[i].separation;
		np.id = pts[i].id;
		// Body-frame contact offset: the contact point relative to s's center at the
		// swept TOI. Since impact == swept_center + support_offset, this is exactly that
		// offset, free of the sweep translation that contaminates (impact - current
		// position). The angular solver re-anchors it at the current center so a fast
		// tangential approach can't fabricate a torque-inducing arm.
		sub(np.lever, pts[i].impact, swept_center);
		// Warm start: inherit last tick's accumulators from the point with the same
		// feature ID. This is the ONLY thing that persists across ticks; the geometry
		// is regenerated. A new ID starts cold, which is correct — it is a contact that
		// did not exist last tick.
		np.accum_n = zero_val;
		np.accum_t.reset();
		for (int j = 0; j < prev_count; ++j) {
			if (slot.points[j].id == np.id) {
				np.accum_n = slot.points[j].accum_n;
				np.accum_t.set(slot.points[j].accum_t);
				break;
			}
		}
	}
	for (int i = 0; i < count; ++i)
		slot.points[i] = next[i];
	slot.point_count = count;

	// The representative the cache-eviction score ranks slots by: the deepest point's
	// normal, i.e. the one with the smallest gap.
	int rep = 0;
	for (int i = 1; i < count; ++i) {
		if (slot.points[i].separation < slot.points[rep].separation)
			rep = i;
	}
	if (count > 0)
		slot.normal.set(slot.points[rep].normal);

	slot.partner = partner;
	slot.surface = surface;
	slot.last_tick = tick;
	return &slot;
}

// Build one row per active rigid constraint. Everything here is fixed for the duration
// of the solve — orientations do not change between the integrate and commit passes — so the lever
// arms and the 3x3 effective mass are derived once and the sweep below is a matrix
// multiply and two adds per visit.
template <typename T, typename Q>
void simulator<T, Q>::build_joint_rows(int nsolids, T dt) {
	joint_rows_.clear();
	const T zero {};
	// How fast a violated limit winds itself back in, as a target relative angular
	// velocity along the recovery axis — the same trick a speculative contact uses to
	// turn a separation distance into a velocity. This is the ONLY thing that closes a
	// violated limit; there is deliberately no position pass (see joint_row::limit_row).
	// It has to be an impulse for two reasons: it propagates down the chain through the
	// pins, where a pseudo-position moves only the row's own two bodies and a shoulder
	// sits 140 degrees outside a 20 degree cone forever; and a contact in the way can
	// REFUSE it, where a pseudo-position simply teleports through and drives the corpse
	// across the floor. The cap is what keeps it from being a catapult.
	const T inv_dt = (dt > zero) ? tr::one() / dt : zero;
	const T max_recover = config_.limit_recovery_max;
	for (auto & held : constraints_) {
		constraint<T, Q> * c = held.get();
		if (!c || !c->is_active() || c->type_ != constraint<T, Q>::type::rigid)
			continue;
		solid<T, Q> * a = c->start_solid_.get();
		if (!a || a->solver_body_index_ < 0 || a->solver_body_index_ >= nsolids)
			continue;
		solid<T, Q> * b = c->end_solid_.get();
		// A solid pinned to itself has no relative motion to solve, and a far end the
		// simulator does not own cannot be moved — fall back to treating it as a fixed
		// world point rather than writing through a bogus solver index.
		if (b == a)
			continue;
		if (b && (b->solver_body_index_ < 0 || b->solver_body_index_ >= nsolids))
			b = nullptr;
		// Both ends asleep or immovable: no free body, nothing to converge.
		if (!a->active_ && (!b || !b->active_))
			continue;

		joint_row r;
		r.a = a;
		r.b = b;
		r.index_a = a->solver_body_index_;
		r.index_b = b ? b->solver_body_index_ : nsolids;
		anchor_lever(r.r_a, a, c->local_anchor_a_);
		if (b) {
			anchor_lever(r.r_b, b, c->local_anchor_b_);
			add(r.anchor_b, b->position_, r.r_b);
		} else {
			r.r_b.reset();
			r.anchor_b = c->end_point_;
		}
		// A SLEEPING endpoint is an anchor, not a free body: zero inverse mass, no spin
		// response. correct_positions and the shock phase already read it that way, and
		// the velocity sweep must agree or it hands a body it has decided is at rest a
		// fresh impulse every tick: corpses lying still with bones turning at 2.5 rad/s
		// inside them.
		const bool a_free = a->active_;
		const bool b_free = b && b->active_;
		r.a_rotates = a_free && a->rotates_dynamically();
		r.b_rotates = b_free && b->rotates_dynamically();
		r.inv_ma = a_free ? a->inv_mass_ : zero;
		r.inv_mb = b_free ? b->inv_mass_ : zero;
		if (r.inv_ma + r.inv_mb <= zero && !r.a_rotates && !r.b_rotates)
			continue;  // two anchors pinned to each other

		// K = (1/ma + 1/mb)I - [r_a]x Ia^-1 [r_a]x - [r_b]x Ib^-1 [r_b]x: the mass the
		// anchor pair presents to an impulse, in every direction at once. Solving all
		// three DOF together is the point — a ball-socket is fully coupled, and taking
		// the axes one at a time converges at a rate that shows up as a sagging chain.
		const T diag = r.inv_ma + r.inv_mb;
		mat3<T> k(diag, zero, zero,
		          zero, diag, zero,
		          zero, zero, diag);
		auto subtract_angular = [&k](const solid<T, Q> * s, const vec3<T> & lever) {
			mat3<T> skew, tmp, term;
			set_skew(skew, lever);
			mul(tmp, skew, s->get_inv_inertia_world());
			mul(term, tmp, skew);
			for (int i = 0; i < 9; ++i)
				k.data[i] -= term.data[i];
		};
		if (r.a_rotates)
			subtract_angular(a, r.r_a);
		if (r.b_rotates)
			subtract_angular(b, r.r_b);
		// Zero threshold, not epsilon: epsilon is a LENGTH, and K's determinant scales
		// with the cube of inverse mass, so a pair of heavy bodies has a legitimately
		// tiny determinant that an epsilon test would reject as singular.
		if (!invert(r.eff_inv, k, zero))
			continue;

		r.damping = c->damping_constant_;
		if (r.damping <= zero)
			r.damping = tr::one();
		else if (r.damping > tr::one())
			r.damping = tr::one();  // over-relaxing a Gauss-Seidel row diverges
		r.bias = c->bias_;
		r.impulse_clamp = c->impulse_clamp_;

		// The angular limits. Everything here is fixed for the solve exactly as K is —
		// orientation does not change between the integrate and commit passes — so the swing-twist
		// decomposition happens once, here, and each sweep below is a dot product and
		// two adds. A limit-free pin (both spans negative) leaves every field alone and
		// costs not one instruction more than a build without limit support.
		if (c->has_limits() && (r.a_rotates || r.b_rotates)) {
			r.limit_relax = c->limit_relaxation_;
			quat<Q> qa, q_rel;
			joint_relative_orientation(qa, q_rel, a->get_orientation_quat(), c->frame_a_,
			                           b ? &b->get_orientation_quat() : nullptr, c->frame_b_);
			T swing {}, twist {};
			vec3<T> swing_axis;
			decompose_swing_twist(q_rel, swing, swing_axis, twist, config_.epsilon);
			T softness = c->limit_softness_;
			if (softness < zero)
				softness = zero;
			else if (softness > tr::one())
				softness = tr::one();
			// Shared by both limits: turn an angle and its span into a world axis, the
			// angular mass the pair presents about it, and how hard the velocity sweep
			// should lean on it.
			auto arm = [&](const vec3<T> & local_axis, T angle, T span, T held,
			               typename joint_row::limit_row & out) {
				if (span < zero)
					return;  // negative span: no limit at all
				const T engage = span * softness;
				if (angle <= engage)
					return;  // deep inside the cone; costs nothing and changes nothing
				vec3<T> axis;
				mul(axis, qa, local_axis);  // parent's joint frame into world
				neg(axis);                  // ...and point it at the way back in
				T spin = zero;
				if (r.a_rotates)
					spin += inv_inertia_along(a, axis);
				if (r.b_rotates)
					spin += inv_inertia_along(b, axis);
				// Neither end can turn about this axis. A limit has no linear half to
				// fall back on, so there is nothing to solve.
				if (spin <= zero)
					return;
				out.on = true;
				out.axis = axis;
				out.eff_spin = tr::one() / spin;
				// Past the span the row is a stop whatever happens below — it never lets
				// the joint open further. The recovery is the other half, and a SETTLED
				// limit winds back only as far as where it settled: it is held out of its
				// cone by something the solver cannot move, and shoving past that every
				// tick only keeps the pair awake.
				const T back_to = (r.limit_settled && held > span) ? held : span;
				const T viol = (angle <= back_to) ? zero : angle - back_to;
				out.recover = viol * inv_dt * c->limit_bias_;
				if (out.recover > max_recover)
					out.recover = max_recover;
				// Inside the soft band the limit only damps the approach, ramping from
				// nothing at softness*span to full at the span. Past the span it is a
				// hard stop and the position pass takes over.
				out.soft = (span > engage) ? (angle - engage) / (span - engage) : tr::one();
				if (out.soft > tr::one())
					out.soft = tr::one();
			};
			// One number for the whole joint: how far outside its cone it actually sits.
			// The settle rule watches this for progress, so it has to be measured before
			// the rows below decide what to do about it.
			T worst_violation {};
			if (c->swing_span_ >= zero) {
				const T over = swing - c->swing_span_;
				if (over > worst_violation)
					worst_violation = over;
			}
			if (c->twist_span_ >= zero) {
				const T over = tr::abs(twist) - c->twist_span_;
				if (over > worst_violation)
					worst_violation = over;
			}
			c->note_limit_violation(worst_violation, swing, twist);
			r.limit_settled = c->limit_settled();

			arm(swing_axis, swing, c->swing_span_, c->get_held_swing(), r.swing);
			// Twist is signed, and its violation axis is +X when the joint has wound one
			// way and -X when it has wound the other — so both directions are the same
			// one-sided row, and only the axis flips.
			vec3<T> twist_axis(tr::one(), zero, zero);
			if (twist < zero) {
				twist_axis.x = -tr::one();
				twist = -twist;
			}
			arm(twist_axis, twist, c->twist_span_, c->get_held_twist(), r.twist);
		}
		joint_rows_.push_back(r);
	}
}

// One Gauss-Seidel visit per joint: drive the relative velocity of the two anchors to
// zero. lambda = K^-1 * (-damping * v_rel), applied as -lambda at a's anchor and
// +lambda at b's, which also torques each body through its lever arm.
template <typename T, typename Q>
void simulator<T, Q>::solve_joints() {
	const T zero {};
	for (auto & r : joint_rows_) {
		solver_body & sa = solver_bodies_[r.index_a];
		solver_body & sb = solver_bodies_[r.index_b];
		// Live surface velocity at each anchor (v + w x r) — w evolves during the sweep,
		// so unlike the lever arms this cannot be precomputed.
		vec3<T> va(sa.velocity), vb(sb.velocity), vrel;
		if (r.a_rotates) {
			vec3<T> w;
			cross(w, sa.angular_velocity, r.r_a);
			add(va, w);
		}
		if (r.b_rotates) {
			vec3<T> w;
			cross(w, sb.angular_velocity, r.r_b);
			add(vb, w);
		}
		sub(vrel, vb, va);
		mul(vrel, -r.damping);
		vec3<T> lambda;
		mul(lambda, r.eff_inv, vrel);
		if (!is_zero(lambda))
			solver_changed_ = true;
		if (r.impulse_clamp > zero) {
			T mag = length(lambda);
			if (mag > r.impulse_clamp)
				mul(lambda, r.impulse_clamp / mag);
		}
		apply_linear(sa, sb, lambda, r.inv_ma, r.inv_mb);
		if (r.a_rotates)
			sub(sa.angular_velocity, spin_change(r.a, r.r_a, lambda));
		if (r.b_rotates)
			add(sb.angular_velocity, spin_change(r.b, r.r_b, lambda));
		if (!r.swing.on && !r.twist.on)
			continue;
		// The angular limits ride on the pin and are solved AFTER it, so each sees the
		// answer the pin has just given. Drive the relative angular velocity along the
		// violation axis to zero; the clamped accumulator is what makes it a stop rather
		// than a hinge, so a limb swinging back off its limit is free the instant it
		// turns around.
		//
		// Pure torque, equal and opposite: whatever a limit does to the bodies' spin it
		// adds no linear momentum, so the pin's own row is the only thing moving them.
		auto solve_limit = [&](typename joint_row::limit_row & lim) {
			if (!lim.on)
				return;
			vec3<Q> wrel;
			sub(wrel, sb.angular_velocity, sa.angular_velocity);
			T lambda = (lim.recover - dot_as<T>(wrel, lim.axis)) * lim.eff_spin * lim.soft * r.limit_relax;
			T next = lim.accum + lambda;
			if (next < zero) {
				lambda = -lim.accum;  // clamp >= 0: the limit pushes back, never pulls in
				next = zero;
			}
			lim.accum = next;
			if (lambda == zero)
				return;
			solver_changed_ = true;
			vec3<T> imp;
			vec3<Q> dw;
			mul(imp, lim.axis, lambda);
			if (r.a_rotates) {
				apply_inv_inertia_world(r.a, imp, dw);
				sub(sa.angular_velocity, dw);
			}
			if (r.b_rotates) {
				apply_inv_inertia_world(r.b, imp, dw);
				add(sb.angular_velocity, dw);
			}
		};
		solve_limit(r.swing);
		solve_limit(r.twist);
	}
}

template <typename T, typename Q>
void simulator<T, Q>::solve_contacts(T dt, bool has_speculative) {
	contact_pairs_.clear();
	// The iterative solve revisits a body through many contacts. Snapshot the
	// mutable velocity state into one dense array and let pairs address it by
	// index, avoiding scattered solid loads/stores in every GS iteration.
	const int nsolids = static_cast<int>(solids_.size());
	// One slot past the static world's is scratch: the coloured order's manifold
	// blocks store a side that is held still there, and nothing reads it.
	solver_bodies_.resize(static_cast<size_t>(nsolids) + 2);
	for (int i = 0; i < nsolids; ++i) {
		auto * s = solids_[i].get();
		s->solver_body_index_ = i;
		solver_bodies_[i].velocity.set(s->velocity_);
		solver_bodies_[i].angular_velocity.set(s->angular_velocity_);
	}
	// Manager-owned geometry resolves through static_world_, which is not in
	// solids_ but still needs a valid immutable solver-state slot.
	static_world_.solver_body_index_ = nsolids;
	solver_bodies_[nsolids].velocity.set(static_world_.velocity_);
	solver_bodies_[nsolids].angular_velocity.set(static_world_.angular_velocity_);

	// Rigid joints share this tick's solver state and iteration budget with the
	// contacts; the indices they address were just assigned above.
	build_joint_rows(nsolids, dt);

	// The phases, in order. Each is its own function so the compiler can inline the
	// small impulse helpers into every one of them: as a single ~1000-line function
	// this blew through GCC's inlining budget, and whether cross() and the impulse
	// appliers were inlined flipped with unrelated edits.
	build_contact_pairs(nsolids);

	if (contact_pairs_.empty() && joint_rows_.empty()) {
		// Nothing to solve, but a support may still have just left a sleeper.
		pushed_sleepers_.clear();
		wake_pushed_sleepers(dt);
		return;
	}

	prepare_contact_pairs(dt);   // 2. vn0 snapshot, restitution target, friction rows
	warm_start_contacts();       // 3.
	iterate_contacts();          // 4. Gauss–Seidel sweeps (contacts + joints)
	apply_rolling_resistance();  // 4a.
	if (has_speculative)
		propagate_shock();         // 4b.
	write_back_contacts();       // 5.
	wake_pushed_sleepers(dt);    // 5a.
	finalize_solver_velocities(nsolids); // 6. cap, then commit to the solids
}

// Relative velocity of the pair at the contact, used by the vn0 snapshot and both
// GS sweeps. On the angular path it is the live surface velocity (v + ω×r) at the
// lever arm — recomputed each visit because ω evolves; for an inv_inertia==0
// kinematic body ω is fixed, so this *is* the kinematic v_bias carry (subsumed, not
// duplicated). The non-angular path is the original v_b − v_a + v_bias, bit-identical.
template <typename T, typename Q>
inline void simulator<T, Q>::contact_point_vrel(const contact_pair & p, vec3<T> & vrel) const {
	const solver_body & sa = solver_bodies_[p.index_a];
	const solver_body & sb = solver_bodies_[p.index_b];
	if (p.has_angular) {
		vec3<T> va = sa.velocity;
		if (p.a_rotates || p.a_kinematic_carry) {
			vec3<T> wxa;
			cross(wxa, sa.angular_velocity, p.r_a);
			add(va, wxa);
		}
		vec3<T> vb = sb.velocity;
		if (p.b_rotates || p.b_kinematic_carry) {
			vec3<T> wxb;
			cross(wxb, sb.angular_velocity, p.r_b);
			add(vb, wxb);
		}
		sub(vrel, vb, va);
	} else {
		sub(vrel, sb.velocity, sa.velocity);
		add(vrel, p.v_bias);
	}
}

// Split a constraint impulse `delta` (a-side convention) across the pair's
// linear velocities by inverse mass — the shared linear half of the three impulse
// appliers below. The inverse masses are passed explicitly (rather than read
// from the pair) so the shock-propagation phase can substitute effective
// masses that zero out frozen anchors.
template <typename T, typename Q>
inline void simulator<T, Q>::apply_linear(solver_body & sa, solver_body & sb, const vec3<T> & delta, T inv_a, T inv_b) {
	const T zero_val {};
	if (inv_a > zero_val) {
		vec3<T> da;
		mul(da, delta, -inv_a);
		add(sa.velocity, da);
	}
	if (inv_b > zero_val) {
		vec3<T> db;
		mul(db, delta, inv_b);
		add(sb.velocity, db);
	}
}

// Apply a constraint impulse `delta` split across the pair by its own inverse
// masses — the general split-impulse step of the warm start and friction visits.
template <typename T, typename Q>
inline void simulator<T, Q>::apply_pair_impulse(contact_pair & p, const vec3<T> & delta) {
	solver_body & sa = solver_bodies_[p.index_a];
	solver_body & sb = solver_bodies_[p.index_b];
	solver_changed_ = true;
	apply_linear(sa, sb, delta, p.inv_ma, p.inv_mb);
	// The same impulse torques each finite-inertia body about the contact
	// point. Δω_a -= Iₐ⁻¹(rₐ × J); Δω_b += I_b⁻¹(r_b × J) (delta is a's-convention
	// J; b receives +J). No-op for inv_inertia==0 bodies (the gate keeps the
	// non-spinning fast path untouched).
	if (p.has_angular) {
		if (p.a_rotates)
			sub(sa.angular_velocity, spin_change(p.a, p.r_a, delta));
		if (p.b_rotates)
			add(sb.angular_velocity, spin_change(p.b, p.r_b, delta));
	}
}

// Specialized apply for a normal-constraint impulse of magnitude `effective`
// along p.normal — the case that runs solver_iterations × npairs × (1 + shock
// passes) times. Shares apply_linear on the linear side; the angular term
// reuses the precomputed p.ang_n_{a,b} (= I⁻¹(r×n)) scaled by `effective`
// instead of recomputing cross + mat3×vec3 per visit. The a_rotates/b_rotates
// gate matches apply_pair_impulse's. The shock phase reaches this through
// solve_normal with a frozen anchor's inverse mass zeroed but its spin response
// kept.
template <typename T, typename Q>
inline void simulator<T, Q>::apply_normal_impulse(contact_pair & p, T effective, T inv_a, T inv_b) {
	solver_body & sa = solver_bodies_[p.index_a];
	solver_body & sb = solver_bodies_[p.index_b];
	vec3<T> delta;
	mul(delta, p.normal, effective);
	solver_changed_ = true;
	apply_linear(sa, sb, delta, inv_a, inv_b);
	if (p.has_angular) {
		if (p.a_rotates) {
			vec3<Q> dw;
			mul_as(dw, p.ang_n_a, effective);
			sub(sa.angular_velocity, dw);
		}
		if (p.b_rotates) {
			vec3<Q> dw;
			mul_as(dw, p.ang_n_b, effective);
			add(sb.angular_velocity, dw);
		}
	}
}

// A friction impulse d1·t1 + d2·t2 through a rotating pair's rows.
template <typename T, typename Q>
inline void simulator<T, Q>::apply_friction_rows(contact_pair & p, T d1, T d2) {
	solver_body & sa = solver_bodies_[p.index_a];
	solver_body & sb = solver_bodies_[p.index_b];
	vec3<T> delta, c;
	mul(delta, p.t1, d1);
	mul(c, p.t2, d2);
	add(delta, c);
	solver_changed_ = true;
	apply_linear(sa, sb, delta, p.inv_ma, p.inv_mb);
	// The spin change I⁻¹(r × (d1·t1 + d2·t2)), from the rows' precomputed I⁻¹(r × t).
	auto spin = [d1, d2](const vec3<T> & ang_t1, const vec3<T> & ang_t2) {
		vec3<Q> dw, dc;
		mul_as(dw, ang_t1, d1);
		mul_as(dc, ang_t2, d2);
		add(dw, dc);
		return dw;
	};
	if (p.a_rotates)
		sub(sa.angular_velocity, spin(p.ang_t1_a, p.ang_t2_a));
	if (p.b_rotates)
		add(sb.angular_velocity, spin(p.ang_t1_b, p.ang_t2_b));
}

// One clamped normal-constraint solve for a pair: drive the relative normal
// velocity to p.target, keep the accumulated impulse non-negative (no sticky
// pull), and apply the resulting split impulse. Shared by the Gauss–Seidel
// normal sweep (cached masses) and the shock-propagation walk (effective masses
// with frozen anchors zeroed). inv_sum is passed in since the caller already
// has it / needs to guard against the immovable-pair (inv_sum == 0) case.
template <typename T, typename Q>
inline void simulator<T, Q>::solve_normal(contact_pair & p, T inv_a, T inv_b, T inv_sum) {
	const T zero_val {};
	vec3<T> vrel;
	contact_point_vrel(p, vrel);  // (v + ω×r) at the contact, or v_b−v_a+v_bias on the linear path
	T vn = dot(vrel, p.normal);
	T lambda_n = (p.target - vn) / inv_sum;
	T new_acc = p.accum_n + lambda_n;
	if (new_acc < zero_val)
		new_acc = zero_val;
	T effective = new_acc - p.accum_n;
	p.accum_n = new_acc;
	if (effective != zero_val)
		apply_normal_impulse(p, effective, inv_a, inv_b);
}

// A rotating pair's friction visit, in its fixed rows (see build_friction_rows): the
// slip cancelled in one step by K⁻¹, the Coulomb clamp below on the 2D accumulator,
// and the change applied through the cached angular responses.
template <typename T, typename Q>
inline void simulator<T, Q>::solve_friction_rows(contact_pair & p, const vec3<T> & vrel) {
	const T v1 = dot(vrel, p.t1);
	const T v2 = dot(vrel, p.t2);
	const T c1 = p.at1;
	const T c2 = p.at2;
	T n1 = c1 - (p.kt11 * v1 + p.kt12 * v2);
	T n2 = c2 - (p.kt12 * v1 + p.kt22 * v2);
	const T mag = length(vec3<T>(n1, n2, T {})); // not sqrt(n1² + n2²): see length()
	if (mag > p.mu_s * p.accum_n && mag > T {}) {
		const T max_d = p.mu_d * p.accum_n;
		if (max_d < mag) {
			const T f = max_d / mag;
			n1 = n1 * f;
			n2 = n2 * f;
		}
	}
	const T d1 = n1 - c1;
	const T d2 = n2 - c2;
	p.at1 = n1;
	p.at2 = n2;
	if (d1 != T {} || d2 != T {})
		apply_friction_rows(p, d1, d2);
}

template <typename T, typename Q>
void simulator<T, Q>::build_contact_pairs(int nsolids) {
	// --- 1. Build the canonical pair list ---
	// Walk every active solid's cache exactly once. For each refreshed slot,
	// look up the partner's slot (if any) and build a single canonical pair
	// covering both sides. The pair_built_tick marker on both slots ensures
	// the pair isn't re-added when we reach the partner's slot later in the
	// iteration. Address ordering only matters for which slot acts as "a vs.
	// b"; the slot we iterate from is always the authoritative source for
	// the refreshed normal / impact data, since the partner may not have a
	// refreshed slot (typical for dynamic→static contacts).
	// Flip traversal each tick to match update()'s alternation (cancels the
	// order-induced directional drift; the canonical a<b pair convention is
	// unaffected — only the build/solve order changes).
	const bool flip = (current_tick_ & 1) != 0;
	for (int si = 0; si < nsolids; ++si) {
		auto * s = solids_[flip ? nsolids - 1 - si : si].get();
		if (!s->active_)
			continue;
		for (int i = 0; i < s->touch_count_; ++i) {
			auto & slot = s->touches_[i];
			if (slot.last_tick != current_tick_)
				continue;
			if (slot.pair_built_tick == current_tick_)
				continue;
			auto * partner = slot.partner;
			if (!partner)
				continue;

			// Canonicalize by the solids' stable insertion ids so we have a
			// reproducible "a < b" within the pair (a raw pointer compare would
			// reorder run-to-run under ASLR; see solid::solve_id_). The stored
			// normal / accum_t conventions then depend on which side a slot
			// belongs to.
			solid<T, Q> * a;
			solid<T, Q> * b;
			if (s->solve_id_ < partner->solve_id_) {
				a = s; b = partner;
			} else {
				a = partner; b = s;
			}
			auto * other_slot = find_touch(partner, s, slot.surface);
			auto * slot_a = (a == s) ? &slot : other_slot;
			auto * slot_b = (a == s) ? other_slot : &slot;
			const bool a_fresh = slot_a && slot_a->last_tick == current_tick_;
			const bool b_fresh = slot_b && slot_b->last_tick == current_tick_;

			// Which side's points become the rows. Both sides normally carry the same
			// manifold (see build_manifold's mirror), but a body sweeping into a
			// resting one takes the single-point path while the resting side clips a
			// full manifold — and a contact that is four rows on one tick and one on
			// the next holds nothing still. Richer wins, ties to `a`: both are
			// properties of the pair, not of traversal order or of who is asleep.
			const bool auth_is_a = (a_fresh && b_fresh)
			    ? slot_a->point_count >= slot_b->point_count
			    : a_fresh;
			auto & src = auth_is_a ? *slot_a : *slot_b;
			auto * mate_slot = auth_is_a ? slot_b : slot_a;
			solid<T, Q> * auth_solid = auth_is_a ? a : b;
			solid<T, Q> * mate_solid = auth_is_a ? b : a;

			// One row per MANIFOLD POINT, sharing a, b and this slot's partner-level
			// data, each with its own normal, lever arms, separation and accumulators.
			// The Gauss-Seidel sweep needs no structural change for this: four rows
			// under a box level it because each row sees its own gap, and that is the
			// entire fix.
			for (int q = 0; q < src.point_count; ++q) {
				auto & pt = src.points[q];
				// The other side's view of this same point, matched by FEATURE ID: the
				// mirror gives both sides the same ids, so the correspondence is exact
				// rather than the nearest-position guess it replaces.
				typename solid<T, Q>::touch::point * mate_pt = nullptr;
				if (mate_slot) {
					for (int j = 0; j < mate_slot->point_count; ++j) {
						if (mate_slot->points[j].id == pt.id) {
							mate_pt = &mate_slot->points[j];
							break;
						}
					}
				}
				// Only a matched point may be WRITTEN to, or four rows alias onto one
				// accumulator and the last wins; an unmatched side warm-starts cold. Its
				// single point is still the right lever arm, which is every pre-manifold
				// path.
				typename solid<T, Q>::touch::point * mate_writeback = mate_pt;
				if (!mate_pt && mate_slot && mate_slot->point_count == 1)
					mate_pt = &mate_slot->points[0];

				contact_pair p;
				p.manifold_rows = static_cast<uint8_t>(src.point_count);
				p.a = a;
				p.b = b;
				p.index_a = a->solver_body_index_;
				p.index_b = b->solver_body_index_;
				// pair.normal: points from a's free side toward b (i.e., the
				// direction that pushes b away from a when we apply +λ to b's
				// velocity along it).
				//
				// A point's normal points from its slot's partner toward its slot's
				// owner. If the authoritative slot is a's, its normal points from b
				// toward a — the opposite of pair.normal. If it is b's, it points
				// from a toward b — same direction.
				if (auth_is_a) {
					neg(p.normal, pt.normal);
				} else {
					p.normal.set(pt.normal);
				}
				p.accum_n = pt.accum_n;
				if (auth_is_a) {
					neg(p.accum_t, pt.accum_t);
				} else {
					p.accum_t.set(pt.accum_t);
				}
				p.separation = pt.separation;  // carried from the authoritative side's point (same as normal/impact)
				// Combine the two bodies' coefficients of restitution. When the
				// bodies' modes differ the higher-precedence one governs (larger
				// enumerator: average < minimum < multiply < maximum). See the
				// restitution_combine precedence contract in solid.h — notably a
				// `minimum` body is NOT immune to a `maximum` partner.
				const T ca = a->material_.restitution;
				const T cb = b->material_.restitution;
				switch (a->material_.combine > b->material_.combine ? a->material_.combine : b->material_.combine) {
				case restitution_combine::minimum: p.cor = ca < cb ? ca : cb; break;
				case restitution_combine::maximum: p.cor = ca > cb ? ca : cb; break;
				case restitution_combine::multiply: p.cor = ca * cb; break;
				case restitution_combine::average:
				default: p.cor = (ca + cb) * tr::half(); break;
				}
				p.core = pt.id == core_point_id;
				if (!p.core) {
					p.mu_s = (a->material_.static_friction + b->material_.static_friction) * tr::half();
					p.mu_d = (a->material_.dynamic_friction + b->material_.dynamic_friction) * tr::half();
					p.mu_roll = (a->material_.rolling_friction + b->material_.rolling_friction) * tr::half();
				}
				// A sleeping body is an anchor for the tick: it takes no gravity and its own
				// supports are not in the solve, so a finite mass here would yield under a
				// load it is in fact holding and the awake body on top would sink into it.
				// What the solve hands it is tallied at the writeback, which decides its waking.
				p.a_asleep = !a->active_ && a->inv_mass_ > T {};
				p.b_asleep = !b->active_ && b->inv_mass_ > T {};
				p.inv_ma = p.a_asleep ? T {} : a->inv_mass_;
				p.inv_mb = p.b_asleep ? T {} : b->inv_mass_;
				p.inv_m_sum = p.inv_ma + p.inv_mb;
				p.slot_a = auth_is_a ? &pt : mate_writeback;
				p.slot_b = auth_is_a ? mate_writeback : &pt;

				// Angular impulse response. Active only when a body in the pair
				// spins dynamically (inv_inertia != 0). The non-angular case keeps eff_n ==
				// inv_m_sum and takes the purely linear v_bias path below. On
				// the angular path the lever arms drive Δω and the effective normal mass
				// picks up the angular term k_n = inv_m_sum + n·((Iₐ⁻¹(rₐ×n))×rₐ) +
				// n·((I_b⁻¹(r_b×n))×r_b) (precomputed: orientation is fixed during the solve).
				p.a_rotates = !p.a_asleep && a->rotates_dynamically();
				p.b_rotates = !p.b_asleep && b->rotates_dynamically();
				const vec3<Q> no_spin {};
				p.a_kinematic_carry = !p.a_rotates && !(a->angular_velocity_ == no_spin);
				p.b_kinematic_carry = !p.b_rotates && !(b->angular_velocity_ == no_spin);
				p.has_angular = p.a_rotates || p.b_rotates;
				p.eff_n = p.inv_m_sum;
				if (p.has_angular) {
					// Each body's lever arm is ITS OWN body-frame contact offset (slot.lever:
					// impact − swept center), radial for a sphere, so a pure normal impulse
					// produces no torque. Two reasons this matters:
					//  1) slot.lever is sweep-free — using slot.impact (the swept-TOI world
					//     point) against the current center would inject the frame's motion
					//     into the arm and spin even a frictionless sphere on oblique impact.
					//  2) Taking each arm from its own slot (not one shared world point) keeps
					//     both radial under pile separation/penetration, where the centers are
					//     not exactly a diameter apart and a shared anchor would fabricate a
					//     tangential moment on the partner.
					// The other side's twin slot is fresh whenever it is a dynamic body (it
					// discovers the same contact in its own pass); the world-anchor fallback
					// only runs for a static/asleep partner, whose inv_inertia is zero so the
					// arm is unused. For a resting contact the sweep is ~0 — unchanged there.
					// `auth_solid` owns `src`, so its own arm is the stored lever; bind it and
					// the other body's so the two assignments below don't restate the a/b
					// canonicalization.
					vec3<T> & self_r    = auth_is_a ? p.r_a : p.r_b;
					vec3<T> & partner_r = auth_is_a ? p.r_b : p.r_a;
					self_r.set(pt.lever);
					if (mate_pt && mate_slot->last_tick == current_tick_) {
						partner_r.set(mate_pt->lever);
					} else {
						vec3<T> world_contact;
						add(world_contact, auth_solid->position_, pt.lever);
						sub(partner_r, world_contact, mate_solid->position_);
						// That point is only a contact point if it lies ON the partner.
						// support() cannot recover the tangential position of a FACE contact
						// and collapses it to the face CENTRE, so when the iterating side was
						// contacted on a face this is that side's own centre — the world origin
						// for a floor centred there — and the arm it implies torques the partner
						// about a point metres outside itself. A speculative contact sits
						// legitimately off the surface by up to the margin and the frame's
						// approach, so the test is the partner's own bounding sphere rather than
						// its box: loose enough for a real contact, and 25x clear of a face
						// centre. Falling back to the radial arm gives the contact straight
						// along the normal, which is what a face contact under the partner would
						// have produced and what every rounded partner already gets.
						// Only worth checking when the arm is actually read: a partner with no
						// inertia never spins, so its arm is unused whatever we put in it.
						if (mate_solid->rotates_dynamically()) {
							aa_box<T> partner_bound;
							mate_solid->get_bound_about_position(partner_bound);
							vec3<T> reach;
							for (int axis = 0; axis < 3; ++axis) {
								const T lo = tr::abs(partner_bound.mins[axis]);
								const T hi = tr::abs(partner_bound.maxs[axis]);
								reach[axis] = (lo > hi ? lo : hi) + config_.speculative_margin + config_.epsilon;
							}
							if (length_squared(partner_r) > length_squared(reach))
								support(partner_r, partner_bound, pt.normal);
						}
					}
					// Normal effective mass, plus the per-body angular impulse-response
					// vectors I⁻¹(rₐ×n) / I⁻¹(r_b×n). A normal impulse is always along n, so
					// I⁻¹(r×(λn)) = λ·I⁻¹(r×n): caching these here — orientation and lever
					// arms are fixed for the whole solve — turns each GS normal apply from a
					// cross + mat3×vec3 per body into one scaled add (the hot-loop win).
					if (p.a_rotates) {
						vec3<T> rxn;
						cross(rxn, p.r_a, p.normal);
						apply_inv_inertia_world(a, rxn, p.ang_n_a);
						p.eff_n += dot(rxn, p.ang_n_a);
					}
					if (p.b_rotates) {
						vec3<T> rxn;
						cross(rxn, p.r_b, p.normal);
						apply_inv_inertia_world(b, rxn, p.ang_n_b);
						p.eff_n += dot(rxn, p.ang_n_b);
					}
				}

				// Angular surface-velocity bias for kinematic carry. The solver
				// drives the relative *surface* velocity (v + ω×r) to its targets, so a
				// spinning kinematic platform drags the riders touching it through the
				// existing non-penetration / friction constraints — no dedicated resolution
				// code. ω is zero on every non-spinning body, so the bias is an exact no-op
				// in translation-only scenes. Only the non-angular path reads it — the
				// angular path recomputes ω×r live at the lever arm (it must, since ω evolves
				// during the solve), so v_bias is not built for those pairs. With
				// !has_angular neither body rotates dynamically, so a/b_kinematic_carry
				// here mean exactly "a/b has a nonzero (kinematic) ω" — the pairs that need
				// the bias.
				p.v_bias.reset();
				if (!p.has_angular && (p.a_kinematic_carry || p.b_kinematic_carry)) {
					// This carry path uses the (slot.impact − position) arm rather
					// than the sweep-free slot.lever the angular path uses: here the arm only
					// feeds a kinematic surface-velocity bias (fixed ω, no impulse), so the
					// sweep contamination is a negligible velocity error, not a fabricated
					// torque.
					vec3<T> ra, rb, term_a, term_b;
					sub(ra, pt.impact, a->position_);
					sub(rb, pt.impact, b->position_);
					cross(term_a, a->angular_velocity_, ra);
					cross(term_b, b->angular_velocity_, rb);
					sub(p.v_bias, term_b, term_a);  // ω_b×r_b − ω_a×r_a
				}

				contact_pairs_.push_back(p);
			}
			slot.pair_built_tick = current_tick_;
			if (other_slot)
				other_slot->pair_built_tick = current_tick_;
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::prepare_contact_pairs(T dt) {
	const T zero_val {};
	const T one = tr::one();
	// Used by the speculative target to convert a separation distance into an
	// allowed/required normal velocity (gap or recovery per tick).
	const T inv_dt = (dt > zero_val) ? one / dt : zero_val;
	// --- 2. Snapshot pre-solver velocities ---
	// Snapshot vn0 (relative normal velocity before any impulses run this tick)
	// to guard restitution. The restitution target is only activated for pairs
	// that were closing at this moment; a pair that another constraint (or the
	// warm-start boost) has already separated should not receive a bounce
	// impulse based on stale data.
	for (auto & p : contact_pairs_) {
		vec3<T> vrel0;
		contact_point_vrel(p, vrel0);
		const T vn0 = dot(vrel0, p.normal);
		// Restitution is paid on the speed the bodies were ALREADY closing at, not on
		// the speed this tick's gravity just handed them. The integrate pass integrates v += a·dt
		// before the solve, so vn0 arrives g·dt hotter than the approach really was, and
		// bouncing back cor·|vn0| returns a slice of that increment as free energy —
		// every bounce, forever. It converges: the ball settles at exactly
		// v = cor·g·dt/(1-cor) and hops there for good. Under the micro threshold
		// (cor < ~0.86 at 60Hz and 1g) restitution switches off before the ball reaches
		// the fixed point and it sleeps, which is why only the bounciest bodies hung.
		// Subtracting the tick's own external increment makes the reference the approach
		// the bodies arrived with, so |target| <= |approach| holds against gravity too.
		// Only the UNTRAVELLED share of that increment is free energy: a body that fell
		// the whole tick into the surface really is g·dt faster there, so subtracting all
		// of it discards the fall's kinetic energy — one tick of height, every bounce.
		// Each side scales its own increment by its own unearned share (see
		// solid::ext_dv_unearned_), which stays 1 for a resting body and for every body
		// on the speculative path, so those keep the full subtraction.
		vec3<T> dv_ext, dv_a;
		mul(dv_ext, p.b->ext_dv_, p.b->ext_dv_unearned_);
		mul(dv_a, p.a->ext_dv_, p.a->ext_dv_unearned_);
		sub(dv_ext, dv_a); // same b − a convention as vrel
		const T vn_rest = vn0 - dot(dv_ext, p.normal);
		// Restitution target and the λ mass-scale are constant across all GS
		// sweeps for this pair, so derive them once here rather than per
		// iteration in the hot loop below.
		// Unified speculative target, by collision class. It is mode-agnostic: a
		// sweep_slide body has already been snapped to its contact, so its recorded
		// gap is <= slop and only the first and third branches can fire — exactly the
		// `(-vn0 > micro) ? -cor*vn0 : 0` target. A speculative body can also
		// carry a positive gap (margin-shell discovery) and take the middle branch.
		//  - genuinely closing (vn0 below -micro): restitution bounce, even with a
		//    gap still remaining (discovery is speculative, so a fast body is found
		//    before it reaches the surface);
		//  - slow approach with a gap: cap so the body closes at most the gap this
		//    tick (vn >= -(gap - slop)/dt), stopping fast bodies short of tunneling,
		//    with no bounce;
		//  - at/inside the contact and not closing (resting pile): drive vn to 0.
		// Existing penetration is removed positionally by correct_positions (NGS),
		// not here, so the velocity solve adds no energy.
		const T gap = p.separation;
		if (p.core) {
			p.target = -tr::max_val(gap, zero_val) * inv_dt;
		} else if (-vn_rest > config_.micro_collision_threshold) {
			// Genuine closing collision: bounce at cor times the inbound speed even
			// when a speculative gap still remains. Withholding restitution until
			// gap<=slop would let the approach cap below bleed off the entire
			// inbound velocity first, so the body would reach the surface with
			// ~zero closing speed and never bounce. cor<=1 keeps |target|<=|vn_rest|,
			// so restitution stays dissipative; the micro threshold lets a slow,
			// settling body fall through to the cap. (The max approach over the tick's
			// sub-steps, along each contact's TOI normal, must not drive this: it can
			// exceed |vn0|, and an effective COR > 1 compounded across a deep
			// frictionless pile and ran energy away, KE → 1e7 with balls flung
			// through the floor.)
			p.target = -p.cor * vn_rest;
		} else if (gap > config_.speculative_slop) {
			p.target = -(gap - config_.speculative_slop) * inv_dt;
		} else {
			p.target = zero_val;
		}
		p.friction_scale = (p.inv_m_sum > zero_val) ? -one / p.inv_m_sum : zero_val;
		if (p.has_angular && (p.mu_s > zero_val || p.mu_d > zero_val)) {
			build_friction_rows<T, Q>(p);
			p.friction_rows = true;
			// The carried impulse, in this tick's tangent plane.
			p.at1 = dot(p.accum_t, p.t1);
			p.at2 = dot(p.accum_t, p.t2);
			sync_friction_rows<T>(p);
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::warm_start_contacts() {
	const T zero_val {};
	// --- 3. Warm-start ---
	// Open the solve with last tick's impulses already applied. accum_n / accum_t then
	// hold THIS tick's impulse, which is what the clamp (>= 0, no pull), the Coulomb
	// cone and the rolling budget all read them as. It is also what settles a deep
	// pile: Gauss–Seidel carries support up one layer per sweep, so the load a pile
	// bears is found across ticks, not within one.
	//
	// Every carried impulse is applied, whichever way the pair is moving. A lateral
	// contact in a resting pile closes at zero give or take solver noise, and starting
	// the ones that read a hair positive cold throws away a real load each tick — the
	// pile then never stops rebuilding it. What must not be carried is a bounce, and
	// the writeback below never stores one.
	for (auto & p : contact_pairs_) {
		if (p.eff_n <= zero_val) {
			p.accum_n = zero_val;
			p.accum_t.reset();
			p.at1 = p.at2 = zero_val;
			continue;
		}
		if (p.accum_n != zero_val)
			apply_normal_impulse(p, p.accum_n, p.inv_ma, p.inv_mb);
		if (p.friction_rows) {
			if (p.at1 != zero_val || p.at2 != zero_val)
				apply_friction_rows(p, p.at1, p.at2);
		} else if (!is_zero(p.accum_t)) {
			apply_pair_impulse(p, p.accum_t);
		}
	}
}

// One visit of a pair's normal row: the sequential sweep makes it in pair order, the
// coloured one colour by colour (see iterate_contacts_coloured).
template <typename T, typename Q>
HOP_FORCE_INLINE void simulator<T, Q>::normal_visit(contact_pair & p) {
	if (p.eff_n <= T {})
		return;
	solve_normal(p, p.inv_ma, p.inv_mb, p.eff_n);
}

// One visit of a pair's friction: Coulomb stick/slip on the linear path, the fixed
// rows on the angular one.
template <typename T, typename Q>
HOP_FORCE_INLINE void simulator<T, Q>::friction_visit(contact_pair & p) {
	const T zero_val {};
	if (p.eff_n <= zero_val)
		return;
	if (p.accum_n <= zero_val || (p.mu_s <= zero_val && p.mu_d <= zero_val)) {
		// No normal load, no grip: take back whatever the warm start applied.
		if (p.friction_rows) {
			if (p.at1 != zero_val || p.at2 != zero_val)
				solver_changed_ = true;
			sync_friction_rows<T>(p);
			p.at1 = p.at2 = zero_val;
		}
		if (!is_zero(p.accum_t)) {
			vec3<T> undo;
			neg(undo, p.accum_t);
			p.accum_t.reset();
			apply_pair_impulse(p, undo);
		}
		return;
	}
	vec3<T> vrel;
	contact_point_vrel(p, vrel);  // (v + ω×r) at the contact, or v_b−v_a+v_bias on the linear path
	if (p.has_angular) {
		solve_friction_rows(p, vrel);
		return;
	}
	T vn = dot(vrel, p.normal);
	vec3<T> vn_vec;
	mul(vn_vec, p.normal, vn);
	vec3<T> vt;
	sub(vt, vrel, vn_vec);  // tangential relative velocity
	// λ_t = −v_t / m_t, m_t = inv_m_sum on the linear path.
	vec3<T> lambda_t;
	mul(lambda_t, vt, p.friction_scale);
	vec3<T> new_accum_t;
	add(new_accum_t, p.accum_t, lambda_t);
	// Coulomb stick/slip: the contact holds (static) as long as the
	// tangential impulse needed to cancel sliding stays within the
	// static cone mu_s·N. Once that's exceeded the contact slips and
	// friction drops to the kinetic cone mu_d·N. The `max_d < mag` guard
	// scales down only — it skips the degenerate mu_d > mu_s case, which
	// would otherwise scale the impulse *up* and inject energy.
	T mag = length(new_accum_t);
	T max_s = p.mu_s * p.accum_n;
	if (mag > max_s && mag > zero_val) {
		T max_d = p.mu_d * p.accum_n;
		if (max_d < mag)
			mul(new_accum_t, max_d / mag);
	}
	vec3<T> delta;
	sub(delta, new_accum_t, p.accum_t);
	p.accum_t.set(new_accum_t);
	if (!is_zero(delta)) {
		apply_pair_impulse(p, delta);
	}
}

template <typename T, typename Q>
void simulator<T, Q>::iterate_contacts() {
	if (config_.contact_order == solver_order::coloured) {
		iterate_contacts_coloured();
		return;
	}
	const bool flip = (current_tick_ & 1) != 0;
	// --- 4. Gauss–Seidel sweeps ---
	// Each iteration solves the normal constraint (clamped accumulated
	// impulse ≥ 0 → no sticky pull) and then the friction constraint
	// (Coulomb cone clamped to the current accumulated normal). Order is
	// normal-then-friction so friction sees a meaningful normal load even
	// on the very first iteration.
	// Restitution note: p.target separates the pair at `cor` times the relative
	// normal velocity it was *actually* closing at when the solver began (vn0,
	// measured along this same pair normal). Because |target| = cor·|vn0| ≤ |vn0|
	// for cor ≤ 1, the post-solve separation can never exceed the approach —
	// restitution is guaranteed dissipative. Earlier this targeted cor times the max
	// approach over the tick's sub-steps (per-contact TOI normal); that can
	// exceed |vn0|, giving an effective COR > 1 that compounded across a deep
	// frictionless pile and ran energy away (KE → 1e7, balls flung through the
	// floor). The target must come from vn0, not from a per-sub-step approach.
	const int npairs = static_cast<int>(contact_pairs_.size());
	for (int iter = 0; iter < config_.solver_iterations; ++iter) {
		solver_changed_ = false;
		// Normal sweep (flip direction each tick — see the build-loop comment).
		// eff_n == inv_m_sum on the non-angular path, so the guard/solve are
		// bit-identical there; the angular path folds in the lever-arm mass.
		for (int k = 0; k < npairs; ++k)
			normal_visit(contact_pairs_[flip ? npairs - 1 - k : k]);
		// Joint sweep, between the normal and friction sweeps rather than in a pass of
		// its own: a pinned limb resting on a floor converges only if the joint and the
		// contact are solved against each other. Two separate passes fight, each undoing
		// what the other just did. Friction still runs last, so it reads the normal load
		// and the joint's correction together.
		solve_joints();
		// Friction sweep (same per-tick flip)
		for (int k = 0; k < npairs; ++k)
			friction_visit(contact_pairs_[flip ? npairs - 1 - k : k]);
		// A sweep that changed nothing has converged exactly: the next would start from
		// the same state and make the same visits, so the result is the same as running
		// every iteration. Common in fixed point, where the impulses round to zero.
		if (!solver_changed_)
			break;
	}
}

// --- 4, coloured ---
// The same sweeps, the same visits (normal_visit, friction_visit), in another order:
// colour by colour, where no two contacts of a colour share a body the solve writes. A
// colour's visits are then independent, and the order within a colour makes no
// difference, so in float the linear contacts of a colour (neither body rotates) are
// solved a SIMD width at a time, each lane doing what normal_visit and friction_visit
// would. Contacts with a rotating body are coloured and solved a manifold at a time, in
// Jacobian form, from blocks built once per tick (see build_rot_blocks and
// rot_normal_blocks), a SIMD width of manifolds at once in float. Every width, and no
// SIMD at all, gives the same result.
template <typename T, typename Q>
void simulator<T, Q>::iterate_contacts_coloured() {
	bool wide_rows = false;
#if HOP_WIDE_LANES > 0
	wide_rows = std::is_same_v<T, float>;
#endif
	build_colouring(wide_rows);
	auto & c = colouring_;
	const bool flip = (current_tick_ & 1) != 0;
	auto each_colour = [&](auto && visit) {
		for (int cc = 0; cc <= colour_overflow; ++cc) {
			const int col = flip ? colour_overflow - cc : cc;
			visit(col);
		}
	};
	// The scalar visits work on copies of their pairs laid out in visiting order. A
	// colour's pairs are scattered through contact_pairs_, and a sweep that hops between
	// them misses the cache far more than one that reads them in a row: on a deep pile
	// that made the coloured order a third slower than the sequential one in fixed point.
	// The visits and their order are the same either way, so the results are too.
	const int nscalar = c.scalar_start[colour_overflow + 1];
	c.ordered.resize(static_cast<size_t>(nscalar));
	for (int i = 0; i < nscalar; ++i)
		c.ordered[i] = contact_pairs_[c.scalar_pairs[i]];
	auto scalar_run = [&](int col, auto && visit) {
		const int b = c.scalar_start[col], e = c.scalar_start[col + 1];
		for (int k = 0; k < e - b; ++k) // in turn, flipped as the sequential sweep is: overflow contacts may share bodies
			visit(c.ordered[flip ? e - 1 - k : b + k]);
	};
	for (int iter = 0; iter < config_.solver_iterations; ++iter) {
		each_colour([&](int col) {
			wide_normal_rows(c.wide_start[col], c.wide_start[col + 1]);
			scalar_run(col, [&](contact_pair & p) { normal_visit(p); });
			rot_sweep(false, col, flip);
		});
		solve_joints(); // between the sweeps, as in the sequential order
		each_colour([&](int col) {
			wide_friction_rows(c.wide_start[col], c.wide_start[col + 1]);
			scalar_run(col, [&](contact_pair & p) { friction_visit(p); });
			rot_sweep(true, col, flip);
		});
	}
	for (int i = 0; i < nscalar; ++i)
		contact_pairs_[c.scalar_pairs[i]] = c.ordered[i];
	// The manifold blocks held their rows' accumulators; hand them back, in block order.
	for (int col = 0; col <= colour_overflow; ++col) {
		const int w = col < colour_overflow ? rot_lanes::width : 1;
		for (int r = c.rot_run_start[col]; r < c.rot_run_start[col + 1]; ++r) {
			const auto & run = c.rot_runs[r];
			for (int lane = 0; lane < run.n; ++lane) {
				const T * d = c.rot_data.data() + c.rot_origin + run.data + lane / w * rot_stride(run.k) * w + lane % w;
				const int first = c.rot_first[run.lane + lane];
				for (int q = 0; q < run.k; ++q) {
					auto & p = contact_pairs_[first + q];
					p.accum_n = d[(rot_normal_at(q) + rn_acc) * w];
					if (p.friction_rows) {
						p.at1 = d[(rot_friction_at(run.k, q) + rf_at1) * w];
						p.at2 = d[(rot_friction_at(run.k, q) + rf_at2) * w];
					}
				}
			}
		}
	}
	// The wide rows held their contacts' accumulators; hand them back.
	if (c.rows > 0) {
		const float * acc = c.wide.data() + wf_acc * c.rows;
		const float * tx = c.wide.data() + wf_tx * c.rows;
		const float * ty = c.wide.data() + wf_ty * c.rows;
		const float * tz = c.wide.data() + wf_tz * c.rows;
		for (int i = 0; i < c.rows; ++i) {
			if (c.wide_pair[i] < 0)
				continue;
			if constexpr (std::is_same_v<T, float>) {
				auto & p = contact_pairs_[c.wide_pair[i]];
				p.accum_n = acc[i];
				p.accum_t.set(tx[i], ty[i], tz[i]);
			}
		}
	}
}

// Greedy colouring in pair order (canonical, so the colouring is too): each contact
// takes the lowest colour that neither of its written bodies' other contacts hold, a
// rotating contact's whole manifold (the rows after it with the same pair and normal,
// up to four) along with it. A
// body is written if any contact moves it (finite mass, or spin), and it conflicts in
// every contact it is in, including one where it is held still: a contact must not read
// a body that another contact of its colour writes, or its result would depend on which
// of them a SIMD width happened to put first.
template <typename T, typename Q>
void simulator<T, Q>::build_colouring(bool wide_rows) {
	auto & c = colouring_;
	const int npairs = static_cast<int>(contact_pairs_.size());
	const int nbodies = static_cast<int>(solver_bodies_.size());
	c.written.assign(static_cast<size_t>(nbodies), 0);
	for (const auto & p : contact_pairs_) {
		if (p.eff_n <= T {})
			continue;
		if (p.inv_ma > T {} || p.a_rotates)
			c.written[p.index_a] = 1;
		if (p.inv_mb > T {} || p.b_rotates)
			c.written[p.index_b] = 1;
	}
	c.taken.assign(static_cast<size_t>(nbodies), 0);
	c.colour.resize(static_cast<size_t>(npairs));
	int scalar_n[colour_overflow + 1] = {};
	int wide_n[colour_overflow + 1] = {};
	c.rot.clear();
	for (int k = 0; k < npairs; ++k) {
		const auto & p = contact_pairs_[k];
		if (p.eff_n <= T {}) { // normal_visit and friction_visit skip it
			c.colour[k] = -1;
			continue;
		}
		const bool wa = c.written[p.index_a] != 0, wb = c.written[p.index_b] != 0;
		uint64_t held = 0;
		if (wa) held |= c.taken[p.index_a];
		if (wb) held |= c.taken[p.index_b];
		int col = 0;
		while (col < colour_overflow && ((held >> col) & 1))
			++col;
		if (col < colour_overflow) {
			if (wa) c.taken[p.index_a] |= uint64_t(1) << col;
			if (wb) c.taken[p.index_b] |= uint64_t(1) << col;
		}
		if (p.has_angular) {
			// A rotating contact takes its whole manifold into this colour: the rows that
			// follow it for the same pair with the same normal, up to four.
			int len = 1;
			while (len < 4 && k + len < npairs) {
				const auto & r = contact_pairs_[k + len];
				if (!r.has_angular || r.eff_n <= T {} || r.index_a != p.index_a || r.index_b != p.index_b ||
				    !(r.normal == p.normal))
					break;
				++len;
			}
			c.rot.push_back({ k, len, col });
			for (int q = 0; q < len; ++q) {
				c.colour[k + q] = -1; // solved in the manifold blocks
				// A row without friction rows (it has no friction) took a carried
				// tangential impulse in the warm start; take it back now, as its first
				// friction visit would. Its manifold's blocks carry no friction for it.
				auto & r = contact_pairs_[k + q];
				if (!r.friction_rows && !is_zero(r.accum_t)) {
					vec3<T> undo;
					neg(undo, r.accum_t);
					r.accum_t.reset();
					apply_pair_impulse(r, undo);
				}
			}
			k += len - 1;
			continue;
		}
		const bool wide = wide_rows && col < colour_overflow;
		c.colour[k] = col + (wide ? 64 : 0);
		++(wide ? wide_n : scalar_n)[col];
	}
	c.scalar_start.resize(colour_overflow + 2);
	c.wide_start.resize(colour_overflow + 2);
	c.scalar_start[0] = c.wide_start[0] = 0;
	for (int col = 0; col <= colour_overflow; ++col) {
		c.scalar_start[col + 1] = c.scalar_start[col] + scalar_n[col];
		c.wide_start[col + 1] = c.wide_start[col] + ((wide_n[col] + 7) & ~7); // whole chunks at every width
	}
	c.rows = c.wide_start[colour_overflow + 1];
	c.scalar_pairs.resize(static_cast<size_t>(c.scalar_start[colour_overflow + 1]));
	c.fill.resize(2 * (colour_overflow + 1));
	for (int col = 0; col <= colour_overflow; ++col) {
		c.fill[col] = c.scalar_start[col];
		c.fill[colour_overflow + 1 + col] = c.wide_start[col];
	}
	if constexpr (std::is_same_v<T, float>) {
		// Padding rows are inert: they read the static world's slot (never written) and
		// write nothing, having no inverse mass.
		const int static_off = static_cast<int>(static_world_.solver_body_index_ * sizeof(solver_body));
		c.wide_pair.assign(static_cast<size_t>(c.rows), -1);
		c.wide_off_a.assign(static_cast<size_t>(c.rows), static_off);
		c.wide_off_b.assign(static_cast<size_t>(c.rows), static_off);
		c.wide.assign(static_cast<size_t>(c.rows) * wf_count, 0.0f);
		float * eff = c.wide.data() + wf_eff * c.rows;
		for (int i = 0; i < c.rows; ++i)
			eff[i] = 1.0f;
	}
	for (int k = 0; k < npairs; ++k) {
		const int code = c.colour[k];
		if (code < 0)
			continue;
		if (code < 64) {
			c.scalar_pairs[c.fill[code]++] = k;
			continue;
		}
		if constexpr (std::is_same_v<T, float>) {
			const auto & p = contact_pairs_[k];
			const int i = c.fill[colour_overflow + 1 + (code - 64)]++;
			c.wide_pair[i] = k;
			c.wide_off_a[i] = static_cast<int>(p.index_a * sizeof(solver_body));
			c.wide_off_b[i] = static_cast<int>(p.index_b * sizeof(solver_body));
			float * w = c.wide.data();
			const int n = c.rows;
			w[wf_nx * n + i] = p.normal.x;
			w[wf_ny * n + i] = p.normal.y;
			w[wf_nz * n + i] = p.normal.z;
			w[wf_bx * n + i] = p.v_bias.x;
			w[wf_by * n + i] = p.v_bias.y;
			w[wf_bz * n + i] = p.v_bias.z;
			w[wf_acc * n + i] = p.accum_n;
			w[wf_target * n + i] = p.target;
			w[wf_eff * n + i] = p.eff_n;
			w[wf_ima * n + i] = p.inv_ma;
			w[wf_imb * n + i] = p.inv_mb;
			w[wf_tx * n + i] = p.accum_t.x;
			w[wf_ty * n + i] = p.accum_t.y;
			w[wf_tz * n + i] = p.accum_t.z;
			w[wf_fs * n + i] = p.friction_scale;
			w[wf_mus * n + i] = p.mu_s;
			w[wf_mud * n + i] = p.mu_d;
		}
	}
	build_rot_blocks();
}

// normal_visit for the wide rows [begin, end), a SIMD width at a time. Each lane is
// solve_normal on the linear path, operation for operation: vrel = (v_b − v_a) + v_bias,
// vn = dot(vrel, n), λ = (target − vn) / eff_n, the accumulator clamped at 0, and the
// change, if nonzero, applied through apply_linear to each side that has inverse mass.
template <typename T, typename Q>
void simulator<T, Q>::wide_normal_rows(int begin, int end) {
#if HOP_WIDE_LANES > 0
	if constexpr (std::is_same_v<T, float>) {
		using L = wide::lanes;
		using V = L::vec;
		auto & c = colouring_;
		char * base = reinterpret_cast<char *>(solver_bodies_.data());
		float * w = c.wide.data();
		const int n = c.rows;
		const V zero = L::zero();
		for (int i = begin; i < end; i += L::width) {
			const int * oa = &c.wide_off_a[i];
			const int * ob = &c.wide_off_b[i];
			const V ax = L::gather(base, oa), ay = L::gather(base + 4, oa), az = L::gather(base + 8, oa);
			const V bx = L::gather(base, ob), by = L::gather(base + 4, ob), bz = L::gather(base + 8, ob);
			const V nx = L::load(w + wf_nx * n + i), ny = L::load(w + wf_ny * n + i), nz = L::load(w + wf_nz * n + i);
			const V rx = L::add(L::sub(bx, ax), L::load(w + wf_bx * n + i));
			const V ry = L::add(L::sub(by, ay), L::load(w + wf_by * n + i));
			const V rz = L::add(L::sub(bz, az), L::load(w + wf_bz * n + i));
			const V vn = L::add(L::add(L::mul(rx, nx), L::mul(ry, ny)), L::mul(rz, nz));
			const V lambda = L::div(L::sub(L::load(w + wf_target * n + i), vn), L::load(w + wf_eff * n + i));
			const V old = L::load(w + wf_acc * n + i);
			V acc = L::add(old, lambda);
			acc = L::select(L::lt(acc, zero), zero, acc);
			L::store(w + wf_acc * n + i, acc);
			const V e = L::sub(acc, old);
			const V changed = L::ne(e, zero);
			const V dx = L::mul(nx, e), dy = L::mul(ny, e), dz = L::mul(nz, e);
			const V ima = L::load(w + wf_ima * n + i), imb = L::load(w + wf_imb * n + i);
			write_lanes<L>(base, oa, L::and_(changed, L::gt(ima, zero)), ax, ay, az, dx, dy, dz, L::neg(ima));
			write_lanes<L>(base, ob, L::and_(changed, L::gt(imb, zero)), bx, by, bz, dx, dy, dz, imb);
		}
		return;
	}
#endif
	(void)begin;
	(void)end;
}

// friction_visit for the wide rows [begin, end) on the linear path: the no-load
// release, Coulomb stick/slip in the static and kinetic cones, and the change applied if
// nonzero, each lane operation for operation as friction_visit.
template <typename T, typename Q>
void simulator<T, Q>::wide_friction_rows(int begin, int end) {
#if HOP_WIDE_LANES > 0
	if constexpr (std::is_same_v<T, float>) {
		using L = wide::lanes;
		using V = L::vec;
		auto & c = colouring_;
		char * base = reinterpret_cast<char *>(solver_bodies_.data());
		float * w = c.wide.data();
		const int n = c.rows;
		const V zero = L::zero();
		for (int i = begin; i < end; i += L::width) {
			const int * oa = &c.wide_off_a[i];
			const int * ob = &c.wide_off_b[i];
			const V acc = L::load(w + wf_acc * n + i);
			const V mus = L::load(w + wf_mus * n + i), mud = L::load(w + wf_mud * n + i);
			const V otx = L::load(w + wf_tx * n + i), oty = L::load(w + wf_ty * n + i), otz = L::load(w + wf_tz * n + i);
			// No normal load or no grip: release whatever the warm start applied.
			const V release = L::or_(L::le(acc, zero), L::and_(L::le(mus, zero), L::le(mud, zero)));
			const V held = L::or_(L::or_(L::ne(otx, zero), L::ne(oty, zero)), L::ne(otz, zero)); // !is_zero(accum_t)
			const V ax = L::gather(base, oa), ay = L::gather(base + 4, oa), az = L::gather(base + 8, oa);
			const V bx = L::gather(base, ob), by = L::gather(base + 4, ob), bz = L::gather(base + 8, ob);
			const V nx = L::load(w + wf_nx * n + i), ny = L::load(w + wf_ny * n + i), nz = L::load(w + wf_nz * n + i);
			const V rx = L::add(L::sub(bx, ax), L::load(w + wf_bx * n + i));
			const V ry = L::add(L::sub(by, ay), L::load(w + wf_by * n + i));
			const V rz = L::add(L::sub(bz, az), L::load(w + wf_bz * n + i));
			const V vn = L::add(L::add(L::mul(rx, nx), L::mul(ry, ny)), L::mul(rz, nz));
			const V fs = L::load(w + wf_fs * n + i);
			// new = accum_t + (vrel − n·vn)·friction_scale
			V tx = L::add(otx, L::mul(L::sub(rx, L::mul(nx, vn)), fs));
			V ty = L::add(oty, L::mul(L::sub(ry, L::mul(ny, vn)), fs));
			V tz = L::add(otz, L::mul(L::sub(rz, L::mul(nz, vn)), fs));
			const V mag = L::sqrt(L::add(L::add(L::mul(tx, tx), L::mul(ty, ty)), L::mul(tz, tz)));
			const V max_d = L::mul(mud, acc);
			const V slip = L::and_(L::and_(L::gt(mag, L::mul(mus, acc)), L::gt(mag, zero)), L::lt(max_d, mag));
			const V scale = L::div(max_d, mag);
			tx = L::select(slip, L::mul(tx, scale), tx);
			ty = L::select(slip, L::mul(ty, scale), ty);
			tz = L::select(slip, L::mul(tz, scale), tz);
			const V dx = L::select(release, L::neg(otx), L::sub(tx, otx));
			const V dy = L::select(release, L::neg(oty), L::sub(ty, oty));
			const V dz = L::select(release, L::neg(otz), L::sub(tz, otz));
			// A released accumulator is reset to zero, one already zero is left as it is.
			const V cleared = L::and_(release, held);
			L::store(w + wf_tx * n + i, L::select(release, L::select(cleared, zero, otx), tx));
			L::store(w + wf_ty * n + i, L::select(release, L::select(cleared, zero, oty), ty));
			L::store(w + wf_tz * n + i, L::select(release, L::select(cleared, zero, otz), tz));
			const V changed = L::or_(L::or_(L::ne(dx, zero), L::ne(dy, zero)), L::ne(dz, zero)); // !is_zero(delta)
			const V ima = L::load(w + wf_ima * n + i), imb = L::load(w + wf_imb * n + i);
			write_lanes<L>(base, oa, L::and_(changed, L::gt(ima, zero)), ax, ay, az, dx, dy, dz, L::neg(ima));
			write_lanes<L>(base, ob, L::and_(changed, L::gt(imb, zero)), bx, by, bz, dx, dy, dz, imb);
		}
		return;
	}
#endif
	(void)begin;
	(void)end;
}

// The rotating manifolds' blocks, rebuilt each tick from the prepared pairs: the
// Jacobian of each row in the form the sweeps want it (r×n and I⁻¹(r×n) per body for the
// normal, the lever arms and I⁻¹(r×t) per body for the two friction rows), so a visit is
// a fixed sequence of multiplies and adds with no branch. A side that neither moves nor
// spins has zero in all of them; one with a kinematic spin keeps its r×n and lever arm,
// so the spin it is given carries the other body, and zero responses, so it takes none.
// Every block is padded to a whole lane width with inert lanes (all zero, reading the
// static world's state and writing a scratch slot), so a lane width never changes which
// manifolds share a block in a way the results could see: no two lanes of a colour
// write a body another lane reads.
template <typename T, typename Q>
void simulator<T, Q>::build_rot_blocks() {
	auto & c = colouring_;
	c.rot_runs.clear();
	c.rot_run_start.assign(colour_overflow + 2, 0);
	if (c.rot.empty())
		return;
	constexpr int W = rot_lanes::width;
	int count[colour_overflow][4] = {};
	for (const auto & m : c.rot)
		if (m.colour < colour_overflow)
			++count[m.colour][m.k - 1];

	// Layout: per ordinary colour, a run of blocks for each manifold size present; then
	// a one-lane run per overflow manifold, in pair order.
	c.rot_runs.reserve(colour_overflow * 4); // the ordinary colours' bound: a run per colour and size
	int run_of[colour_overflow][4];
	int data = 0, lanes = 0;
	for (int col = 0; col < colour_overflow; ++col) {
		c.rot_run_start[col] = static_cast<int>(c.rot_runs.size());
		for (int k = 1; k <= 4; ++k) {
			const int n = count[col][k - 1];
			run_of[col][k - 1] = static_cast<int>(c.rot_runs.size());
			if (n == 0)
				continue;
			const int blocks = (n + W - 1) / W;
			c.rot_runs.push_back({ k, n, blocks, data, lanes });
			data += blocks * rot_stride(k) * W;
			lanes += blocks * W;
		}
	}
	c.rot_run_start[colour_overflow] = static_cast<int>(c.rot_runs.size());
	for (const auto & m : c.rot) {
		if (m.colour < colour_overflow)
			continue;
		c.rot_runs.push_back({ m.k, 1, 1, data, lanes });
		data += rot_stride(m.k);
		++lanes;
	}
	c.rot_run_start[colour_overflow + 1] = static_cast<int>(c.rot_runs.size());

	// Room to start the blocks on a 64-byte boundary. Every field of every lane is
	// written below, so a vector that does not grow is not cleared.
	c.rot_data.resize(static_cast<size_t>(data) + 64 / sizeof(T) + 1);
	const auto addr = reinterpret_cast<uintptr_t>(c.rot_data.data());
	const size_t mis = (64 - addr % 64) % 64;
	c.rot_origin = addr % sizeof(T) == 0 && mis % sizeof(T) == 0 ? mis / sizeof(T) : 0;
	c.rot_offs.resize(static_cast<size_t>(lanes) * 4);
	c.rot_first.resize(static_cast<size_t>(lanes));
	T * const blocks = c.rot_data.data() + c.rot_origin;

	// The inert lanes that pad each ordinary run to whole blocks: they read the static
	// world's slot and write the scratch one past it (see solve_contacts).
	const int static_off = static_cast<int>(static_world_.solver_body_index_ * sizeof(solver_body));
	const int sink_off = static_off + static_cast<int>(sizeof(solver_body));
	for (int r = 0; r < c.rot_run_start[colour_overflow]; ++r) {
		const auto & run = c.rot_runs[r];
		for (int lane = run.n; lane < run.blocks * W; ++lane) {
			const int block = lane / W, j = lane % W;
			T * d = blocks + run.data + block * rot_stride(run.k) * W + j;
			for (int f = 0; f < rot_stride(run.k); ++f)
				d[f * W] = T {};
			int * o = c.rot_offs.data() + 4 * (run.lane + block * W) + j;
			o[0] = o[W] = static_off;
			o[2 * W] = o[3 * W] = sink_off;
		}
	}
	int next[colour_overflow][4] = {};
	int over_run = c.rot_run_start[colour_overflow];
	for (const auto & m : c.rot) {
		if (m.colour < colour_overflow) {
			const auto & run = c.rot_runs[run_of[m.colour][m.k - 1]];
			const int lane = next[m.colour][m.k - 1]++;
			const int block = lane / W, j = lane % W;
			c.rot_first[run.lane + lane] = m.first;
			rot_fill<W>(m, blocks + run.data + block * rot_stride(m.k) * W + j,
			            c.rot_offs.data() + 4 * (run.lane + block * W) + j, sink_off);
		} else {
			const auto & run = c.rot_runs[over_run++];
			c.rot_first[run.lane] = m.first;
			rot_fill<1>(m, blocks + run.data, c.rot_offs.data() + 4 * run.lane, sink_off);
		}
	}
}

// One manifold's lane of its block: every field, the unused ones zero.
template <typename T, typename Q>
template <int W>
void simulator<T, Q>::rot_fill(const typename colouring::rot_manifold & m, T * d, int * o, int sink_off) const {
	auto put = [d](int field, T v) { d[field * W] = v; };
	auto put3 = [d](int field, const vec3<T> & v) {
		d[field * W] = v.x;
		d[(field + 1) * W] = v.y;
		d[(field + 2) * W] = v.z;
	};
	const vec3<T> none;
	const auto & p0 = contact_pairs_[m.first];
	o[0] = static_cast<int>(p0.index_a * sizeof(solver_body));
	o[W] = static_cast<int>(p0.index_b * sizeof(solver_body));
	o[2 * W] = p0.inv_ma > T {} || p0.a_rotates ? o[0] : sink_off;
	o[3 * W] = p0.inv_mb > T {} || p0.b_rotates ? o[W] : sink_off;
	put3(rh_nx, p0.normal);
	put(rh_ima, p0.inv_ma);
	put(rh_imb, p0.inv_mb);
	const int fh = rot_friction_header(m.k);
	put3(fh + rfh_t1x, p0.friction_rows ? p0.t1 : none);
	put3(fh + rfh_t2x, p0.friction_rows ? p0.t2 : none);
	put(fh + rfh_mus, p0.mu_s);
	put(fh + rfh_mud, p0.mu_d);
	const bool lever_a = p0.a_rotates || p0.a_kinematic_carry;
	const bool lever_b = p0.b_rotates || p0.b_kinematic_carry;
	for (int q = 0; q < m.k; ++q) {
		const auto & p = contact_pairs_[m.first + q];
		const int nb = rot_normal_at(q);
		vec3<T> rxn;
		if (lever_a)
			cross(rxn, p.r_a, p.normal);
		put3(nb + rn_cax, lever_a ? rxn : none);
		if (lever_b)
			cross(rxn, p.r_b, p.normal);
		put3(nb + rn_cbx, lever_b ? rxn : none);
		put3(nb + rn_iax, p.a_rotates ? p.ang_n_a : none);
		put3(nb + rn_ibx, p.b_rotates ? p.ang_n_b : none);
		put(nb + rn_m, wide::one<T, Q>::inv_mass(p.eff_n));
		put(nb + rn_target, p.target);
		put(nb + rn_acc, p.accum_n);
		const int fb = rot_friction_at(m.k, q);
		put3(fb + rf_rax, lever_a ? p.r_a : none);
		put3(fb + rf_rbx, lever_b ? p.r_b : none);
		if (p.friction_rows) {
			put3(fb + rf_1ax, p.ang_t1_a); // zero for a side that does not rotate
			put3(fb + rf_2ax, p.ang_t2_a);
			put3(fb + rf_1bx, p.ang_t1_b);
			put3(fb + rf_2bx, p.ang_t2_b);
			put(fb + rf_k11, p.kt11);
			put(fb + rf_k12, p.kt12);
			put(fb + rf_k22, p.kt22);
			put(fb + rf_at1, p.at1);
			put(fb + rf_at2, p.at2);
		} else {
			for (int f = rf_1ax; f < rf_count; ++f)
				put(fb + f, T {});
		}
	}
}

// One sweep (normal or friction) over a colour's rotating manifolds. An ordinary
// colour's blocks are independent, so their order is free; the overflow colour's are
// solved one at a time in pair order, reversed on the ticks the sequential sweep is.
template <typename T, typename Q>
void simulator<T, Q>::rot_sweep(bool friction, int colour, bool flip) {
	const auto & c = colouring_;
	const int b = c.rot_run_start[colour], n = c.rot_run_start[colour + 1] - b;
	if (colour < colour_overflow) {
		for (int i = 0; i < n; ++i)
			rot_run_sweep<rot_lanes>(friction, c.rot_runs[b + i], flip);
	} else {
		for (int i = 0; i < n; ++i)
			rot_run_sweep<wide::one<T, Q>>(friction, c.rot_runs[b + (flip ? n - 1 - i : i)], flip);
	}
}

template <typename T, typename Q>
template <typename L>
void simulator<T, Q>::rot_run_sweep(bool friction, const typename colouring::rot_run & run, bool flip) {
	auto sweep = [&](auto points) {
		constexpr int K = decltype(points)::value;
		if (friction)
			flip ? rot_friction_blocks<L, K, true>(run) : rot_friction_blocks<L, K, false>(run);
		else
			flip ? rot_normal_blocks<L, K, true>(run) : rot_normal_blocks<L, K, false>(run);
	};
	switch (run.k) {
	case 1: sweep(std::integral_constant<int, 1> {}); break;
	case 2: sweep(std::integral_constant<int, 2> {}); break;
	case 3: sweep(std::integral_constant<int, 3> {}); break;
	case 4: sweep(std::integral_constant<int, 4> {}); break;
	default: break;
	}
}

// A lane width of bodies' velocity and spin, from or to the byte offsets in off.
template <typename T, typename Q>
template <typename L>
HOP_FORCE_INLINE void simulator<T, Q>::rot_load_body(const char * base, const int * off, typename L::vec (&v)[3],
                                                     typename L::svec (&w)[3]) const {
	if constexpr (L::width == 1) {
		const solver_body & s = *reinterpret_cast<const solver_body *>(base + off[0]);
		v[0] = s.velocity.x;
		v[1] = s.velocity.y;
		v[2] = s.velocity.z;
		w[0] = s.angular_velocity.x;
		w[1] = s.angular_velocity.y;
		w[2] = s.angular_velocity.z;
	} else {
		static_assert(sizeof(solver_body) == 6 * sizeof(float), "the lanes read a body as six floats");
		typename L::vec r[6];
		L::load6(base, off, r);
		v[0] = r[0];
		v[1] = r[1];
		v[2] = r[2];
		w[0] = r[3];
		w[1] = r[4];
		w[2] = r[5];
	}
}

template <typename T, typename Q>
template <typename L>
HOP_FORCE_INLINE void simulator<T, Q>::rot_store_body(char * base, const int * off, const typename L::vec (&v)[3],
                                                      const typename L::svec (&w)[3]) {
	if constexpr (L::width == 1) {
		solver_body & s = *reinterpret_cast<solver_body *>(base + off[0]);
		s.velocity.set(v[0], v[1], v[2]);
		s.angular_velocity.set(w[0], w[1], w[2]);
	} else {
		const typename L::vec r[6] = { v[0], v[1], v[2], w[0], w[1], w[2] };
		L::store6(base, off, r);
	}
}

// The normal rows of a run of k-point manifolds, a lane width at a time. Each lane loads
// its two bodies once, solves its points in turn (reversed on flipped ticks, as the
// sequential sweep visits a manifold's rows), and stores them once:
//   vn = n·(v_b − v_a) + (r_b×n)·ω_b − (r_a×n)·ω_a
//   λ  = (target − vn) / k,   the accumulator clamped at 0
//   v_a −= n·λ/m_a,  v_b += n·λ/m_b,  ω_a −= I_a⁻¹(r_a×n)·λ,  ω_b += I_b⁻¹(r_b×n)·λ
template <typename T, typename Q>
template <typename L, int K, bool Flip>
void simulator<T, Q>::rot_normal_blocks(const typename colouring::rot_run & run) {
	using V = typename L::vec;
	using S = typename L::svec;
	constexpr int W = L::width;
	constexpr int stride = rot_stride(K) * W;
	T * d = colouring_.rot_data.data() + colouring_.rot_origin + run.data;
	const int * o = colouring_.rot_offs.data() + 4 * run.lane;
	char * base = reinterpret_cast<char *>(solver_bodies_.data());
	for (int b = 0; b < run.blocks; ++b, d += stride, o += 4 * W) {
		V va[3], vb[3];
		S wa[3], wb[3];
		rot_load_body<L>(base, o, va, wa);
		rot_load_body<L>(base, o + W, vb, wb);
		const V nx = L::load(d + rh_nx * W), ny = L::load(d + rh_ny * W), nz = L::load(d + rh_nz * W);
		const V ima = L::load(d + rh_ima * W), imb = L::load(d + rh_imb * W);
		for (int i = 0; i < K; ++i) {
			T * f = d + rot_normal_at(Flip ? K - 1 - i : i) * W;
			auto ld = [f](int field) { return L::load(f + field * L::width); };
			const V dx = L::sub(vb[0], va[0]), dy = L::sub(vb[1], va[1]), dz = L::sub(vb[2], va[2]);
			V vn = L::add(L::add(L::mul(nx, dx), L::mul(ny, dy)), L::mul(nz, dz));
			const V sb = L::add(L::add(L::mul_spin(wb[0], ld(rn_cbx)), L::mul_spin(wb[1], ld(rn_cby))),
			                    L::mul_spin(wb[2], ld(rn_cbz)));
			const V sa = L::add(L::add(L::mul_spin(wa[0], ld(rn_cax)), L::mul_spin(wa[1], ld(rn_cay))),
			                    L::mul_spin(wa[2], ld(rn_caz)));
			vn = L::sub(L::add(vn, sb), sa);
			const V lambda = L::mass(L::sub(ld(rn_target), vn), ld(rn_m));
			const V old = ld(rn_acc);
			const V acc = L::max0(L::add(old, lambda));
			L::store(f + rn_acc * W, acc);
			const V e = L::sub(acc, old);
			const V ea = L::mul(e, ima), eb = L::mul(e, imb);
			va[0] = L::sub(va[0], L::mul(nx, ea));
			va[1] = L::sub(va[1], L::mul(ny, ea));
			va[2] = L::sub(va[2], L::mul(nz, ea));
			vb[0] = L::add(vb[0], L::mul(nx, eb));
			vb[1] = L::add(vb[1], L::mul(ny, eb));
			vb[2] = L::add(vb[2], L::mul(nz, eb));
			wa[0] = L::sub(wa[0], L::spin(ld(rn_iax), e));
			wa[1] = L::sub(wa[1], L::spin(ld(rn_iay), e));
			wa[2] = L::sub(wa[2], L::spin(ld(rn_iaz), e));
			wb[0] = L::add(wb[0], L::spin(ld(rn_ibx), e));
			wb[1] = L::add(wb[1], L::spin(ld(rn_iby), e));
			wb[2] = L::add(wb[2], L::spin(ld(rn_ibz), e));
		}
		rot_store_body<L>(base, o + 2 * W, va, wa);
		rot_store_body<L>(base, o + 3 * W, vb, wb);
	}
}

// The friction rows of a run of k-point manifolds, as rot_normal_blocks does the normal
// ones. Per point: the slip of the contact point in the rows' tangents, cancelled in one
// step by K⁻¹, the 2D accumulator held to the static cone or scaled to the kinetic one,
// and the change applied through the rows. A point that has lost its load has a cone of
// zero, so the same steps take back what the warm start gave it, through the rows.
template <typename T, typename Q>
template <typename L, int K, bool Flip>
void simulator<T, Q>::rot_friction_blocks(const typename colouring::rot_run & run) {
	using V = typename L::vec;
	using S = typename L::svec;
	constexpr int W = L::width;
	constexpr int stride = rot_stride(K) * W;
	T * d = colouring_.rot_data.data() + colouring_.rot_origin + run.data;
	const int * o = colouring_.rot_offs.data() + 4 * run.lane;
	char * base = reinterpret_cast<char *>(solver_bodies_.data());
	for (int b = 0; b < run.blocks; ++b, d += stride, o += 4 * W) {
		V va[3], vb[3];
		S wa[3], wb[3];
		rot_load_body<L>(base, o, va, wa);
		rot_load_body<L>(base, o + W, vb, wb);
		const T * h = d + rot_friction_header(K) * W;
		const V t1x = L::load(h + rfh_t1x * W), t1y = L::load(h + rfh_t1y * W), t1z = L::load(h + rfh_t1z * W);
		const V t2x = L::load(h + rfh_t2x * W), t2y = L::load(h + rfh_t2y * W), t2z = L::load(h + rfh_t2z * W);
		const V mus = L::load(h + rfh_mus * W), mud = L::load(h + rfh_mud * W);
		const V ima = L::load(d + rh_ima * W), imb = L::load(d + rh_imb * W);
		for (int i = 0; i < K; ++i) {
			const int q = Flip ? K - 1 - i : i;
			const V acc = L::load(d + (rot_normal_at(q) + rn_acc) * W);
			T * f = d + rot_friction_at(K, q) * W;
			auto ld = [f](int field) { return L::load(f + field * L::width); };
			// The contact point's velocity on each body, v + ω×r.
			const V rax = ld(rf_rax), ray = ld(rf_ray), raz = ld(rf_raz);
			const V rbx = ld(rf_rbx), rby = ld(rf_rby), rbz = ld(rf_rbz);
			const V pax = L::add(va[0], L::sub(L::mul_spin(wa[1], raz), L::mul_spin(wa[2], ray)));
			const V pay = L::add(va[1], L::sub(L::mul_spin(wa[2], rax), L::mul_spin(wa[0], raz)));
			const V paz = L::add(va[2], L::sub(L::mul_spin(wa[0], ray), L::mul_spin(wa[1], rax)));
			const V pbx = L::add(vb[0], L::sub(L::mul_spin(wb[1], rbz), L::mul_spin(wb[2], rby)));
			const V pby = L::add(vb[1], L::sub(L::mul_spin(wb[2], rbx), L::mul_spin(wb[0], rbz)));
			const V pbz = L::add(vb[2], L::sub(L::mul_spin(wb[0], rby), L::mul_spin(wb[1], rbx)));
			const V rx = L::sub(pbx, pax), ry = L::sub(pby, pay), rz = L::sub(pbz, paz);
			const V v1 = L::add(L::add(L::mul(t1x, rx), L::mul(t1y, ry)), L::mul(t1z, rz));
			const V v2 = L::add(L::add(L::mul(t2x, rx), L::mul(t2y, ry)), L::mul(t2z, rz));
			const V c1 = ld(rf_at1), c2 = ld(rf_at2);
			const V k12 = ld(rf_k12);
			V n1 = L::sub(c1, L::add(L::mul(ld(rf_k11), v1), L::mul(k12, v2)));
			V n2 = L::sub(c2, L::add(L::mul(k12, v1), L::mul(ld(rf_k22), v2)));
			// Coulomb: past the static cone μs·N the accumulator is scaled back to the
			// kinetic one μd·N (only ever down).
			const V mag = L::hypot(n1, n2);
			const V max_d = L::mul(mud, acc);
			const auto slip = L::and_(L::gt(mag, L::mul(mus, acc)), L::gt(mag, max_d));
			const V scale = L::ratio_or_one(slip, max_d, mag);
			n1 = L::mul(n1, scale);
			n2 = L::mul(n2, scale);
			L::store(f + rf_at1 * W, n1);
			L::store(f + rf_at2 * W, n2);
			const V d1 = L::sub(n1, c1), d2 = L::sub(n2, c2);
			const V px = L::add(L::mul(t1x, d1), L::mul(t2x, d2));
			const V py = L::add(L::mul(t1y, d1), L::mul(t2y, d2));
			const V pz = L::add(L::mul(t1z, d1), L::mul(t2z, d2));
			va[0] = L::sub(va[0], L::mul(px, ima));
			va[1] = L::sub(va[1], L::mul(py, ima));
			va[2] = L::sub(va[2], L::mul(pz, ima));
			vb[0] = L::add(vb[0], L::mul(px, imb));
			vb[1] = L::add(vb[1], L::mul(py, imb));
			vb[2] = L::add(vb[2], L::mul(pz, imb));
			wa[0] = L::sub(wa[0], L::add(L::spin(ld(rf_1ax), d1), L::spin(ld(rf_2ax), d2)));
			wa[1] = L::sub(wa[1], L::add(L::spin(ld(rf_1ay), d1), L::spin(ld(rf_2ay), d2)));
			wa[2] = L::sub(wa[2], L::add(L::spin(ld(rf_1az), d1), L::spin(ld(rf_2az), d2)));
			wb[0] = L::add(wb[0], L::add(L::spin(ld(rf_1bx), d1), L::spin(ld(rf_2bx), d2)));
			wb[1] = L::add(wb[1], L::add(L::spin(ld(rf_1by), d1), L::spin(ld(rf_2by), d2)));
			wb[2] = L::add(wb[2], L::add(L::spin(ld(rf_1bz), d1), L::spin(ld(rf_2bz), d2)));
		}
		rot_store_body<L>(base, o + 2 * W, va, wa);
		rot_store_body<L>(base, o + 3 * W, vb, wb);
	}
}

template <typename T, typename Q>
void simulator<T, Q>::apply_rolling_resistance() {
	const T zero_val {};
	// --- 4a. Rolling resistance ---
	// For the shapes a manifold cannot help. A sphere touches a floor at one point, so
	// does a capsule stood on its end and a box balanced on a corner it genuinely is
	// balanced on; clipping returns one point because there IS one point. Nothing in the
	// contact constraints resists spin about such a contact, which is why a ball rolls
	// forever on flat ground and why a one-point body is handed fresh spin every tick.
	//
	// The mechanism is deliberately NOT a manifold: a torque opposing the relative spin
	// at the contact, bounded by mu_roll*N*r, applied equal and opposite so it adds no
	// linear momentum. Applied ONCE per tick from the converged normal impulse rather
	// than inside the Gauss-Seidel sweep, because accum_n is the tick's total normal
	// impulse and mu_roll*accum_n*r is therefore exactly the tick's torque budget —
	// spending it per iteration would spend it solver_iterations times over. And the
	// impulse is clamped to what would stop the spin dead, so it can only ever remove
	// spin, never reverse it into a body that starts rolling the other way.
	for (auto & p : contact_pairs_) {
		if (p.mu_roll <= zero_val || p.accum_n <= zero_val || !p.has_angular)
			continue;
		solver_body & sa = solver_bodies_[p.index_a];
		solver_body & sb = solver_bodies_[p.index_b];
		vec3<Q> wrel;
		sub(wrel, sb.angular_velocity, sa.angular_velocity);
		vec3<Q> spin_axis(wrel); // normalized in the rotation scalar, used in T
		if (!normalize_carefully(spin_axis, rotation_epsilon<Q>(config_.epsilon)))
			continue;
		const vec3<T> axis = vec3_cast<T>(spin_axis);
		// The angular mass the pair presents about that axis, and the lever the contact
		// acts at — for a sphere its radius, which is what makes the bound the textbook
		// mu_roll*N*r.
		T spin = zero_val;
		T radius = zero_val;
		if (p.a_rotates) {
			spin += inv_inertia_along(p.a, axis);
			const T la = length(p.r_a);
			if (la > radius) radius = la;
		}
		if (p.b_rotates) {
			spin += inv_inertia_along(p.b, axis);
			const T lb = length(p.r_b);
			if (lb > radius) radius = lb;
		}
		if (spin <= zero_val || radius <= zero_val)
			continue;
		const T stop = div_as<T>(length(wrel), spin);   // the impulse that kills the spin exactly
		T lambda = p.mu_roll * p.accum_n * radius;      // ...and the budget it may spend
		if (lambda > stop)
			lambda = stop;
		vec3<T> imp;
		vec3<Q> dw;
		mul(imp, axis, lambda);
		if (p.a_rotates) {
			apply_inv_inertia_world(p.a, imp, dw);
			add(sa.angular_velocity, dw);
		}
		if (p.b_rotates) {
			apply_inv_inertia_world(p.b, imp, dw);
			sub(sb.angular_velocity, dw);
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::propagate_shock() {
	const T zero_val {};
	const int npairs = static_cast<int>(contact_pairs_.size());
	// --- 4b. Shock propagation ---
	// Plain Gauss–Seidel transmits one layer of support per sweep, so an N-deep
	// pile needs ~N sweeps before the bottom contacts carry the weight above them.
	// With a fixed iteration budget a tall pile stays under-supported: it
	// compresses into penetration (sinks), and the never-zeroed normal velocities
	// keep the bottom layer churning instead of sleeping. Shock propagation fixes
	// this in O(1) sweeps: walk the contacts from the support end up the gravity
	// chain and, as each body's support-from-below is resolved, freeze it into a
	// rigid anchor (effective inverse mass 0) so the body above solves against firm
	// ground and its reaction can't shove the support back down. Normal-only —
	// friction and restitution are already handled by the GS loop above. Single-point
	// contacts only: a manifold is one load path already spread, and freezing an anchor
	// under it over-drives every row (see the order build below).
	// Speculative path only; needs a gravity direction to define "down" (a zero-g
	// gas has no stacking chain to propagate, so skip it).
	const bool have_gravity =
	    config_.gravity.x != zero_val || config_.gravity.y != zero_val || config_.gravity.z != zero_val;
	if (config_.shock_iterations > 0 && npairs > 0 && have_gravity) {
		// A body is a standing anchor from the outset if it can't move (static /
		// infinite mass) or is asleep (a settled lower layer supporting the rest).
		auto pre_frozen = [zero_val](const solid<T, Q> * s, T inv_m) {
			return inv_m <= zero_val || !s->active_;
		};
		// "Support depth" along gravity: dot(position, gravity) grows the further a
		// body sits down the gravity vector, so the deeper body of a pair is the one
		// nearer the anchor (it supports the other). Raw dot — unnormalized gravity
		// scales every depth equally, leaving the ordering unchanged. Positions are
		// frozen during the velocity solve, so each pair's depth key and deeper-body
		// ("lo") are computed once here and reused by both the sort and every pass.
		// Single-point contacts only, and decided here rather than per visit: it is a
		// property of the contact, fixed for the tick. Against a frozen anchor a row
		// drives the free body as if the whole weight bore on it ALONE — right for one
		// point carrying one load path, N times over-driven for a manifold, where the
		// rows sit at different lever arms so the excess lands as torque and walks a box
		// stack apart faster than no shock phase at all. A manifold wants none of it
		// either: spreading one contact's load across the surface is what this phase
		// exists to arrange, and a manifold arrives with that already done. Leaving those
		// rows out of the order keeps them out of the sort and out of every pass — in an
		// all-boxes scene that is the entire array.
		shock_order_.clear();
		shock_key_.resize(npairs);
		shock_lo_.resize(npairs);
		for (int k = 0; k < npairs; ++k) {
			const contact_pair & p = contact_pairs_[k];
			if (p.manifold_rows > 1)
				continue;
			T da = dot(p.a->position_, config_.gravity);
			T db = dot(p.b->position_, config_.gravity);
			shock_order_.push_back(k);
			shock_key_[k] = tr::max_val(da, db);
			shock_lo_[k] = da >= db ? p.a : p.b;
		}
		const int nshock = static_cast<int>(shock_order_.size());
		// Order contacts support-end-first: descending depth, so a body's contacts
		// from below are visited before the contacts it supports from above.
		// Equal depths keep the canonical pair order, so the sweep stays deterministic
		// (fixed-point included). The index tie-break gives std::sort stable_sort's
		// order without the buffer stable_sort allocates.
		std::sort(shock_order_.begin(), shock_order_.end(), [this](int i, int j) {
			return shock_key_[i] > shock_key_[j] || (shock_key_[i] == shock_key_[j] && i < j);
		});
		for (int pass = 0; pass < config_.shock_iterations && nshock > 0; ++pass) {
			// Re-seed the freeze state each pass: only the standing anchors start
			// frozen; the support-end-first walk re-freezes the rest against the
			// updated velocities.
			for (auto & p : contact_pairs_) {
				p.a->solve_frozen_ = pre_frozen(p.a, p.inv_ma);
				p.b->solve_frozen_ = pre_frozen(p.b, p.inv_mb);
			}
			for (int oi = 0; oi < nshock; ++oi) {
				int idx = shock_order_[oi];
				contact_pair & p = contact_pairs_[idx];
				// The deeper (more-anchored) body has had its support-from-below
				// resolved by now — earlier in the walk — so freeze it: it anchors
				// this contact and everything above it. Frozen bodies contribute zero
				// effective inverse mass, so the solve drives the free body alone and
				// its reaction can't shove the support back down.
				shock_lo_[idx]->solve_frozen_ = true;
				T inv_a = p.a->solve_frozen_ ? zero_val : p.inv_ma;
				T inv_b = p.b->solve_frozen_ ? zero_val : p.inv_mb;
				T inv_sum = inv_a + inv_b;
				if (inv_sum <= zero_val)
					continue;
				// Effective normal mass with the frozen anchor's LINEAR term removed but
				// the angular response kept (apply_normal_impulse still torques a frozen
				// rotating body). Passing the bare inverse-mass sum here overstates the
				// step by eff_n/inv_m_sum for any body with an off-axis lever arm.
				T eff_shock = p.eff_n - p.inv_m_sum + inv_sum;
				if (eff_shock <= zero_val)
					continue;
				solve_normal(p, inv_a, inv_b, eff_shock);
			}
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::write_back_contacts() {
	const T zero_val {};
	// --- 5. Writeback ---
	// Store the converged per-pair impulses back into both sides' cache slots
	// so next tick's warm-start picks up where we left off.
	// A bounce (target > 0) is stored as nothing: its impulse is the impact, not a load
	// the pair goes on bearing, and applied again next tick it would throw the body off
	// the surface it just left.
	pushed_sleepers_.clear();
	for (auto & p : contact_pairs_) {
		if (p.friction_rows)
			sync_friction_rows<T>(p);
		if (p.a_asleep || p.b_asleep) {
			// The impulse this row handed its sleeping side: +J on b, the reaction on a.
			solid<T, Q> * sleeper = p.a_asleep ? p.a : p.b;
			vec3<T> push;
			mul(push, p.normal, p.accum_n);
			add(push, p.accum_t);
			if (p.a_asleep)
				neg(push);
			if (sleeper->solve_push_tick_ != current_tick_) {
				sleeper->solve_push_tick_ = current_tick_;
				sleeper->solve_push_.reset();
				pushed_sleepers_.push_back(sleeper);
			}
			add(sleeper->solve_push_, push);
		}
		if (p.target > zero_val) {
			p.accum_n = zero_val;
			p.accum_t.reset();
		}
		if (p.slot_a) {
			p.slot_a->accum_n = p.accum_n;
			neg(p.slot_a->accum_t, p.accum_t);
		}
		if (p.slot_b) {
			p.slot_b->accum_n = p.accum_n;
			p.slot_b->accum_t.set(p.accum_t);
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::wake_pushed_sleepers(T dt) {
	const T zero_val {};
	// --- 5a. Wake the sleepers that were pushed past what holds them ---
	// A sleeper was an anchor all tick, so its velocity says nothing. What can move it is
	// the impulse its awake partners handed it, plus its own weight, less whatever the
	// contacts it rested on can answer: each can push along its normal, and together
	// they grip within the Coulomb cone. The solve's impulses alone do not say. An awake
	// body under an anchor has nothing to hold up and pushes on it not at all, and a
	// pile's support paths are not unique, so the solve shifts them every tick; a test
	// reading either would wake a sleeper for nothing and the pile would never rest. What
	// the contacts cannot hold is carried in sleep_push_, so a steady shove adds up to a
	// wake just as a knock does, and a sleeper whose support has left falls.
	//
	// The solve only hands this a sleeper some pair reached, and a support that leaves
	// may build none: it falls or slides away from what rests on it, and the integrate pass looks for
	// contacts only along a body's own motion. So a plank stayed asleep over a gap, the
	// one beneath it pulled out or fallen. A sleeper with an awake partner that is no
	// longer where it touched it is asked too, with nothing pushed.
	// (Not one merely beside an awake partner: asked every tick, a sleeper in a pile that
	// never quite settles is woken by the asking.)
	for (auto & owned : solids_) {
		solid<T, Q> * s = owned.get();
		if (s->active_ || s->inv_mass_ <= zero_val || s->solve_push_tick_ == current_tick_)
			continue;
		for (int k = 0; k < s->touch_count_; ++k) {
			const auto & slot = s->touches_[k];
			if (!slot.partner || slot.partner == &static_world_ || !slot.partner->active_ ||
			    slot.partner->inv_mass_ <= zero_val || !partner_left(slot))
				continue;
			s->solve_push_tick_ = current_tick_;
			s->solve_push_.reset();
			pushed_sleepers_.push_back(s);
			break;
		}
	}
	for (solid<T, Q> * s : pushed_sleepers_) {
		if (s->active_)
			continue; // woken already this tick, with the load of a sleeper before it
		vec3<T> r;
		mul(r, config_.gravity, s->coefficient_of_gravity_ * s->mass_ * dt);
		add(r, s->solve_push_);
		add(r, s->sleep_push_);
		// The contacts s rested on: the ones in the solve on its last awake tick or
		// since. Its own refresh stamps only the partners it was moving toward; one
		// resting on it from above stamps the pair instead.
		int rested_tick = -1;
		for (int k = 0; k < s->touch_count_; ++k)
			if (s->touches_[k].last_tick > rested_tick)
				rested_tick = s->touches_[k].last_tick;
		const T touching = config_.speculative_slop + config_.epsilon;
		T held[solid<T, Q>::max_touches * max_manifold_points] = {};
		T grip = zero_val;
		// Where the contacts that hold s up touch it, and whether any of them is a face
		// or an edge rather than a lone point.
		vec3<T> support[solid<T, Q>::max_touches * max_manifold_points];
		int supports = 0;
		bool on_face = false;
		bool lost = false; // a body that held s up is gone from under it
		for (int pass = 0; pass < 4; ++pass) {
			int h = 0;
			for (int k = 0; k < s->touch_count_; ++k) {
				const auto & slot = s->touches_[k];
				bool holds = slot.partner && (slot.last_tick == rested_tick || slot.pair_built_tick >= rested_tick);
				if (holds && slot.partner->active_ && slot.partner->inv_mass_ > zero_val) {
					// An awake partner holds unless it is leaving.
					const solver_body & sp = solver_bodies_[slot.partner->solver_body_index_];
					holds = dot(sp.velocity, slot.normal) > -config_.deactivate_speed;
				}
				// Friction at a single point holds a body that cannot turn. One that can
				// rolls about that point instead, so only a manifold grips it.
				const bool grips = slot.point_count > 1 || !s->rotates_dynamically();
				for (int q = 0; q < slot.point_count; ++q, ++h) {
					const auto & pt = slot.points[q];
					// A body that held s up from below as s last woke, or since, now gone
					// from under it. Since, not only on its last tick: pulled out from
					// under a layer the sleepers above held level, it can leave s at rest on
					// what is left long enough to sleep again. As s woke: its leaving is
					// often what woke s, a tick or two after it last touched. Not long
					// before: s has slept, at rest, without one that went then, and it is
					// no news.
					if (pass == 0 && !lost && slot.partner && slot.partner != &static_world_ &&
					    slot.partner->inv_mass_ > zero_val && dot(pt.normal, config_.gravity) < zero_val &&
					    std::max(slot.last_tick, slot.pair_built_tick) + config_.deactivate_count >= s->woke_tick_ &&
					    !partner_at(slot, pt.impact))
						lost = true;
					// Touching, to within the rounding a body resting at exactly the slop
					// gap reads back with. An awake partner under an anchor carries no
					// impulse, so the gap is the only evidence there is.
					if (!holds || !(pt.separation <= touching || pt.accum_n > zero_val))
						continue;
					// Still there: s slept through whatever its partners did since.
					if (slot.partner != &static_world_ && !partner_at(slot, pt.impact))
						continue;
					if (pass == 0 && dot(pt.normal, config_.gravity) < zero_val) {
						support[supports++] = pt.impact;
						on_face = on_face || slot.point_count > 1;
					}
					T next = held[h] - dot(r, pt.normal);
					if (next < zero_val)
						next = zero_val;
					vec3<T> d;
					mul(d, pt.normal, next - held[h]);
					add(r, d);
					if (grips)
						grip += next - held[h];
					held[h] = next;
				}
			}
		}
		const T slip = length(r);
		const T cone = s->material_.static_friction * grip;
		if (slip <= cone)
			r.reset();
		else
			mul(r, (slip - cone) / slip);
		s->sleep_push_.set(r);
		vec3<T> disp;
		mul(disp, r, s->inv_mass_ * dt);
		if (!at_rest(s, disp, vec3<Q>(), dt))
			s->activate();
		// The test above weighs forces, not where they act, so a plank left on one of
		// the three it lay across is held: that one can bear all its weight. It would
		// tip. A body resting on a face or an edge stays only while its centre of mass
		// is over what holds it up. Asked only once something that held it has gone:
		// where it fell asleep it was at rest, and the friction of a squeeze from the
		// side can hold a body this test would call overhanging. (On lone points, as a
		// ball in a pile rests, the normals run through the centre and the forces are
		// the whole story.)
		else if (lost && on_face && !centre_over_support(s->position_, support, supports))
			wake_with_load(s);
	}
}

// Whether a sleeper's contact point is still within its partner's bound, to within
// speculative_margin.
template <typename T, typename Q>
bool simulator<T, Q>::partner_at(const typename solid<T, Q>::touch & slot, const vec3<T> & at) const {
	const aa_box<T> & pb = slot.partner->world_bound_;
	const T m = config_.speculative_margin;
	return !(at.x < pb.mins.x - m || at.x > pb.maxs.x + m || at.y < pb.mins.y - m || at.y > pb.maxs.y + m ||
	         at.z < pb.mins.z - m || at.z > pb.maxs.z + m);
}

// Whether a sleeper's awake partner has gone from one of the points it touched it at:
// slid out from under it, or fallen more than speculative_margin away. (Not whether it
// is moving away: a sweep_slide body's velocity carries the residual its snap leaves,
// and read as leaving, it woke its sleeping neighbours over and over.)
template <typename T, typename Q>
bool simulator<T, Q>::partner_left(const typename solid<T, Q>::touch & slot) const {
	for (int q = 0; q < slot.point_count; ++q)
		if (!partner_at(slot, slot.points[q].impact))
			return true;
	return false;
}

// Whether c, looked at along gravity, lies over the convex hull of the points pts, or
// within speculative_margin of it: the static test for whether a body resting on those
// points tips. In the plane across gravity, with c at the origin.
template <typename T, typename Q>
bool simulator<T, Q>::centre_over_support(const vec3<T> & c, const vec3<T> * pts, int n) const {
	const T zero_val {};
	if (n == 0)
		return false;
	vec3<T> down;
	normalize(down, config_.gravity);
	// Two directions across gravity, from the world axis least along it.
	vec3<T> axis;
	const T ax = tr::abs(down.x), ay = tr::abs(down.y), az = tr::abs(down.z);
	if (ax <= ay && ax <= az)
		axis.x = tr::one();
	else if (ay <= az)
		axis.y = tr::one();
	else
		axis.z = tr::one();
	vec3<T> u, v;
	cross(u, down, axis);
	normalize(u);
	cross(v, down, u);
	struct p2 {
		T x, y;
	};
	p2 p[solid<T, Q>::max_touches * max_manifold_points];
	for (int i = 0; i < n; ++i) {
		vec3<T> d;
		sub(d, pts[i], c);
		p[i] = { dot(d, u), dot(d, v) };
	}
	// Andrew's monotone chain: sort by x then y, then the lower and upper hulls,
	// counterclockwise, dropping collinear points.
	for (int i = 1; i < n; ++i)
		for (int j = i; j > 0 && (p[j].x < p[j - 1].x || (p[j].x == p[j - 1].x && p[j].y < p[j - 1].y)); --j)
			std::swap(p[j], p[j - 1]);
	auto turn = [](const p2 & o, const p2 & a, const p2 & b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
	p2 hull[2 * solid<T, Q>::max_touches * max_manifold_points];
	int h = 0;
	for (int i = 0; i < n; ++i) {
		while (h >= 2 && turn(hull[h - 2], hull[h - 1], p[i]) <= zero_val)
			--h;
		hull[h++] = p[i];
	}
	for (int i = n - 2, lower = h + 1; i >= 0; --i) {
		while (h >= lower && turn(hull[h - 2], hull[h - 1], p[i]) <= zero_val)
			--h;
		hull[h++] = p[i];
	}
	if (h > 1)
		--h; // the last point repeats the first
	const p2 origin { zero_val, zero_val };
	if (h >= 3) {
		bool inside = true;
		for (int i = 0; i < h && inside; ++i)
			inside = turn(hull[i], hull[(i + 1) % h], origin) >= zero_val;
		if (inside)
			return true;
	}
	// Outside, or the hull is a point or a segment: near enough to its edge.
	const T tol = config_.speculative_margin;
	const T tol2 = tol * tol;
	for (int i = 0; i < h; ++i) {
		const p2 & a = hull[i];
		const p2 & b = hull[(i + 1) % h];
		const p2 ab { b.x - a.x, b.y - a.y };
		const T len2 = ab.x * ab.x + ab.y * ab.y;
		T t = zero_val;
		if (len2 > zero_val) {
			t = -(a.x * ab.x + a.y * ab.y) / len2;
			if (t < zero_val)
				t = zero_val;
			else if (t > tr::one())
				t = tr::one();
		}
		const T x = a.x + ab.x * t, y = a.y + ab.y * t;
		if (x * x + y * y <= tol2)
			return true;
	}
	return false;
}

// Wakes s and every body resting on it, directly or through others. A sleeper is an
// immovable anchor to the solve, so one resting on s, or on anything awake that rests on
// s, would pin s where it is: a tower over a layer left on one plank would stand, the
// woken layer held level by the sleeping layer above, and that by the next, each still
// over the layer beneath it. So the walk goes on through what is already awake.
template <typename T, typename Q> void simulator<T, Q>::wake_with_load(solid<T, Q> * s) {
	if (s->inv_mass_ <= T {})
		return; // a floor rests on nothing, and would wake all that sleeps on it
	auto & q = wake_queue_;
	q.clear();
	const unsigned stamp = ++wake_stamp_;
	s->wake_stamp_ = stamp;
	q.push_back(s);
	for (size_t i = 0; i < q.size(); ++i) {
		solid<T, Q> * b = q[i];
		b->activate();
		for (int k = 0; k < b->touch_count_; ++k) {
			const auto & slot = b->touches_[k];
			solid<T, Q> * p = slot.partner;
			// The slot's normal points from p toward b: along gravity when p rests on b.
			if (!p || p->wake_stamp_ == stamp || p->inv_mass_ <= T {} || !(dot(slot.normal, config_.gravity) > T {}))
				continue;
			p->wake_stamp_ = stamp;
			q.push_back(p);
		}
	}
}

template <typename T, typename Q>
void simulator<T, Q>::finalize_solver_velocities(int nsolids) {
	const T zero_val {};
	// --- 6. Cap solver-mutated velocities ---
	// Cap: the per-body velocity cap in update_solid runs at integration time —
	// a full tick before it would catch anything solve_contacts produced here.
	// Without it a Gauss–Seidel overshoot (deep/stiff pile, near-singular
	// inv_m_sum, or fixed-point round-off) ships into the next tick's integration
	// at full magnitude and can tunnel a body through geometry. Capping after the
	// sweeps (rather than inside apply_pair_impulse, which runs per impulse) keeps
	// the solver's output bounded like integration's for one cheap idempotent pass.
	const bool do_cap = config_.max_velocity_component > zero_val;
	const bool do_cap_w = config_.max_angular_velocity_component > Q {};
	auto finalize = [this, do_cap, do_cap_w](solid<T, Q> * s, int index, T inv_m) {
		// A sleeper was an anchor all tick: nothing to cap.
		if (!s->active_ || inv_m <= T{})
			return;
		solver_body & state = solver_bodies_[index];
		if (do_cap)
			cap_vec3(state.velocity, config_.max_velocity_component);
		// Cap solver-induced spin for the same reason the linear cap exists: a
		// Gauss–Seidel overshoot in a dense pile (amplified by a small moment of
		// inertia) can drive ω unbounded — integrate_angular only caps at the NEXT
		// tick's integration, a full tick too late to stop it shipping into the commit pass
		// and, in the worst case, running away to inf/NaN. Gated by its own configurable
		// bound (max_angular_velocity_component, 0 = off), the rotational twin of the
		// linear knob. No-op for the non-rotating default (inv_inertia == 0).
		if (do_cap_w && s->rotates_dynamically())
			cap_spin(state.angular_velocity, config_.max_angular_velocity_component);
	};
	for (auto & p : contact_pairs_) {
		finalize(p.a, p.index_a, p.inv_ma);
		finalize(p.b, p.index_b, p.inv_mb);
	}
	// A body held only by a joint touches nothing, so the walk above never reaches it.
	for (auto & r : joint_rows_) {
		finalize(r.a, r.index_a, r.inv_ma);
		if (r.b)
			finalize(r.b, r.index_b, r.inv_mb);
	}
	// Commit the dense scratch state once the iterative solve, cap, and wake
	// decisions are complete. static_world_ has no entry in solids_ and remains
	// immutable.
	for (int i = 0; i < nsolids; ++i) {
		solids_[i]->velocity_.set(solver_bodies_[i].velocity);
		solids_[i]->angular_velocity_.set(solver_bodies_[i].angular_velocity);
	}
}


template <typename T, typename Q>
void simulator<T, Q>::integration_step(solid<T, Q> * s,
                                    const vec3<T> & x,
                                    const vec3<T> & v,
                                    const vec3<T> & dx,
                                    const vec3<T> & dv,
                                    T dt,
                                    vec3<T> & result_x,
                                    vec3<T> & result_v) {
	vec3<T> tx;
	vec3<T> tv;
	mul(tx, dx, dt);
	add(tx, x);
	mul(tv, dv, dt);
	add(tv, v);
	result_x.set(tv);
	update_acceleration(result_v, s, tx, tv);
}

} // namespace hop
