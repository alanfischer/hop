#pragma once

#include <algorithm>
#include <functional>
#include <hop/collision.h>
#include <hop/math/quat.h>
#include <hop/math/rounded_box.h>
#include <hop/math/support.h>
#include <hop/shape.h>
#include <memory>
#include <vector>

namespace hop {

// How two contacting bodies' coefficients of restitution are combined into the
// single COR used to resolve the contact. Each body carries its own mode; when
// the two differ, the higher-precedence one governs, precedence being ascending
// enum order (the numerically larger enumerator wins).
//
// Precedence is asymmetric, so a lower mode is NOT an absolute per-body
// guarantee: a `minimum`/COR-0 body still bounces fully off a `maximum`/COR-1
// partner (resolved cor = max(0, 1) = 1). Only `maximum`, as the top mode,
// always wins. To force behavior regardless of the partner, set `maximum` for
// bouncy; for damped, set `minimum` and keep partners off `multiply`/`maximum`.
enum class restitution_combine { average, minimum, multiply, maximum };

// A body's surface response: how it bounces and grips. A value type, so a scene
// can define one per surface kind and hand it to every body made of it:
//
//   hop::material<T> rubber;
//   rubber.restitution = tr::from_milli(800);
//   rubber.combine = hop::restitution_combine::maximum;
//   for (auto & b : balls) b->set_material(rubber);
//
// The defaults are a new solid's. At a contact the two bodies' frictions are
// averaged and their restitutions combined per restitution_combine (above).
template <typename T> struct material {
	T restitution = scalar_traits<T>::half();
	restitution_combine combine = restitution_combine::average;
	T static_friction = scalar_traits<T>::half();
	T dynamic_friction = scalar_traits<T>::half();
	// Resistance to SPIN at a contact, for the shapes a manifold cannot help. A sphere
	// resting on a floor touches at exactly one point and always will; no clipping
	// scheme changes that, and that single point hands out a corner-lever impulse every
	// tick. This is the standard treatment and the only thing that stops a ball rolling
	// forever on flat ground: a torque opposing the relative spin at the contact, bounded
	// by mu_roll*N*r and able only to REMOVE spin, never reverse it. Zero by default.
	T rolling_friction = T {};
};

// Per-body contact-resolution strategy.
//  - speculative: discover -> solve velocity -> integrate, with an NGS position
//    backstop. Contacts are made non-penetrating at the velocity level before the
//    body moves, so resting piles dissipate to true rest and fast bodies don't
//    tunnel. This is the dynamics-solver path.
//  - sweep_slide: the swept collide-and-slide path — integrate, sweep to the
//    earliest time-of-impact, snap, and slide the remainder along the surface.
//    Geometric, convergence-independent, character-controller-style movement.
// A sweep_slide body still exchanges impulses through the shared velocity solve,
// so it is pushed by speculative bodies normally; only its *positioning* differs.
// The two can be mixed per body (e.g. a sweep_slide character among speculative
// balls). See simulator::update.
//  - inherit: whatever the simulator's default is (simulator_config::default_contact_mode).
//    A new solid starts here, and add_solid resolves it; a body never runs as inherit.
enum class contact_mode { speculative, sweep_slide, inherit };

template <typename T, typename Q> class solid : public std::enable_shared_from_this<solid<T, Q>> {
public:
	using ptr = std::shared_ptr<solid<T, Q>>;
	using tr = scalar_traits<T>;

	// A single persistent contact slot: one per PARTNER this solid has hit recently,
	// holding a MANIFOLD of up to max_manifold_points contact points against it.
	// Populated by the simulator's discovery pass and consumed by the post-integration
	// contact solver, which iterates Gauss–Seidel sweeps over every active body's
	// points. last_tick is the refresh marker — slots whose last_tick falls behind the
	// current tick are considered stale and dropped by the solver.
	//
	// One slot per partner is load-bearing well beyond the solver (stale-partner
	// compaction, the sustained-contact test that gates callbacks, the support test in
	// try_deactivate, the pair dedup and the gravity-aligned eviction heuristic), so a
	// manifold lives INSIDE a slot as sub-points rather than as slots of its own. The
	// slot keeps a representative normal/impact/lever — the deepest point's — for
	// those consumers.
	struct touch {
		// One contact point of the manifold. Each carries its own normal and its own
		// signed gap, which is the entire reason the manifold exists: it is what tells
		// a tilted box that one corner is 3 mm deep and the opposite one 8 mm clear,
		// and what levels it instead of rocking it.
		//
		// `id` is the feature ID the narrowphase packs from the contacting features.
		// It is the warm-start key: next tick's freshly-clipped point with the same ID
		// inherits this one's accum_n / accum_t. Nothing geometric persists.
		struct point {
			vec3<T> impact;           // world contact point on the surface (lever-arm origin for angular surface velocity)
			vec3<T> lever;            // contact point relative to THIS solid's center at discovery (impact − swept center). Sweep-independent body-frame offset; the angular solver anchors it at the current center so a fast oblique impact doesn't fabricate a tangential lever arm (which would spin a frictionless sphere)
			vec3<T> normal;           // points from partner toward this solid (the separating direction for self)
			vec3<T> accum_t;          // accumulated friction impulse (this-side convention: the impulse applied to self)
			T       accum_n {};       // accumulated normal impulse magnitude (>= 0)
			T       separation {};    // signed gap along normal at discovery: 0 touching, <0 penetrating (speculative target)
			uint32_t id = 0;          // feature ID; the warm-start key across ticks
		};
		solid<T, Q> * partner = nullptr;
		// Which of the partner's surfaces: a body in a corner of one mesh holds a slot
		// for the floor and one for each wall. 0 for a partner with one surface.
		uint32_t   surface = 0;
		vec3<T>    normal;            // representative (the deepest point's); points from partner toward this solid. The ONE thing the manifold still summarises per partner, because the cache-eviction score needs a single direction to rank slots by
		T          impact_speed {};   // approach speed at TOI; wake / callback gating
		int        last_tick = -1;    // refresh marker; stale slots are skipped by the solver
		int        pair_built_tick = -1; // bumped to current_tick when the solver has already built a pair via this slot's twin (dedup)
		int        manifold_tick = -1; // bumped to current_tick when these points were CLIPPED, not fallen back to the trace's single contact; the partner mirrors them rather than clipping its own
		vec3<T>    offset;            // sweep_slide only: self minus partner position when swept into
		point      points[max_manifold_points];
		int        point_count = 0;
	};
	static constexpr int max_touches = 12;

	static T infinite_mass() { return -tr::one(); }

	solid() { reset(); }

	void destroy() {
		while (!constraints_.empty()) {
			auto * c = constraints_[0];
			if (c->start_solid_.get() == this) {
				c->destroy();
			} else {
				c->set_end_solid(nullptr);
				internal_remove_constraint(c);
			}
		}
		shapes_.clear();
	}

	void reset() {
		destroy();
		scope_ = -1;
		collision_scope_ = -1;
		collide_with_scope_ = -1;
		trigger_scope_ = 0;
		mass_ = tr::one();
		inv_mass_ = tr::one();
		position_.reset();
		orientation_.reset();
		oriented_ = false;
		orientation_q_.reset();
		velocity_.reset();
		angular_velocity_.reset();
		ext_dv_.reset();
		ext_dv_unearned_ = tr::one();
		force_.reset();
		torque_.reset();
		inertia_.reset();
		inv_inertia_.reset(); // zero ⇒ no dynamic spin (rotation opt-in)
		update_inv_inertia_world(); // orientation is identity + inv_inertia zero here ⇒ M = 0
		coefficient_of_gravity_ = tr::one();
		material_ = material<T> {};
		coefficient_of_effective_drag_ = T {};
		coefficient_of_angular_damping_ = T {};
		local_bound_.reset();
		world_bound_.reset();
		collision_callback_ = nullptr;
		user_data_ = nullptr;
		active_ = true;
		deactivate_count_ = 0;
		touch_count_ = 0;
		for (auto & slot : touches_)
			slot = touch{};  // restore every slot to its in-class defaults
		simulator_ = nullptr;
		contact_mode_ = contact_mode::inherit;
	}

	// Scope bitmasks. Four independent ints with different roles:
	//
	//   scope_              — per-tick activation mask. Matched against the
	//                         `scope` argument of simulator::update(dt, scope):
	//                         the solid is updated only if (scope_ & scope) != 0
	//                         (or `scope` is 0, the "tick everything" default).
	//                         Default `-1` (all bits = always tick).
	//
	//   collision_scope_    — channels this solid broadcasts on. When something
	//                         else traces against this solid, the trace's
	//                         collide_with bits must intersect this mask, or
	//                         the pair is filtered out. Default `-1`.
	//
	//   collide_with_scope_ — channels this solid listens to. Set to 0 to
	//                         disable broad-phase entirely for this solid
	//                         (useful for sensors that only emit callbacks).
	//                         Used as the `collide_with_bits` argument when
	//                         the solid is the moving side of a sweep.
	//                         Default `-1`.
	//
	//   trigger_scope_      — trigger / zone identification bits. When another
	//                         solid is found to be statically overlapping this
	//                         one (collision time t == 0), these bits are OR'd
	//                         into the resulting collision::scope field. Lets
	//                         callers tag a solid as a "damage zone" or "water
	//                         volume" and read which zones their player is
	//                         currently inside off the trace result. Works for
	//                         primitive shapes AND traceable meshes. Default 0
	//                         (no trigger bits — the solid is just geometry).
	void set_scope(int s) { scope_ = s; }
	int get_scope() const { return scope_; }
	void set_collision_scope(int s) { collision_scope_ = s; }
	int get_collision_scope() const { return collision_scope_; }
	void set_collide_with_scope(int s) { collide_with_scope_ = s; }
	int get_collide_with_scope() const { return collide_with_scope_; }
	void set_trigger_scope(int s) { trigger_scope_ = s; }
	int get_trigger_scope() const { return trigger_scope_; }

	// Contact-resolution strategy for this body (see contact_mode). New bodies
	// inherit the simulator's default (simulator_config::default_contact_mode) when
	// added; call this to override an individual body — e.g. a sweep_slide
	// character moving among speculative balls. The choice holds whether it is made
	// before or after add_solid, and survives a move to another simulator. inherit
	// on a body already in a simulator takes that simulator's default at once.
	void set_contact_mode(contact_mode m) {
		contact_mode_ = m == contact_mode::inherit && simulator_ ? simulator_->get_config().default_contact_mode : m;
	}
	contact_mode get_contact_mode() const { return contact_mode_; }
	// True when this body is resolved by the speculative solve: its position is
	// committed in the simulator's Pass B (from the solved velocity + NGS
	// correction) rather than during the Pass A swept move, and it absorbs NGS
	// position correction. The single predicate the per-body dispatch keys on, so a
	// future third mode forces one explicit decision here rather than silently
	// falling between the Pass A / Pass B branches.
	bool uses_speculative_solve() const { return contact_mode_ == contact_mode::speculative; }

	// Mass
	void set_mass(T mass) {
		mass_ = mass;
		if (mass > T {}) {
			inv_mass_ = tr::one() / mass;
		} else {
			inv_mass_ = T {};
		}
	}
	T get_mass() const { return mass_; }
	void set_infinite_mass() {
		mass_ = infinite_mass();
		inv_mass_ = T {};
	}
	bool has_infinite_mass() const { return mass_ == infinite_mass(); }

	// Position / Velocity / Force
	void set_position(const vec3<T> & pos);
	const vec3<T> & get_position() const { return position_; }
	// Static orientation: a fixed body rotation the narrowphase honors (traceable
	// + GJK paths). No angular velocity / torque — see the rotation design notes.
	// Identity by default, in which case it is an exact no-op everywhere.
	void set_orientation(const mat3<Q> & r) {
		orientation_ = r;
		set_quat_from_mat3(orientation_q_, r); // keep the integrated quat in sync with external writes
		orientation_changed();
	}
	// Commit an integrated quat (dynamic spin): single writer of the
	// "both representations + world AABB are now consistent" transition, so the
	// mat3/quat invariant can't silently desync. set_orientation is its mat3-in twin.
	void set_orientation_from_quat(const quat<Q> & q) {
		orientation_q_ = q;
		set_mat3_from_quat(orientation_, q);
		orientation_changed();
	}
	const mat3<Q> & get_orientation() const { return orientation_; }
	bool is_oriented() const { return oriented_; }
	const quat<Q> & get_orientation_quat() const { return orientation_q_; }
	void set_velocity(const vec3<T> & vel) {
		velocity_.set(vel);
		activate();
	}
	const vec3<T> & get_velocity() const { return velocity_; }
	// Kinematic angular velocity (axis·rate about `position_`). Scripted spin only:
	// there is no inertia/torque integration here, so a finite-mass body does not
	// acquire it from collisions. Its sole effect is the surface
	// velocity ω × (contact − position) the contact solver feeds into the existing
	// non-penetration / friction constraints, so a spinning kinematic platform
	// carries the riders touching it. Zero by default → exact no-op everywhere.
	void set_angular_velocity(const vec3<Q> & av) {
		angular_velocity_.set(av);
		activate();
	}
	const vec3<Q> & get_angular_velocity() const { return angular_velocity_; }
	void add_force(const vec3<T> & f) {
		add(force_, f);
		activate();
	}
	const vec3<T> & get_force() const { return force_; }
	void clear_force() { force_.reset(); }

	// Dynamic rotation. Inertia is the principal-axis diagonal in the body
	// frame; inv_inertia_ (the per-component reciprocal, 0 where a component is 0) is
	// the canonical marker — inv_inertia_==0 means "this body never spins
	// dynamically" (static/kinematic brushes, pinned props). Defaults to zero, so a
	// body acquires spin only once a game gives it finite inertia (rotation opt-in).
	void set_inertia(const vec3<T> & I) {
		inertia_.set(I);
		inv_inertia_.x = I.x > T {} ? tr::one() / I.x : T {};
		inv_inertia_.y = I.y > T {} ? tr::one() / I.y : T {};
		inv_inertia_.z = I.z > T {} ? tr::one() / I.z : T {};
		update_inv_inertia_world();
	}
	const vec3<T> & get_inertia() const { return inertia_; }
	const vec3<T> & get_inv_inertia() const { return inv_inertia_; }
	// Cached world-space inverse inertia tensor M = R·diag(inv_inertia)·Rᵀ. The
	// solver applies I⁻¹ (angular effective mass + every angular impulse) many
	// times per tick, but orientation is fixed for the duration of the contact
	// solve — so we build M once here (from set_inertia and the orientation
	// writers) and the hot path reduces to a single mat3×vec3. Zero for a
	// non-rotating body (inv_inertia == 0 ⇒ M == 0).
	const mat3<T> & get_inv_inertia_world() const { return inv_inertia_world_; }
	// True, in a fixed-point T, when the inverse inertia is the same about every axis (a
	// sphere, a cube, a regular octahedron, or a body that doesn't spin): M is then that
	// number times the identity whatever the orientation, and I⁻¹·v is v scaled by it.
	// Floating point keeps the products, so its results stay what they were: there the
	// multiplies are cheap and their rounding is far below anything a scene shows.
	bool isotropic_inertia() const { return isotropic_inertia_; }
	void update_inv_inertia_world() {
		isotropic_inertia_ = is_fixed_scalar_v<T> && inv_inertia_.x == inv_inertia_.y && inv_inertia_.y == inv_inertia_.z;
		if (isotropic_inertia_) {
			// R·(d·1)·Rᵀ = d·R·Rᵀ = d·1 for a rotation R: built directly rather than
			// through products that would only add rounding to it.
			const T d = inv_inertia_.x;
			mat3<T> & m = inv_inertia_world_;
			m.data[0] = m.data[4] = m.data[8] = d;
			m.data[1] = m.data[2] = m.data[3] = T {};
			m.data[5] = m.data[6] = m.data[7] = T {};
			return;
		}
		if constexpr (std::is_same_v<T, Q>) {
			mat3<T> d; // diag(inv_inertia_); default-constructed to identity, so clear it
			d.data[0] = inv_inertia_.x;
			d.data[4] = inv_inertia_.y;
			d.data[8] = inv_inertia_.z;
			d.data[1] = d.data[2] = d.data[3] = T {};
			d.data[5] = d.data[6] = d.data[7] = T {};
			// R·D scales R's columns by the inverse inertias: D's zeros make exact
			// zero products, so these are the full product's bits.
			mat3<T> rt, rd;
			transpose(rt, orientation_);
			for (int i = 0; i < 9; ++i)
				rd.data[i] = orientation_.data[i] * d.data[(i / 3) * 4];
			mul(inv_inertia_world_, rd, rt);
		} else {
			// R·D scales R's columns by the inverse inertias (a rotation in Q times values
			// in T, so in T); then (R·D)·Rᵀ, reading Rᵀ off R. The same bits as the full
			// products, without the zeros.
			const T inv[3] = { inv_inertia_.x, inv_inertia_.y, inv_inertia_.z };
			const Q * r = orientation_.data;
			mat3<T> rd;
			for (int i = 0; i < 9; ++i)
				rd.data[i] = mul_as<T>(r[i], inv[i / 3]);
			for (int row = 0; row < 3; ++row)
				for (int col = 0; col < 3; ++col)
					inv_inertia_world_.data[row + col * 3] =
					    dot3_as<T>(r[col], rd.data[row], r[col + 3], rd.data[row + 3], r[col + 6], rd.data[row + 6]);
		}
	}
	// True iff the body integrates orientation under torque (any inv_inertia axis
	// non-zero). The integrator early-outs on false, so the cost is a single compare
	// for the default (non-rotating) body.
	bool rotates_dynamically() const {
		return inv_inertia_.x != T {} || inv_inertia_.y != T {} || inv_inertia_.z != T {};
	}
	void add_torque(const vec3<T> & t) {
		add(torque_, t);
		activate();
	}
	const vec3<T> & get_torque() const { return torque_; }
	void clear_torque() { torque_.reset(); }

	// Coefficients
	void set_coefficient_of_gravity(T c) { coefficient_of_gravity_ = c; }
	T get_coefficient_of_gravity() const { return coefficient_of_gravity_; }
	// Surface response: restitution and friction (see hop::material).
	void set_material(const material<T> & m) { material_ = m; }
	const material<T> & get_material() const { return material_; }
	// The material's restitution alone: a hop::lite body's one surface setting, under its name.
	void set_restitution(T e) { material_.restitution = e; }
	void set_coefficient_of_effective_drag(T c) { coefficient_of_effective_drag_ = c; }
	T get_coefficient_of_effective_drag() const { return coefficient_of_effective_drag_; }
	// How fast free spin bleeds away, as the fraction of ω removed per second: ω is
	// scaled by (1 - c*dt) each integration, so it decays with time constant 1/c and
	// never reverses. A rate rather than a torque on purpose — a torque would divide by
	// the inertia and so damp a thin gib and a fat one at different rates, where what a
	// caller asks for here is "shed this tumble in about a second". It is the angular
	// half of coefficient_of_effective_drag, which is a fluid force because a fluid
	// really does push on a body; nothing pushes on spin. Zero by default.
	void set_coefficient_of_angular_damping(T c) { coefficient_of_angular_damping_ = c; }
	T get_coefficient_of_angular_damping() const { return coefficient_of_angular_damping_; }

	// Shapes
	void add_shape(typename shape<T, Q>::ptr s) {
		shapes_.push_back(s);
		s->solid_ = this;
		update_local_bound();
		activate();
	}

	void remove_shape(typename shape<T, Q>::ptr s) {
		shapes_.erase(std::remove(shapes_.begin(), shapes_.end(), s), shapes_.end());
		s->solid_ = nullptr;
		update_local_bound();
		activate();
	}

	void remove_all_shapes() {
		shapes_.clear();
		update_local_bound();
		activate();
	}
	const std::vector<typename shape<T, Q>::ptr> & get_shapes() const { return shapes_; }
	// The body as a hop::lite body is, a rounded box about its position: exactly, when it has
	// one shape, a sphere, a box or an axis-aligned capsule, centred and unturned (as
	// simulator::add_body makes it); otherwise the box of its local bound about its position.
	rounded_box<T> get_rounded_box() const {
		if (shapes_.size() == 1 && !oriented_) {
			const shape<T, Q> & sh = *shapes_[0];
			rounded_box<T> out;
			vec3<T> centre;
			bool exact = false;
			if (!sh.is_rotated()) {
				switch (sh.get_type()) {
				case shape_type::sphere: exact = to_rounded_box(out, centre, sh.get_sphere()); break;
				case shape_type::box: exact = to_rounded_box(out, centre, sh.get_box()); break;
				case shape_type::capsule: exact = to_rounded_box(out, centre, sh.get_capsule()); break;
				default: break;
				}
			}
			add(centre, sh.get_local_position());
			if (exact && is_zero(centre))
				return out;
		}
		rounded_box<T> out;
		const aa_box<T> b = world_bound_;
		vec3<T> lo, hi;
		sub(lo, position_, b.mins);
		sub(hi, b.maxs, position_);
		out.half.set(std::max(lo.x, hi.x), std::max(lo.y, hi.y), std::max(lo.z, hi.z));
		return out;
	}

	// The pair-ordering key (see solve_id_); the manifold generator orders its two
	// solids by it so the manifold is a function of the pair, not of who asked.
	std::size_t get_solve_id() const { return solve_id_; }

	const aa_box<T> & get_local_bound() const { return local_bound_; }
	const aa_box<T> & get_world_bound() const { return world_bound_; }

	// The solid's extent about its own position, WITH its orientation folded in — what
	// a caller wants when it is going to re-anchor the bound somewhere other than the
	// solid's current position (a swept query box, a mesh-local query box). Note this
	// is NOT local_bound_, which is the shape extent before the solid's orientation;
	// adding that raw to a moved anchor is a broad-phase box too small and pointing
	// the wrong way for any rotated solid.
	void get_bound_about_position(aa_box<T> & out) const {
		out.set(world_bound_.mins, world_bound_.maxs);
		sub(out, position_);
	}

	// Diagnostic: read the persistent contact cache. Slots whose last_tick
	// matches the simulator's current tick are live contacts this step; older
	// slots are stale (will be reaped on the next solver pass).
	int get_touch_count() const { return touch_count_; }
	const touch & get_touch(int i) const { return touches_[i]; }

	using collision_fn = std::function<void(const collision<T, Q> &)>;
	void set_collision_callback(collision_fn fn) { collision_callback_ = std::move(fn); }
	const collision_fn & get_collision_callback() const { return collision_callback_; }

	using collision_filter_fn = std::function<bool(solid<T, Q> *)>;
	void set_collision_filter(collision_filter_fn fn) { collision_filter_ = std::move(fn); }
	bool should_collide(solid<T, Q> * other) const { return !collision_filter_ || (other && collision_filter_(other)); }

	void set_user_data(void * d) { user_data_ = d; }
	void * get_user_data() const { return user_data_; }

	void activate() {
		if (deactivate_count_ > 0)
			deactivate_count_ = 0;
		if (!active_) {
			active_ = true;
			for (auto * c : constraints_) {
				// Whatever woke this body may have changed what its constraints are up
				// against, so one that had settled gets to try again.
				c->clear_settle();
				if (c->start_solid_.get() != this && c->start_solid_)
					c->start_solid_->activate();
				else if (c->end_solid_.get() != this && c->end_solid_)
					c->end_solid_->activate();
			}
		}
	}

	void set_stay_active(bool a) {
		deactivate_count_ = a ? -1 : 0;
		activate();
	}
	void deactivate() {
		active_ = false;
		woke_seen_ = false;
		deactivate_count_ = 0;
		// A sleeping body is at rest by definition. The deactivation test gates on
		// positional stillness, but the swept-collision snap can leave a small
		// residual velocity in velocity_ each tick (the body jitters in place
		// without its position drifting). Freezing that residual would (a) make a
		// "resting" pile carry phantom kinetic energy and (b) inject it back the
		// instant a neighbour wakes the body. Zero it so sleep means rest.
		velocity_.reset();
		sleep_push_.reset();
		// The same, for spin. The sleep test tolerates ω up to deactivate_speed_, so a
		// body that settles while still turning slightly freezes that turn and reads as
		// moving forever after. A body only spins dynamically
		// if it has inertia; the kinematic carry ω a game scripts is written every tick
		// and simply reasserted, so clearing it here costs it nothing.
		if (rotates_dynamically())
			angular_velocity_.reset();
		ext_dv_.reset();
		ext_dv_unearned_ = tr::one();
	}
	bool active() const { return active_ && simulator_ != nullptr; }

	void update_local_bound() {
		if (shapes_.empty()) {
			local_bound_.reset();
		} else {
			shape_bound_in_solid(local_bound_, *shapes_[0]);
			aa_box<T> box;
			for (int i = 1; i < static_cast<int>(shapes_.size()); ++i) {
				shape_bound_in_solid(box, *shapes_[i]);
				local_bound_.merge(box);
			}
		}
		recompute_world_bound();
	}

private:
	void internal_set_simulator(simulator<T, Q> * s) { simulator_ = s; }
	void internal_add_constraint(constraint<T, Q> * c) { constraints_.push_back(c); }
	void internal_remove_constraint(constraint<T, Q> * c) {
		constraints_.erase(std::remove(constraints_.begin(), constraints_.end(), c), constraints_.end());
	}

	// Bypass activate(). The simulator calls this from update_solid every tick
	// to commit the integrated position; activating from there would re-arm the
	// deactivation counter on every step and prevent solids from ever sleeping.
	void set_position_direct(const vec3<T> & pos) {
		position_.set(pos);
		recompute_world_bound();
	}

	// world_bound_ = AABB enclosing (orientation_ · local_bound_) + position_.
	void recompute_world_bound() {
		if (oriented_)
			rotate_aabb(world_bound_, local_bound_, orientation_);
		else
			recenter_aabb(world_bound_, local_bound_);
		add(world_bound_, position_);
	}

	// The single follow-up to every orientation_ write: the cached flag, the world
	// inverse inertia and the world AABB all depend on it.
	void orientation_changed() {
		oriented_ = orientation_ != mat3<Q>();
		update_inv_inertia_world();
		recompute_world_bound();
	}

	// A shape's AABB in this solid's frame: its own bound through its local pose.
	static void shape_bound_in_solid(aa_box<T> & out, const shape<T, Q> & sh) {
		sh.get_bound(out);
		if (sh.is_rotated())
			rotate_aabb(out, out, sh.get_local_rotation());
		else
			recenter_aabb(out, out);
		add(out, sh.get_local_position());
	}

	// -- Hot: every-tick gates and integration math --
	bool active_ = true;
	bool oriented_ = false;       // orientation_ != identity, cached by orientation_changed()
	bool isotropic_inertia_ = false; // fixed-point T and inv_inertia_'s three components equal, cached by update_inv_inertia_world()
	int scope_ = -1;
	vec3<T> position_;
	mat3<Q> orientation_;         // body→world rotation; the queried form. For a dynamic body it is derived from orientation_q_ each step; identity by default
	quat<Q> orientation_q_;       // integrated orientation (dynamic spin); kept in sync with orientation_ (set_orientation / integrate_angular)
	vec3<T> velocity_;
	vec3<Q> angular_velocity_;    // world-frame ω, in the rotation scalar (axis·rate about position_); zero by default = no-op. Kinematic scripted spin OR dynamically integrated
	vec3<T> force_;
	vec3<T> torque_;              // accumulated world-frame torque; cleared each integrate_angular
	vec3<T> inertia_;             // principal-axis diagonal (Ix,Iy,Iz) in the body frame; for the I·ω gyroscopic term
	vec3<T> inv_inertia_;         // per-component reciprocal of inertia_ (0 where a component is 0). PRIMARY marker: inv_inertia_==0 ⇒ never spins dynamically. Zero by default ⇒ rotation is opt-in
	mat3<T> inv_inertia_world_;   // cached R·diag(inv_inertia_)·Rᵀ; see get_inv_inertia_world/update_inv_inertia_world. Zero for a non-rotating body
	vec3<T> pos_correction_;      // speculative NGS position solver scratch (pseudo-position, not velocity)
	vec3<T> discovery_delta_;     // speculative: the predicted motion discovery swept this tick (commit_solid checks the solved move against it)
	vec3<T> joint_shift_;         // speculative: project_joints' share of pos_correction_ this tick (exempt from commit_solid's static clamp)
	vec3<T> rot_correction_;      // the angular half of the same scratch: a small-angle world-frame rotation (axis * radians). Written only by the rigid-joint position pass, which cannot fix an anchor error by translation alone
	int projected_tick_ = -1;     // tick simulator::project_joints last moved this body (once per tick, so the chain is moved to it rather than fought over); -1 = never
	vec3<T> ext_dv_;              // velocity this tick's integration added from external acceleration (gravity, drag, force_); solve_contacts subtracts it out of the restitution reference. Zero for a body that didn't integrate
	T ext_dv_unearned_ {};        // share of ext_dv_ NOT yet paid for by travel, in [0,1]; solve_contacts scales ext_dv_ by it. 1 = body never moved this tick (subtract it all), 0 = it travelled the whole tick into its contact (subtract none). Set by update_solid's sweep; left 1 everywhere else
	vec3<T> sleep_push_;          // while asleep: impulse awake partners have handed this body that its sleeping supports could not hold, carried across ticks. solve_contacts wakes it once that would move it
	vec3<T> solve_push_;          // solve_contacts scratch: impulse awake partners handed this sleeping body this tick
	int solve_push_tick_ = -1;    // tick solve_push_ belongs to
	bool solve_frozen_ = false;   // shock-propagation scratch: treated as a rigid support for this tick's velocity solve
	contact_mode contact_mode_ = contact_mode::inherit;  // positioning strategy (see contact_mode)
	aa_box<T> world_bound_;       // broad phase reads this
	aa_box<T> local_bound_;
	std::vector<typename shape<T, Q>::ptr> shapes_;
	T mass_ {};
	T inv_mass_ {};
	T coefficient_of_gravity_ {};
	T coefficient_of_effective_drag_ {};
	T coefficient_of_angular_damping_ {};

	// -- Warm: collision response (read on actual hits, not per pair) --
	material<T> material_;
	int collision_scope_ = -1;
	int collide_with_scope_ = -1;
	int trigger_scope_ = 0;
	int deactivate_count_ = 0;
	unsigned wake_stamp_ = 0;     // simulator::wake_with_load: the walk that last reached this body
	int woke_tick_ = 0;           // the simulator's tick when it first ran this body since it last woke
	bool woke_seen_ = false;      // woke_tick_ is this waking's; cleared when the body falls asleep
	simulator<T, Q> * simulator_ = nullptr;
	// Stable, monotonic id assigned by the simulator at add time. The contact
	// solver canonicalizes each pair as a<b by this id rather than by raw
	// pointer: heap addresses vary run-to-run (ASLR), and in low-precision
	// fixed-point the resulting flip in impulse-application order diverges into
	// different trajectories. An insertion id makes the solve order — and thus
	// the result — reproducible across runs.
	std::size_t solve_id_ = 0;
	// Dense solver_bodies_ slot for this body. Valid only during solve_contacts
	// (rewritten each call); -1 and stale otherwise.
	int solver_body_index_ = -1;

	// -- Cold: rarely accessed in the hot path --
	// Persistent per-pair contact cache. Each slot remembers a body this solid
	// is (or was very recently) in contact with, with the previous tick's
	// accumulated normal/friction impulses for warm-starting. The simulator's
	// post-integration solver walks every active solid's slots, builds a unique
	// pair list, and runs Gauss–Seidel sweeps over it; this is what makes a
	// settled stack transmit load through all support contacts in one tick.
	//
	// max_touches slots cover the simultaneous support set a body can hold in a
	// dense pile (floor + neighbors + a wall), with headroom past the 6-neighbor
	// kissing arrangement a sphere can wedge into. When a further distinct partner
	// is hit with the cache full, we evict whichever cached slot contributes least
	// to gravity-aligned support (smallest dot(normal, -g)), tie-breaking by oldest
	// last_tick.
	touch touches_[max_touches];
	int touch_count_ = 0;

	std::vector<constraint<T, Q> *> constraints_;

	collision_fn collision_callback_;
	collision_filter_fn collision_filter_;
	void * user_data_ = nullptr;

	friend class constraint<T, Q>;
	friend class shape<T, Q>;
	friend class simulator<T, Q>;
};

template <typename T, typename Q> inline void solid<T, Q>::set_position(const vec3<T> & pos) {
	set_position_direct(pos);
	activate();
}

// A shape's world rotation, its solid's orientation times its own local rotation.
// Most shapes have none, and the product by an identity is exact, so it is then a
// copy: 27 multiplies saved, the same bits.
template <typename T, typename Q>
inline void world_rotation(mat3<Q> & R, const solid<T, Q> * s, const shape<T, Q> * sh) {
	if (sh->is_rotated())
		mul(R, s->get_orientation(), sh->get_local_rotation());
	else
		R.set(s->get_orientation());
}

} // namespace hop
