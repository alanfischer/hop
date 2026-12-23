#pragma once

// hop::lite::simulator. Part of hop/lite.h, which says what lite is and what it leaves out.

#include <cstdint>
#include <type_traits>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>
#include <hop/math/aa_box.h>
#include <hop/fwd.h>
#include <hop/material.h>
#include <hop/math/quat.h>
#include <hop/math/segment.h>
#include <hop/traceables/simple_traceable.h>
#include <hop/body_flags.h>
#include <hop/lite/platform.h>
#include <hop/lite/config.h>
#include <hop/lite/sweep.h>
#include <hop/lite/solid.h>
#include <hop/lite/constraint.h>

namespace hop {
namespace lite {

// The hooks a simulator of T calls, if any were defined for it.
template <typename T> struct platform_steps {
	static constexpr bool enabled = false;
};
#define HOP_LITE_PLATFORM_STEPS(T, R, BIND, BROADPHASE, KICK, REFRESH_BOUNDS)                \
	template <> struct platform_steps<T> {                                                    \
		static constexpr bool enabled = true;                                                 \
		using raw = R;                                                                        \
		static_assert(sizeof(T) == sizeof(R), #T " is its raw " #R);                          \
		static void bind(const basic_simulator_arrays<R> * a) { BIND(a); }                    \
		static uint8_t broadphase(const basic_broadphase_job<R> * j) { return BROADPHASE(j); } \
		static void kick(const basic_kick_job<R> * j) { KICK(j); }                            \
		static void refresh_bounds(uint8_t i) { REFRESH_BOUNDS(i); }                          \
	};
#if defined(HOP_LITE_BIND)
HOP_LITE_PLATFORM_STEPS(fixed12, int32_t, HOP_LITE_BIND, HOP_LITE_BROADPHASE, HOP_LITE_KICK, HOP_LITE_REFRESH_BOUNDS)
#endif
#if defined(HOP_LITE_BIND8)
HOP_LITE_PLATFORM_STEPS(fixed8, int16_t, HOP_LITE_BIND8, HOP_LITE_BROADPHASE8, HOP_LITE_KICK8, HOP_LITE_REFRESH_BOUNDS8)
#endif
#undef HOP_LITE_PLATFORM_STEPS


namespace detail {
// A set of up to N bodies, a bit each: one integer if there is one that wide, or several.
template <int N> struct body_set {
	using word = std::conditional_t<
	    (N <= 8), uint8_t, std::conditional_t<(N <= 16), uint16_t, std::conditional_t<(N <= 32 || N > 64), uint32_t, uint64_t>>>;
	static constexpr int bits = 8 * sizeof(word), count = (N + bits - 1) / bits;
	word words[count];
	static int at(uint8_t i) { return count == 1 ? 0 : i / bits; }
	static uint8_t bit(uint8_t i) { return count == 1 ? i : i % bits; }
	void clear() {
		for (auto & w : words)
			w = 0;
	}
	void add(uint8_t i) { words[at(i)] |= static_cast<word>(word(1) << bit(i)); }
	bool has(uint8_t i) const { return (words[at(i)] >> bit(i)) & 1u; }
};

// A simulator's traceable, if it has one: nothing at all if not (an empty base).
template <typename T, bool HasTraceable> struct traceable_slot {};
template <typename T> struct traceable_slot<T, true> {
protected:
	lite::traceable<T> * traceable_ = nullptr;
	aa_box<T> traceable_bound_;
};
} // namespace detail

// HasTraceable: the simulator can be given a traceable (set_traceable). Without one a
// simulator has no trace of it, so a 6502 build pays nothing for it.
template <typename T, int MaxBodies = 16, int MaxLinks = 8, bool HasTraceable = false>
class simulator : public detail::traceable_slot<T, HasTraceable> {
public:
	using tr = scalar_traits<T>;
	using scalar_type = T;
	using rotation_type = T; // hop::simulator's Q: what the ignored rotation calls take
	static constexpr bool has_rotation = false;
	static constexpr bool has_friction = false;
	// What add_body gives: a body (see lite::solid). hop::simulator::solid_ptr's counterpart.
	using solid_ptr = lite::solid<simulator>;
	// What add_spring and the rest give: a link (see lite::constraint). hop::simulator::
	// constraint_ptr's counterpart.
	using constraint_ptr = lite::constraint<simulator>;
	using constraint_type = link_type; // hop::simulator::constraint_type's counterpart
	// Called for each new impact: the body that was moving (a), what it hit (b), their closing
	// speed along the normal, and the normal (out of b, toward a).
	using hit_callback = void (*)(void * user, const solid_ptr & a, const solid_ptr & b, T speed, const vec3<T> & normal);
	static constexpr uint8_t none = 0xFF;
	// The traceable's index, where a body's would be: from trace_solid and trace_segment,
	// and as the hit callback's b. It has a body's slot past the last, a static one, so a
	// bounce off it, or a push out of it, is a static body's; set_restitution(traceable_hit,
	// e) sets its restitution.
	static constexpr uint8_t traceable_hit = MaxBodies;
	// How many bodies broadphase found: a byte, with room for near_trigger, up to 128 bodies.
	using found_count = std::conditional_t<(MaxBodies <= 128), uint8_t, uint16_t>;
	// Beside that count: a trigger's bounds meet the box it was asked about.
	static constexpr found_count near_trigger = MaxBodies <= 128 ? 0x80 : 0x8000;
	static_assert(MaxBodies < 255 && MaxLinks < 255, "bodies and links are indexed by uint8_t");

	simulator(const simulator_config<T> & config = {}) {
		set_config(config);
		if constexpr (HasTraceable) {
			const uint8_t s = traceable_hit;
			vx_[s] = vy_[s] = vz_[s] = ax_[s] = ay_[s] = az_[s] = inv_mass_[s] = T {};
			restitution_[s] = tr::one();
			flags_[s] = body_static;
		}
	}

	// Settings, at any time: from the next update. Counts are clamped to their valid range.
	void set_config(const simulator_config<T> & config) {
		config_ = config;
		if (config_.max_collision_iterations < 1)
			config_.max_collision_iterations = 1;
		accel_valid_ = false;
	}
	const simulator_config<T> & get_config() const { return config_; }

	// Bodies -------------------------------------------------------------------------

	// mass ≤ 0 (or body_static) makes the body immovable. No body (an empty solid, whose
	// index is none) when the simulator is full.
	solid_ptr add_body(const rounded_box<T> & c, const vec3<T> & position, T mass, uint8_t flags = 0) {
		if (count_ >= MaxBodies)
			return {};
		const uint8_t i = count_++;
		accel_valid_ = false;
		px_[i] = position.x;
		py_[i] = position.y;
		pz_[i] = position.z;
		vx_[i] = vy_[i] = vz_[i] = T {};
		hx_[i] = c.half.x;
		hy_[i] = c.half.y;
		hz_[i] = c.half.z;
		r_[i] = c.radius;
		ex_[i] = c.half.x + c.radius;
		ey_[i] = c.half.y + c.radius;
		ez_[i] = c.half.z + c.radius;
		refresh_bounds(i);
		if (mass <= T {})
			flags |= body_static;
		inv_mass_[i] = (flags & body_static) ? T {} : tr::one() / mass;
		restitution_[i] = tr::one();
		flags_[i] = flags;
		touched_[i].clear();
		if (flags & body_trigger)
			++trigger_count_;
		return { this, i };
	}
	// A convex solid, as the sphere about its position that reaches its furthest corner: lite
	// has no such shape. Include hop/math/support.h (hop/hop.h does) to call it.
	solid_ptr add_body(const convex_solid<T> & cs, const vec3<T> & position, T mass, uint8_t flags = 0) {
		ensure_vertices(cs);
		T r {};
		for (const auto & v : cs.vertices)
			r = tr::max_val(r, length(v));
		return add_body(rounded_box<T>::sphere(r), position, mass, flags);
	}
	// An immovable box spanning [mins, maxs].
	solid_ptr add_static_box(const vec3<T> & mins, const vec3<T> & maxs) {
		rounded_box<T> c;
		vec3<T> centre;
		to_rounded_box(c, centre, aa_box<T>(mins, maxs));
		return add_body(c, centre, T {}, body_static);
	}

	int body_count() const { return count_; }
	// Body i, as add_body gave it.
	solid_ptr get_solid(uint8_t i) { return { this, i }; }
	vec3<T> get_position(uint8_t i) const { return { px_[i], py_[i], pz_[i] }; }
	vec3<T> get_velocity(uint8_t i) const { return { vx_[i], vy_[i], vz_[i] }; }
	rounded_box<T> get_shape(uint8_t i) const { return { vec3<T>(hx_[i], hy_[i], hz_[i]), r_[i] }; }
	[[deprecated("use get_shape")]] rounded_box<T> get_collider(uint8_t i) const { return get_shape(i); }
	void set_position(uint8_t i, const vec3<T> & p) {
		accel_valid_ = false;
		px_[i] = p.x;
		py_[i] = p.y;
		pz_[i] = p.z;
		refresh_bounds(i);
		activate(i);
	}
	// A static body's velocity, zero unless set, is what bounces off it see: set it for one the
	// game moves itself between updates, a player or a lift.
	void set_velocity(uint8_t i, const vec3<T> & v) {
		activate(i);
		vx_[i] = v.x;
		vy_[i] = v.y;
		vz_[i] = v.z;
	}
	bool has_infinite_mass(uint8_t i) const { return (flags_[i] & (body_static | body_trigger)) != 0; }
	T get_mass(uint8_t i) const { return has_infinite_mass(i) ? -tr::one() : tr::one() / inv_mass_[i]; }
	// See lite::solid.
	bool active(uint8_t i) const { return !(flags_[i] & asleep); }
	void activate(uint8_t i) {
		if (active(i))
			return;
		flags_[i] &= uint8_t(~asleep);
		accel_valid_ = false; // gravity pulls it again
	}
#ifndef HOP_LITE_NO_SLEEP
	void deactivate(uint8_t i) {
		vx_[i] = vy_[i] = vz_[i] = T {};
		flags_[i] |= asleep;
		any_asleep_ = true;
	}
#endif
	// The pair's restitution is the smaller of the two bodies' (hop's "minimum" combine).
	void set_restitution(uint8_t i, T e) { restitution_[i] = e; }

	// Links --------------------------------------------------------------------------

	// A spring between two bodies' centers: force stiffness·(length − rest_length)
	// along it, plus damping times the ends' relative velocity.
	// Each gives the link (a lite::constraint), or none when the simulator has no room for it.
	constraint_ptr add_spring(uint8_t a, uint8_t b, T rest_length, T stiffness, T damping = T {}) {
		return get_constraint(add_link_impl(link_type::spring, a, b, vec3<T>(), rest_length, stiffness, damping));
	}
	// A spring from a body's center to a fixed world point.
	constraint_ptr add_anchor_spring(uint8_t a, const vec3<T> & anchor, T rest_length, T stiffness, T damping = T {}) {
		return get_constraint(add_link_impl(link_type::spring, a, none, anchor, rest_length, stiffness, damping));
	}
	// A rope between two bodies' centers. Pulled taut faster than the micro collision
	// threshold it snaps back elastically; slower, it just holds.
	// (The stiffness and damping are hop's, and ignored.)
	constraint_ptr add_rope(uint8_t a, uint8_t b, T length, T /*stiffness*/ = T {}, T /*damping*/ = T {}) {
		return get_constraint(add_link_impl(link_type::rope, a, b, vec3<T>(), length, T {}, T {}));
	}
	// A rope from a body's center to a fixed world point.
	constraint_ptr add_anchor_rope(uint8_t a, const vec3<T> & anchor, T length, T /*stiffness*/ = T {}, T /*damping*/ = T {}) {
		return get_constraint(add_link_impl(link_type::rope, a, none, anchor, length, T {}, T {}));
	}
	// Link l, as add_spring or the rest gave it; none gives none.
	constraint_ptr get_constraint(uint8_t l) { return { this, l }; }
	// Takes a link away. The others keep their indices; this one's goes to the next link
	// added, so let go of any constraint that holds it.
	void remove_constraint(uint8_t l) {
		ltype_[l] = link_type::none;
		accel_valid_ = false;
		while (link_count_ && ltype_[link_count_ - 1] == link_type::none)
			--link_count_;
	}
	void set_link_anchor(uint8_t l, const vec3<T> & p) {
		lb_[l] = none;
		lax_[l] = p.x;
		lay_[l] = p.y;
		laz_[l] = p.z;
		share_link(l);
		accel_valid_ = false;
	}
	// The links are 0 to link_count() - 1, those of get_link_type link_type::none removed.
	int link_count() const { return link_count_; }
	uint8_t link_body_a(uint8_t l) const { return la_[l]; }
	uint8_t link_body_b(uint8_t l) const { return lb_[l]; }
	link_type get_link_type(uint8_t l) const { return ltype_[l]; }
	T link_rest_length(uint8_t l) const { return lrest_[l]; }
	T link_stiffness(uint8_t l) const { return lk_[l]; }
	T link_damping(uint8_t l) const { return ldamp_[l]; }
	// The fixed point a link to one ends at; zero for a link between bodies.
	vec3<T> link_anchor(uint8_t l) const { return { lax_[l], lay_[l], laz_[l] }; }
	// The link's far end: body b's center, or the anchor point.
	vec3<T> link_end(uint8_t l) const { return lb_[l] == none ? link_anchor(l) : get_position(lb_[l]); }

#ifndef HOP_LITE_NO_HITS
	// One callback for the simulator, nullptr for none: called for each new impact, during
	// the update, as it happens: each hit fast enough to bounce (see simulator_config's
	// micro_collision_threshold), unless the two were already in contact, and a slower one if
	// they hadn't met lately, so not for a body lying on another. b is traceable_solid() for the traceable.
	void set_hit_callback(hit_callback cb, void * user) {
		hit_cb_ = cb;
		hit_user_ = user;
	}
#endif

	// The traceable ------------------------------------------------------------------

	// Static geometry every moving body is swept against too, as against a static body;
	// nullptr for none. The simulator keeps the pointer, not the traceable: it must outlive
	// the simulator, or be cleared. Its bound is read now. Only for a simulator made with
	// HasTraceable.
	void set_traceable(lite::traceable<T> * t) {
		static_assert(HasTraceable, "make the simulator with HasTraceable = true to give it a traceable");
		this->traceable_ = t;
		if (t)
			t->get_bound(this->traceable_bound_);
	}

	// Queries ------------------------------------------------------------------------

	// What a body of shape c meets moving from seg.origin along seg.direction, as a body's own
	// sweep would: the nearest body (its index is traceable_hit for the traceable), or none; the
	// hit into result, which is left as it was when there is none. Triggers and `ignore` are
	// left out, so a body can trace its own move. As in a body's sweep, something it starts in
	// contact with and moves away from doesn't stop it.
	HOP_LITE_COLD solid_ptr trace_solid(trace_hit<T> & result,
	                                    const rounded_box<T> & c,
	                                    const segment<T> & seg,
	                                    uint8_t ignore = none) {
		return get_solid(trace<false>(result, c, seg, ignore));
	}
	// The same for a body of the simulator as the mover, its shape, leaving itself out:
	// hop::simulator::trace_solid's counterpart.
	solid_ptr trace_solid(trace_hit<T> & result, solid_ptr mover, const segment<T> & seg) {
		return trace_solid(result, get_shape(mover), seg, mover);
	}
	// The same for a point: hop::simulator::trace_segment's counterpart.
	HOP_LITE_COLD solid_ptr trace_segment(trace_hit<T> & result, const segment<T> & seg, uint8_t ignore = none) {
		return get_solid(trace<true>(result, rounded_box<T> {}, seg, ignore));
	}
	// What a trace that met the traceable gives (hop::simulator::traceable_solid's counterpart):
	// a solid of index traceable_hit, which has a velocity, restitution and flags, but no
	// position or shape.
	solid_ptr traceable_solid() { return { this, traceable_hit }; }

	// Simulation ---------------------------------------------------------------------

	// Leapfrog (kick-drift-kick): half the acceleration, the sweep, then the other half
	// with the acceleration where the bodies ended up, which is kept for the next tick's
	// first half. Kicking the whole dt before the sweep instead would reflect a full
	// tick of gravity at every bounce: an elastic ball gained ~1% of its height a bounce.
	void update(T dt) {
		if constexpr (platform_steps<T>::enabled) {
			using R = typename platform_steps<T>::raw;
			static_assert(MaxBodies * sizeof(R) <= 256, "arrays are indexed by a byte");
			auto raw = [](T * a) { return reinterpret_cast<R *>(a); };
			const basic_simulator_arrays<R> arrays { raw(px_), raw(py_), raw(pz_), raw(vx_), raw(vy_), raw(vz_), raw(ax_), raw(ay_), raw(az_),
				                                 raw(ex_), raw(ey_), raw(ez_), raw(lox_), raw(hix_), raw(loy_), raw(hiy_), raw(loz_), raw(hiz_),
				                                 flags_ };
			platform_steps<T>::bind(&arrays);
			in_update_ = true;
		}
#ifndef HOP_LITE_NO_SLEEP
		if (any_asleep_)
			wake_hit();
#endif
		if (!accel_valid_)
			compute_accelerations();
		for (uint8_t i = 0; i < count_; ++i)
			touched_[i].clear();
#ifndef HOP_LITE_NO_HITS
		if (++update_count_ % 32 == 0)
			forget_contacts();
#endif
		const T half_dt = dt * tr::half();
		kick(half_dt);
		// Alternate the order each tick, as hop does, so no body always moves first.
		flip_ = !flip_;
#ifndef HOP_LITE_NO_HITS
		for (uint8_t i = 0; i < count_; ++i)
			hit_[flip_][i].clear();
#endif
		for (uint8_t k = 0; k < count_; ++k) {
			const uint8_t i = flip_ ? static_cast<uint8_t>(count_ - 1 - k) : k;
			HOP_LITE_ASSUME(i < MaxBodies);
			if (!(flags_[i] & unmoved))
				sweep_body(i, dt);
#ifndef HOP_LITE_NO_SLEEP
			else if (!active(i))
				touch_triggers(i); // it lies in what it lay in
#endif
		}
		enforce_ropes(); // after every body has moved: a rope may tie two of them
		compute_accelerations();
		kick(half_dt);
		in_update_ = false;
	}

	// Did moving body b touch trigger t during the last update? Tested wherever b's
	// motion stopped: at each impact, where a rope pulled it, and where it ended the
	// tick. So a body that bounces on something inside a trigger and is out of it again
	// by the end of the tick still touched it, as in hop, whose step ends at an impact.
	// One that crosses a trigger without stopping in it, within one tick, did not.
	bool touched(uint8_t t, uint8_t b) const { return touched_[b].has(t); }

	// Do bodies a and b overlap (or touch) now? For triggers; ignores their flags.
	HOP_LITE_COLD bool overlaps(uint8_t a, uint8_t b) const {
		const T R = r_[a] + r_[b];
		// Each axis's gap past their boxes, summed squared. One past R rules them out
		// before its square: exactly when their bounds don't meet, which lets the
		// broadphase rule triggers out for touch_triggers. That also keeps a narrow T
		// from rounding a gap a little past R down to touching, or from wrapping
		// far-apart bodies' squares. A loop: on the 6502 a third of the code.
		const T * const p[3] = { px_, py_, pz_ };
		const T * const h[3] = { hx_, hy_, hz_ };
		T sum {};
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
		for (uint8_t k = 0; k < 3; ++k) {
			const T e = excess(p[k][a] - p[k][b], h[k][a] + h[k][b]);
			if (e > R)
				return false;
			sum += e * e;
		}
		return sum <= R * R;
	}

private:
	simulator_config<T> config_;

	// A flag beside body_flags': the body is asleep (see deactivate).
	static constexpr uint8_t asleep = 0x80;
	// What update leaves where it is.
	static constexpr uint8_t unmoved = body_static | body_trigger | asleep;

	// The triggers body i overlaps where it is now, into touched_. Called wherever its
	// motion stops in a tick (see touched) and might meet a trigger.
	HOP_LITE_COLD void touch_triggers(uint8_t i) {
		if (!trigger_count_)
			return;
		for (uint8_t t = 0; t < count_; ++t) {
			HOP_LITE_ASSUME(t < MaxBodies);
			if ((flags_[t] & body_trigger) && overlaps(t, i))
				touched_[i].add(t);
		}
	}

#ifndef HOP_LITE_NO_SLEEP
	// Wakes the sleepers a hit gave a velocity: once an update, and not in respond, which is hot.
	HOP_LITE_COLD void wake_hit() {
		any_asleep_ = false;
		for (uint8_t i = 0; i < count_; ++i) {
			if (active(i))
				continue;
			if (vx_[i] != T {} || vy_[i] != T {} || vz_[i] != T {}) {
				activate(i);
			} else
				any_asleep_ = true;
		}
	}
#endif

#ifndef HOP_LITE_NO_HITS
	// The bodies each met lately: in the last 32 to 64 updates, as every 32 the older half is
	// dropped. A body never meets itself: its own bit stands for the traceable.
	HOP_LITE_COLD void forget_contacts() {
		for (uint8_t i = 0; i < count_; ++i) {
			if (!active(i))
				continue; // a sleeper keeps its contacts, so that waking isn't an impact
			met_before_[i] = met_[i];
			met_[i].clear();
		}
	}
	// Notes that i met j. Is it a new impact? Not if they met last update, or before in this
	// one. Then one fast enough to bounce is, and a slow one if they hadn't met lately: a body
	// at rest meets what it rests on most ticks, not all.
	HOP_LITE_COLD bool new_impact(uint8_t i, uint8_t j, bool fast) {
		const uint8_t bit = j == traceable_hit ? i : j;
		const bool fresh = !hit_[0][i].has(bit) && !hit_[1][i].has(bit) && (fast || !(met_[i].has(bit) || met_before_[i].has(bit)));
		hit_[flip_][i].add(bit);
		met_[i].add(bit);
		if (!(flags_[j] & body_static)) { // which is never the one moving, so never asked about
			hit_[flip_][j].add(i);
			met_[j].add(i);
		}
		return fresh;
	}
#endif

	bool falls(uint8_t i) const { return !(flags_[i] & (unmoved | body_no_gravity)); }

	static T excess(T d, T h) {
		const T a = tr::abs(d);
		return a > h ? a - h : T {};
	}

	uint8_t add_link_impl(link_type type, uint8_t a, uint8_t b, const vec3<T> & anchor, T rest, T k, T damping) {
		uint8_t l = 0; // the first index free
		while (l < link_count_ && ltype_[l] != link_type::none)
			++l;
		if (l >= MaxLinks)
			return none;
		if (l == link_count_)
			++link_count_;
		accel_valid_ = false;
		ltype_[l] = type;
		la_[l] = a;
		lb_[l] = b;
		lax_[l] = anchor.x;
		lay_[l] = anchor.y;
		laz_[l] = anchor.z;
		lrest_[l] = rest;
		lk_[l] = k;
		ldamp_[l] = damping;
		share_link(l);
		return l;
	}
	// Each end's share of a rope's correction, by inverse mass.
	void share_link(uint8_t l) {
		const uint8_t b = lb_[l];
		const T wa = inv_mass_[la_[l]], wb = b == none ? T {} : inv_mass_[b], w = wa + wb;
		lshare_a_[l] = w == T {} ? T {} : wa / w;
		lshare_b_[l] = w == T {} ? T {} : wb / w;
	}

	// Gravity plus the links' forces over mass, for every body, at their positions now.
	HOP_LITE_STEP void compute_accelerations() {
		accel_valid_ = true;
		for (uint8_t i = 0; i < count_; ++i) {
			HOP_LITE_ASSUME(i < MaxBodies);
			const bool f = falls(i);
			ax_[i] = f ? config_.gravity.x : T {};
			ay_[i] = f ? config_.gravity.y : T {};
			az_[i] = f ? config_.gravity.z : T {};
		}
		for (uint8_t l = 0; l < link_count_; ++l) {
			HOP_LITE_ASSUME(l < MaxLinks);
			if (ltype_[l] != link_type::spring)
				continue;
			const uint8_t a = la_[l], b = lb_[l];
			HOP_LITE_ASSUME(a < MaxBodies && (b < MaxBodies || b == none));
			const bool body_end = b != none;
			// From a toward the far end.
			const T dx = (body_end ? px_[b] : lax_[l]) - px_[a];
			const T dy = (body_end ? py_[b] : lay_[l]) - py_[a];
			const T dz = (body_end ? pz_[b] : laz_[l]) - pz_[a];
			const T len = tr::sqrt(dx * dx + dy * dy + dz * dz);
			T fx {}, fy {}, fz {};
			if (len > T {}) {
				const T s = lk_[l] * (len - lrest_[l]) / len;
				fx = dx * s;
				fy = dy * s;
				fz = dz * s;
			}
			if (ldamp_[l] != T {}) {
				const T c = ldamp_[l];
				fx += ((body_end ? vx_[b] : T {}) - vx_[a]) * c;
				fy += ((body_end ? vy_[b] : T {}) - vy_[a]) * c;
				fz += ((body_end ? vz_[b] : T {}) - vz_[a]) * c;
			}
			const T ia = inv_mass_[a];
			ax_[a] += fx * ia;
			ay_[a] += fy * ia;
			az_[a] += fz * ia;
			if (body_end) {
				const T ib = inv_mass_[b];
				ax_[b] -= fx * ib;
				ay_[b] -= fy * ib;
				az_[b] -= fz * ib;
			}
		}
	}

	// Pull every overstretched rope back to its length (moving its ends apart by
	// inverse mass) and stop the ends separating along it: elastically if they were
	// separating faster than the micro collision threshold, as a contact would.
	HOP_LITE_STEP void enforce_ropes() {
		for (uint8_t l = 0; l < link_count_; ++l) {
			HOP_LITE_ASSUME(l < MaxLinks);
			if (ltype_[l] != link_type::rope)
				continue;
			const uint8_t a = la_[l], b = lb_[l];
			HOP_LITE_ASSUME(a < MaxBodies && (b < MaxBodies || b == none));
			const bool body_end = b != none;
			const T dx = (body_end ? px_[b] : lax_[l]) - px_[a];
			const T dy = (body_end ? py_[b] : lay_[l]) - py_[a];
			const T dz = (body_end ? pz_[b] : laz_[l]) - pz_[a];
			const T len2 = dx * dx + dy * dy + dz * dz;
			if (!(len2 > lrest_[l] * lrest_[l]))
				continue; // slack: no square root needed to know it
			const T len = tr::sqrt(len2);
			if (!(len > lrest_[l]))
				continue;
			// Each end's share of a correction (by inverse mass), fixed when the rope
			// was added: no divides here.
			const T fa = lshare_a_[l], fb = lshare_b_[l];
			if (fa == T {} && fb == T {})
				continue;
			// Unit direction from a to b.
			const T inv_len = tr::one() / len;
			const T nx = dx * inv_len, ny = dy * inv_len, nz = dz * inv_len;
			const T excess = len - lrest_[l];
			const T sa = excess * fa, sb = excess * fb;
			px_[a] += nx * sa;
			py_[a] += ny * sa;
			pz_[a] += nz * sa;
			refresh_bounds(a);
			touch_triggers(a);
			if (body_end) {
				px_[b] -= nx * sb;
				py_[b] -= ny * sb;
				pz_[b] -= nz * sb;
				refresh_bounds(b);
				touch_triggers(b);
			}
			const T vbx = body_end ? vx_[b] : T {}, vby = body_end ? vy_[b] : T {}, vbz = body_end ? vz_[b] : T {};
			const T separating = (vbx - vx_[a]) * nx + (vby - vy_[a]) * ny + (vbz - vz_[a]) * nz;
			if (separating <= T {})
				continue;
			// The ends' velocities change by (1 + e)·separating, shared out the same way.
			const T j = separating > config_.micro_collision_threshold ? separating + separating : separating;
			const T ja = j * fa, jb = j * fb;
			vx_[a] += nx * ja;
			vy_[a] += ny * ja;
			vz_[a] += nz * ja;
			if (body_end) {
				vx_[b] -= nx * jb;
				vy_[b] -= ny * jb;
				vz_[b] -= nz * jb;
			}
		}
	}

	HOP_LITE_STEP void kick(T h) {
		if constexpr (platform_steps<T>::enabled) {
			const basic_kick_job<typename platform_steps<T>::raw> job { h.raw, { (config_.gravity.x * h).raw, (config_.gravity.y * h).raw, (config_.gravity.z * h).raw },
				                                                        { config_.gravity.x.raw, config_.gravity.y.raw, config_.gravity.z.raw }, count_, unmoved };
			platform_steps<T>::kick(&job);
			return;
		}
		const T gxh = config_.gravity.x * h, gyh = config_.gravity.y * h, gzh = config_.gravity.z * h;
		for (uint8_t i = 0; i < count_; ++i) {
			HOP_LITE_ASSUME(i < MaxBodies);
			if (flags_[i] & unmoved)
				continue;
			// Most components are zero, or gravity alone (no link pulling): skip their
			// multiplies.
			const T ax = ax_[i], ay = ay_[i], az = az_[i];
			if (ax != T {})
				vx_[i] += ax == config_.gravity.x ? gxh : ax * h;
			if (ay != T {})
				vy_[i] += ay == config_.gravity.y ? gyh : ay * h;
			if (az != T {})
				vz_[i] += az == config_.gravity.z ? gzh : az * h;
		}
	}

	// The box each body occupies, kept up to date as it moves, for the broadphase.
	HOP_LITE_STEP void refresh_bounds(uint8_t i) {
		HOP_LITE_ASSUME(i < MaxBodies);
		if constexpr (platform_steps<T>::enabled) {
			if (in_update_) { // only while update has the platform steps bound to this simulator
				platform_steps<T>::refresh_bounds(i);
				return;
			}
		}
		lox_[i] = px_[i] - ex_[i];
		hix_[i] = px_[i] + ex_[i];
		loy_[i] = py_[i] - ey_[i];
		hiy_[i] = py_[i] + ey_[i];
		loz_[i] = pz_[i] - ez_[i];
		hiz_[i] = pz_[i] + ez_[i];
	}

	// Move body i through this tick's displacement, bouncing off whatever it meets.
	HOP_LITE_STEP void sweep_body(uint8_t i, T dt) {
		HOP_LITE_ASSUME(i < MaxBodies);
		T left = tr::one(); // fraction of the tick still to move
		// Made once, not each pass or for each candidate (on the 6502 each is a memset
		// call): narrowphase sets every field it reports, and best is read only once
		// a hit has been copied into it.
		sweep_hit<T> best, hit;
		for (int pass = 0; pass < config_.max_collision_iterations && left > T {}; ++pass) {
			const T scale = pass == 0 ? dt : dt * left; // left is 1 on the first pass
			const vec3<T> d(vx_[i] * scale, vy_[i] * scale, vz_[i] * scale);
			uint8_t best_j = none;
			uint8_t candidates[MaxBodies];
			const found_count found = broadphase(i, d, candidates);
			const uint8_t n = static_cast<uint8_t>(found & found_count(~near_trigger));
			// No trigger's bounds meet the box this pass sweeps through: nowhere it stops
			// in this pass overlaps one (unless a push out of a wall moves it).
			const bool near = found & near_trigger;
			HOP_LITE_ASSUME(n <= MaxBodies);
			for (uint8_t k = 0; k < n; ++k) {
				const uint8_t j = candidates[k];
				if (narrowphase(i, j, d, hit) && (best_j == none || hit.time < best.time)) {
					best = hit;
					best_j = j;
				}
			}
			if constexpr (HasTraceable) {
				if (this->traceable_ && sweep_traceable(i, d, hit) && (best_j == none || hit.time < best.time)) {
					best = hit;
					best_j = traceable_hit;
				}
			}
			if (best_j == none) {
				px_[i] += d.x;
				py_[i] += d.y;
				pz_[i] += d.z;
				if (near)
					touch_triggers(i);
				break;
			}
			const bool pushed = best.depth > T {};
			if (pushed)
				push_out(i, best_j, best);
			px_[i] += d.x * best.time;
			py_[i] += d.y * best.time;
			pz_[i] += d.z * best.time;
			if (near || pushed)
				touch_triggers(i); // at the impact
			left = left * (tr::one() - best.time);
			// Blocked by a body that is already moving away: nothing to bounce off and
			// no way past it this tick.
			if (!respond(i, best_j, best.normal, (tr::one() - left) * dt, dt) && best.time == T {})
				break;
		}
		refresh_bounds(i);
	}

	// The bodies whose bounds meet the box i sweeps through along d (grown by its own
	// extent), into `out`; returns how many, plus near_trigger if a trigger's bounds
	// meet it too. Triggers and i itself are left out of `out`.
	HOP_LITE_STEP found_count broadphase(uint8_t i, const vec3<T> & d, uint8_t * out) const {
		HOP_LITE_ASSUME(i < MaxBodies);
		if constexpr (platform_steps<T>::enabled) {
			const basic_broadphase_job<typename platform_steps<T>::raw> job { { d.x.raw, d.y.raw, d.z.raw }, out, count_, i, body_trigger };
			return platform_steps<T>::broadphase(&job);
		}
		const T lox = (d.x < T {} ? px_[i] + d.x : px_[i]) - ex_[i], hix = (d.x < T {} ? px_[i] : px_[i] + d.x) + ex_[i];
		const T loy = (d.y < T {} ? py_[i] + d.y : py_[i]) - ey_[i], hiy = (d.y < T {} ? py_[i] : py_[i] + d.y) + ey_[i];
		const T loz = (d.z < T {} ? pz_[i] + d.z : pz_[i]) - ez_[i], hiz = (d.z < T {} ? pz_[i] : pz_[i] + d.z) + ez_[i];
		const uint8_t n = count_;
		HOP_LITE_ASSUME(n <= MaxBodies); // so j·sizeof(T) fits an 8-bit index register
		found_count found = 0, near = 0;
		for (uint8_t j = 0; j < n; ++j) {
			if (j == i)
				continue;
			if (hix < lox_[j] || lox > hix_[j] || hiy < loy_[j] || loy > hiy_[j] || hiz < loz_[j] || loz > hiz_[j])
				continue;
			if (flags_[j] & body_trigger)
				near = near_trigger;
			else
				out[found++] = j;
		}
		return found_count(found | near);
	}

	// The box a box of half extents (ex, ey, ez) sweeps through along seg.
	static aa_box<T> swept(const segment<T> & seg, T ex, T ey, T ez) {
		const vec3<T> & p = seg.origin;
		const vec3<T> & d = seg.direction;
		return aa_box<T>((d.x < T {} ? p.x + d.x : p.x) - ex,
		                 (d.y < T {} ? p.y + d.y : p.y) - ey,
		                 (d.z < T {} ? p.z + d.z : p.z) - ez,
		                 (d.x < T {} ? p.x : p.x + d.x) + ex,
		                 (d.y < T {} ? p.y : p.y + d.y) + ey,
		                 (d.z < T {} ? p.z : p.z + d.z) + ez);
	}
	bool meets_traceable(const aa_box<T> & a) const {
		const aa_box<T> & b = this->traceable_bound_;
		return a.mins.x <= b.maxs.x && a.maxs.x >= b.mins.x && a.mins.y <= b.maxs.y && a.maxs.y >= b.mins.y &&
		       a.mins.z <= b.maxs.z && a.maxs.z >= b.mins.z;
	}

	// trace_solid's and trace_segment's: the bodies, then the traceable, the nearer. A point
	// asks the traceable's trace_segment.
	template <bool Point>
	uint8_t trace(trace_hit<T> & result, const rounded_box<T> & c, const segment<T> & seg, uint8_t ignore) {
		const aa_box<T> box = swept(seg, c.half.x + c.radius, c.half.y + c.radius, c.half.z + c.radius);
		result.user_id = 0;
		uint8_t best = trace_bodies(result, c, seg, box, ignore);
		if constexpr (HasTraceable) {
			if (this->traceable_ && meets_traceable(box)) {
				trace_hit<T> hit;
				if constexpr (Point)
					this->traceable_->trace_segment(hit, seg);
				else
					this->traceable_->trace_solid(hit, c, seg);
				if (hit.hit && !leaves(hit, seg.direction) && (best == none || hit.time < result.time)) {
					result = hit;
					best = traceable_hit;
				}
			}
		}
		return best;
	}

	// A hit at the start that the motion leaves: d moves off the surface, or along it.
	static bool leaves(const sweep_hit<T> & hit, const vec3<T> & d) {
		return hit.time == T {} && d.x * hit.normal.x + d.y * hit.normal.y + d.z * hit.normal.z >= T {};
	}

	// Body i's sweep along d against the traceable, into `hit`. As narrowphase against a
	// static body: false if it misses, or if i starts in contact and is leaving (pushed
	// out if it had sunk in).
	HOP_LITE_COLD bool sweep_traceable(uint8_t i, const vec3<T> & d, sweep_hit<T> & hit) {
		HOP_LITE_ASSUME(i < MaxBodies);
		segment<T> seg;
		seg.origin = vec3<T>(px_[i], py_[i], pz_[i]);
		seg.direction = d;
		if (!meets_traceable(swept(seg, ex_[i], ey_[i], ez_[i])))
			return false;
		trace_hit<T> traced;
		this->traceable_->trace_solid(traced, get_shape(i), seg);
		hit = traced;
		if (!hit.hit)
			return false;
		// Leaving: in contact and, as against a body, the move not into it, or else the
		// velocity closing no faster than a thousandth of the micro collision threshold.
		// respond makes the velocity along the surface, but on a surface that isn't along an
		// axis it rounds (in double as in fixed point) to just into it, or the move d does,
		// and an exact test then blocks the body at time 0 on every pass, holding it on the
		// surface for good. One that creeps in slower than this is pushed out next tick.
		if (hit.time == T {} && (d.x * hit.normal.x + d.y * hit.normal.y + d.z * hit.normal.z >= T {} ||
		                         vx_[i] * hit.normal.x + vy_[i] * hit.normal.y + vz_[i] * hit.normal.z +
		                                 config_.micro_collision_threshold * tr::from_milli(1) >=
		                             T {})) {
			if (hit.depth > T {})
				push_out(i, traceable_hit, hit);
			return false;
		}
		return true;
	}

	// The bodies a shape c meets moving along seg, for the queries: the nearest's index
	// (or none), its hit into `best`. Leaves out triggers, `ignore`, and those it starts
	// against and leaves.
	// box: the box c sweeps through, swept().
	uint8_t trace_bodies(sweep_hit<T> & best,
	                     const rounded_box<T> & c,
	                     const segment<T> & seg,
	                     const aa_box<T> & box,
	                     uint8_t ignore) const {
		const vec3<T> & p = seg.origin;
		const vec3<T> & d = seg.direction;
		const T lox = box.mins.x, hix = box.maxs.x, loy = box.mins.y, hiy = box.maxs.y, loz = box.mins.z,
		        hiz = box.maxs.z;
		uint8_t best_j = none;
		sweep_hit<T> hit;
		for (uint8_t j = 0; j < count_; ++j) {
			if (j == ignore || (flags_[j] & body_trigger))
				continue;
			if (hix < lox_[j] || lox > hix_[j] || hiy < loy_[j] || loy > hiy_[j] || hiz < loz_[j] || loz > hiz_[j])
				continue;
			const T P[3] = { p.x - px_[j], p.y - py_[j], p.z - pz_[j] };
			const T D[3] = { d.x, d.y, d.z };
			const T H[3] = { c.half.x + hx_[j], c.half.y + hy_[j], c.half.z + hz_[j] };
			hit = sweep_hit<T> {};
			detail::sweep_rb(hit, P, D, H, c.radius + r_[j]);
			if (!hit.hit || leaves(hit, d))
				continue;
			if (best_j == none || hit.time < best.time) {
				best = hit;
				best_j = j;
			}
		}
		return best_j;
	}

	// The exact sweep of i along d against j, into `hit`. False if it misses, or if i
	// starts in contact with j but is already leaving: i moves off j, or (if j has yet
	// to move this tick) the two are separating, j faster than i follows; once j has
	// moved, or if it is static, i must not follow it in.
	HOP_LITE_STEP bool narrowphase(uint8_t i, uint8_t j, const vec3<T> & d, sweep_hit<T> & hit) {
		HOP_LITE_ASSUME(i < MaxBodies && j < MaxBodies);
		// Relative to j's center; the Minkowski sum of the two shapes.
		const T P[3] = { px_[i] - px_[j], py_[i] - py_[j], pz_[i] - pz_[j] };
		const T D[3] = { d.x, d.y, d.z };
		const T H[3] = { hx_[i] + hx_[j], hy_[i] + hy_[j], hz_[i] + hz_[j] };
		hit.hit = false;
		hit.depth = T {};
		detail::sweep_rb(hit, P, D, H, r_[i] + r_[j]);
		if (!hit.hit)
			return false;
		// A static body never moves in update, whatever its velocity.
		const bool j_moves_later = !(flags_[j] & body_static) && (flip_ ? j < i : j > i);
		// Spelt out rather than dot(), which fuses its sum in fixed point
		// (hop/math/fused.h): its wide products would bypass a platform's fast
		// multiply (the C64's table) where lite's own arithmetic uses it, and a sign
		// test gains nothing from them.
		if (hit.time == T {} &&
		    (d.x * hit.normal.x + d.y * hit.normal.y + d.z * hit.normal.z >= T {} ||
		     (j_moves_later &&
		      (vx_[i] - vx_[j]) * hit.normal.x + (vy_[i] - vy_[j]) * hit.normal.y + (vz_[i] - vz_[j]) * hit.normal.z >= T {}))) {
			if (hit.depth > T {})
				push_out(i, j, hit);
			return false;
		}
		return true;
	}

	// Move body i out of a static body it has sunk into (the walls; a rope's pull can
	// leave it a little way in). Between two moving bodies an overlap is left to the
	// velocity response, which parts them if they are closing: shoving them apart by
	// position, with no velocity to pay for it, fed energy into the scene (it doubled
	// in ten minutes at 100 ms).
	HOP_LITE_STEP void push_out(uint8_t i, uint8_t j, const sweep_hit<T> & hit) {
		HOP_LITE_ASSUME(i < MaxBodies && j < slots);
		if (!(flags_[j] & body_static))
			return;
		px_[i] += hit.normal.x * hit.depth;
		py_[i] += hit.normal.y * hit.depth;
		pz_[i] += hit.normal.z * hit.depth;
	}

	// Exchange the restitution impulse between i and j along n (out of j, toward i),
	// `at` into a tick of length dt. False if they weren't closing.
	HOP_LITE_STEP bool respond(uint8_t i, uint8_t j, const vec3<T> & n, T at, T dt) {
		HOP_LITE_ASSUME(i < MaxBodies && j < slots);
		const T vn = (vx_[i] - vx_[j]) * n.x + (vy_[i] - vy_[j]) * n.y + (vz_[i] - vz_[j]) * n.z;
		if (vn >= T {})
			return false;
		const T wi = inv_mass_[i], wj = inv_mass_[j], w = wi + wj;
		// A slow contact settles instead of bouncing: closing at or below the micro
		// collision threshold (as hop), or no faster than twice what one tick of the
		// acceleration pressing the two together produces. The second matters at large
		// steps: a body held against a wall by gravity or a spring arrives each tick at
		// about |a·n|·dt, which at 150 ms passes the fixed threshold, and bouncing it
		// elastically every tick fed energy in without bound. (The factor of two leaves
		// room for a spring's acceleration being a tick stale.) At hop's usual 16 ms it
		// changes nothing: twice a tick of gravity is 0.31 m/s.
		T e {};
		[[maybe_unused]] bool fast = false; // enough to bounce, for new_impact
		if (-vn > config_.micro_collision_threshold) {
			const T an = (ax_[i] - ax_[j]) * n.x + (ay_[i] - ay_[j]) * n.y + (az_[i] - az_[j]) * n.z;
			const T pressed = an < T {} ? -(an + an) * dt : T {};
			if (-vn > pressed) {
				fast = true;
				e = tr::min_val(restitution_[i], restitution_[j]);
			}
		}
		// The impulse reflects the velocity the sweep moves with, which leapfrog keeps
		// at its mid-tick value: half a tick of gravity is in it however early or late
		// in the tick the bounce really happened. A bounce at time τ·dt should have
		// reflected τ·dt of it, so the result is off by (½ − τ)·dt·(1 + e)·(g·n) along n,
		// a random-signed energy error (±13% of a bounce's height at 100 ms). Add it
		// back. Gravity only: it is constant, so the correction is exact, where a
		// spring's acceleration is stale by the time of impact and correcting for it
		// fed energy into a linked scene. And only for a bounce: a resting contact is
		// not one impact at τ.
		T correction {};
		const bool fi = falls(i), fj = falls(j);
		if (e > T {} && fi != fj) {
			T gn = config_.gravity.x * n.x + config_.gravity.y * n.y + config_.gravity.z * n.z;
			if (fj)
				gn = -gn;
			correction = (dt * tr::half() - at) * (tr::one() + e) * gn;
		}
		// The change in relative velocity along n, shared by inverse mass. Against
		// something immovable all of it is i's: no divide.
		const T dv = -(tr::one() + e) * vn + correction;
		T ji = dv, jj {};
		if (wj != T {}) {
			const T jn = dv / w;
			ji = jn * wi;
			jj = jn * wj;
		} else if (wi == T {})
			return false;
		vx_[i] += n.x * ji;
		vy_[i] += n.y * ji;
		vz_[i] += n.z * ji;
		vx_[j] -= n.x * jj;
		vy_[j] -= n.y * jj;
		vz_[j] -= n.z * jj;
#ifndef HOP_LITE_NO_HITS
		if (new_impact(i, j, fast) && hit_cb_)
			hit_cb_(hit_user_, get_solid(i), get_solid(j), -vn, n);
#endif
		return true;
	}

	// Bodies, as a structure of arrays.
	// Slots: the bodies', and the traceable's past them (velocity, acceleration, inverse
	// mass, restitution and flags: what respond and push_out read of a body hit).
	static constexpr int slots = MaxBodies + (HasTraceable ? 1 : 0);
	T px_[MaxBodies], py_[MaxBodies], pz_[MaxBodies];
	T vx_[slots], vy_[slots], vz_[slots];
	T ax_[slots], ay_[slots], az_[slots];
	T hx_[MaxBodies], hy_[MaxBodies], hz_[MaxBodies], r_[MaxBodies];
	T ex_[MaxBodies], ey_[MaxBodies], ez_[MaxBodies]; // half extent of the bounds: h + r
	T lox_[MaxBodies], hix_[MaxBodies], loy_[MaxBodies], hiy_[MaxBodies], loz_[MaxBodies], hiz_[MaxBodies]; // the bounds
	T inv_mass_[slots], restitution_[slots];
	uint8_t flags_[slots];
	detail::body_set<MaxBodies> touched_[MaxBodies]; // the triggers each touched during the last update
#ifndef HOP_LITE_NO_HITS
	detail::body_set<MaxBodies> met_[MaxBodies] = {}, met_before_[MaxBodies] = {}; // see forget_contacts
	detail::body_set<MaxBodies> hit_[2][MaxBodies] = {}; // those each met this update, at flip_, and last
	uint8_t update_count_ = 0;
	hit_callback hit_cb_ = nullptr;
	void * hit_user_ = nullptr;
#endif
	uint8_t count_ = 0;
	uint8_t trigger_count_ = 0;

	// Links, likewise.
	link_type ltype_[MaxLinks];
	uint8_t la_[MaxLinks], lb_[MaxLinks];
	T lax_[MaxLinks], lay_[MaxLinks], laz_[MaxLinks];
	T lrest_[MaxLinks], lk_[MaxLinks], ldamp_[MaxLinks];
	T lshare_a_[MaxLinks], lshare_b_[MaxLinks]; // each end's share of a rope correction
	uint8_t link_count_ = 0;

	bool flip_ = false;
	bool accel_valid_ = false;
#ifndef HOP_LITE_NO_SLEEP
	bool any_asleep_ = false;
#endif
	bool in_update_ = false; // platform steps are bound to this simulator's arrays
};

} // namespace lite
} // namespace hop
