#pragma once

// hop::lite — a small translation-only simulator for 8-bit targets.
//
// The full hop::simulator needs hundreds of kilobytes of 6502 code. lite keeps hop's
// swept-collision idea and its scalar types, and gives up everything an 8-bit machine
// can't afford:
//
//   - No rotation. Bodies translate only.
//   - One collider shape: a rounded axis-aligned box, i.e. a box "core" of half
//     extents h ≥ 0 grown by a radius r ≥ 0. A sphere is h = 0; a box is r = 0; a
//     capsule along an axis is a core with one nonzero half extent. Without rotation
//     the Minkowski sum of two of these is another one (cores add, radii add), so
//     every pair test is the same exact one: sweep a point against a rounded box.
//   - Sequential sweep-and-bounce: each body in turn sweeps its displacement against
//     every other body where it stands, stops at the first contact, exchanges a
//     restitution impulse, and sweeps on with what remains (a few times at most).
//     No contact manifolds, no global solve, no friction, no sleeping. Velocities
//     step by leapfrog around the sweep, which keeps elastic bounces elastic.
//   - Springs, as forces (the same law as hop's constraint spring), and ropes, as
//     hard length limits. hop's rope is a stiff one-sided spring; at the large steps
//     an 8-bit machine needs (100 ms), a stiff spring snapping taut while its body
//     bounces off a wall pumps energy in without bound, and a hard limit can't.
//   - Trigger bodies, which never collide but can be asked what they overlap.
//
// It is written for the 6502 as much as C++ allows: fixed capacity, bodies stored
// as a structure of arrays indexed by uint8_t, no heap, no virtual calls. On a
// 64-bit host it is simply a small simulator; templated on the scalar type, it runs
// in double, float, fixed16 or fixed12, and fixed12 gives the same bits everywhere.

#include <cstdint>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>

namespace hop {
namespace lite {

// A rounded axis-aligned box: the points within `radius` of the box with half
// extents `half` (centered on the body's position).
template <typename T> struct collider {
	vec3<T> half;
	T radius {};

	static collider sphere(T r) { return { vec3<T>(), r }; }
	static collider box(const vec3<T> & h) { return { h, T {} }; }
	// A capsule whose spine runs along `axis` (0 = x, 1 = y, 2 = z), `half_length`
	// either side of the center.
	static collider capsule(int axis, T half_length, T r) {
		vec3<T> h;
		(axis == 0 ? h.x : axis == 1 ? h.y : h.z) = half_length;
		return { h, r };
	}
};

enum body_flags : uint8_t {
	body_static = 1,     // never moves; infinite mass
	body_trigger = 2,    // never collides; use world::overlaps() to ask what it touches
	body_no_gravity = 4, // gravity doesn't act on it
};

enum class link_type : uint8_t {
	spring, // pulls when stretched, pushes when compressed
	rope,   // can't be stretched past its length; slack shorter than it
};

// The first contact found by a sweep: when (fraction of the move), and the surface
// normal there (pointing out of the obstacle, toward the swept point).
template <typename T> struct sweep_hit {
	T time {};
	vec3<T> normal;
	T depth {}; // > 0 when the point started inside, by this much
	bool hit = false;
};

// Sweep the point p along d (the whole move is t ∈ [0, 1]) against the rounded box of
// half extents h and radius r centered at the origin. Exact: the box faces are a slab
// test against the box grown by r; edges and corners are cylinder and sphere solves.
// A point already inside reports time 0, the way out (normal) and how deep it is.
template <typename T> sweep_hit<T> sweep_point_rounded_box(const vec3<T> & p, const vec3<T> & d, const vec3<T> & h, T r) {
	using tr = scalar_traits<T>;
	const T zero {};
	sweep_hit<T> out;
	const T P[3] = { p.x, p.y, p.z };
	const T D[3] = { d.x, d.y, d.z };
	const T H[3] = { h.x, h.y, h.z };

	// Where does p start? The excess over the core along each axis tells us.
	T ex[3];
	T ex2 = zero;
	for (int i = 0; i < 3; ++i) {
		const T a = tr::abs(P[i]);
		ex[i] = a > H[i] ? a - H[i] : zero;
		ex2 += ex[i] * ex[i];
	}
	// Inside: within the rounding, or (with no rounding) strictly within the core.
	bool inside = ex2 < r * r;
	if (r == zero && ex2 == zero) {
		inside = true;
		for (int i = 0; i < 3; ++i)
			if (tr::abs(P[i]) >= H[i])
				inside = false;
	}
	if (inside) {
		// Out through the nearest face, or away from the core if p is in a rounded
		// edge or corner zone.
		out.hit = true;
		out.time = zero;
		if (ex2 == zero) {
			int best = 0;
			T best_gap = H[0] - tr::abs(P[0]);
			for (int i = 1; i < 3; ++i) {
				const T gap = H[i] - tr::abs(P[i]);
				if (gap < best_gap) {
					best_gap = gap;
					best = i;
				}
			}
			T n[3] = { zero, zero, zero };
			n[best] = P[best] < zero ? -tr::one() : tr::one();
			out.normal = vec3<T>(n[0], n[1], n[2]);
			out.depth = best_gap + r;
		} else {
			const T len = tr::sqrt(ex2);
			T n[3];
			for (int i = 0; i < 3; ++i)
				n[i] = P[i] < zero ? -(ex[i] / len) : ex[i] / len;
			out.normal = vec3<T>(n[0], n[1], n[2]);
			out.depth = r - len;
		}
		return out;
	}

	// Outside. Faces first: the slab test against the box grown by r. A point exactly
	// on a face counts as outside it, so a resting body that presses in is caught.
	T t_enter = zero;
	int enter_axis = -1;
	for (int i = 0; i < 3; ++i) {
		const T lim = H[i] + r;
		if (P[i] >= lim) {
			if (D[i] >= zero)
				return out; // outside this slab and not closing
			const T t = (P[i] - lim) / -D[i];
			if (t > t_enter || enter_axis < 0) {
				t_enter = t;
				enter_axis = i;
			}
		} else if (P[i] <= -lim) {
			if (D[i] <= zero)
				return out;
			const T t = (-lim - P[i]) / D[i];
			if (t > t_enter || enter_axis < 0) {
				t_enter = t;
				enter_axis = i;
			}
		}
	}
	if (t_enter > tr::one())
		return out;
	// The point where the move meets the grown box (p itself if it is already inside
	// that box but outside the rounding).
	T Q[3];
	bool in_core_shadow = true; // within the core on every axis but the entry one
	for (int i = 0; i < 3; ++i) {
		Q[i] = enter_axis < 0 ? P[i] : P[i] + D[i] * t_enter;
		if (i != enter_axis && tr::abs(Q[i]) > H[i])
			in_core_shadow = false;
		if (i != enter_axis && tr::abs(Q[i]) > H[i] + r)
			return out; // misses the grown box altogether
	}
	if (enter_axis >= 0 && in_core_shadow) {
		T n[3] = { zero, zero, zero };
		n[enter_axis] = P[enter_axis] < zero ? -tr::one() : tr::one();
		out.hit = true;
		out.time = t_enter;
		out.normal = vec3<T>(n[0], n[1], n[2]);
		return out;
	}

	// Edges and corners. With no rounding there are none: a box meets a box face first.
	if (r == zero)
		return out;
	// Every rounded feature the move can reach from here belongs to one corner of the
	// core: on each axis, the side p is already past, or else the side it is heading
	// for. Try that corner's sphere and its three edges' cylinders.
	T C[3];
	for (int i = 0; i < 3; ++i) {
		const bool neg = tr::abs(Q[i]) > H[i] ? Q[i] < zero : D[i] < zero;
		C[i] = neg ? -H[i] : H[i];
	}
	// A short move loses its precision when squared in fixed point, so solve with the
	// move scaled up by 2^shift (exact). Along the scaled move the same points come
	// 2^shift times sooner: the whole move ends at t' = 1/2^shift, and t = t'·2^shift.
	T s[3] = { D[0], D[1], D[2] };
	int shift = 0;
	{
		T m = tr::max_val(tr::abs(s[0]), tr::max_val(tr::abs(s[1]), tr::abs(s[2])));
		while (m < tr::half() && shift < 10 && m > zero) {
			for (int i = 0; i < 3; ++i)
				s[i] = s[i] * 2;
			m = m * 2;
			++shift;
		}
	}
	T scale = tr::one();
	for (int i = 0; i < shift; ++i)
		scale = scale * 2;
	const T end = tr::one() / scale; // exact: a power of two

	T best_t = end + end;  // in scaled time; anything past `end` is a miss
	int best_feature = -2;         // -1: corner sphere, 0..2: edge along that axis
	const T rr = r * r;
	// Sphere at the corner, then cylinders along each axis (skipping the axis' own
	// coordinate), each as a quadratic a·t² + 2b·t + c = 0 for its earliest root.
	for (int f = -1; f < 3; ++f) {
		if (f >= 0 && H[f] == zero)
			continue; // a zero-length edge is just the corner
		T a = zero, b = zero, c = -rr;
		for (int i = 0; i < 3; ++i) {
			if (i == f)
				continue;
			const T rel = P[i] - C[i];
			a += s[i] * s[i];
			b += rel * s[i];
			c += rel * rel;
		}
		if (b >= zero || a == zero)
			continue; // not closing on this feature
		const T disc = b * b - a * c;
		if (disc < zero)
			continue;
		T t = (-b - tr::sqrt(disc)) / a;
		if (t < zero)
			t = zero;
		if (t >= best_t)
			continue;
		if (f >= 0) {
			// The cylinder is only the edge between the corner and its neighbour.
			const T along = P[f] + s[f] * t;
			if (tr::abs(along) > H[f])
				continue;
		}
		best_t = t;
		best_feature = f;
	}
	if (best_feature == -2 || best_t > end)
		return out;
	out.hit = true;
	out.time = best_t * scale;
	// The normal is (point − nearest feature point) / r: no sqrt needed.
	T n[3];
	for (int i = 0; i < 3; ++i)
		n[i] = i == best_feature ? zero : (P[i] + s[i] * best_t - C[i]) / r;
	out.normal = vec3<T>(n[0], n[1], n[2]);
	return out;
}

// Called for each bounce during a tick: the body that was moving (a), what it hit
// (b), their closing speed along the normal, and the normal (out of b, toward a).
template <typename T> using hit_callback = void (*)(void * user, uint8_t a, uint8_t b, T speed, const vec3<T> & normal);

template <typename T, int MaxBodies = 16, int MaxLinks = 8> class world {
public:
	using tr = scalar_traits<T>;
	static constexpr uint8_t none = 0xFF;
	static_assert(MaxBodies < 255 && MaxLinks < 255, "bodies and links are indexed by uint8_t");

	// Settings, all public: set them before the first update.
	vec3<T> gravity { T {}, T {}, -tr::from_milli(9810) };
	// Closing speeds at or below this get no restitution bounce (as hop's
	// micro_collision_threshold): a resting body settles instead of chattering.
	T micro_collision_threshold = tr::one();
	// How many times a body may hit something and sweep on within one tick.
	int max_sweeps = 4;

	// Bodies -------------------------------------------------------------------------

	// mass ≤ 0 (or body_static) makes the body immovable.
	uint8_t add_body(const collider<T> & c, const vec3<T> & position, T mass, uint8_t flags = 0) {
		if (count_ >= MaxBodies)
			return none;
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
		if (mass <= T {})
			flags |= body_static;
		inv_mass_[i] = (flags & body_static) ? T {} : tr::one() / mass;
		restitution_[i] = tr::one();
		flags_[i] = flags;
		return i;
	}
	// An immovable box spanning [mins, maxs].
	uint8_t add_static_box(const vec3<T> & mins, const vec3<T> & maxs) {
		vec3<T> c, h;
		add(c, mins, maxs);
		mul(c, tr::half());
		sub(h, maxs, mins);
		mul(h, tr::half());
		return add_body(collider<T>::box(h), c, T {}, body_static);
	}

	int body_count() const { return count_; }
	vec3<T> get_position(uint8_t i) const { return { px_[i], py_[i], pz_[i] }; }
	vec3<T> get_velocity(uint8_t i) const { return { vx_[i], vy_[i], vz_[i] }; }
	collider<T> get_collider(uint8_t i) const { return { vec3<T>(hx_[i], hy_[i], hz_[i]), r_[i] }; }
	void set_position(uint8_t i, const vec3<T> & p) {
		accel_valid_ = false;
		px_[i] = p.x;
		py_[i] = p.y;
		pz_[i] = p.z;
	}
	void set_velocity(uint8_t i, const vec3<T> & v) {
		vx_[i] = v.x;
		vy_[i] = v.y;
		vz_[i] = v.z;
	}
	// The pair's restitution is the smaller of the two bodies' (hop's "minimum" combine).
	void set_restitution(uint8_t i, T e) { restitution_[i] = e; }

	// Links --------------------------------------------------------------------------

	// A spring between two bodies' centers: force stiffness·(length − rest_length)
	// along it, plus damping times the ends' relative velocity.
	uint8_t add_spring(uint8_t a, uint8_t b, T rest_length, T stiffness, T damping = T {}) {
		return add_link_impl(link_type::spring, a, b, vec3<T>(), rest_length, stiffness, damping);
	}
	// A spring from a body's center to a fixed world point.
	uint8_t add_anchor_spring(uint8_t a, const vec3<T> & anchor, T rest_length, T stiffness, T damping = T {}) {
		return add_link_impl(link_type::spring, a, none, anchor, rest_length, stiffness, damping);
	}
	// A rope between two bodies' centers. Pulled taut faster than the micro collision
	// threshold it snaps back elastically; slower, it just holds.
	uint8_t add_rope(uint8_t a, uint8_t b, T length) { return add_link_impl(link_type::rope, a, b, vec3<T>(), length, T {}, T {}); }
	// A rope from a body's center to a fixed world point.
	uint8_t add_anchor_rope(uint8_t a, const vec3<T> & anchor, T length) {
		return add_link_impl(link_type::rope, a, none, anchor, length, T {}, T {});
	}
	int link_count() const { return link_count_; }
	uint8_t link_body_a(uint8_t l) const { return la_[l]; }
	uint8_t link_body_b(uint8_t l) const { return lb_[l]; }
	link_type get_link_type(uint8_t l) const { return ltype_[l]; }
	T link_rest_length(uint8_t l) const { return lrest_[l]; }
	T link_stiffness(uint8_t l) const { return lk_[l]; }
	// The link's far end: body b's center, or the anchor point.
	vec3<T> link_end(uint8_t l) const { return lb_[l] == none ? vec3<T>(lax_[l], lay_[l], laz_[l]) : get_position(lb_[l]); }

	void set_hit_callback(hit_callback<T> cb, void * user) {
		hit_cb_ = cb;
		hit_user_ = user;
	}

	// Simulation ---------------------------------------------------------------------

	// Leapfrog (kick-drift-kick): half the acceleration, the sweep, then the other half
	// with the acceleration where the bodies ended up, which is kept for the next tick's
	// first half. Kicking the whole dt before the sweep instead would reflect a full
	// tick of gravity at every bounce: an elastic ball gained ~1% of its height a bounce.
	void update(T dt) {
		if (!accel_valid_)
			compute_accelerations();
		const T half_dt = dt * tr::half();
		kick(half_dt);
		// Alternate the order each tick, as hop does, so no body always moves first.
		flip_ = !flip_;
		for (uint8_t k = 0; k < count_; ++k) {
			const uint8_t i = flip_ ? static_cast<uint8_t>(count_ - 1 - k) : k;
			if (!(flags_[i] & (body_static | body_trigger)))
				sweep_body(i, dt);
		}
		enforce_ropes(); // after every body has moved: a rope may tie two of them
		compute_accelerations();
		kick(half_dt);
	}

	// Do bodies a and b overlap (or touch)? For triggers; ignores their flags.
	bool overlaps(uint8_t a, uint8_t b) const {
		const T R = r_[a] + r_[b];
		const T e0 = excess(px_[a] - px_[b], hx_[a] + hx_[b]);
		const T e1 = excess(py_[a] - py_[b], hy_[a] + hy_[b]);
		const T e2 = excess(pz_[a] - pz_[b], hz_[a] + hz_[b]);
		return e0 * e0 + e1 * e1 + e2 * e2 <= R * R;
	}

private:
	bool falls(uint8_t i) const { return !(flags_[i] & (body_static | body_trigger | body_no_gravity)); }

	static T excess(T d, T h) {
		const T a = tr::abs(d);
		return a > h ? a - h : T {};
	}

	uint8_t add_link_impl(link_type type, uint8_t a, uint8_t b, const vec3<T> & anchor, T rest, T k, T damping) {
		if (link_count_ >= MaxLinks)
			return none;
		const uint8_t l = link_count_++;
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
		return l;
	}

	// Gravity plus the links' forces over mass, for every body, at their positions now.
	void compute_accelerations() {
		accel_valid_ = true;
		for (uint8_t i = 0; i < count_; ++i) {
			const bool f = falls(i);
			ax_[i] = f ? gravity.x : T {};
			ay_[i] = f ? gravity.y : T {};
			az_[i] = f ? gravity.z : T {};
		}
		for (uint8_t l = 0; l < link_count_; ++l) {
			if (ltype_[l] != link_type::spring)
				continue;
			const uint8_t a = la_[l], b = lb_[l];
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
	void enforce_ropes() {
		for (uint8_t l = 0; l < link_count_; ++l) {
			if (ltype_[l] != link_type::rope)
				continue;
			const uint8_t a = la_[l], b = lb_[l];
			const bool body_end = b != none;
			const T dx = (body_end ? px_[b] : lax_[l]) - px_[a];
			const T dy = (body_end ? py_[b] : lay_[l]) - py_[a];
			const T dz = (body_end ? pz_[b] : laz_[l]) - pz_[a];
			const T len = tr::sqrt(dx * dx + dy * dy + dz * dz);
			if (!(len > lrest_[l]))
				continue;
			const T wa = inv_mass_[a], wb = body_end ? inv_mass_[b] : T {}, w = wa + wb;
			if (w == T {})
				continue;
			// Unit direction from a to b.
			const T nx = dx / len, ny = dy / len, nz = dz / len;
			const T excess = len - lrest_[l];
			const T sa = excess * wa / w, sb = excess * wb / w;
			px_[a] += nx * sa;
			py_[a] += ny * sa;
			pz_[a] += nz * sa;
			if (body_end) {
				px_[b] -= nx * sb;
				py_[b] -= ny * sb;
				pz_[b] -= nz * sb;
			}
			const T vbx = body_end ? vx_[b] : T {}, vby = body_end ? vy_[b] : T {}, vbz = body_end ? vz_[b] : T {};
			const T separating = (vbx - vx_[a]) * nx + (vby - vy_[a]) * ny + (vbz - vz_[a]) * nz;
			if (separating <= T {})
				continue;
			const T e = separating > micro_collision_threshold ? tr::one() : T {};
			const T j = (tr::one() + e) * separating / w;
			const T ja = j * wa, jb = j * wb;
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

	void kick(T h) {
		for (uint8_t i = 0; i < count_; ++i) {
			vx_[i] += ax_[i] * h;
			vy_[i] += ay_[i] * h;
			vz_[i] += az_[i] * h;
		}
	}

	// Move body i through this tick's displacement, bouncing off whatever it meets.
	void sweep_body(uint8_t i, T dt) {
		T left = tr::one(); // fraction of the tick still to move
		for (int pass = 0; pass < max_sweeps && left > T {}; ++pass) {
			const T scale = dt * left;
			const vec3<T> d(vx_[i] * scale, vy_[i] * scale, vz_[i] * scale);
			sweep_hit<T> best;
			best.time = tr::one();
			uint8_t best_j = none;
			for (uint8_t j = 0; j < count_; ++j) {
				if (j == i || (flags_[j] & body_trigger))
					continue;
				// Relative to j's center; the Minkowski sum of the two colliders.
				const vec3<T> p(px_[i] - px_[j], py_[i] - py_[j], pz_[i] - pz_[j]);
				const vec3<T> h(hx_[i] + hx_[j], hy_[i] + hy_[j], hz_[i] + hz_[j]);
				const T r = r_[i] + r_[j];
				if (!swept_bounds_overlap(p, d, h, r))
					continue;
				const sweep_hit<T> hit = sweep_point_rounded_box(p, d, h, r);
				if (!hit.hit)
					continue;
				// Starting in contact but already leaving: let it go. Leaving means i moves
				// off j, or (if j has yet to move this tick) the two are separating, j
				// faster than i follows; once j has moved, i must not follow it in.
				const bool j_moves_later = flip_ ? j < i : j > i;
				if (hit.time == T {} &&
				    (dot(d, hit.normal) >= T {} ||
				     (j_moves_later &&
				      (vx_[i] - vx_[j]) * hit.normal.x + (vy_[i] - vy_[j]) * hit.normal.y + (vz_[i] - vz_[j]) * hit.normal.z >= T {}))) {
					if (hit.depth > T {})
						push_out(i, j, hit);
					continue;
				}
				if (best_j == none || hit.time < best.time) {
					best = hit;
					best_j = j;
				}
			}
			if (best_j == none) {
				px_[i] += d.x;
				py_[i] += d.y;
				pz_[i] += d.z;
				return;
			}
			if (best.depth > T {})
				push_out(i, best_j, best);
			px_[i] += d.x * best.time;
			py_[i] += d.y * best.time;
			pz_[i] += d.z * best.time;
			left = left * (tr::one() - best.time);
			// Blocked by a body that is already moving away: nothing to bounce off and
			// no way past it this tick.
			if (!respond(i, best_j, best.normal, (tr::one() - left) * dt, dt) && best.time == T {})
				return;
		}
	}

	// Conservative overlap of the swept point's box with the grown box: cheap and
	// rejects nearly every pair before the exact sweep.
	static bool swept_bounds_overlap(const vec3<T> & p, const vec3<T> & d, const vec3<T> & h, T r) {
		return span_hits(p.x, d.x, h.x + r) && span_hits(p.y, d.y, h.y + r) && span_hits(p.z, d.z, h.z + r);
	}
	static bool span_hits(T p, T d, T lim) {
		const T a = d < T {} ? p + d : p, b = d < T {} ? p : p + d;
		return b >= -lim && a <= lim;
	}

	// Move body i out of a static body it has sunk into (the walls; a rope's pull can
	// leave it a little way in). Between two moving bodies an overlap is left to the
	// velocity response, which parts them if they are closing: shoving them apart by
	// position, with no velocity to pay for it, fed energy into the scene (it doubled
	// in ten minutes at 100 ms).
	void push_out(uint8_t i, uint8_t j, const sweep_hit<T> & hit) {
		if (!(flags_[j] & body_static))
			return;
		px_[i] += hit.normal.x * hit.depth;
		py_[i] += hit.normal.y * hit.depth;
		pz_[i] += hit.normal.z * hit.depth;
	}

	// Exchange the restitution impulse between i and j along n (out of j, toward i),
	// `at` into a tick of length dt. False if they weren't closing.
	bool respond(uint8_t i, uint8_t j, const vec3<T> & n, T at, T dt) {
		const T vn = (vx_[i] - vx_[j]) * n.x + (vy_[i] - vy_[j]) * n.y + (vz_[i] - vz_[j]) * n.z;
		if (vn >= T {})
			return false;
		const T wi = inv_mass_[i], wj = inv_mass_[j], w = wi + wj;
		if (w == T {})
			return false;
		const T e = -vn > micro_collision_threshold ? tr::min_val(restitution_[i], restitution_[j]) : T {};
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
			T gn = gravity.x * n.x + gravity.y * n.y + gravity.z * n.z;
			if (fj)
				gn = -gn;
			correction = (dt * tr::half() - at) * (tr::one() + e) * gn;
		}
		const T jn = (-(tr::one() + e) * vn + correction) / w;
		const T ji = jn * wi, jj = jn * wj;
		vx_[i] += n.x * ji;
		vy_[i] += n.y * ji;
		vz_[i] += n.z * ji;
		vx_[j] -= n.x * jj;
		vy_[j] -= n.y * jj;
		vz_[j] -= n.z * jj;
		if (hit_cb_)
			hit_cb_(hit_user_, i, j, -vn, n);
		return true;
	}

	// Bodies, as a structure of arrays.
	T px_[MaxBodies], py_[MaxBodies], pz_[MaxBodies];
	T vx_[MaxBodies], vy_[MaxBodies], vz_[MaxBodies];
	T ax_[MaxBodies], ay_[MaxBodies], az_[MaxBodies];
	T hx_[MaxBodies], hy_[MaxBodies], hz_[MaxBodies], r_[MaxBodies];
	T inv_mass_[MaxBodies], restitution_[MaxBodies];
	uint8_t flags_[MaxBodies];
	uint8_t count_ = 0;

	// Links, likewise.
	link_type ltype_[MaxLinks];
	uint8_t la_[MaxLinks], lb_[MaxLinks];
	T lax_[MaxLinks], lay_[MaxLinks], laz_[MaxLinks];
	T lrest_[MaxLinks], lk_[MaxLinks], ldamp_[MaxLinks];
	uint8_t link_count_ = 0;

	bool flip_ = false;
	bool accel_valid_ = false;
	hit_callback<T> hit_cb_ = nullptr;
	void * hit_user_ = nullptr;
};

} // namespace lite
} // namespace hop
