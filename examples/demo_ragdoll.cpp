// A corpse is 21 boxes and 20 pins. Does the chain hold, does it sleep, and what does it
// cost?
//
// It opens a raylib window and drops a corpse you can watch; --headless runs the tables
// instead. The tables exit non-zero while anything is wrong, so they are the acceptance
// test for constraint::type::rigid.
//
// The bodies are laid out like the hitboxes on a GoldSrc player model, because that is
// literally where the game's ragdoll comes from: models/player/*.mdl carries 21 boxes in
// bone-local space, one per bone below the root, and the game builds a PhysicalBone3D from
// each. Every bone is collision_scope 0 / collide_with 1 — it falls against the floor and
// passes through every other bone, which is what keeps a limb from fighting its own torso.
//
// ── TABLE 1: the chain holds ────────────────────────────────────────────────
//
// The joint error is the distance between a pin's two anchors, which a satisfied pin holds
// at zero. This is the test a force spring cannot pass at any stiffness: a spring needs a
// nonzero stretch to produce force at all, so a chain hung off one SAGS by construction,
// and raising k to hide the sag makes an explicitly-integrated chain ring and then leave.
//
// ── TABLE 2: the box sleeps now; the corpse still does not, and why ─────────
//
// Sleep was meant to be the affordability argument: a wizard corpse lies on the floor for
// sixty seconds, and eight of them at 21 bodies apiece only fit in hop's budget if they go
// quiet. For most of this file's life the thing stopping that was underneath the joints:
//
//   AN ORIENTED BOX RESTING ON A FLOOR SPINS FOREVER.
//
// The control at the bottom of Table 2 is one box, no joints, no ragdoll. Dropped tilted by
// 0.05 rad — three degrees — it used to turn at several rad/s for as long as you ran it,
// and no amount of damping touched it, because the spin was not accumulating: it was handed
// out fresh every tick. hop resolved a pair at ONE point, and support() on a tilted box
// returns a CORNER, so a box lying almost flat was held up at a corner and one tick of
// gravity's impulse at that lever was worth ~4 rad/s on a 0.35 kg bone. It tipped, caught
// the next corner, and rocked there permanently. The smaller the body the worse it was
// (|w| roughly 1/size), and a corpse's extremities are its smallest bodies.
//
// CONTACT MANIFOLDS fixed that, and the control table is where to read it: every row is now
// 0.0000 and every box sleeps, tilted or not. A box resting on a face is resolved at three
// or four points, each with its own gap, and four rows under a box level it where one row
// could only rock it.
//
// What still keeps this corpse awake is the JOINTS, and it is worth being precise about
// which half. Run the per-bone state and the bones still turning are the ones touching
// NOTHING — dangling limbs held only by pins:
//
//   - On a pin-only corpse, two coincident ball-sockets leave the bone between them free to
//     swivel about the axis through both anchors. Nothing is in contact with it, nothing
//     damps it, and it keeps whatever spin it landed with forever. The neck does this at a
//     perfectly steady 12.5 rad/s. That is not a bug — it is what a frictionless
//     ball-socket chain does — which is one more reason a corpse wants limits.
//   - On a limited corpse it is quieter (~1 rad/s) but does not stop, because a limb pinned
//     under the torso against the floor sits OUTSIDE its cone and physically cannot get
//     back in. The velocity-level recovery fires every tick, gets refused by the contact in
//     the way, and fires again. This is inherent to limits ("a settled corpse carries real
//     residual violation and always will"); manifolds do not touch it.
//
// So Table 3's asleep column reads 0/N — whole-corpse sleep needs all 21 — while ms/tick
// REST has fallen BELOW ms/tick fall, which is the number that actually proves it out:
// most bones now sleep and stop being solved. Whole-corpse sleep is a joint problem, and
// the game accordingly keeps its own displacement estimator as the fallback for the corpses
// that never satisfy hop.
//
// ── TABLE 4: the corpse keeps its shape ─────────────────────────────────────
//
// This is the reason angular limits exist at all. A pin is a ball-socket: it constrains
// POSITION and says nothing whatever about relative orientation, so a pin-only corpse's
// twenty joints are free 360-degree swivels and a neck folded to the knees satisfies every
// constraint in the system. Table 1 can read 6 mm of joint error while the body holding to
// it collapses into a heap.
//
// So the table reports the same drop twice, pins against cones, and three numbers: how far
// past its span the worst joint sits (a limit declared but not enforced reads in tens of
// degrees), how far the pins were pried open doing it (a limit is pure torque at the
// velocity level and a turn about the joint at the position level, so this must not move),
// and head-minus-pelvis — which is the one that actually answers "does it look like a body".
//
// ── TABLE 5: the limb stays a limb ──────────────────────────────────────────
//
// The failure here does not look like physics, it looks like a bug report: half a corpse
// inside a wall, half fallen out, the model drawn stretched metres long. Nothing stretched
// — there are no bone LENGTHS in this pipeline. A rig is 21 bodies and 20 pins, the skin is
// drawn between wherever the bodies are, and the only thing holding two of them a bone
// apart is a constraint the solver is allowed to lose.
//
// It loses in one state: both ends held. Here the world holds one bone deep inside the slab
// the corpse is lying on, putting it back every tick — which is what a start-in-solid
// ejection that may only move a body by its own box size does to a bone buried deeper than
// that — while the slab holds the rest of the corpse up. The velocity sweep is refused by
// the floor contact and the position pass shares its correction by inverse mass, so neither
// end can take it and the error simply stands.
//
// set_joint_projection is the answer and this table is the argument for it. Worth being
// precise about whose fault the burial is, though, because the pass is a mitigation: in
// Wizard Wars a brush entity is on the world layer with a mask of NOTHING and a ragdoll puts
// 20 of its 21 bones on no layer at all (so the game finds one corpse, not 21), so a moving
// brush can neither push a bone nor be blocked by one. It engulfs it. That is a layer
// decision taken for an unrelated reason, not a law of physics.
//
// ── TABLE 3: what it costs ──────────────────────────────────────────────────
//
// Milliseconds per tick against corpse count, now with and without the limits, because up
// to two extra angular rows per joint is not free until it has been measured. hop's whole-frame budget in Wizard Wars is
// ~6.5 ms, and a corpse is supposed to be a rounding error in it. If eight corpses are not,
// the fallback (see plans/one_corpse_ragdoll.md) is to merge hitboxes per limb segment down
// to ~11 bodies, which is a change to the game's builder and not to hop.
//
// The column to read is ms/tick REST against ms/tick FALL. Resting used to be the EXPENSIVE
// state — 1.7x the cost of falling — because resting was the state hop could not leave: the
// corner-lever spin kept every body awake and every contact being solved forever. With
// manifolds the inversion is the proof: resting is now CHEAPER than falling, because most
// bones genuinely sleep and stop being solved at all. Contact rows went up ~4x on the way
// down and the falling column barely moved, which is the trade manifolds were after.
//
// ── SCALARS ─────────────────────────────────────────────────────────────────
//
// Pass a scalar flag to pick the arithmetic: --float (default), --double, --fixed16,
// --fixed32, or --fixed (= --fixed16). See example_common.h. The tables' bars were set in
// float; a fixed-point run that fails them is reporting where that type's limits are.
// Scene setup (masses, anchors, joint frames) is computed in float and converted, and the
// measurements are read back into float, so only the simulation itself runs in the type.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>
#include <hop/hop.h>
#include <raylib.h>
#include <rlgl.h>
#include "example_common.h"

using namespace hop;

namespace {

struct bone_def {
	const char * name;
	int parent;
	float x, y, z;     // rest centre, pelvis-relative in metres
	float hx, hy, hz;  // half extents
	// The joint limits, and the frame they are measured in. `dir` is the way the bone
	// runs at rest, which becomes the cone's axis — the game gets this for free because
	// a GoldSrc bone runs down its own local +X, but the boxes here are laid out in
	// world, so the demo has to say so. `swing`/`twist` are the spans in degrees, and
	// negative means no limit. `centre` aims the cone that many degrees OFF the rest
	// pose, about `bend`, which is what turns a symmetric cone into a one-sided hinge —
	// an elbow at centre 60 with a span of 60 travels 0 to 120 and never backwards.
	float dx, dy, dz;
	float swing, twist, centre;
	float bx, by, bz;
};

// A humanoid the size of a GoldSrc player: ~1.8 m standing, pelvis at 1.0.
//
// The spans are the starting table from plans/ragdoll_joint_limits.md, which is a table to
// start an argument with and not one to trust. The game tunes its own against the BAKED
// pose of a real player model; these only have to be plausible enough that the corpse below
// keeps a shape.
const bone_def kBones[] = {
	//  name         parent    centre x/y/z          half extents              bone dir       swing twist centre   bend axis
	{ "pelvis",     -1,  0.00f, 1.00f,  0.00f, 0.090f, 0.090f, 0.070f,  0, 1, 0,    -1,   -1,    0,   0, 0, 0 },
	{ "spine",       0,  0.00f, 1.18f,  0.00f, 0.100f, 0.090f, 0.070f,  0, 1, 0,    25,   25,    0,   0, 0, 0 },
	{ "chest",       1,  0.00f, 1.36f,  0.00f, 0.110f, 0.090f, 0.080f,  0, 1, 0,    25,   25,    0,   0, 0, 0 },
	{ "neck",        2,  0.00f, 1.52f,  0.00f, 0.050f, 0.050f, 0.050f,  0, 1, 0,    30,   30,    0,   0, 0, 0 },
	{ "head",        3,  0.00f, 1.66f,  0.00f, 0.090f, 0.100f, 0.090f,  0, 1, 0,    45,   40,    0,   0, 0, 0 },
	{ "l_clavicle",  2,  0.09f, 1.48f,  0.00f, 0.060f, 0.040f, 0.040f,  1, 0, 0,    20,   15,    0,   0, 0, 0 },
	{ "l_upperarm",  5,  0.28f, 1.46f,  0.00f, 0.120f, 0.050f, 0.050f,  1, 0, 0,    80,   60,    0,   0, 0, 0 },
	{ "l_forearm",   6,  0.52f, 1.46f,  0.00f, 0.120f, 0.045f, 0.045f,  1, 0, 0,    60,   10,   60,   0, 0, -1 },
	{ "l_hand",      7,  0.70f, 1.46f,  0.00f, 0.060f, 0.040f, 0.030f,  1, 0, 0,    45,   30,    0,   0, 0, 0 },
	{ "r_clavicle",  2, -0.09f, 1.48f,  0.00f, 0.060f, 0.040f, 0.040f, -1, 0, 0,    20,   15,    0,   0, 0, 0 },
	{ "r_upperarm",  9, -0.28f, 1.46f,  0.00f, 0.120f, 0.050f, 0.050f, -1, 0, 0,    80,   60,    0,   0, 0, 0 },
	{ "r_forearm",  10, -0.52f, 1.46f,  0.00f, 0.120f, 0.045f, 0.045f, -1, 0, 0,    60,   10,   60,   0, 0, 1 },
	{ "r_hand",     11, -0.70f, 1.46f,  0.00f, 0.060f, 0.040f, 0.030f, -1, 0, 0,    45,   30,    0,   0, 0, 0 },
	{ "l_thigh",     0,  0.09f, 0.78f,  0.00f, 0.070f, 0.200f, 0.070f,  0, -1, 0,   60,   30,    0,   0, 0, 0 },
	{ "l_calf",     13,  0.09f, 0.40f,  0.00f, 0.060f, 0.190f, 0.060f,  0, -1, 0,   60,    5,   60,   1, 0, 0 },
	{ "l_foot",     14,  0.09f, 0.06f,  0.04f, 0.050f, 0.050f, 0.110f,  0, 0, 1,    35,   15,    0,   0, 0, 0 },
	{ "l_toe",      15,  0.09f, 0.03f,  0.16f, 0.040f, 0.030f, 0.040f,  0, 0, 1,    20,   10,    0,   0, 0, 0 },
	{ "r_thigh",     0, -0.09f, 0.78f,  0.00f, 0.070f, 0.200f, 0.070f,  0, -1, 0,   60,   30,    0,   0, 0, 0 },
	{ "r_calf",     17, -0.09f, 0.40f,  0.00f, 0.060f, 0.190f, 0.060f,  0, -1, 0,   60,    5,   60,   1, 0, 0 },
	{ "r_foot",     18, -0.09f, 0.06f,  0.04f, 0.050f, 0.050f, 0.110f,  0, 0, 1,    35,   15,    0,   0, 0, 0 },
	{ "r_toe",      19, -0.09f, 0.03f,  0.16f, 0.040f, 0.030f, 0.040f,  0, 0, 1,    20,   10,    0,   0, 0, 0 },
};
const int kBoneCount = static_cast<int>(sizeof(kBones) / sizeof(kBones[0]));
const int kHeadBone = 4;
const int kStrayBone = 12;   // r_hand — a leaf, so a stray one puts a whole arm at stake
const int kDrops = 32;  // one drop is chaos; only the mean over many is a measurement

const float kDeg = 3.14159265f / 180.0f;

// The rotation that takes +X — hop's twist axis, and Bullet's — onto `d`. Built in float
// whatever the simulation runs in: it is scene setup, converted once.
quat<float> align_x_to(const vec3<float> & d) {
	const vec3<float> x(1.0f, 0.0f, 0.0f);
	vec3<float> axis;
	cross(axis, x, d);
	const float s = std::sqrt(length_squared(axis));
	const float c = dot(x, d);
	quat<float> q;
	if (s < 1e-6f) {
		if (c < 0.0f)  // antiparallel: any perpendicular axis will do
			set_quat_from_axis_angle(q, vec3<float>(0.0f, 0.0f, 1.0f), 3.14159265f);
		return q;
	}
	mul(axis, 1.0f / s);
	set_quat_from_axis_angle(q, axis, std::atan2(s, c));
	return q;
}

const int kFloorScope = 1;
const float kDensity = 900.0f;  // flesh, near enough

// Everything that touches the simulation, once per scalar type.
template <typename T, typename Q> struct demo {
using tr = scalar_traits<T>;

// num<Q> for rotations, which are in the rotation scalar Q.
template <typename X = T> static X num(float f) { return ex::num<X>(f); }
static vec3<T> v3(float x, float y, float z) { return vec3<T>(num(x), num(y), num(z)); }
static quat<Q> to_q(const quat<float> & q) { return quat<Q>(num<Q>(q.x), num<Q>(q.y), num<Q>(q.z), num<Q>(q.w)); }
// Measurements are read back in float — the same arithmetic the float build always did,
// and in fixed point it keeps a squared millimetre from rounding to zero. T or Q.
template <typename X> static float fl(X v) { return static_cast<float>(ex::dbl(v)); }
template <typename X> static float len(const vec3<X> & v) {
	const float x = fl(v.x), y = fl(v.y), z = fl(v.z);
	return std::sqrt(x * x + y * y + z * z);
}
static float dist_squared(const vec3<T> & a, const vec3<T> & b) {
	const float dx = fl(a.x) - fl(b.x), dy = fl(a.y) - fl(b.y), dz = fl(a.z) - fl(b.z);
	return dx * dx + dy * dy + dz * dz;
}
static float dist(const vec3<T> & a, const vec3<T> & b) { return std::sqrt(dist_squared(a, b)); }

struct ragdoll {
	std::vector<std::shared_ptr<solid<T, Q>>> bones;
	std::vector<std::shared_ptr<constraint<T, Q>>> joints;
};

// One corpse, dropped in at `origin` with every bone carrying `launch`. `limited` builds
// the limited corpse: the same twenty pins, each with a cone and a twist span on it.
static ragdoll build(simulator<T, Q> & sim, const vec3<T> & origin, const vec3<T> & launch,
                     bool limited = false) {
	ragdoll r;
	r.bones.resize(kBoneCount);
	for (int i = 0; i < kBoneCount; ++i) {
		const bone_def & b = kBones[i];
		auto s = std::make_shared<solid<T, Q>>();
		const float mass = 8.0f * b.hx * b.hy * b.hz * kDensity;
		const float sx = 2.0f * b.hx, sy = 2.0f * b.hy, sz = 2.0f * b.hz;
		s->set_mass(num(mass));
		s->set_inertia(v3(mass * (sy * sy + sz * sz) / 12.0f,
		                  mass * (sx * sx + sz * sz) / 12.0f,
		                  mass * (sx * sx + sy * sy) / 12.0f));
		s->add_shape(std::make_shared<shape<T, Q>>(
		    aa_box<T>(v3(-b.hx, -b.hy, -b.hz), v3(b.hx, b.hy, b.hz))));
		s->set_position(vec3<T>(origin.x + num(b.x), origin.y + num(b.y), origin.z + num(b.z)));
		s->set_velocity(launch);
		sim.add_solid(s);
		// After add_solid, which stamps the space default. A rigid joint is solved in
		// Pass B, so its bodies must not have committed their position back in Pass A.
		s->set_contact_mode(contact_mode::speculative);
		// The game's layer 0 / mask WORLD: a bone hears the floor and broadcasts to
		// nothing, so limbs pass through each other and nothing can be hit by an arm.
		s->set_collision_scope(0);
		s->set_collide_with_scope(kFloorScope);
		r.bones[i] = s;
	}
	for (int i = 0; i < kBoneCount; ++i) {
		const bone_def & b = kBones[i];
		if (b.parent < 0)
			continue;  // the pelvis is the free root
		const bone_def & p = kBones[b.parent];
		// The pin sits between the two bone centres — near enough to the real joint for
		// a corpse, and exactly what PhysicalBone3D hands the server.
		vec3<float> anchor((b.x + p.x) * 0.5f, (b.y + p.y) * 0.5f, (b.z + p.z) * 0.5f);
		auto c = std::make_shared<constraint<T, Q>>(r.bones[b.parent], r.bones[i]);
		c->set_type(constraint<T, Q>::type::rigid);
		c->set_local_anchor_a(v3(anchor.x - p.x, anchor.y - p.y, anchor.z - p.z));
		c->set_local_anchor_b(v3(anchor.x - b.x, anchor.y - b.y, anchor.z - b.z));
		if (limited) {
			// Every bone starts identity-oriented, so a frame written in world is a frame
			// written in either body's local space, and the rest pose is zero swing.
			const quat<float> aligned = align_x_to(vec3<float>(b.dx, b.dy, b.dz));
			c->set_frame_b(to_q(aligned));
			if (b.centre != 0.0f) {
				// Aim the parent's frame off the rest pose, so the rest pose sits at the
				// EDGE of the cone and the joint can only travel one way out of it.
				quat<float> off, centred;
				set_quat_from_axis_angle(off, vec3<float>(b.bx, b.by, b.bz), b.centre * kDeg);
				mul(centred, off, aligned);
				c->set_frame_a(to_q(centred));
			} else {
				c->set_frame_a(to_q(aligned));
			}
			c->set_swing_span(num(b.swing < 0.0f ? -1.0f : b.swing * kDeg));
			c->set_twist_span(num(b.twist < 0.0f ? -1.0f : b.twist * kDeg));
		}
		sim.add_constraint(c);
		r.joints.push_back(c);
	}
	return r;
}

// Corpse number `drop` of kDrops: dropped on his feet, shoved, and flung. One drop is not a
// measurement — a ragdoll on a floor is chaos — and every table that reports a mean walks
// the SAME 32 deaths, which is what makes two tables' numbers comparable.
static ragdoll drop_spread(simulator<T, Q> & sim, int drop, bool limited) {
	const float turn = drop * 1.7f;
	return build(sim, v3(0.0f, 0.05f + 0.35f * (drop % 3), 0.0f),
	             v3(1.6f * std::cos(turn) * (drop % 4),
	                0.4f * (drop % 2),
	                1.6f * std::sin(turn) * (drop % 4)), limited);
}

static void add_floor(simulator<T, Q> & sim) {
	auto floor = std::make_shared<solid<T, Q>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});  // infinite mass still falls without this
	floor->add_shape(std::make_shared<shape<T, Q>>(
	    aa_box<T>(v3(-50.0f, -1.0f, -50.0f), v3(50.0f, 0.0f, 50.0f))));
	floor->set_position(vec3<T>());
	sim.add_solid(floor);
	floor->set_collision_scope(kFloorScope);
	floor->set_collide_with_scope(0);
}

static vec3<T> anchor_world(const solid<T, Q> * s, const vec3<T> & local) {
	vec3<T> lever, out;
	mul(lever, s->get_orientation(), local);
	add(out, s->get_position(), lever);
	return out;
}

// Largest gap between any pin's two anchors, in metres.
static float worst_joint_error(const ragdoll & r) {
	float worst = 0.0f;
	for (auto & c : r.joints) {
		vec3<T> a = anchor_world(c->get_start_solid(), c->get_local_anchor_a());
		vec3<T> b = anchor_world(c->get_end_solid(), c->get_local_anchor_b());
		float e = dist(a, b);
		if (e > worst)
			worst = e;
	}
	return worst;
}

// How far past its spans the worst joint in the corpse is sitting, in degrees. This is the
// number that says whether the limits are being ENFORCED, as opposed to merely declared.
static void worst_limit_violation(const ragdoll & r, float & swing_out, float & twist_out) {
	swing_out = 0.0f;
	twist_out = 0.0f;
	for (auto & c : r.joints) {
		T swing_t {}, twist_t {};
		if (!c->measure_limits(swing_t, twist_t, num(0.001f)))
			continue;
		const float swing = fl(swing_t), twist = fl(twist_t);
		const float ss = fl(c->get_swing_span());
		const float ts = fl(c->get_twist_span());
		if (ss >= 0.0f && swing > ss && (swing - ss) / kDeg > swing_out)
			swing_out = (swing - ss) / kDeg;
		if (ts >= 0.0f && std::fabs(twist) > ts && (std::fabs(twist) - ts) / kDeg > twist_out)
			twist_out = (std::fabs(twist) - ts) / kDeg;
	}
}

// How far the corpse has actually TRAVELLED over a window, as the worst bone's displacement
// from where it was `window` ticks ago. Not speed: a bone balanced on a box corner is handed
// a few rad/s every tick for as long as it lies there (see the header), so an instantaneous
// speed never reads still and never will until hop grows contact manifolds. Displacement
// sees through that — a shivering bone stays where it is, and a snaking one does not, which
// is also the difference the eye makes.
static float worst_travel(const ragdoll & r, const std::vector<vec3<T>> & then) {
	float worst = 0.0f;
	for (size_t i = 0; i < r.bones.size(); ++i) {
		const float d = dist(r.bones[i]->get_position(), then[i]);
		if (d > worst)
			worst = d;
	}
	return worst;
}

static void snapshot(const ragdoll & r, std::vector<vec3<T>> & out) {
	out.resize(r.bones.size());
	for (size_t i = 0; i < r.bones.size(); ++i)
		out[i] = r.bones[i]->get_position();
}

static bool all_asleep(const ragdoll & r) {
	for (auto & s : r.bones)
		if (s->active())
			return false;
	return true;
}

static bool sane(const ragdoll & r) {
	for (auto & s : r.bones) {
		const vec3<T> & pt = s->get_position();
		const vec3<float> p(fl(pt.x), fl(pt.y), fl(pt.z));
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			return false;
		if (std::fabs(p.x) > 100.0f || std::fabs(p.y) > 100.0f || std::fabs(p.z) > 100.0f)
			return false;
	}
	return true;
}

// The control for Table 2: one box, no joints, no ragdoll. Returns the mean |ω| over the
// second half of a ten-second run, long after it has landed.
static float resting_box_spin(float half, float tilt, bool * slept_out = nullptr) {
	simulator<T, Q> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = v3(0.0f, -20.0f, 0.0f); sim.set_config(cfg); }
	add_floor(sim);
	auto b = std::make_shared<solid<T, Q>>();
	const float m = 8.0f * half * half * half * kDensity;
	const float side = 2.0f * half;
	b->set_mass(num(m));
	b->set_inertia(v3(m * (side * side + side * side) / 12.0f,
	                  m * (side * side + side * side) / 12.0f,
	                  m * (side * side + side * side) / 12.0f));
	b->add_shape(std::make_shared<shape<T, Q>>(
	    aa_box<T>(v3(-half, -half, -half), v3(half, half, half))));
	if (tilt != 0.0f) {
		mat3<Q> r;
		set_mat3_from_axis_angle(r, vec3<Q>(num<Q>(0.5774f), num<Q>(0.5774f), num<Q>(0.5774f)), num<Q>(tilt));
		b->set_orientation(r);
	}
	b->set_position(v3(0.0f, 0.5f, 0.0f));
	sim.add_solid(b);
	b->set_contact_mode(contact_mode::speculative);
	b->set_collision_scope(0);
	b->set_collide_with_scope(kFloorScope);
	double sum = 0.0;
	int n = 0;
	for (int i = 0; i <= 600; ++i) {
		sim.update(tr::from_milli(16));
		if (i > 300) {
			sum += len(b->get_angular_velocity());
			++n;
		}
	}
	if (slept_out)
		*slept_out = !b->active();
	return static_cast<float>(sum / n);
}

static int run_tables() {
	bool ok = true;
	const T dt = tr::from_milli(16);

	// ── TABLE 1: the chain holds ────────────────────────────────────────────
	printf("Scalar: %s\n\n", ex::scalar_name<T, Q>());
	printf("Table 1: one corpse dropped from 1.2 m, thrown backwards at 4 m/s.\n");
	printf("  %6s  %10s  %10s  %8s\n", "tick", "worst_err", "pelvis_y", "awake");
	simulator<T, Q> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = v3(0.0f, -20.0f, 0.0f); sim.set_config(cfg); }  // the game's world gravity
	add_floor(sim);
	ragdoll doll = build(sim, v3(0.0f, 1.2f, 0.0f), v3(0.0f, 1.0f, -4.0f));
	float worst_settled = 0.0f;
	double err_sum = 0.0;
	int err_n = 0;
	int slept_at = -1;
	for (int tick = 0; tick <= 600; ++tick) {
		sim.update(dt);
		float err = worst_joint_error(doll);
		if (tick > 60) {
			if (err > worst_settled)
				worst_settled = err;
			err_sum += err;
			++err_n;
		}
		if (slept_at < 0 && all_asleep(doll))
			slept_at = tick;
		if (tick % 60 == 0 || tick == 600) {
			int awake = 0;
			for (auto & s : doll.bones)
				awake += s->active() ? 1 : 0;
			printf("  %6d  %10.4f  %10.3f  %8d\n", tick, err,
			       fl(doll.bones[0]->get_position().y), awake);
		}
	}
	const float err_mean = static_cast<float>(err_sum / err_n);
	printf("  joint error after settling: mean %.4f m, worst %.4f m\n", err_mean, worst_settled);
	if (!sane(doll)) {
		printf("  FAIL: a bone left the world\n");
		ok = false;
	}
	// The mean is the measure of whether the chain holds; a sagging chain reads in
	// centimetres and a chain coming apart in tenths. The worst single tick is kept as a
	// separate, looser bound because the extremities are being shaken by the resting-box
	// spin in Table 2 — a hand flicked at the end of a four-link chain stretches for a
	// tick, and that is the shake's fault, not the pin's.
	if (err_mean > 0.01f) {
		printf("  FAIL: the chain sags (mean %.4f m > 0.01 m)\n", err_mean);
		ok = false;
	}
	if (worst_settled > 0.15f) {
		printf("  FAIL: the chain came apart (worst %.4f m > 0.15 m)\n", worst_settled);
		ok = false;
	}

	// ── TABLE 2: sleep, and the control that says whose fault it is ─────────
	printf("\nTable 2: sleep.\n");
	if (slept_at >= 0) {
		printf("  whole corpse asleep at tick %d (%.1f s)\n", slept_at, slept_at * 0.016f);
	} else {
		printf("  corpse still awake after 600 ticks (9.6 s) — see this file's header: what is\n");
		printf("  left turning is dangling limbs on frictionless pins, not anything in contact.\n");
	}
	printf("  Control — one box on a floor, no joints anywhere:\n");
	printf("    %10s  %10s  %12s  %7s\n", "half (m)", "tilt (rad)", "mean |w|", "asleep");
	for (float half : { 0.04f, 0.16f, 0.64f }) {
		for (float tilt : { 0.0f, 0.05f }) {
			bool slept = false;
			const float spin = resting_box_spin(half, tilt, &slept);
			printf("    %10.3f  %10.2f  %12.4f  %7s\n", half, tilt, spin, slept ? "yes" : "NO");
			// THE headline result for manifolds. A tilted box used to turn at 5 rad/s forever;
			// with a manifold under it there is nothing for gravity to lever against and
			// it comes to rest like the axis-aligned one always did. A regression here
			// means the clip stopped producing more than one point.
			if (spin > 0.01f) {
				printf("    FAIL: a resting box spins at %.4f rad/s (half %.2f, tilt %.2f)\n",
				       spin, half, tilt);
				ok = false;
			}
			if (!slept) {
				printf("    FAIL: a resting box never sleeps (half %.2f, tilt %.2f)\n", half, tilt);
				ok = false;
			}
		}
	}

	// ── TABLE 4: the corpse keeps its shape, and stops ──────────────────────
	printf("\nTable 4: limits. %d corpses, each thrown differently, 300 ticks each.\n", kDrops);
	printf("  %10s  %11s  %11s  %9s  %11s  %11s  %9s\n",
	       "joints", "head-pelvis", "settled", "crawl", "swing rest", "twist rest", "worst pin");
	float limited_span = 0.0f;
	float pins_span = 0.0f;
	float limited_rest_swing = 0.0f;
	float limited_rest_twist = 0.0f;
	float limited_settle = 0.0f;
	float limited_crawl = 0.0f;
	float pins_settle = 0.0f;
	float pins_crawl = 0.0f;
	float limited_pin = 0.0f;
	for (int pass = 0; pass < 2; ++pass) {
		const bool limited = pass == 1;
		double span_sum = 0.0, swing_sum = 0.0, twist_sum = 0.0, settle_sum = 0.0, crawl_sum = 0.0;
		float worst_pin = 0.0f;
		int never = 0;
		for (int drop = 0; drop < kDrops; ++drop) {
			simulator<T, Q> s3;
			{ auto cfg = s3.get_config(); cfg.gravity = v3(0.0f, -20.0f, 0.0f); s3.set_config(cfg); }
			add_floor(s3);
			ragdoll d = drop_spread(s3, drop, limited);
			std::vector<vec3<T>> mark;
			snapshot(d, mark);
			int settled_at = -1;
			double late_travel = 0.0;
			int late_windows = 0;
			float rest_swing = 0.0f, rest_twist = 0.0f;
			for (int tick = 0; tick <= 300; ++tick) {
				s3.update(dt);
				const float pin = worst_joint_error(d);
				if (tick > 60 && pin > worst_pin)
					worst_pin = pin;
				if (tick % 30 == 29) {
					const float travel = worst_travel(d, mark);
					if (travel > 0.05f)
						settled_at = -1;
					else if (settled_at < 0)
						settled_at = tick - 29;
					if (tick > 200) {
						late_travel += travel;
						++late_windows;
					}
					snapshot(d, mark);
				}
			}
			// The settled pose is the one that matters, so it is measured once, at the end,
			// rather than 301 times and thrown away 300 of them — every call decomposes
			// every joint.
			worst_limit_violation(d, rest_swing, rest_twist);
			crawl_sum += late_travel / late_windows;
			span_sum += dist(d.bones[kHeadBone]->get_position(), d.bones[0]->get_position());
			swing_sum += rest_swing;
			twist_sum += rest_twist;
			if (settled_at >= 0)
				settle_sum += settled_at * 0.016;
			else
				++never;
		}
		const float span = static_cast<float>(span_sum / kDrops);
		const float settle = (never < kDrops)
		    ? static_cast<float>(settle_sum / (kDrops - never)) : 0.0f;
		char when[24];
		if (never == kDrops)
			snprintf(when, sizeof(when), "never");
		else if (never)
			snprintf(when, sizeof(when), "%.2f s (%d never)", settle, never);
		else
			snprintf(when, sizeof(when), "%.2f s", settle);
		const float crawl = static_cast<float>(crawl_sum / kDrops);
		printf("  %10s  %11.3f  %11s  %7.3f m  %8.1f deg  %8.1f deg  %9.4f\n",
		       limited ? "limited" : "pins only", span, when, crawl,
		       static_cast<float>(swing_sum / kDrops), static_cast<float>(twist_sum / kDrops),
		       worst_pin);
		if (limited) {
			limited_crawl = crawl;
			limited_span = span;
			limited_rest_swing = static_cast<float>(swing_sum / kDrops);
			limited_rest_twist = static_cast<float>(twist_sum / kDrops);
			limited_settle = (never == kDrops) ? 99.0f : settle;
			limited_pin = worst_pin;
		} else {
			pins_span = span;
			pins_crawl = crawl;
			pins_settle = (never == kDrops) ? 99.0f : settle;
		}
	}
	// The limits have to be ENFORCED, not merely declared. The bar is loose on purpose: a
	// forearm pinned under a torso against the floor is outside its cone and physically
	// cannot get back in, so a settled corpse carries real residual violation and always
	// will. What this catches is the failure that matters — a limit that is not being
	// solved at all reads in three figures, not two.
	if (limited_rest_swing > 30.0f || limited_rest_twist > 35.0f) {
		printf("  FAIL: joints settle %.1f/%.1f deg past their spans\n",
		       limited_rest_swing, limited_rest_twist);
		ok = false;
	}
	// And they must not do it by prying the pins open. A limit is a pure torque, so the
	// pin underneath it should read much as it does in Table 1.
	if (limited_pin > 0.15f) {
		printf("  FAIL: the limits opened the pins (%.4f m)\n", limited_pin);
		ok = false;
	}
	printf("  A corpse keeps its spine: %.3f m head to pelvis, against %.3f m on pins\n",
	       limited_span, pins_span);
	printf("  alone and %.3f m standing.\n", 0.66f);
	if (limited_span < 0.50f) {
		printf("  FAIL: the limited corpse folded into a heap (%.3f m)\n", limited_span);
		ok = false;
	}
	// And it has to STOP. A corpse still crawling seconds after it lands reads as alive,
	// and it is also 21 bodies still on the physics bill. Nothing ever comes fully to rest
	// — every bone balances on a box corner that hands it a few rad/s a tick, which is not
	// limits' to fix — so the bar is the pin-only corpse beside it: adding limits must
	// not add motion. It did once. A limit with a position pass drove a corpse across the
	// floor at 0.20 m per half-second against this 0.035 m, and two corpses in twelve ever
	// came to rest; that pass is gone and this is the test that keeps it gone.
	printf("  And it stops: %.3f m of crawl per half-second against %.3f m on pins, settling\n",
	       limited_crawl, pins_crawl);
	printf("  in %.2f s against %.2f s.\n", limited_settle, pins_settle);
	if (limited_crawl > pins_crawl * 1.5f + 0.01f) {
		printf("  FAIL: the limits drive the corpse (%.3f m per half-second, pins %.3f m)\n",
		       limited_crawl, pins_crawl);
		ok = false;
	}
	if (limited_settle > 3.0f) {
		printf("  FAIL: the corpse writhes for %.2f s before it settles\n", limited_settle);
		ok = false;
	}

	// ── TABLE 5: the limb stays a limb ─────────────────────────────────────
	printf("\nTable 5: one bone held where it does not belong, %d corpses, 60 ticks.\n", kDrops);
	printf("  %11s  %11s  %11s  %11s\n", "projection", "worst pin", "head-pelvis", "body drag");
	float stray_pin[2] = { 0.0f, 0.0f };
	float stray_drag[2] = { 0.0f, 0.0f };
	for (int pass = 0; pass < 2; ++pass) {
		// Off, then the shipping default of one anchor span — well past the error Tables 1
		// and 4 show a corpse settling with, so it is silent in ordinary play.
		const float projection = pass == 0 ? 0.0f : 1.0f;
		double pin_sum = 0.0, span_sum = 0.0, drag_sum = 0.0;
		for (int drop = 0; drop < kDrops; ++drop) {
			simulator<T, Q> s5;
			auto config = s5.get_config();
			config.gravity = v3(0.0f, -20.0f, 0.0f);
			config.joint_projection = num(projection);
			s5.set_config(config);
			add_floor(s5);
			ragdoll d = drop_spread(s5, drop, true);
			for (int tick = 0; tick < 180; ++tick)
				s5.update(dt);  // land and settle first: this is about a corpse, not a fall

			auto & stray = d.bones[kStrayBone];
			const vec3<T> settled = d.bones[0]->get_position();
			// Where the world insists the bone belongs: inside the slab, put back every
			// tick. Finite mass, not thrown — this is what a capped start-in-solid ejection
			// does to a bone buried deeper than its own box (hop_bsp_traceable.h,
			// hull_push_out; TumblingCorpse._push_bones_clear).
			const vec3<T> buried(settled.x, num(-0.6f), settled.z);
			stray->set_collide_with_scope(0);  // already inside the brush; the floor is no help
			float worst = 0.0f;
			for (int tick = 0; tick < 60; ++tick) {
				stray->set_position(buried);
				s5.update(dt);
				const float pin = worst_joint_error(d);
				if (pin > worst)
					worst = pin;
			}
			pin_sum += worst;
			span_sum += dist(d.bones[kHeadBone]->get_position(), d.bones[0]->get_position());
			// Whether the stray bone took the corpse with it — a pin that cannot be closed
			// is a pin still pulling, and that walks the body into the geometry after it.
			drag_sum += dist(d.bones[0]->get_position(), settled);
		}
		stray_pin[pass] = static_cast<float>(pin_sum / kDrops);
		stray_drag[pass] = static_cast<float>(drag_sum / kDrops);
		printf("  %11s  %11.3f  %11.3f  %11.3f\n", pass == 0 ? "off" : "1.00",
		       stray_pin[pass], span_sum / kDrops, stray_drag[pass]);
	}
	// Only an argument if the state is really this bad without the pass.
	if (stray_pin[0] < 0.3f) {
		printf("  FAIL: a stray bone only pried the worst pin open %.3f m — not reproducing\n",
		       stray_pin[0]);
		ok = false;
	}
	// And with it, nothing opens past the loosest tolerance in the rig (0.22 m, the hip).
	if (stray_pin[1] > 0.3f) {
		printf("  FAIL: projection left the worst pin %.3f m open\n", stray_pin[1]);
		ok = false;
	}
	// And the corpse stays where it died. To the millimetre: both settle within a few
	// of them, and below that the two runs differ by which way the solve happened to go.
	if (stray_drag[1] > stray_drag[0] + 0.001f) {
		printf("  FAIL: projection dragged the body further (%.3f m against %.3f m)\n",
		       stray_drag[1], stray_drag[0]);
		ok = false;
	}
	printf("  A stray bone is put back instead of pulling: %.3f m of open pin against\n"
	       "  %.3f m, and the body stays within %.3f m of where it died against %.3f m.\n",
	       stray_pin[1], stray_pin[0], stray_drag[1], stray_drag[0]);

	// ── TABLE 3: what it costs ──────────────────────────────────────────────
	printf("\nTable 3: cost, %d bodies and %d joints per corpse.\n",
	       kBoneCount, kBoneCount - 1);
	printf("  %8s  %8s  %9s  %12s  %12s  %8s  %7s\n",
	       "corpses", "bodies", "joints", "ms/tick fall", "ms/tick rest", "asleep", "bones");
	for (int pass = 0; pass < 2; ++pass) {
		const bool limited = pass == 1;
		for (int corpses : { 1, 2, 4, 8 }) {
			simulator<T, Q> s2;
			{ auto cfg = s2.get_config(); cfg.gravity = v3(0.0f, -20.0f, 0.0f); s2.set_config(cfg); }
			add_floor(s2);
			std::vector<ragdoll> dolls;
			for (int i = 0; i < corpses; ++i)
				dolls.push_back(build(s2, v3(i * 2.5f - corpses * 1.25f, 1.2f, 0.0f),
				                      v3(0.0f, 1.0f, -4.0f), limited));
			auto run = [&](int ticks) {
				auto t0 = std::chrono::steady_clock::now();
				for (int i = 0; i < ticks; ++i)
					s2.update(dt);
				auto t1 = std::chrono::steady_clock::now();
				return std::chrono::duration<double, std::milli>(t1 - t0).count() / ticks;
			};
			double falling = run(120);   // in the air and hitting the floor: the expensive part
			double resting = run(480);   // settled, and for most of a corpse's life this is it
			int asleep = 0;
			for (auto & d : dolls)
				asleep += all_asleep(d) ? 1 : 0;
			int sleeping_bones = 0, total_bones = 0;
			for (auto & d : dolls)
				for (auto & bn : d.bones) {
					total_bones += 1;
					sleeping_bones += bn->active() ? 0 : 1;
				}
			printf("  %8d  %8d  %9s  %12.3f  %12.3f  %6d/%d  %5d/%d\n", corpses, corpses * kBoneCount,
			       limited ? "limited" : "pins", falling, resting, asleep, corpses,
			       sleeping_bones, total_bones);
			// Before manifolds, resting cost 1.7x what FALLING did: a resting body never
			// stopped being solved, because it never stopped moving. Now it is roughly
			// level with falling or below it. The bar is loose because these are
			// wall-clock numbers on a shared machine and they wander; the sleeping-bone
			// count beside them is the measurement that does not.
			if (resting > falling * 1.3) {
				printf("  FAIL: resting (%.3f ms) still costs %.1fx falling (%.3f ms)\n",
				       resting, resting / falling, falling);
				ok = false;
			}
			// Whole corpses do not sleep — Table 2's header says why, and it is the
			// joints — but most of their BONES must, or the manifold is not doing its
			// job. With one contact per partner this was 0 of 168, every run.
			if (sleeping_bones * 3 < total_bones) {
				printf("  FAIL: only %d of %d bones asleep at rest\n", sleeping_bones, total_bones);
				ok = false;
			}
			// Eight corpses is the worst case the game can produce at once. Awake, because
			// nothing sleeps yet, this is the number that has to fit.
			if (corpses == 8 && resting > 6.5) {
				printf("  FAIL: eight corpses cost %.2f ms/tick, over the whole frame budget\n", resting);
				ok = false;
			}
		}
	}

	printf("\n%s\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

// Space : pause   . : step   R : drop again   N : next throw   L : limits   P : projection
// hop and raylib are both Y-up here, so positions pass straight through.
static Vector3 to_rl(const vec3<T> & v) {
	return { fl(v.x), fl(v.y), fl(v.z) };
}

static void draw_bone(const solid<T, Q> & s, const bone_def & b, Color face, Color wire) {
	const mat3<Q> & R = s.get_orientation();
	const vec3<T> & p = s.get_position();
	// Column-major, which is what rlMultMatrixf takes.
	const float m[16] = {
		fl(R.at(0, 0)), fl(R.at(1, 0)), fl(R.at(2, 0)), 0.0f,
		fl(R.at(0, 1)), fl(R.at(1, 1)), fl(R.at(2, 1)), 0.0f,
		fl(R.at(0, 2)), fl(R.at(1, 2)), fl(R.at(2, 2)), 0.0f,
		fl(p.x), fl(p.y), fl(p.z), 1.0f,
	};
	rlPushMatrix();
	rlMultMatrixf(m);
	DrawCube({ 0.0f, 0.0f, 0.0f }, 2.0f * b.hx, 2.0f * b.hy, 2.0f * b.hz, face);
	DrawCubeWires({ 0.0f, 0.0f, 0.0f }, 2.0f * b.hx, 2.0f * b.hy, 2.0f * b.hz, wire);
	rlPopMatrix();
}

struct scene {
	std::unique_ptr<simulator<T, Q>> sim;
	ragdoll doll;
};

static void drop(scene & sc, int throw_index, bool limited, float projection) {
	sc.sim = std::make_unique<simulator<T, Q>>();
	auto config = sc.sim->get_config();
	config.gravity = v3(0.0f, -20.0f, 0.0f);
	config.joint_projection = num(projection);
	sc.sim->set_config(config);
	add_floor(*sc.sim);
	// Throw 0 is Table 1's; the rest are the spread Tables 4 and 5 average over.
	sc.doll = throw_index == 0
	    ? build(*sc.sim, v3(0.0f, 1.2f, 0.0f), v3(0.0f, 1.0f, -4.0f), limited)
	    : drop_spread(*sc.sim, throw_index, limited);
}

static void run_view() {
	const T dt = tr::from_milli(16);
	int throw_index = 0;
	bool limited = true;
	float projection = 1.0f;
	scene sc;
	drop(sc, throw_index, limited, projection);

	InitWindow(1280, 720, "hop — ragdoll");
	SetTargetFPS(60);

	bool paused = false;
	float cam_angle = 0.8f;
	float phys_ms = 0.0f;
	Vector3 focus = { 0.0f, 0.5f, 0.0f };

	while (!WindowShouldClose()) {
		if (IsKeyPressed(KEY_SPACE)) paused = !paused;
		if (IsKeyPressed(KEY_R)) drop(sc, throw_index, limited, projection);
		if (IsKeyPressed(KEY_N)) {
			throw_index = (throw_index + 1) % kDrops;
			drop(sc, throw_index, limited, projection);
		}
		if (IsKeyPressed(KEY_L)) {
			limited = !limited;
			drop(sc, throw_index, limited, projection);
		}
		if (IsKeyPressed(KEY_P)) {
			projection = projection > 0.0f ? 0.0f : 1.0f;
			auto config = sc.sim->get_config();
			config.joint_projection = num(projection);
			sc.sim->set_config(config);
		}
		if (IsKeyDown(KEY_LEFT)) cam_angle -= 1.5f * GetFrameTime();
		if (IsKeyDown(KEY_RIGHT)) cam_angle += 1.5f * GetFrameTime();

		if (!paused || IsKeyPressed(KEY_PERIOD)) {
			auto t0 = std::chrono::steady_clock::now();
			sc.sim->update(dt);
			auto t1 = std::chrono::steady_clock::now();
			phys_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
		}

		const Vector3 pelvis = to_rl(sc.doll.bones[0]->get_position());
		focus.x += (pelvis.x - focus.x) * 0.05f;
		focus.y += (std::max(pelvis.y, 0.3f) - focus.y) * 0.05f;
		focus.z += (pelvis.z - focus.z) * 0.05f;

		Camera3D cam = {};
		cam.position = { focus.x + 3.2f * cosf(cam_angle), focus.y + 1.4f,
		                 focus.z + 3.2f * sinf(cam_angle) };
		cam.target = focus;
		cam.up = { 0.0f, 1.0f, 0.0f };
		cam.fovy = 50.0f;
		cam.projection = CAMERA_PERSPECTIVE;

		BeginDrawing();
		ClearBackground({ 18, 18, 26, 255 });
		BeginMode3D(cam);
		DrawPlane({ 0.0f, 0.0f, 0.0f }, { 40.0f, 40.0f }, { 40, 42, 58, 255 });
		DrawGrid(40, 0.5f);

		int awake = 0;
		for (int i = 0; i < kBoneCount; ++i) {
			const bool active = sc.doll.bones[i]->active();
			awake += active ? 1 : 0;
			draw_bone(*sc.doll.bones[i], kBones[i],
			          active ? Color { 205, 150, 120, 255 } : Color { 110, 110, 120, 255 },
			          { 30, 20, 20, 255 });
		}
		// A pin drawn open is a pin the solver has not closed.
		for (auto & c : sc.doll.joints) {
			const vec3<T> a = anchor_world(c->get_start_solid(), c->get_local_anchor_a());
			const vec3<T> b = anchor_world(c->get_end_solid(), c->get_local_anchor_b());
			const bool open = dist_squared(a, b) > 0.02f * 0.02f;
			DrawSphere(to_rl(a), 0.015f, open ? RED : SKYBLUE);
			if (open)
				DrawLine3D(to_rl(a), to_rl(b), RED);
		}
		EndMode3D();

		DrawText(TextFormat("Throw:      %d / %d", throw_index, kDrops - 1), 12, 12, 20, WHITE);
		DrawText(TextFormat("Limits:     %s", limited ? "ON" : "OFF (pins only)"), 12, 36, 20, WHITE);
		DrawText(TextFormat("Projection: %s", projection > 0.0f ? "ON" : "OFF"), 12, 60, 20, WHITE);
		DrawText(TextFormat("Worst pin:  %.4f m", worst_joint_error(sc.doll)), 12, 84, 20, WHITE);
		DrawText(TextFormat("Awake:      %d / %d bones", awake, kBoneCount), 12, 108, 20, WHITE);
		DrawText(TextFormat("Physics:    %.2f ms", phys_ms), 12, 132, 20, WHITE);
		DrawText(TextFormat("Scalar:     %s", ex::scalar_name<T, Q>()), 12, 156, 20, WHITE);
		if (paused)
			DrawText("PAUSED", 580, 330, 40, { 255, 220, 60, 220 });
		DrawText("Space : pause   . : step   R : drop again   N : next throw   L : limits   "
		         "P : projection   Left/Right : orbit   (--headless runs the tables)",
		         12, 694, 16, { 110, 110, 140, 255 });
		EndDrawing();
	}
	CloseWindow();
}
}; // struct demo

} // namespace

int main(int argc, char ** argv) {
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	bool headless = false;
	for (int i = 1; i < argc; ++i)
		if (std::strcmp(argv[i], "--headless") == 0)
			headless = true;
	return ex::with_scalars(kind, [&](auto tag, auto qtag) {
		using D = demo<typename decltype(tag)::type, typename decltype(qtag)::type>;
		if (!headless) {
			D::run_view();
			return 0;
		}
		return D::run_tables();
	});
}
