// demo_gib_floor.cpp — what the BSP trace knows about the shape it is holding.
//
// Toggle the floor between a plain aa_box and a GoldSrc BSP hull, throw gib-sized
// debris at it, and compare. This demo was written to show the BSP hull getting it
// wrong; it now shows the half that is fixed and the half that is not.
//
//   F / click        floor: BOX <-> BSP
//   1 / click        spawn 6 boxes
//   2 / click        spawn 6 capsules
//   C / click        clear
//   G                show/hide what the BSP trace actually sees
//   SPACE            pause
//
// WHAT IT USED TO DO. A GoldSrc hull trace reduces the mover to a point and expands
// every plane by how far the mover reaches along that plane's normal. That reach came
// from `s->get_local_bound()` — the body's bounding box with its rotation stripped out
// — so a 12x2x7 bone reported the same 1 cm downward reach standing on its end as it
// did lying flat. Every attitude rested at the same height, half of the wrong extent.
//
// WHAT IT DOES NOW, with the BSP floor and G on. The grey wireframe is the box the
// trace expands the hull by, and it now turns with the body: the expansion is the
// support function of an ORIENTED box, sum_j |n.m_j| * half_j against the mover's own
// axes (see mover_basis in hop_bsp_traceable.h). A bone on its end rests on its long
// half-extent, on its edge on its middle one. --selftest prints the four heights.
//
// The red dot is the contact witness, and it is now the feature of the box that
// actually touches — the corner when a gib lands on a corner, the midpoint of an edge
// when it lands on an edge, the centre of a face when it lands flat. That last one is
// the whole trick: on a face the box has two axes lying parallel to the floor and
// "which end of them touches" has no answer, so box_support_point takes the midpoint
// rather than picking a corner. Picking one is what used to spin a gib resting on flat
// ground to 37 rad/s, and it is why the witness sat at the centre for so long.
//
// Debris landing on an edge or a corner therefore falls onto a face, because the
// witness is off to one side and the floor's push has something to turn. Switch to the
// BOX floor (F) and it should look much the same now; --selftest prints both.
//
// STILL MISSING. One contact per body pair per frame, so a box lying flat is held up
// at a single point in the middle of its face. That is enough to rest and enough to
// tip, but not enough to be STIFF: nothing resists a nudge, and a stack of gibs stays
// wobbly. Several simultaneous contacts against one surface would need trace_solid to
// report a set rather than one collision.
//
// Space note: this demo is Y-UP, unlike hop's other raylib demos, because the BSP
// traceable converts between the host's space and GoldSrc's Z-up, and the host space it
// was written against is Y-up metres. Running it Y-up is what makes it reproduce the
// game rather than something adjacent to it.
//
// Scalars: double by default; --float, --double, --fixed16, --fixed32, or --fixed
// (= --fixed16) pick another (see example_common.h). The BSP traceable is a verbatim copy
// from hop-godot that converts through double, so it only exists for float and double:
// under a fixed-point type the floor is the aa_box only, and the BSP column reads n/a.

#include <hop/hop.h>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "bsp/bsp_blob.h"
#include "bsp/hop_bsp_traceable.h"
#include "example_common.h"

// GoldSrc units to metres, as WizardWars scales its maps.
static const double SCALE = 0.025;
static const double GRAVITY = 20.0;
static const double DT = 1.0 / 60.0;
static const double GIB_LIFETIME = 6.0;
static const double GIB_MASS = 0.2;
// Matches the shipped game: hop-godot applies BODY angular damp only, and skips the
// write once a body is turning slower than the sleep threshold (otherwise the write
// re-activates it every step and it can never sleep).
static const double ANGULAR_DAMP = 3.0;

static const double FLOOR_HALF = 6.0;  // metres, both floors

// Real gib proportions, metres, taken from the shipped GoldSrc gib models.
struct GibSize { const char *name; double x, y, z; };
static const GibSize GIB_SIZES[6] = {
	{ "bone",   0.120, 0.024, 0.070 },
	{ "shard",  0.100, 0.013, 0.060 },
	{ "rod",    0.180, 0.020, 0.020 },
	{ "plate",  0.090, 0.020, 0.070 },
	{ "chunk",  0.060, 0.050, 0.040 },
	{ "cinder", 0.050, 0.030, 0.050 },
};

// Own RNG rather than raylib's, so --selftest runs with no window open.
static unsigned g_seed = 12345;
static float frand(float a, float b) {
	g_seed = g_seed * 1664525u + 1013904223u;
	return a + (b - a) * (float)((g_seed >> 8) & 0xFFFF) / 65535.0f;
}

struct Button {
	Rectangle rect;
	const char *label;
	bool hot = false;
};

static bool button(Button &b) {
	const Vector2 m = GetMousePosition();
	b.hot = CheckCollisionPointRec(m, b.rect);
	DrawRectangleRec(b.rect, b.hot ? (Color){ 70, 70, 78, 255 } : (Color){ 48, 48, 54, 255 });
	DrawRectangleLinesEx(b.rect, 1, (Color){ 110, 110, 120, 255 });
	const int tw = MeasureText(b.label, 16);
	DrawText(b.label, (int)(b.rect.x + (b.rect.width - tw) / 2), (int)(b.rect.y + 9), 16, RAYWHITE);
	return b.hot && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// ---------------------------------------------------------------------------

// Everything that touches the simulation, once per scalar type.
template <typename T, typename Q> struct demo {
using V = hop::vec3<T>;

// The BSP traceable (a hop-godot copy) casts positions through double, so it exists
// only for a floating-point position scalar; the rotation scalar may be anything.
static constexpr bool HAS_BSP = std::is_floating_point_v<T>;

static T num(double d) { return ex::num<T>(d); }
template <typename X> static double dbl(X v) { return ex::dbl(v); } // T or the rotation scalar Q
static V vec(double x, double y, double z) { return V(num(x), num(y), num(z)); }

struct Gib {
	std::shared_ptr<hop::solid<T, Q>> solid;
	V half;            // half-extents of the box the collider spans
	double radius = 0; // capsule only
	bool capsule = false;
	double age = 0;
	Color color {};
};

static Vector3 rl(const V &v) { return (Vector3){ (float)dbl(v.x), (float)dbl(v.y), (float)dbl(v.z) }; }

// Principal-axis inertia of a solid box.
static V box_inertia(const V &half, double m) {
	const double x = 2 * dbl(half.x), y = 2 * dbl(half.y), z = 2 * dbl(half.z);
	return vec(m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12);
}

// Capsule about its own axis (x) and across it, treating it as a cylinder plus caps.
static V capsule_inertia(double half_len, double r, double m) {
	const double L = 2 * half_len + 2 * r;
	return vec(0.5 * m * r * r, m * (3 * r * r + L * L) / 12, m * (3 * r * r + L * L) / 12);
}

// raylib names its Matrix fields by ROW (m0,m4,m8,m12 is the first row) while storing
// them column-major, which is what rlMultMatrixf wants. hop's mat3 is column-major too
// and is addressed at(row, col).
static Matrix to_matrix(const hop::mat3<Q> &R, const V &p) {
	Matrix m = MatrixIdentity();
	m.m0 = (float)dbl(R.at(0, 0)); m.m4 = (float)dbl(R.at(0, 1)); m.m8  = (float)dbl(R.at(0, 2)); m.m12 = (float)dbl(p.x);
	m.m1 = (float)dbl(R.at(1, 0)); m.m5 = (float)dbl(R.at(1, 1)); m.m9  = (float)dbl(R.at(1, 2)); m.m13 = (float)dbl(p.y);
	m.m2 = (float)dbl(R.at(2, 0)); m.m6 = (float)dbl(R.at(2, 1)); m.m10 = (float)dbl(R.at(2, 2)); m.m14 = (float)dbl(p.z);
	return m;
}

// ---------------------------------------------------------------------------

struct World {
	hop::simulator<T, Q> sim;
	std::shared_ptr<hop::solid<T, Q>> floor;
	std::vector<uint8_t> blob;                       // kept alive for the traceable
	std::vector<Gib> gibs;
	bool bsp = true;

	void build(bool use_bsp) {
		gibs.clear();
		sim = hop::simulator<T, Q>();
		{ auto cfg = sim.get_config(); cfg.gravity = vec(0, -GRAVITY, 0); sim.set_config(cfg); }
		// hop-godot gives every dynamic body speculative contacts, so the demo must too
		// or it is not reproducing the game's path.
		auto config = sim.get_config();
		config.default_contact_mode = hop::contact_mode::speculative;
		sim.set_config(config);

		bsp = use_bsp;
		floor = std::make_shared<hop::solid<T, Q>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T {});
		hop::material<T> floor_mat;
		floor_mat.static_friction = num(1);
		floor_mat.dynamic_friction = num(1);
		floor->set_material(floor_mat);

		bool built = false;
		if constexpr (HAS_BSP) {
			if (bsp) {
				// A slab whose top face is exactly y = 0, authored in GoldSrc units.
				const double gs = FLOOR_HALF / SCALE;
				const double mins[3] = { -gs, -gs, -64 }, maxs[3] = { gs, gs, 0 };
				blob = bsp_blob::make_box_map(mins, maxs);
				auto tr = std::make_unique<HopBspTraceable<T, Q>>();
				tr->build(blob.data(), blob.size(), 0, (T)SCALE, hopbsp::BLOCK_SOLID);
				floor->add_shape(std::make_shared<hop::shape<T, Q>>(std::move(tr)));
				built = true;
			}
		}
		if (!built) {
			bsp = false;
			hop::aa_box<T> box;
			box.mins = vec(-FLOOR_HALF, -1, -FLOOR_HALF);
			box.maxs = vec(FLOOR_HALF, 0, FLOOR_HALF);
			floor->add_shape(std::make_shared<hop::shape<T, Q>>(box));
		}
		sim.add_solid(floor);
	}

	void spawn(bool capsules) {
		for (int i = 0; i < 6; ++i) {
			const GibSize &g = GIB_SIZES[i];
			Gib gib;
			gib.capsule = capsules;
			gib.half = vec(g.x * 0.5, g.y * 0.5, g.z * 0.5);

			auto s = std::make_shared<hop::solid<T, Q>>();
			if (capsules) {
				// Same length, rounded off: radius from the thinner cross-section, so a
				// bone stays a bone rather than becoming a sausage.
				const double r = std::fmax(0.5 * std::fmin(g.y, g.z), 0.006);
				const double hl = std::fmax(0.5 * g.x - r, 0.001);
				gib.radius = r;
				gib.half = vec(hl + r, r, r);
				s->add_shape(std::make_shared<hop::shape<T, Q>>(
					hop::capsule<T>(vec(-hl, 0, 0), vec(2 * hl, 0, 0), num(r))));
				s->set_inertia(capsule_inertia(hl, r, GIB_MASS));
			} else {
				hop::aa_box<T> b;
				b.mins.set(-gib.half.x, -gib.half.y, -gib.half.z);
				b.maxs.set(gib.half.x, gib.half.y, gib.half.z);
				s->add_shape(std::make_shared<hop::shape<T, Q>>(b));
				s->set_inertia(box_inertia(gib.half, GIB_MASS));
			}
			s->set_mass(num(GIB_MASS));
			hop::material<T> s_mat;
			s_mat.static_friction = num(1);
			s_mat.dynamic_friction = num(1);
			s_mat.restitution = T {};
			s->set_material(s_mat);
			s->set_position(vec(frand(-0.7f, 0.7f), 1.4 + 0.12 * i, frand(-0.7f, 0.7f)));
			s->set_velocity(vec(frand(-1.2f, 1.2f), 0, frand(-1.2f, 1.2f)));

			// A random attitude, and a tumble about an axis ACROSS the long axis — a
			// thrown stick turns end over end.
			hop::quat<Q> q;
			V axis = vec(frand(-1, 1), frand(-1, 1), frand(-1, 1));
			if (dbl(hop::length(axis)) < 1e-3) axis = vec(0, 1, 0);
			hop::mul(axis, num(1.0 / dbl(hop::length(axis))));
			hop::set_quat_from_axis_angle(q, hop::vec3_cast<Q>(axis), ex::num<Q>(frand(0, 6.28f)));
			s->set_orientation_from_quat(q);
			s->set_angular_velocity(ex::vec<Q>(frand(-4, 4), frand(6, 14), frand(-4, 4)));

			sim.add_solid(s);
			gib.solid = s;
			gib.color = capsules ? (Color){ 90, 150, 220, 255 } : (Color){ 220, 140, 70, 255 };
			gibs.push_back(gib);
		}
	}

	void step() {
		// hop-godot's angular-damp loop, guard included: skip the write once the body is
		// slower than the sleep threshold, or set_angular_velocity's activate() resets
		// the deactivation counter every step and nothing ever sleeps.
		for (auto &g : gibs) {
			if (!g.solid->rotates_dynamically()) continue;
			if (hop::length(g.solid->get_angular_velocity()) < hop::scalar_cast<Q>(sim.get_config().deactivate_speed))
				continue;
			hop::vec3<Q> w = g.solid->get_angular_velocity();
			hop::mul(w, ex::num<Q>(std::fmax(0.0, 1.0 - ANGULAR_DAMP * DT)));
			g.solid->set_angular_velocity(w);
		}

		sim.update(num(DT));

		for (size_t i = 0; i < gibs.size();) {
			gibs[i].age += DT;
			// Gone below the floor's edge counts as gone, so a gib that rolls off does
			// not stay in the list falling forever.
			if (gibs[i].age >= GIB_LIFETIME || dbl(gibs[i].solid->get_position().y) < -3.0) {
				sim.remove_solid(gibs[i].solid);
				gibs.erase(gibs.begin() + (long)i);
			} else {
				++i;
			}
		}
	}
};

// ---------------------------------------------------------------------------

// Headless proof that this demo reproduces the bug, for when you want the number
// rather than the picture. Drops one identical box from four attitudes on each floor
// and prints where it comes to rest.
static int selftest() {
	// Named for the feature the box is actually balanced on, which is the thing the
	// witness point has to get right. The two 90-degree cases are FACE rests — a
	// quarter turn just puts a different face down — so staying put is correct there,
	// and the interesting rows are the last two.
	struct Case { const char *name; double ax, ay, az; double angle; };
	const Case cases[] = {
		{ "flat face", 1, 0, 0, 0.0 },
		{ "end face   (Z 90)", 0, 0, 1, M_PI / 2 },
		{ "side face  (X 90)", 1, 0, 0, M_PI / 2 },
		{ "long edge  (X 45)", 1, 0, 0, M_PI / 4 },
		{ "corner (111 by 45)", 1, 1, 1, M_PI / 4 },
	};
	const int NCASES = (int)(sizeof cases / sizeof cases[0]);
	// The last two are balanced on an edge and on a corner. Nothing rests like that:
	// they have to fall onto a face, and whether they do is what the contact point
	// decides. The face rests above are the control — they must NOT move.
	const int FIRST_UNSTABLE = 3;
	const V half = vec(0.060, 0.012, 0.035);  // the bone, half-extents

	printf("Scalar: %s%s\n\n", ex::scalar_name<T, Q>(),
	       HAS_BSP ? "" : " (no BSP traceable in fixed point: BSP column is n/a)");
	printf("A box resting on each floor, from five attitudes.\n");
	printf("A real floor gives each face rest its own height; half-Y is %.4f, half-X %.4f.\n\n",
	       dbl(half.y), dbl(half.x));
	printf("%-20s %-22s %-22s\n", "dropped", "BSP hull", "aa_box");
	printf("%-20s %-22s %-22s\n", "", "rest y   tilt  slept", "rest y   tilt  slept");

	double rest[8][2] = {};
	double tilt[8][2] = {};
	bool slept[8][2] = {};
	for (int floor_kind = HAS_BSP ? 0 : 1; floor_kind < 2; ++floor_kind) {
		for (int c = 0; c < NCASES; ++c) {
			World w;
			w.build(/*use_bsp=*/floor_kind == 0);
			auto s = std::make_shared<hop::solid<T, Q>>();
			hop::aa_box<T> b;
			b.mins.set(-half.x, -half.y, -half.z);
			b.maxs.set(half.x, half.y, half.z);
			s->add_shape(std::make_shared<hop::shape<T, Q>>(b));
			s->set_mass(num(GIB_MASS));
			s->set_inertia(box_inertia(half, GIB_MASS));
			hop::material<T> s_mat;
			s_mat.static_friction = num(1);
			s_mat.dynamic_friction = num(1);
			s_mat.restitution = T {};
			s->set_material(s_mat);
			s->set_position(vec(0, 0.35, 0));
			hop::quat<Q> q;
			const Case & cs = cases[c];
			const double inv = 1.0 / std::sqrt(cs.ax * cs.ax + cs.ay * cs.ay + cs.az * cs.az);
			const V ax = vec(cs.ax * inv, cs.ay * inv, cs.az * inv);
			hop::set_quat_from_axis_angle(q, hop::vec3_cast<Q>(ax), ex::num<Q>(cs.angle));
			s->set_orientation_from_quat(q);
			w.sim.add_solid(s);
			for (int i = 0; i < 600; ++i) w.sim.update(num(DT));
			rest[c][floor_kind] = dbl(s->get_position().y);
			slept[c][floor_kind] = !s->active();
			// How far the body's own Y axis ended up from world up: 0 deg means it is
			// lying flat, 90 means it is standing on a side.
			const hop::mat3<Q> &R = s->get_orientation();
			const double uy = dbl(R.at(1, 1));
			tilt[c][floor_kind] = std::acos(std::fmax(-1.0, std::fmin(1.0, std::fabs(uy)))) * 180.0 / M_PI;
		}
	}
	for (int c = 0; c < NCASES; ++c) {
		if (HAS_BSP)
			printf("%-20s %-8.4f %-5.0f %-7s ", cases[c].name, rest[c][0], tilt[c][0],
			       slept[c][0] ? "yes" : "no");
		else
			printf("%-20s %-22s ", cases[c].name, "n/a");
		printf("%-8.4f %-5.0f %-7s\n", rest[c][1], tilt[c][1], slept[c][1] ? "yes" : "no");
	}

	// Two independent questions, so two numbers.
	//
	// SPREAD, over the face rests: does the trace see the shape TURN? A real floor
	// gives each attitude its own height. One height for all of them means the
	// expansion is reading the unrotated bounding box.
	double spread_bsp = 0, spread_box = 0;
	for (int c = 1; c < FIRST_UNSTABLE; ++c) {
		spread_bsp = std::fmax(spread_bsp, std::fabs(rest[c][0] - rest[0][0]));
		spread_box = std::fmax(spread_box, std::fabs(rest[c][1] - rest[0][1]));
	}
	// TILT, over the edge and corner rests only: does the contact point have an arm to
	// tip with? The face rests are excluded because staying put is right for them.
	double worst_tilt_bsp = 0, worst_tilt_box = 0;
	for (int c = FIRST_UNSTABLE; c < NCASES; ++c) {
		worst_tilt_bsp = std::fmax(worst_tilt_bsp, tilt[c][0]);
		worst_tilt_box = std::fmax(worst_tilt_box, tilt[c][1]);
	}
	if (!HAS_BSP) {
		printf("\nheight spread, face rests:       box %.4f\n", spread_box);
		printf("worst tilt left, edge + corner:  box %.0f deg\n", worst_tilt_box);
		printf("\nThe BSP comparison this demo is about needs a floating-point scalar.\n");
		return 0;
	}
	printf("\nheight spread, face rests:       BSP %.4f   box %.4f\n", spread_bsp, spread_box);
	printf("worst tilt left, edge + corner:  BSP %.0f deg   box %.0f deg\n",
	       worst_tilt_bsp, worst_tilt_box);
	printf("\n%s\n", spread_bsp < 1e-4
		? "REGRESSED (expansion). BSP gives ONE height for every attitude, so the trace is\n"
		  "not seeing the shape turn and half-Y is the downward reach whatever the tilt."
		: "Heights track the attitude: each face rest sits at how far the TURNED box\n"
		  "reaches downward, so the hull expansion is oriented.");
	printf("\n%s\n", worst_tilt_bsp > 15.0
		? "REGRESSED (contact point). A box is still balanced on an edge or a corner. The\n"
		  "witness has no arm across the surface, so the impulse holding the box up cannot\n"
		  "turn it, and nothing makes it fall onto a face."
		: "Edge and corner rests fall onto a face: the witness is the box feature that\n"
		  "actually touches, so it has an arm to tip with. Face rests keep the centre —\n"
		  "that is the tie in box_support_point, and it is what stops a flat landing from\n"
		  "torquing itself.");
	printf("\nThe aa_box column is orientation-AWARE, which is the point of the comparison.\n"
	       "Its absolute numbers are honest now that the two speculative box-vs-box defects\n"
	       "are fixed (#85, the shock pass solving at the wrong effective mass, and #86, the\n"
	       "lever arm fabricated from a face centre), but the signal here is still the\n"
	       "spread rather than the value: it is the BSP column this demo is about.\n");
	return 0;
}

static int run_view() {
	const int W = 1280, H = 720;
	InitWindow(W, H, "hop — gibs on a BSP floor vs a box floor");
	SetTargetFPS(60);

	World world;
	world.build(/*use_bsp=*/true);

	bool paused = false;
	bool show_trace_view = true;

	Camera3D cam = { 0 };
	cam.position = (Vector3){ 2.6f, 1.5f, 2.6f };
	cam.target = (Vector3){ 0.0f, 0.15f, 0.0f };
	cam.up = (Vector3){ 0.0f, 1.0f, 0.0f };
	cam.fovy = 45.0f;
	cam.projection = CAMERA_PERSPECTIVE;

	while (!WindowShouldClose()) {
		Button b_floor { { 16, 52, 190, 34 }, world.bsp ? "Floor: BSP HULL" : "Floor: AA BOX" };
		Button b_boxes { { 16, 94, 190, 34 }, "1  Spawn 6 boxes" };
		Button b_caps  { { 16, 132, 190, 34 }, "2  Spawn 6 capsules" };
		Button b_clear { { 16, 170, 190, 34 }, "C  Clear" };

		if (IsKeyPressed(KEY_SPACE)) paused = !paused;
		if (IsKeyPressed(KEY_G)) show_trace_view = !show_trace_view;

		// The third-person camera steals the mouse to look with, so leave it alone while
		// the pointer is over the button panel.
		const bool over_ui = GetMouseX() < 230 && GetMouseY() < 230;
		if (!over_ui) UpdateCamera(&cam, CAMERA_THIRD_PERSON);

		if (!paused) world.step();

		BeginDrawing();
		ClearBackground((Color){ 24, 26, 30, 255 });

		BeginMode3D(cam);
		// The floor, drawn the same either way — the difference is what it collides as.
		DrawCubeV((Vector3){ 0, -0.5f, 0 },
		          (Vector3){ (float)(2 * FLOOR_HALF), 1.0f, (float)(2 * FLOOR_HALF) },
		          world.bsp ? (Color){ 46, 58, 46, 255 } : (Color){ 44, 48, 62, 255 });
		DrawGrid(24, 0.5f);

		for (const Gib &g : world.gibs) {
			const V p = g.solid->get_position();
			const hop::mat3<Q> &R = g.solid->get_orientation();
			const Color c = g.solid->active() ? g.color
			                                  : (Color){ 130, 130, 130, 255 };

			if (g.capsule) {
				// Endpoints of the spine, turned with the body.
				V ax = hop::vec3_cast<T>(hop::vec3<Q>(R.at(0, 0), R.at(1, 0), R.at(2, 0)));  // body +x in world
				const double hl = dbl(g.half.x) - g.radius;
				V a = p, bb = p;
				V d = ax; hop::mul(d, num(hl));
				hop::sub(a, d);
				hop::add(bb, d);
				DrawCapsule(rl(a), rl(bb), (float)g.radius, 12, 6, c);
				DrawCapsuleWires(rl(a), rl(bb), (float)g.radius, 12, 6, Fade(BLACK, 0.35f));
			} else {
				rlPushMatrix();
				const Matrix m = to_matrix(R, p);
				rlMultMatrixf(MatrixToFloat(m));
				DrawCubeV((Vector3){ 0, 0, 0 },
				          (Vector3){ (float)(2 * dbl(g.half.x)), (float)(2 * dbl(g.half.y)), (float)(2 * dbl(g.half.z)) }, c);
				DrawCubeWiresV((Vector3){ 0, 0, 0 },
				               (Vector3){ (float)(2 * dbl(g.half.x)), (float)(2 * dbl(g.half.y)), (float)(2 * dbl(g.half.z)) },
				               Fade(BLACK, 0.35f));
				rlPopMatrix();
			}

			if (show_trace_view && world.bsp) {
				// The box the trace expands the hull by: the local bound, TURNED with
				// the body. On a box gib it now coincides with the shape itself, which
				// is the point — it used to sit there axis-aligned while the gib rolled
				// inside it. On a capsule it is the circumscribing box, the closest a
				// plane expansion can come to a rounded shape.
				const hop::aa_box<T> &lb = g.solid->get_local_bound();
				const Vector3 size = { (float)dbl(lb.maxs.x - lb.mins.x), (float)dbl(lb.maxs.y - lb.mins.y),
				                       (float)dbl(lb.maxs.z - lb.mins.z) };
				rlPushMatrix();
				rlMultMatrixf(MatrixToFloat(to_matrix(R, p)));
				DrawCubeWiresV((Vector3){ 0, 0, 0 }, size, (Color){ 200, 200, 205, 190 });
				rlPopMatrix();

				// And the contact patch it reported. Every point of every manifold, not
				// one witness per partner — seeing the whole patch is the point of it.
				for (int t = 0; t < g.solid->get_touch_count(); ++t) {
					const auto &tc = g.solid->get_touch(t);
					for (int q = 0; q < tc.point_count; ++q)
						DrawSphere(rl(tc.points[q].impact), 0.012f, (Color){ 230, 60, 60, 255 });
				}
			}
		}
		EndMode3D();

		// --- HUD ---
		DrawRectangle(0, 0, 420, 232, Fade(BLACK, 0.55f));
		DrawText(TextFormat("gibs on a BSP floor vs a box floor  [%s]", ex::scalar_name<T, Q>()), 16, 16, 20, RAYWHITE);

		if (button(b_floor)) world.build(!world.bsp);
		if (button(b_boxes)) world.spawn(false);
		if (button(b_caps)) world.spawn(true);
		if (button(b_clear)) world.build(world.bsp);
		if (IsKeyPressed(KEY_F)) world.build(!world.bsp);
		if (IsKeyPressed(KEY_ONE)) world.spawn(false);
		if (IsKeyPressed(KEY_TWO)) world.spawn(true);
		if (IsKeyPressed(KEY_C)) world.build(world.bsp);

		char line[192];
		snprintf(line, sizeof line, "gibs: %d      %s", (int)world.gibs.size(),
		         paused ? "PAUSED (space)" : "");
		DrawText(line, 220, 60, 16, (Color){ 190, 190, 200, 255 });
		DrawText(show_trace_view ? "G: trace view ON" : "G: trace view OFF", 220, 82, 16,
		         (Color){ 190, 190, 200, 255 });
		DrawText("drag to look, WASD to move", 220, 104, 16, (Color){ 130, 130, 140, 255 });

		const int y0 = 244;
		if (world.bsp) {
			DrawRectangle(0, y0 - 8, 420, 108, Fade(BLACK, 0.45f));
			DrawText("Grey wire = the box the trace expands by.", 16, y0, 16, (Color){ 225, 225, 230, 255 });
			DrawText("It TURNS with the body now, so on-end and", 16, y0 + 20, 16, (Color){ 170, 200, 170, 255 });
			DrawText("flat rest at their own half-extents.", 16, y0 + 40, 16, (Color){ 170, 200, 170, 255 });
			DrawText("Red dot = the box feature that touches:", 16, y0 + 60, 16, (Color){ 170, 200, 170, 255 });
			DrawText("corner, edge midpoint, or face centre.", 16, y0 + 80, 16, (Color){ 170, 200, 170, 255 });
		} else {
			DrawRectangle(0, y0 - 8, 420, 48, Fade(BLACK, 0.45f));
			DrawText("Box floor: real shape, real contacts.", 16, y0, 16, (Color){ 225, 225, 230, 255 });
			DrawText("Debris beds down on a face. Compare (F).", 16, y0 + 20, 16, (Color){ 190, 190, 200, 255 });
		}

		// Resting height is the tell: against the BSP hull every attitude reports the
		// same number, because the trace only ever reads half the unrotated Y extent.
		int shown = 0;
		for (const Gib &g : world.gibs) {
			if (g.solid->active() || shown >= 6) continue;
			// What the gib SHOULD rest at: how far its turned box reaches downward,
			// which is the same support sum the trace now does. Lying flat this is
			// half-Y; on end it is half-X. It used to be half-Y whatever the attitude.
			const hop::aa_box<T> &lb = g.solid->get_local_bound();
			const hop::mat3<Q> &Rg = g.solid->get_orientation();
			const double lh[3] = { 0.5 * dbl(lb.maxs.x - lb.mins.x),
			                       0.5 * dbl(lb.maxs.y - lb.mins.y),
			                       0.5 * dbl(lb.maxs.z - lb.mins.z) };
			double expect = 0;
			for (int j = 0; j < 3; ++j) {
				const double d = dbl(Rg.at(1, j));  // world up . body axis j
				expect += (d < 0 ? -d : d) * lh[j];
			}
			snprintf(line, sizeof line, "%-6s rest y %6.4f   reach %6.4f",
			         GIB_SIZES[shown].name, dbl(g.solid->get_position().y), expect);
			DrawText(line, 16, H - 130 + shown * 18, 15, (Color){ 170, 200, 170, 255 });
			++shown;
		}
		if (shown > 0)
			DrawText("settled gibs:", 16, H - 152, 15, (Color){ 225, 225, 230, 255 });

		DrawFPS(W - 90, 12);
		EndDrawing();
	}

	CloseWindow();
	return 0;
}
}; // struct demo

int main(int argc, char **argv) {
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv, ex::scalar_kind::double_);
	bool selftest = false;
	for (int i = 1; i < argc; ++i)
		if (strcmp(argv[i], "--selftest") == 0) selftest = true;
	return ex::with_scalars(kind, [&](auto tag, auto qtag) {
		using D = demo<typename decltype(tag)::type, typename decltype(qtag)::type>;
		return selftest ? D::selftest() : D::run_view();
	});
}
