// Bodies dropped on a HeightMapShape3D-style heightfield rest on it, and rays down onto it hit it.
//
// A box sweep used to report an overlap as a zero-depth touch, so once a box sank past
// the contact margin nothing pushed it back and the manifold's corner probes, starting
// inside the ground, found nothing: the box sank a little more every tick and fell
// through. And against an unturned grid a turned box was sized as an axis-aligned one.
// Sloped ground showed both; a flat grid hid them. Each case here drops a body on a
// plane-shaped grid, turned 180° about Y or not, and checks it never sinks into it.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include <hop/hop.h>
#include <hop/traceables/heightfield_traceable.h>

static const double pi = 3.14159265358979323846;  // MSVC has no M_PI

using T = double;
using V = hop::vec3<T>;

static const int N = 65;
static const T CELL = 1.6;

static V vec(T x, T y, T z) { V v; v.x = x; v.y = y; v.z = z; return v; }

// World ground height: a plane through the origin.
struct Slope { T sx, sz; T at(T x, T z) const { return sx * x + sz * z; } };

static std::unique_ptr<hop::heightfield_traceable<T>> make_field(const Slope & s, bool turned) {
	std::vector<float> h(N * N);
	const T half = (N - 1) * 0.5;
	for (int j = 0; j < N; ++j)
		for (int i = 0; i < N; ++i) {
			T x = (i - half) * CELL, z = (j - half) * CELL;
			// Turned 180° about Y, grid-local (x, z) lies at world (-x, -z).
			h[j * N + i] = (float)(turned ? s.at(-x, -z) : s.at(x, z));
		}
	auto f = std::make_unique<hop::heightfield_traceable<T>>();
	f->build(N, N, h.data(), vec(CELL, 1, CELL), V());
	return f;
}

struct Drop { T lowest; T final_height; };

// Drops a body (a sphere of radius hy, or a box of half-extents hx,hy,hz turned by
// `yaw`) from 1 above the ground at the origin; returns its centre's lowest height over
// the ground below it, and its height once it has come to rest, while it is still over
// the grid. Dead drops, no bounce: at the default restitution a box landing on a corner
// tumbles down the slope for seconds, or all the way off it, and which one swings on any
// change to the solver. Sinking is what is under test, so the rest height is read when it
// rests rather than at a fixed tick.
static Drop drop(const Slope & s, bool turned, bool box, T hx, T hy, T hz, T yaw) {
	hop::simulator<T> sim;
	auto config = sim.get_config();
	config.gravity = vec(0, -20, 0);
	config.default_contact_mode = hop::contact_mode::speculative;
	sim.set_config(config);
	auto world = std::make_shared<hop::solid<T>>();
	world->set_infinite_mass();
	world->set_coefficient_of_gravity(T {});
	hop::material<T> world_mat;
	world_mat.restitution = T {};
	world->set_material(world_mat);
	world->add_shape(std::make_shared<hop::shape<T>>(make_field(s, turned)));
	if (turned)
		world->set_orientation(hop::mat3<T>(-1, 0, 0, 0, 1, 0, 0, 0, -1));
	sim.add_solid(world);
	world->set_collision_scope(1);
	world->set_collide_with_scope(0);

	auto body = std::make_shared<hop::solid<T>>();
	if (box) {
		hop::aa_box<T> b;
		b.mins = vec(-hx, -hy, -hz);
		b.maxs = vec(hx, hy, hz);
		body->add_shape(std::make_shared<hop::shape<T>>(b));
	} else {
		body->add_shape(std::make_shared<hop::shape<T>>(hop::sphere<T>(V(), hy)));
	}
	// Unit mass, and the solid's own inertia: hop-godot derives it from the shape the same way.
	body->set_mass((T)1);
	hop::material<T> body_mat;
	body_mat.restitution = T {};
	body->set_material(body_mat);
	if (box)
		body->set_inertia(vec((hy * hy + hz * hz) / 3, (hx * hx + hz * hz) / 3, (hx * hx + hy * hy) / 3));
	else
		body->set_inertia(vec(hy * hy * 0.4, hy * hy * 0.4, hy * hy * 0.4));
	const T c = std::cos(yaw), sn = std::sin(yaw);
	body->set_orientation(hop::mat3<T>(c, 0, sn, 0, 1, 0, -sn, 0, c));
	body->set_position(vec(0, s.at(0, 0) + 1, 0));
	sim.add_solid(body);
	body->set_contact_mode(hop::contact_mode::speculative);
	body->set_collision_scope(0);
	body->set_collide_with_scope(1);

	Drop d {1e9, 0};
	const T edge = (N - 1) * 0.5 * CELL - 3;
	int still = 0;
	for (int i = 0; i < 900 && still < 30; ++i) {
		sim.update((T)(1.0 / 60.0));
		V p = body->get_position();
		if (std::fabs(p.x) > edge || std::fabs(p.z) > edge)
			break;  // slid off the grid's edge: past here there is no ground to check
		d.final_height = p.y - s.at(p.x, p.z);
		if (d.final_height < d.lowest)
			d.lowest = d.final_height;
		const bool resting = hop::length(body->get_velocity()) < 0.05 && hop::length(body->get_angular_velocity()) < 0.1;
		still = resting ? still + 1 : 0;
	}
	return d;
}

// A ray straight down exactly on a grid line (or through a grid point) lies on the edge of the
// cells either side. The DDA visits one of them, and rounding put the ray a hair outside the
// triangle there: the ray fell through the ground. As a game sets one up: float, the grid turned
// 180° about Y and lifted, heights stretched, rays from high above. On a grid of `n` points a side,
// out to its edges: the further out, the more of a cell a float's rounding is. `aside` is how far the
// grid is off the lines, as rounding leaves one that an importer centred.
template <typename S>
static int vertical_ray_misses(int n, bool turned, S aside) {
	using W = hop::vec3<S>;
	auto v = [](S x, S y, S z) { W w; w.x = x; w.y = y; w.z = z; return w; };
	const int out = n / 2 - 1;
	const S cell = S(0.4);
	std::vector<float> h(n * n);
	for (int k = 0; k < n * n; ++k)
		h[k] = 0.4f * std::sin(0.37f * (float)(k % n)) * std::cos(0.23f * (float)(k / n));
	auto f = std::make_unique<hop::heightfield_traceable<S>>();
	f->build(n, n, h.data(), v(cell, S(3.8), cell), W());
	hop::simulator<S> sim;
	auto ground = std::make_shared<hop::solid<S>>();
	ground->set_infinite_mass();
	ground->add_shape(std::make_shared<hop::shape<S>>(std::move(f)));
	if (turned)
		ground->set_orientation(hop::mat3<S>(-1, 0, 0, 0, 1, 0, 0, 0, -1));
	ground->set_position(v(aside, S(2.8), aside));
	sim.add_solid(ground);
	int misses = 0;
	for (int i = -out; i <= out; ++i)
		for (int kind = 0; kind < 3; ++kind) {
			// On a line of constant x, of constant z, or through a grid point.
			// Where a game has it, rounded once, which is not always where the grid's own sum puts it.
			S x = S(i * 0.4 + (kind == 1 ? 0.137 : 0.0));
			S z = S((i * 7) % out * 0.4 + (kind == 0 ? 0.071 : 0.0));
			hop::segment<S> seg;
			seg.set_start_end(v(x, S(30), z), v(x, S(-50), z));
			hop::collision<S> r;
			sim.test_segment(r, seg, ground.get());
			if (!(r.time < hop::scalar_traits<S>::one()))
				++misses;
		}
	return misses;
}

// The same from far off, square to a tilted grid: where the ray starts is far out along the world's axes
// and at the middle of the grid's own, so only the height there tells how much was rounded.
static int square_ray_misses(int n, double tilt_x, double tilt_z, double away) {
	using S = float;
	using W = hop::vec3<S>;
	auto v = [](double x, double y, double z) { W w; w.x = (S)x; w.y = (S)y; w.z = (S)z; return w; };
	const double cell = 0.4;
	std::vector<float> h(n * n, 0.0f);
	auto f = std::make_unique<hop::heightfield_traceable<S>>();
	f->build(n, n, h.data(), v(cell, 1, cell), W());
	const double cx = std::cos(tilt_x), sx = std::sin(tilt_x), cz = std::cos(tilt_z), sz = std::sin(tilt_z);
	const double m[9] = {cz, -sz * cx, sz * sx, sz, cz * cx, -cz * sx, 0, sx, cx};
	hop::simulator<S> sim;
	auto ground = std::make_shared<hop::solid<S>>();
	ground->set_infinite_mass();
	ground->add_shape(std::make_shared<hop::shape<S>>(std::move(f)));
	ground->set_orientation(hop::mat3<S>((S)m[0], (S)m[1], (S)m[2], (S)m[3], (S)m[4], (S)m[5], (S)m[6], (S)m[7], (S)m[8]));
	sim.add_solid(ground);
	int misses = 0;
	const int out = n / 2 - 1;
	for (int i = -out; i <= out; ++i)
		for (int kind = 0; kind < 3; ++kind) {
			const double x = i * cell + (kind == 1 ? 0.137 : 0.0);
			const double z = (i * 7) % out * cell + (kind == 0 ? 0.071 : 0.0);
			auto at = [&](double up) {
				return v(m[0] * x + m[1] * up + m[2] * z, m[3] * x + m[4] * up + m[5] * z, m[6] * x + m[7] * up + m[8] * z);
			};
			hop::segment<S> seg;
			seg.set_start_end(at(away), at(-50));
			hop::collision<S> r;
			sim.test_segment(r, seg, ground.get());
			if (!(r.time < hop::scalar_traits<S>::one()))
				++misses;
		}
	return misses;
}

// The ground is solid below: a thin plate in it is pushed up, though the shorter way out is
// down. One wholly below it, coming up, is still stopped.
static bool plate_is_pushed_up() {
	auto field = make_field({ 0.2, 0.1 }, false);
	const V up = vec(-0.2, 1, -0.1);
	bool ok = true;
	for (T sunk : { 0.0, 0.004, 0.008 }) {
		hop::solid<T> plate;
		plate.add_shape(std::make_shared<hop::shape<T>>(hop::aa_box<T>(vec(-0.4, -0.01, -0.07), vec(0.4, 0.01, 0.07))));
		hop::segment<T> still;
		still.origin = vec(0.3, 0.09 - sunk, 0.3);  // over the ground, 0.2 * 0.3 + 0.1 * 0.3, by -sunk
		hop::collision<T> hits[4];
		const int n = field->trace_solid(hits, 4, &plate, V(), hop::mat3<T>(), still, 0.008, hop::default_trace_query);
		for (int k = 0; k < n; ++k)
			if (hop::dot(hits[k].normal, up) < 0) {
				printf("  FAILED: a plate %.0f mm into the ground is pushed down out of it\n", sunk * 1000);
				ok = false;
			}
		ok = ok && n > 0;
	}
	hop::solid<T> box;
	box.add_shape(std::make_shared<hop::shape<T>>(hop::aa_box<T>(vec(-0.1, -0.1, -0.1), vec(0.1, 0.1, 0.1))));
	hop::segment<T> rising;
	rising.origin = vec(0, -1, 0);
	rising.direction = vec(0, 2, 0);
	hop::collision<T> hit[1];
	if (field->trace_solid(hit, 1, &box, V(), hop::mat3<T>(), rising, 0, hop::default_trace_query) != 1 || hit[0].normal.y > 0) {
		printf("  FAILED: a box rising from below is not stopped at the ground\n");
		ok = false;
	}
	return ok;
}

int main() {
	printf("test_heightfield_traceable:\n");
	const Slope slopes[] = {{0, 0}, {0.36, 0}, {0, 0.36}, {0.2, 0.3}};
	const char * names[] = {"sphere", "cube", "plank"};
	int cases = 0;
	for (bool turned : {false, true})
		for (const Slope & s : slopes)
			for (T yaw : {0.0, 0.5, pi / 2})
				for (int shape = 0; shape < 3; ++shape) {
					// A plank is longer than a cell: 5 x 0.5 x 1.5.
					const T hx = shape == 2 ? 2.5 : 0.5, hy = shape == 2 ? 0.25 : 0.5,
					        hz = shape == 2 ? 0.75 : 0.5;
					Drop d = drop(s, turned, shape > 0, hx, hy, hz, yaw);
					if (d.lowest < hy * 0.5 || d.final_height < hy * 0.9 || d.final_height > hy * 2)
						printf("  FAIL turned=%d slope=(%.2f,%.2f) yaw=%.2f %s: lowest %.3f final %.3f\n", turned,
						       s.sx, s.sz, yaw, names[shape], d.lowest, d.final_height);
					// Never more than half its depth into the ground, even landing on a corner...
					assert(d.lowest >= hy * 0.5);
					// ...and it comes to rest on it, not in it or held above it.
					assert(d.final_height >= hy * 0.9 && d.final_height <= hy * 2);
					++cases;
				}
	printf("  %d drops rest on the grid\n", cases);
	int fell = 0;
	for (int n : {129, 509, 1025})
		for (bool turned : {false, true})
			for (double aside : {-0.000003, 0.0, 0.00000304}) {
				int f = vertical_ray_misses<float>(n, turned, (float)aside), d = vertical_ray_misses<double>(n, turned, aside);
				if (f || d)
					printf("  FAIL n=%d turned=%d aside=%g: vertical rays on grid lines fell through: %d float, %d double\n", n, turned, aside, f, d);
				fell += f + d;
			}
	for (int n : {17, 65, 129})
		for (double tilt : {0.2, 0.5, 0.8})
			for (double away : {100.0, 300.0, 1000.0})
				if (int f = square_ray_misses(n, tilt, 0.6 * tilt, away)) {
					printf("  FAIL n=%d tilt=%g: rays from %g square to the grid fell through: %d\n", n, tilt, away, f);
					fell += f;
				}
	assert(fell == 0);
	printf("  vertical rays on grid lines and points hit it\n");
	const bool pushed_up = plate_is_pushed_up();
	assert(pushed_up);
	(void)pushed_up;
	printf("  a thin plate in the ground is pushed up, and a box from below is stopped\n");
	printf("ALL PASSED\n");
	return 0;
}
