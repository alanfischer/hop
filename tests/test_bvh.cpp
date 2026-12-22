#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
#include <set>
#include <hop/hop.h>

using namespace hop;

// ============================================================
// BVH tests
// ============================================================

template <typename T>
static void test_bvh_empty() {
	bvh<T, int> tree;
	assert(tree.empty());
	assert(tree.size() == 0);

	// Queries on empty tree should not crash
	int count = 0;
	tree.query_aabb(aa_box<T>(vec3<T>{}, vec3<T>(scalar_traits<T>::one(), scalar_traits<T>::one(), scalar_traits<T>::one())),
		[&](int) { count++; });
	assert(count == 0);

	tree.query_ray(vec3<T>{}, vec3<T>(scalar_traits<T>::one(), T{}, T{}),
		[&](int, T &) { count++; });
	assert(count == 0);

	printf("  bvh empty: OK\n");
}

template <typename T>
static void test_bvh_single_item() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	std::vector<std::pair<aa_box<T>, int>> entries;
	entries.push_back({aa_box<T>(vec3<T>(T{}, T{}, T{}), vec3<T>(tr::one(), tr::one(), tr::one())), 42});
	tree.build(entries);

	assert(!tree.empty());
	assert(tree.size() == 1);

	// Query that overlaps
	int found = -1;
	tree.query_aabb(aa_box<T>(vec3<T>(tr::half(), tr::half(), tr::half()),
	                          vec3<T>(tr::two(), tr::two(), tr::two())),
		[&](int item) { found = item; });
	assert(found == 42);

	// Query that misses
	found = -1;
	tree.query_aabb(aa_box<T>(vec3<T>(tr::from_int(5), tr::from_int(5), tr::from_int(5)),
	                          vec3<T>(tr::from_int(6), tr::from_int(6), tr::from_int(6))),
		[&](int item) { found = item; });
	assert(found == -1);

	printf("  bvh single item: OK\n");
}

template <typename T>
static void test_bvh_many_items() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	// Create a 10x10x1 grid of boxes
	std::vector<std::pair<aa_box<T>, int>> entries;
	for (int x = 0; x < 10; x++) {
		for (int y = 0; y < 10; y++) {
			T fx = tr::from_int(x);
			T fy = tr::from_int(y);
			T one = tr::one();
			aa_box<T> box(vec3<T>(fx, fy, T{}), vec3<T>(fx + one, fy + one, one));
			entries.push_back({box, x * 10 + y});
		}
	}
	tree.build(entries);

	assert(!tree.empty());

	// Query a small region — should find only nearby items
	std::set<int> found;
	aa_box<T> query(vec3<T>(tr::half(), tr::half(), T{}),
	                vec3<T>(tr::one() + tr::half(), tr::one() + tr::half(), tr::one()));
	tree.query_aabb(query, [&](int item) { found.insert(item); });

	// Should find items at (0,0), (0,1), (1,0), (1,1) = indices 0, 1, 10, 11
	assert(found.count(0) == 1);   // (0,0)
	assert(found.count(1) == 1);   // (0,1)
	assert(found.count(10) == 1);  // (1,0)
	assert(found.count(11) == 1);  // (1,1)
	assert(found.size() == 4);

	// Query far away — should find nothing
	found.clear();
	aa_box<T> far_query(vec3<T>(tr::from_int(20), tr::from_int(20), T{}),
	                    vec3<T>(tr::from_int(21), tr::from_int(21), tr::one()));
	tree.query_aabb(far_query, [&](int item) { found.insert(item); });
	assert(found.empty());

	printf("  bvh many items: OK\n");
}

template <typename T>
static void test_bvh_ray_query() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	// Three boxes along the X axis at x=1, x=5, x=10
	std::vector<std::pair<aa_box<T>, int>> entries;
	T half = tr::half();
	for (int i : {1, 5, 10}) {
		T cx = tr::from_int(i);
		aa_box<T> box(vec3<T>(cx - half, -half, -half), vec3<T>(cx + half, half, half));
		entries.push_back({box, i});
	}
	tree.build(entries);

	// Ray along +X from origin
	int first_hit = -1;
	tree.query_ray(vec3<T>{}, vec3<T>(tr::from_int(20), T{}, T{}),
		[&](int item, T & best_t) {
			// Simple: the closest box center gives earliest hit
			// We just record the first item the BVH visits that could be hit
			T t = tr::from_int(item) / tr::from_int(20); // approximate parametric time
			if (t < best_t) {
				best_t = t;
				first_hit = item;
			}
		});
	assert(first_hit == 1); // closest box at x=1

	printf("  bvh ray query: OK\n");
}

// Regression: zero-direction axes must not be treated as "ray hits everything".
// Under a sentinel 1/0 ≈ big, fixed16 multiplied through (mins - origin) × big
// overflows int32 silently and produces garbage t-ranges. The slab test must
// fall back to a containment check on the zero-direction axis instead.
template <typename T>
static void test_bvh_ray_query_parallel_axis() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	// Two boxes well-separated on X. A ray parallel to Y starting past both
	// on X must miss both, not hit them through overflow garbage.
	std::vector<std::pair<aa_box<T>, int>> entries;
	T half = tr::half();
	for (int i : {0, 1}) {
		T cx = tr::from_int(i * 2);  // x=0 and x=2
		aa_box<T> box(vec3<T>(cx - half, -half, -half), vec3<T>(cx + half, half, half));
		entries.push_back({box, i});
	}
	tree.build(entries);

	int hits = 0;
	// Ray starts at x=10 (far outside both boxes) and moves in +Y only.
	// Direction has zero x and z components.
	tree.query_ray(vec3<T>(tr::from_int(10), T{}, T{}), vec3<T>(T{}, tr::from_int(5), T{}),
		[&](int, T &) { hits++; });
	assert(hits == 0);

	// Same origin and a zero-direction-on-x ray that does pass through the
	// box at x=2 should NOT hit it either (x=10 is still outside the x slab).
	hits = 0;
	tree.query_ray(vec3<T>(tr::from_int(10), T{}, T{}), vec3<T>(T{}, T{}, tr::from_int(5)),
		[&](int, T &) { hits++; });
	assert(hits == 0);

	// Control: ray parallel to Y starting inside the x slab of the x=0 box
	// MUST hit it (and only it).
	hits = 0;
	int last = -1;
	tree.query_ray(vec3<T>(T{}, -tr::from_int(5), T{}), vec3<T>(T{}, tr::from_int(20), T{}),
		[&](int item, T & best_t) { hits++; last = item; best_t = tr::one(); });
	assert(hits == 1);
	assert(last == 0);

	printf("  bvh ray query parallel axis: OK\n");
}

// ============================================================
// BVH Manager tests
// ============================================================

template <typename T>
static void test_bvh_manager_basic() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>{}; sim->set_config(cfg); }

	bvh_manager<T> mgr;
	sim->set_manager(&mgr);

	// Create 3 static solids spread along X
	std::vector<std::shared_ptr<solid<T>>> solids;
	for (int i = 0; i < 3; i++) {
		auto s = std::make_shared<solid<T>>();
		s->set_infinite_mass();
		T x = tr::from_int(i * 10);
		s->set_position(vec3<T>(x, T{}, T{}));
		auto sh = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
		s->add_shape(sh);
		sim->add_solid(s);
		solids.push_back(s);
	}

	assert(mgr.get_static_count() == 3);
	assert(mgr.get_dynamic_count() == 0);

	// Query around first solid
	solid<T> * found[10];
	int count = sim->find_solids_in_aa_box(
		aa_box<T>(vec3<T>(-tr::two(), -tr::two(), -tr::two()),
		          vec3<T>(tr::two(), tr::two(), tr::two())),
		found, 10);
	assert(count == 1);
	assert(found[0] == solids[0].get());

	// Query that encompasses all
	count = sim->find_solids_in_aa_box(
		aa_box<T>(vec3<T>(-tr::two(), -tr::two(), -tr::two()),
		          vec3<T>(tr::from_int(22), tr::two(), tr::two())),
		found, 10);
	assert(count == 3);

	printf("  bvh_manager basic: OK\n");
}

template <typename T>
static void test_bvh_manager_mixed() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>{}; sim->set_config(cfg); }

	bvh_manager<T> mgr;
	sim->set_manager(&mgr);

	// One static solid at origin
	auto stat = std::make_shared<solid<T>>();
	stat->set_infinite_mass();
	stat->set_position(vec3<T>{});
	auto sh1 = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
	stat->add_shape(sh1);
	sim->add_solid(stat);

	// One dynamic solid at x=5
	auto dyn = std::make_shared<solid<T>>();
	dyn->set_mass(tr::one());
	dyn->set_position(vec3<T>(tr::from_int(5), T{}, T{}));
	auto sh2 = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
	dyn->add_shape(sh2);
	sim->add_solid(dyn);

	assert(mgr.get_static_count() == 1);
	assert(mgr.get_dynamic_count() == 1);

	// Query that finds both
	solid<T> * found[10];
	int count = sim->find_solids_in_aa_box(
		aa_box<T>(vec3<T>(-tr::two(), -tr::two(), -tr::two()),
		          vec3<T>(tr::from_int(7), tr::two(), tr::two())),
		found, 10);
	assert(count == 2);

	// Query that finds only the static
	count = sim->find_solids_in_aa_box(
		aa_box<T>(vec3<T>(-tr::two(), -tr::two(), -tr::two()),
		          vec3<T>(tr::two(), tr::two(), tr::two())),
		found, 10);
	assert(count == 1);
	assert(found[0] == stat.get());

	// Query that finds only the dynamic
	count = sim->find_solids_in_aa_box(
		aa_box<T>(vec3<T>(tr::from_int(4), -tr::two(), -tr::two()),
		          vec3<T>(tr::from_int(7), tr::two(), tr::two())),
		found, 10);
	assert(count == 1);
	assert(found[0] == dyn.get());

	printf("  bvh_manager mixed static+dynamic: OK\n");
}

template <typename T>
static void test_bvh_manager_remove() {
	using tr = scalar_traits<T>;

	bvh_manager<T> mgr;

	auto s1 = std::make_shared<solid<T>>();
	s1->set_infinite_mass();
	s1->set_position(vec3<T>{});
	auto sh = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
	s1->add_shape(sh);

	mgr.add_solid(s1.get(), true);
	assert(mgr.get_static_count() == 1);

	mgr.remove_solid(s1.get());
	assert(mgr.get_static_count() == 0);

	// Query should find nothing after removal
	mgr.rebuild();
	solid<T> * found[10];
	int count = mgr.find_solids_in_aa_box(
		aa_box<T>(vec3<T>(-tr::from_int(100), -tr::from_int(100), -tr::from_int(100)),
		          vec3<T>(tr::from_int(100), tr::from_int(100), tr::from_int(100))),
		found, 10);
	assert(count == 0);

	printf("  bvh_manager remove: OK\n");
}

template <typename T>
static void test_bvh_manager_trace_segment() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>{}; sim->set_config(cfg); }

	bvh_manager<T> mgr;
	sim->set_manager(&mgr);

	// Place a static box at x=5
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_position(vec3<T>(tr::from_int(5), T{}, T{}));
	wall->set_collision_scope(1);
	auto sh = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
	wall->add_shape(sh);
	sim->add_solid(wall);
	wall->deactivate();

	// Trace a segment from origin toward +X
	collision<T> result;
	segment<T> seg;
	seg.set_start_end(vec3<T>{}, vec3<T>(tr::from_int(10), T{}, T{}));
	sim->trace_segment(result, seg, {1});

	// Should hit the box at approximately x=4 (box extends from 4 to 6)
	float hit_x = tr::to_float(result.point.x);
	printf("  trace_segment hit at x=%.3f (expected ~4.0)\n", hit_x);
	assert(result.time < tr::one());
	assert(hit_x > 3.5f && hit_x < 4.5f);

	printf("  bvh_manager trace_segment: OK\n");
}

template <typename T>
static void test_bvh_manager_trace_solid() {
	using tr = scalar_traits<T>;

	auto sim = std::make_shared<simulator<T>>();
	{ auto cfg = sim->get_config(); cfg.gravity = vec3<T>{}; sim->set_config(cfg); }

	bvh_manager<T> mgr;
	sim->set_manager(&mgr);

	// Static wall at x=10
	auto wall = std::make_shared<solid<T>>();
	wall->set_infinite_mass();
	wall->set_position(vec3<T>(tr::from_int(10), T{}, T{}));
	wall->set_collision_scope(1);
	auto sh_wall = std::make_shared<shape<T>>(aa_box<T>(tr::one()));
	wall->add_shape(sh_wall);
	sim->add_solid(wall);
	wall->deactivate();

	// Moving sphere starting at origin
	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->set_position(vec3<T>{});
	ball->set_collide_with_scope(1);
	auto sh_ball = std::make_shared<shape<T>>(hop::sphere<T>(vec3<T>{}, tr::one()));
	ball->add_shape(sh_ball);
	sim->add_solid(ball);

	// Trace the ball from origin to x=20
	collision<T> result;
	segment<T> seg;
	seg.set_start_end(vec3<T>{}, vec3<T>(tr::from_int(20), T{}, T{}));
	sim->trace_solid(result, ball.get(), seg, {1});

	// Should hit: ball radius 1 + box extends from 9 to 11
	// So contact at x ≈ 8 (ball center when sphere surface touches box at x=9)
	float hit_t = tr::to_float(result.time);
	printf("  trace_solid hit at t=%.3f (expected ~0.4)\n", hit_t);
	assert(result.time < tr::one());
	assert(hit_t > 0.3f && hit_t < 0.5f);

	printf("  bvh_manager trace_solid: OK\n");
}

// ============================================================
// Main
// ============================================================

// Build a tree, "move" the items by replacing their AABBs, refit, then
// check queries against the moved positions return the right items.
template <typename T>
static void test_bvh_refit() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	// 8 unit cubes laid out along +X at integer offsets.
	std::vector<std::pair<aa_box<T>, int>> entries;
	for (int i = 0; i < 8; ++i) {
		T x0 = tr::from_int(i);
		T x1 = tr::from_int(i) + tr::one();
		entries.push_back({ aa_box<T>(vec3<T>(x0, T{}, T{}), vec3<T>(x1, tr::one(), tr::one())), i });
	}
	tree.build(entries);

	// Translate every item by +Y by 10 units. Refit should propagate the
	// new boxes to internal nodes — a query at the original Y range hits
	// nothing, and a query at the translated Y range hits everything.
	std::vector<aa_box<T>> moved;
	for (int i = 0; i < 8; ++i) {
		T x0 = tr::from_int(i);
		T x1 = tr::from_int(i) + tr::one();
		T y0 = tr::from_int(10);
		T y1 = tr::from_int(11);
		moved.push_back(aa_box<T>(vec3<T>(x0, y0, T{}), vec3<T>(x1, y1, tr::one())));
	}
	tree.refit([&](int item) { return moved[item]; });

	// Original location: should be empty now.
	int hits = 0;
	tree.query_aabb(aa_box<T>(vec3<T>(T{}, T{}, T{}),
	                          vec3<T>(tr::from_int(8), tr::one(), tr::one())),
		[&](int) { hits++; });
	assert(hits == 0);

	// Translated location: should hit all 8.
	std::set<int> seen;
	tree.query_aabb(aa_box<T>(vec3<T>(T{}, tr::from_int(10), T{}),
	                          vec3<T>(tr::from_int(8), tr::from_int(11), tr::one())),
		[&](int item) { seen.insert(item); });
	assert(seen.size() == 8);

	printf("  bvh refit: OK\n");
}

// collect_leaves should return every item exactly once. The order should be
// spatial-cluster (left-to-right by the BVH split axes) — verify by building
// items along +X and confirming the X-coordinates come back monotonically.
template <typename T> static void test_bvh_collect_leaves() {
	using tr = scalar_traits<T>;
	bvh<T, int> tree;

	// 16 unit cubes at integer offsets along +X.
	std::vector<std::pair<aa_box<T>, int>> entries;
	for (int i = 0; i < 16; ++i) {
		T x0 = tr::from_int(i);
		T x1 = tr::from_int(i) + tr::one();
		entries.push_back({ aa_box<T>(vec3<T>(x0, T{}, T{}), vec3<T>(x1, tr::one(), tr::one())), i });
	}
	tree.build(entries);

	std::vector<int> leaves;
	tree.collect_leaves(leaves);
	assert(static_cast<int>(leaves.size()) == 16);
	std::set<int> unique(leaves.begin(), leaves.end());
	assert(unique.size() == 16);
	// Boxes laid out along +X should come back in increasing X order.
	for (size_t i = 1; i < leaves.size(); ++i)
		assert(leaves[i - 1] < leaves[i]);

	// Empty tree: empty output, no crash.
	bvh<T, int> empty_tree;
	std::vector<int> empty_leaves;
	empty_tree.collect_leaves(empty_leaves);
	assert(empty_leaves.empty());

	printf("  bvh collect_leaves: OK\n");
}

// The simulator registers what it holds with its manager: nothing is added twice, the
// tree follows mass, a removal reaches the manager, set_manager after the adds catches
// up, and an explicit add_solid moves a solid to the other tree.
template <typename T>
static void test_bvh_manager_auto_register() {
	using tr = scalar_traits<T>;
	auto make = [](bool infinite, T x) {
		auto s = std::make_shared<solid<T>>();
		if (infinite)
			s->set_infinite_mass();
		s->set_position(vec3<T>(x, T{}, T{}));
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(tr::one())));
		return s;
	};

	auto sim = std::make_shared<simulator<T>>();
	bvh_manager<T> mgr;
	sim->set_manager(&mgr);
	auto wall = make(true, T{});
	auto ball = make(false, tr::from_int(5));
	sim->add_solid(wall);
	sim->add_solid(ball);
	assert(mgr.get_static_count() == 1);
	assert(mgr.get_dynamic_count() == 1);

	// The old double registration is harmless: same tree, no duplicate.
	mgr.add_solid(wall.get(), true);
	mgr.add_solid(ball.get(), false);
	assert(mgr.get_static_count() == 1);
	assert(mgr.get_dynamic_count() == 1);

	solid<T> * found[10];
	const aa_box<T> everything(vec3<T>(-tr::from_int(9), -tr::two(), -tr::two()),
	                           vec3<T>(tr::from_int(9), tr::two(), tr::two()));
	assert(sim->find_solids_in_aa_box(everything, found, 10) == 2);

	// An explicit add moves a solid between trees.
	mgr.add_solid(wall.get(), false);
	assert(mgr.get_static_count() == 0);
	assert(mgr.get_dynamic_count() == 2);
	mgr.add_solid(wall.get(), true);

	sim->remove_solid(ball);
	assert(mgr.get_dynamic_count() == 0);
	assert(sim->find_solids_in_aa_box(everything, found, 10) == 1);

	// Attaching a manager after the adds registers what is already there, and detaching
	// it unregisters them.
	auto sim2 = std::make_shared<simulator<T>>();
	sim2->add_solid(make(true, T{}));
	sim2->add_solid(make(false, tr::two()));
	sim2->add_solid(make(false, tr::from_int(4)));
	bvh_manager<T> late;
	sim2->set_manager(&late);
	assert(late.get_static_count() == 1);
	assert(late.get_dynamic_count() == 2);
	sim2->set_manager(nullptr);
	assert(late.get_static_count() == 0);
	assert(late.get_dynamic_count() == 0);

	printf("  bvh_manager auto-registration: OK\n");
}

// Enough infinite-mass solids to put the static tree in use, one of which the game then
// moves: the tree is rebuilt at the next tick and a query finds it where it went.
template <typename T>
static void test_bvh_manager_static_moved() {
	using tr = scalar_traits<T>;
	simulator_config<T> config;
	config.gravity = vec3<T> {};
	auto sim = std::make_shared<simulator<T>>(config);
	bvh_manager<T> mgr;
	sim->set_manager(&mgr);
	std::vector<std::shared_ptr<solid<T>>> walls;
	for (int i = 0; i < bvh_manager<T>::linear_scan_threshold + 4; ++i) {
		auto s = std::make_shared<solid<T>>();
		s->set_infinite_mass();
		s->set_coefficient_of_gravity(T{});
		s->set_position(vec3<T>(tr::from_int(3 * i), T{}, T{}));
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(tr::one())));
		sim->add_solid(s);
		walls.push_back(s);
	}
	solid<T> * found[64];
	const aa_box<T> far(vec3<T>(-tr::one(), tr::from_int(49), -tr::one()),
	                    vec3<T>(tr::one(), tr::from_int(51), tr::one()));
	assert(sim->find_solids_in_aa_box(far, found, 64) == 0);  // builds the static tree

	walls[0]->set_position(vec3<T>(T{}, tr::from_int(50), T{}));
	sim->update(tr::from_milli(10));
	assert(sim->find_solids_in_aa_box(far, found, 64) == 1);
	assert(found[0] == walls[0].get());
	printf("  bvh_manager moved static: OK\n");
}

// The tree's shape is a function of when it was last rebuilt, so a manager must decide
// only WHICH solids a query finds, never the order the simulator sees them in: the
// contacts a body finds are order-dependent. Two piles, identical but for extra
// rebuild_dynamic() calls between ticks on one, must stay bit-identical.
template <typename T>
static void test_bvh_manager_rebuild_is_invisible() {
	using tr = scalar_traits<T>;
	struct world {
		simulator<T> sim;
		bvh_manager<T> mgr;
		std::vector<std::shared_ptr<solid<T>>> balls;
	};
	auto build = [](world & w) {
		w.sim.set_manager(&w.mgr);
		auto floor = std::make_shared<solid<T>>();
		floor->set_infinite_mass();
		floor->set_coefficient_of_gravity(T{});
		floor->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(3), -tr::from_int(3), -tr::one()), vec3<T>(tr::from_int(3), tr::from_int(3), T{}))));
		w.sim.add_solid(floor);
		for (int i = 0; i < 48; ++i) {
			auto s = std::make_shared<solid<T>>();
			s->set_mass(tr::one());
			s->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>{}, tr::half())));
			// A loose column, offset so the spheres land on one another off-centre.
			s->set_position(vec3<T>(tr::from_milli((i % 4) * 300 - 450 + (i % 3) * 70), tr::from_milli(((i / 4) % 3) * 300 - 300),
			                        tr::from_milli(600 + i * 450)));
			w.sim.add_solid(s);
			w.balls.push_back(s);
		}
	};
	world a, b;
	build(a);
	build(b);
	const T dt = tr::from_milli(16);
	for (int t = 0; t < 150; ++t) {
		if (t % 7 == 3)
			b.mgr.rebuild_dynamic(); // out of the manager's own 16-tick cycle
		a.sim.update(dt);
		b.sim.update(dt);
		for (size_t i = 0; i < a.balls.size(); ++i) {
			assert(a.balls[i]->get_position() == b.balls[i]->get_position());
			assert(a.balls[i]->get_velocity() == b.balls[i]->get_velocity());
		}
	}
	// And the order is the canonical one: a query reports in solve_id order.
	solid<T> * found[64];
	const aa_box<T> all(vec3<T>(-tr::from_int(9), -tr::from_int(9), -tr::from_int(9)),
	                    vec3<T>(tr::from_int(9), tr::from_int(9), tr::from_int(30)));
	const int n = a.sim.find_solids_in_aa_box(all, found, 64);
	assert(n == 49);
	for (int i = 1; i < n; ++i)
		assert(found[i - 1]->get_solve_id() < found[i]->get_solve_id());
	printf("  bvh_manager rebuild is invisible to the simulation: OK\n");
}

// A manager's post_update(s) runs between speculative commits, and may remove a solid.
// The commits after it must not meet that solid: clamp_to_static's partners are gathered
// once a tick, and an add or a remove has to throw that gather away. (Under
// AddressSanitizer, a stale gather is a use-after-free here.)
template <typename T>
static void test_remove_anchor_between_commits() {
	using tr = scalar_traits<T>;
	struct remover : bvh_manager<T> {
		simulator<T> * sim = nullptr;
		std::shared_ptr<solid<T>> victim;
		void post_update(solid<T> * s, T dt) override {
			bvh_manager<T>::post_update(s, dt);
			if (victim && !s->has_infinite_mass()) {
				sim->remove_solid(victim);
				victim.reset(); // the simulator held the last other reference
			}
		}
	};
	simulator<T> sim;
	auto c = sim.get_config();
	c.default_contact_mode = contact_mode::speculative;
	sim.set_config(c);
	remover mgr;
	mgr.sim = &sim;
	sim.set_manager(&mgr);
	auto slab = [&](T z) {
		auto s = std::make_shared<solid<T>>();
		s->set_infinite_mass();
		s->set_coefficient_of_gravity(T{});
		s->add_shape(std::make_shared<shape<T>>(
		    aa_box<T>(vec3<T>(-tr::from_int(8), -tr::from_int(8), -tr::half()), vec3<T>(tr::from_int(8), tr::from_int(8), tr::half()))));
		s->set_position(vec3<T>(T{}, T{}, z));
		sim.add_solid(s);
		return s;
	};
	slab(-tr::half());                       // the floor
	mgr.victim = slab(-tr::from_int(3));     // a slab under it, removed mid-tick
	std::vector<std::shared_ptr<solid<T>>> balls;
	for (int i = 0; i < 24; ++i) {
		auto s = std::make_shared<solid<T>>();
		s->set_mass(tr::one());
		s->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T>{}, tr::half())));
		s->set_position(vec3<T>(tr::from_int(i % 6 * 2 - 5), tr::from_int(i / 6 * 2 - 3), tr::from_milli(700)));
		s->set_velocity(vec3<T>(T{}, T{}, -tr::from_int(30))); // fast: the commit leaves what discovery covered
		sim.add_solid(s);
		balls.push_back(s);
	}
	for (int t = 0; t < 20; ++t)
		sim.update(tr::from_milli(16));
	assert(!mgr.victim);
	for (auto & b : balls)
		assert(b->get_position().z > T{}); // still stopped by the floor
	printf("  removing an anchor between speculative commits: OK\n");
}

int main() {
	printf("test_bvh (float):\n");
	test_bvh_empty<float>();
	test_bvh_single_item<float>();
	test_bvh_many_items<float>();
	test_bvh_ray_query<float>();
	test_bvh_ray_query_parallel_axis<float>();
	test_bvh_refit<float>();
	test_bvh_collect_leaves<float>();

	printf("test_bvh (fixed16):\n");
	test_bvh_empty<fixed16>();
	test_bvh_single_item<fixed16>();
	test_bvh_many_items<fixed16>();
	test_bvh_ray_query<fixed16>();
	test_bvh_ray_query_parallel_axis<fixed16>();
	test_bvh_refit<fixed16>();
	test_bvh_collect_leaves<fixed16>();

	printf("test_bvh_manager (float):\n");
	test_bvh_manager_basic<float>();
	test_bvh_manager_mixed<float>();
	test_bvh_manager_remove<float>();
	test_bvh_manager_trace_segment<float>();
	test_bvh_manager_trace_solid<float>();
	test_bvh_manager_auto_register<float>();
	test_bvh_manager_static_moved<float>();
	test_bvh_manager_rebuild_is_invisible<float>();
	test_remove_anchor_between_commits<float>();

	printf("test_bvh_manager (fixed16):\n");
	test_bvh_manager_basic<fixed16>();
	test_bvh_manager_mixed<fixed16>();
	test_bvh_manager_remove<fixed16>();
	test_bvh_manager_trace_segment<fixed16>();
	test_bvh_manager_trace_solid<fixed16>();
	test_bvh_manager_auto_register<fixed16>();
	test_bvh_manager_static_moved<fixed16>();
	test_bvh_manager_rebuild_is_invisible<fixed16>();
	test_remove_anchor_between_commits<fixed16>();

	printf("ALL PASSED\n");
	return 0;
}
