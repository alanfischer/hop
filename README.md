# hop

**[▶ Try it in your browser at alan.fish/hop](https://alan.fish/hop/)**: pull planks out of a tower, throw balls into a pile, and run any scene in float or fixed point.

[![The hop playground: a tower of planks knocked apart by thrown balls, in the browser](docs/playground.png)](https://alan.fish/hop/)

A standalone, header-only C++17 physics library for swept-collision simulation. Extracted from the [toadlet](https://github.com/alanfischer/toadlet) game engine.

Supports `float`, `double`, `fixed12`, `fixed16`, and `fixed32` scalar types via template parameterization, allowing deterministic fixed-point physics alongside standard floating-point in the same binary.

For 8-bit machines there is also `hop::lite`, a small translation-only simulator built on the same swept-collision idea, and `fixed8`, a Q8.8 scalar for it. Their proof is a C64: [`examples/c64`](examples/c64/README.md) runs the bounce demo's room in `fixed8` on a 6502, bit-identical to the same scene on a PC, and [`docs/c64_log.md`](docs/c64_log.md) is the log of getting it there.

![demo_bounce — box, sphere, and capsules bouncing inside a room with collision sparks and a spring-constraint pendulum](docs/demo_bounce.gif)
![demo_bounce_fixed — box, sphere, and capsules bouncing inside a room with collision sparks and a spring-constraint pendulum](docs/demo_bounce_fixed16.gif)
<img src="examples/c64/bounce_c64.gif" width="384" alt="bounce_c64 — the same room in fixed8 on an emulated Commodore 64, drawn as a wireframe in the C64's hi-res bitmap with its bodies as sprites">

## Authors

- Alan Fischer (me@alan.fish)
- Andrew Fischer (contact@apastron.co)

## Design Philosophy

Hop began as a **translation-only** physics engine — and that fast, predictable core is still its heart: continuous swept-collision detection, deterministic fixed-point support, and a tick that allocates nothing once warm. Solids, shapes and constraints are `shared_ptr`-owned and allocated when the scene is built; `update()` reuses its scratch, growing it only when a scene reaches a new high-water mark (`tests/test_alloc.cpp` holds it to that). It was designed for the [toadlet](https://github.com/alanfischer/toadlet) game engine, where gameplay objects (characters, projectiles, pickups, triggers, vehicles on terrain) need solid collision response without the cost of a full rigid-body solver on every body.

**Rotation is opt-in, per body.** Every rotational term sits behind an *identity fast path*: a solid with identity orientation and zero inertia runs exactly the translation-only code, bit for bit, fixed point included. There is no template flag and no global switch:

- Leave a solid alone and it never rotates.
- `set_orientation(...)` tilts a static brush (honored by the narrowphase and traceables) without making it spin.
- `set_inertia(...)` makes a body rotate dynamically: it spins under torque, tumbles off off-center hits, rolls by friction, and is torqued by off-center constraint anchors.
- `set_angular_velocity(...)` on a kinematic platform carries its riders (a spinning `func_rotating`-style mover), with no inertia needed.

Orientation is held fixed for each frame's trace, which is enough for ordinary spin and rotating platforms. For a fast, thin spinner that could pass through a small obstacle between frames (a blade trap), `simulator_config::angular_substeps_max = n` splits that body's frame into up to `n` fixed-orientation sub-traces.

**Rotation can have its own scalar.** `simulator<T, Q>` keeps positions, velocities, masses and inertias in `T`, and orientations and angular velocities in `Q` (which defaults to `T`). Positions need range; rotation needs fraction bits. So `simulator<fixed8, fixed32>` keeps `fixed8`'s small positions and still spins a free body within a thousandth of a degree of exact over a minute (with `fixed8` alone it drifts about 140°), and turns a T-handle over within a twentieth of a second of when `double` does. The arithmetic where the two meet, such as a rotation acting on a position or a spin crossed with a lever arm, is in `hop/math/mixed.h`; with one float type it is exactly the plain expression. In a fixed-point type a sum of products (a dot product, a cross product, a matrix or quaternion product) is fused: the products are added exactly and rounded once, to nearest (`hop/math/fused.h`), which is cheaper than rounding each and keeps a spinning body's rate (a `fixed16` spin that lost 20% of its rate over a minute now holds it within 2%).

The design notes are in `docs/rotation_plan.md`.

## Features

- **Swept collision detection** (continuous collision detection) for sphere, capsule, box, and convex solid shapes
- **GJK closest-point narrowphase** for rounded-vs-polytope pairs — correct edge/vertex contact normals (a capsule rides up a thin ledge instead of catching on a fabricated wall) and vertex-bounded; switchable to a cheaper plane-inflation path via `simulator_config::accurate_narrowphase`
- **Multiple numerical integrators**: Euler, Improved Euler, Heun (default), Runge-Kutta
- **Collision response** with coefficient of restitution, conservation of momentum, and friction
- **Opt-in rigid-body rotation** — static orientation honored by the narrowphase and traceables, dynamic spin under torque (drift-free exponential quaternion integration), lever-arm angular impulse response (off-center hits tumble, friction rolls), kinematic angular carry for spinning platforms, and torque from off-center constraint anchors; bodies that don't rotate stay bit-identical (see Design Philosophy)
- **Stacking contact solver** — a post-integration Gauss–Seidel pass over the touched-pair graph (warm-started, with restitution targets and Coulomb-cone friction at the velocity level) lets resting piles transmit load and settle; iteration count is tunable via `simulator_config::solver_iterations`, and `contact_order` can solve independent contacts in SIMD lanes (see Solver order)
- **Constraint system** with spring constants, damping, and distance thresholds; anchors live in each body's local frame and rotate with it, so an off-center anchor torques a dynamic body through its lever arm
- **Rigid joints** — ball-socket pins with optional cone-twist angular limits, solved as velocity impulses plus a mass-weighted position pass, which is enough to hang a 21-body ragdoll off 20 of them. A mass-weighted pass cannot close a joint whose ends are BOTH held, though, and nothing else bounds how far a pin may be pried open, so `simulator_config::joint_projection` adds a last-resort geometric pass that moves the dependent end of an over-stretched joint by the excess — bounded error, bought with penetration
- **Deactivation/sleeping** for inactive solids
- **Mesh traceables** — triangle meshes (`trimesh_traceable`, BVH-accelerated), heightfield grids (`heightfield_traceable`) and half-spaces (`plane_traceable`), as optional headers in `include/hop/traceables/`. Attach one to a static solid as a `traceable` shape. Every mover shape sweeps exactly against a triangle, edges and corners included, and a seam between flat or concave neighbours is not an edge (active edges), so a body slides over a mesh without catching
- **BVH spatial acceleration** — bounding volume hierarchy for broad-phase collision queries via `bvh_manager`
- **Collision scopes** — bitmask filtering for selective collision groups, plus `trigger_scope` for damage-zone / sensor-volume tagging
- **Per-solid collision filters** — custom `std::function` callback for fine-grained collision filtering
- **Fixed-point arithmetic** — `fixed16` & `fixed32` types with polynomial sin/cos/atan2, Newton-Raphson sqrt, and branchless min/max/abs; `fixed12` (Q12.12 in 24 bits) and `fixed8` (Q8.8 in 16 bits, for small scenes) for 8-bit targets, each wrapping identically on every platform, with sums of products fused (rounded once) and hooks to swap in a platform's own multiply, fused multiply-add, divide and square root
- **`hop::lite`** (`include/hop/lite.h`) — a translation-only simulator for 8-bit targets: one body shape (`hop::rounded_box`, a rounded axis-aligned box, so spheres, boxes and capsules), sequential sweep-and-bounce, springs, ropes as hard limits, and trigger bodies (`simulator::touched` reports a trigger touched anywhere a body stopped during the update, as at an impact mid-tick). A simulator made with `HasTraceable` also sweeps its bodies against one `lite::traceable`: static geometry such as a BSP's hulls or a heightfield. That is hop's `simple_traceable` (`include/hop/traceables/simple_traceable.h`), `hop::traceable` cut down to what lite has. `simulator::trace_solid` and `trace_segment` ask what a shape or a point would meet. A `hop::shape` takes a `simple_traceable` too, through `make_traceable` (`traceables/simple_traceable_adapter.h`), so one piece of level geometry serves both simulators. Bodies, links and settings are made with the same calls in both, so a game can be written once for either (see [Swapping hop::lite and hop::simulator](#swapping-hoplite-and-hopsimulator), which also lists what still differs). Fixed capacity, no heap; its hot steps can be handed to platform code (6502 assembly in `examples/c64`)
- **Web playground** — the example scenes in WebAssembly, to play with in a browser at [alan.fish/hop](https://alan.fish/hop/)
- **Zero external dependencies** — only the C++ standard library

## Overlap / Intersection Queries

Hop's fundamental primitive is the **swept segment** — every collision test moves a shape along a line and finds the earliest contact time `t ∈ [0, 1]`. There is no separate static overlap API; instead, use a **zero-direction segment** (`seg.origin == seg.end`) to ask "is this solid already overlapping something?"

```cpp
hop::segment<float> seg;
seg.set_start_end(pos, pos);   // zero direction = static overlap query

hop::collision<float> result;
sim->trace_solid(result, my_solid, seg, {collision_mask});

bool overlapping = result.time < 1.0f;  // t == 0 means solid is inside
```

### Long rays

A trace's segment must be `in_trace_range` (`segment.h`). Debug builds assert this. For
float, that means finite with no displacement component past `max_trace_component()`
(1e12). Longer segments overflow the narrowphase and silently miss. For fixed point, the
end point must not wrap (fixed16 wraps past ±32k). Clip an "infinite" ray to your world
bounds before tracing. hop doesn't clip it for you: `time` is a fraction of the segment
you passed, and clipping inside hop would change every reported time.

### Trace queries

Every trace takes a `hop::trace_query`. Its `collide_with_bits` filter whole solids by
`collision_scope`, as they always have, and the whole query also reaches each traceable,
so one mesh can answer different queries differently:

```cpp
hop::trace_query pick;
pick.collide_with_bits = SOLID | FLUID;  // a traceable tests these per triangle
pick.cull_back_faces = true;             // front faces only, for this query alone
pick.accept = [&](uintptr_t tri) { return room_of[tri] == room; };  // optional veto
sim->trace_segment(result, ray, pick);
// result.user_id names the feature hit: trimesh_traceable reports the triangle index
```

A body's own sweeps pass its `collide_with_scope` and nothing else. A traceable skips a
feature the query rejects and keeps searching, so the next one behind it can still be
hit. See the contract in `traceable.h`.

### Writing a custom traceable

A traceable of your own (a mesh, heightfield or voxel grid) implements `traceable::trace_solid`. `traceable.h` has the full contract, and `trimesh_traceable::trace_solid` is a reference implementation. Level geometry that `hop::lite` should take too can implement the much smaller `simple_traceable` instead (`traceables/simple_traceable.h`, which lists what it gives up) and reach a shape through `make_traceable`.

```cpp
int trace_solid(collision<T> out[], int max_out, solid<T> * s, const vec3<T> & position,
                const mat3<T> & orientation, const segment<T> & seg, T margin,
                const trace_query & query);
```

The parts that are easy to miss:

- **Report every surface.** `out[0]` is the blocking hit: the earliest time, or among overlaps the deepest. `out[1..]` are the other surfaces the body touches at the start, each a static overlap with its own normal, one per surface (merge coplanar features). `max_out == 1` asks for the blocking hit alone; with room for more and no blocking hit, the deepest of the touched surfaces comes first. Return how many entries you wrote, 0 for no hit. The simulator gives each surface a contact of its own, so a body in a corner of one mesh holds the floor and both walls; a traceable that reports only `out[0]` lets a crowd press a body through the surfaces it left out.
- **Handle a zero-direction segment.** It is a static overlap query, and the usual sweep guard skips every face for it, reporting "clear" even when the solid is fully inside the mesh:

  ```cpp
  T denom = dot(face_n, seg.direction);
  if (denom >= T{}) continue;   // moving away or parallel — skip
  ```

  Add an explicit branch: a static overlap test against the geometry inflated by `margin`, reporting `result.time = T{}` and the depth on a hit. The built-in traceables do it per triangle: a capsule or sphere by the closest points of its spine, a box or convex solid by its signed distance to the pair's configuration-space obstacle (`tri::polytope_local_vs_triangle`).
- **Honor the mover's orientation.** Transform the mover into the target's local frame by `Rᵀ`, run the unrotated sweep, and map the normal and point back out by `R`. Identity orientation reduces to the unrotated path exactly.
- **Fill `col.impact`** with the world-space witness point on the target surface (not the mover's origin). It is the lever arm the angular response needs (`r = impact − solid.position`), so a target that leaves it unset gives rotating bodies no angular response at its contacts. It never feeds back into `time`, `normal` or `depth`, so fixed-point replay is unaffected.
- **Apply the query** to each feature, as in Trace queries above: skip one it rejects and keep searching, and set `user_id` to name the feature hit.

## Collision Pairs

Traceable-vs-Traceable is not supported. Segment traces (raycasting) work against all shape types.

**No cylinder primitive**: a cylinder's flat cap meets its curved side at a sharp circular edge. Sweeping any shape against that edge requires finding the intersection with a quarter-torus, which is a degree-4 polynomial — inconsistent with the quadratic math used everywhere else in hop, and impractical in fixed-point. Use a **capsule** instead: it is geometrically equivalent for collision purposes, and its hemispherical caps turn the hard rim problem into a smooth sphere test. If flat caps are required, a `convex_solid` approximation is available.

### Narrowphase: accurate (GJK) vs cheap (inflation)

For pairs where one shape is **rounded** (sphere/capsule) and the other a **polytope** (box/convex_solid), hop offers two narrowphase methods, selected per-simulator with `simulator_config::accurate_narrowphase` (default `true`):

- **Accurate** — GJK closest-point distance + conservative advancement, working from the polytope's **support function** (its vertex hull). The contact normal is the true direction between the closest features, so it is correct at **edges and vertices**: a capsule sweeping a ledge gets an up-and-out normal and rides over it, rather than the fabricated vertical-wall normal a face-based method reports. It is also inherently **bounded** — an ill-formed or unbounded plane set still has a finite vertex hull, so it can't phantom-block from afar.
- **Cheap** — the legacy path: inflate the convex's planes (or expand the box's AABB) by the rounded shape's support, then ray-trace. Exact on faces and slightly faster, but **face-normals-only** at edges (no ride-up). `accurate_narrowphase = false` forces this globally.

`gjk_eligible_pair()` in `collide.h` names the eligible set. Two classes of pair are intentionally **not** routed through GJK:

- **rounded × rounded** (sphere/capsule pairs) — these have exact closed-form swept tests (`trace_sphere`, `trace_capsule`, `trace_capsule_capsule`); GJK would only approximate them.
- **polytope × polytope** (box×box, box/convex × convex) — their combined rounded radius is zero, so GJK would have to resolve contact at distance ≈ 0, where the divisions lose precision in fixed-point. The non-zero radius of a rounded shape is exactly what keeps GJK well-conditioned, so it is the defining property of eligibility. Axis-aligned polytope pairs keep the plane-inflation path, which is exact on faces anyway; an **oriented** polytope pair instead routes through the Minkowski configuration-space-obstacle sweep (`trace_pair_oriented_polytope` in `collide.h`), which honors the rotation while staying on the same zero-radius, fixed-point-safe swept-trace machinery.

Two semantics worth knowing about the swept GJK path:

- A swept query is blocked **only by a contact it is moving into**. A body resting on a convex surface slides, walks, and steps off the edge freely (a tangential or separating contact does not stop the sweep); resting/ground contact is reported separately by the caller's down-probe, not by the motion cast.
- On **deep core penetration** the GJK path declines and the pair falls back to the inflation path, which recovers the overlap depth for de-penetration.

## Contact Solver, Settling & Sleep

By default hop's tick runs in the **reverse of the textbook sequential-impulse order**. A standard rigid-body engine solves velocity constraints *first* and then integrates positions; hop integrates positions first (in `update_solid`, including gravity and the swept push-out that snaps a body to its earliest time of impact), and *then* runs the contact solver (`solve_contacts`) to fix up velocities. Position always advances by an exact TOI snap rather than a predicted-then-corrected step, which is what keeps the swept collision and fixed-point determinism clean.

The cost is a small **energy injection at contacts**: each tick a resting body sinks slightly into its neighbor under gravity, the push-out lifts it back out, and only then does the velocity solver run. For a few contacts this is invisible. A deep pile transmits load and *looks* settled, but its kinetic energy plateaus instead of decaying, so it never fully sleeps. `examples/demo_stress.cpp` (6,859 spheres) shows it, and its `--headless` mode measures it.

**So each body chooses its strategy: `contact_mode`, not a global switch.** Set it with `solid::set_contact_mode`, before or after `add_solid`; a body that never chooses gets `simulator_config::default_contact_mode` when it is added.

- **`contact_mode::sweep_slide`** (the default) — integrate → snap → slide, as above: exact TOI placement, the never-penetrate behavior, and crisp collide-and-slide movement. Ideal for a player/character and the single- or few-body game-object case hop targets.
- **`contact_mode::speculative`** — discover → solve → integrate, with margin-shell contact discovery and an iterative NGS position solver. On `demo_stress` it removes the energy injection (~50× less residual KE), keeps a deep pile off the floor, and — with real Coulomb friction — settles a centered, drift-free pile. Ideal for dynamic debris/balls that need to pile and sleep.

The two are resolved in a single unified tick and **interoperate**: the velocity solve is shared (its target reduces to the legacy restitution response at a closed contact, so a `sweep_slide` body gets exactly the legacy behavior), and impulses are exchanged at each body's real mass. So a finite-mass `sweep_slide` character is genuinely *pushed* by `speculative` balls while still sliding crisply along walls — `tests/test_simulator.cpp::test_mixed_modes_push` guards this. Position de-penetration stays per-strategy (a `sweep_slide` body owns its position via the snap/slide; the NGS treats it as an immovable support, so a speculative partner takes the whole correction).

For a `sweep_slide` pile, two knobs hide the churn without removing it:

- `deactivate_speed` / `deactivate_count` — how slow, and for how many consecutive ticks, before a body sleeps. Loosening them sleeps far more of the pile, and speeds it up, but past a point *freezes bodies mid-motion*, leaving the pile puffed up with frozen-in voids. Bodies joined by constraints sleep together, once every one of them has been still that long and no constraint between them is loaded, just as waking one wakes the rest.
- `solver_iterations` — Gauss–Seidel sweeps (default 16). Lower is fine for shallow contacts; deep stacks need the full count. It is **not** a speed knob: the cost is the swept narrowphase, not the solver, and fewer iterations leave more bodies churning awake, so lowering it usually makes a pile slower.

### Solver order

`simulator_config::contact_order` picks the order the Gauss–Seidel sweeps visit contacts in:

- **`solver_order::sequential`** (the default in fixed point) — contact pairs one at a time, in pair order, alternating direction each tick. This is the order hop has always used, and its results are unchanged.
- **`solver_order::coloured`** (the default in `float` and `double`) — the pairs are first split into colours, so that no two pairs of a colour move the same body. The solver then works through the colours one at a time. Within a colour the pairs are independent, so in `float` on x86 the solver takes several at once in SIMD lanes: 4 with SSE2, which every x86-64 compiler has, and 8 with AVX2 (`-mavx2`, `/arch:AVX2`).
  - Contacts between non-rotating bodies are coloured one row at a time and solved a lane per row, exactly as the one-at-a-time code solves them.
  - Contacts with a rotating body are coloured a *manifold* at a time: a pair's up to four rows that share a normal take one colour and one lane, which solves them in turn, loading the two bodies once. Their Jacobians (r×n and I⁻¹(r×n) per body, the friction rows' lever arms, responses and 2×2 inverse mass) are laid out once per tick in blocks of a lane width, so a visit is a fixed run of multiplies and adds with no branch. In `double`, fixed point, or without SIMD, the same kernel runs one manifold at a time.

Coloured is a different order, not an approximation: it converges like sequential, and a pile settles to about the same height and sleeps as far as it does under sequential (`tests/test_coloured_solver.cpp`). What it changes is the low bits, so a scene run in one order does not replay bit for bit in the other. It pays where the solver is the cost.

The default follows the scalar type: coloured where it is faster (`float`, and `double`), sequential where it is not (fixed point). Floating-point scenes written before the coloured order existed therefore run in a different order now, and do not replay bit for bit against recordings made then; set `contact_order = solver_order::sequential` to keep the old results.

Measured on one Xeon core (`taskset`, interleaved runs, medians; the solve phase is `iterate_contacts` alone):

| scene | iterations | solve phase vs sequential | whole step vs sequential |
|---|---|---|---|
| box pile, 512 spinning boxes (`demo_boxpile --headless 8 8 N coloured`), AVX2 | 16 | 2.1× faster | 1.2× |
| same, SSE2 | 16 | 1.8× | 1.1× |
| same, AVX2 | 64 | 2.2× | 1.5× |
| same, SSE2 | 64 | 1.9× | 1.35× |
| 6,859 non-rotating spheres (`demo_stress --headless 150 --iters 64 --cor 0.75 --wall-cor 0.5 --friction 0.4 --no-roll --sleep-speed 0 --sleep-ticks 1000000 --coloured`), AVX2 / SSE2 | 64 | 3.0× / 2.5× | 1.7× / 1.6× |

On the box pile the coloured order rests the pile where sequential does (mean height 1.597 m against 1.597 m) with about as many contact rows. Before manifolds were coloured whole, a box's four rows under it took four colours, the pile settled 2 cm lower, the extra overlap made 25% more rows, and the coloured order was 1.3× *slower* than sequential there. The same spheres frictionless under `sweep_slide` (`demo_stress --headless --cor 0.75 --wall-cor 0.5 --friction 0 --no-roll --sweep-slide`), where the narrowphase dominates, gain 5–10%. In `double` and fixed point there are no lanes; the shared kernel then solves a manifold at a time, which on the box pile is 1.15× faster than sequential in `double` and 15% slower in `fixed16` (1.2× faster than the row-at-a-time coloured solve it replaces in both).

Coloured results do not depend on the SIMD width. Each SIMD lane does exactly the IEEE operations a single lane does (the row lanes those of the one-at-a-time code, the manifold lanes those of the one-lane instance of their kernel), so SSE2, AVX2 and a `HOP_NO_SIMD` build give the same bits, and the test requires it. As with any float determinism across builds, this holds only while the compiler does not fuse a multiply and an add into an FMA. Build with `-ffp-contract=off` (GCC, Clang) wherever FMA is available, which means an `-march` that has it, or ARM. Define `HOP_NO_SIMD` to turn the lanes off.

## Scope Bitmasks

Each `solid` carries four independent `int` bitmasks. They serve different purposes — keeping them straight is easier with one sentence per role:

| Mask | Default | Role |
|---|---|---|
| `scope` | `-1` | Per-tick activation. The solid is updated only when `(scope & update_arg) != 0`. |
| `collision_scope` | `-1` | Channels this solid **broadcasts on**. A trace against me must intersect this. |
| `collide_with_scope` | `-1` | Channels this solid **listens to**. Set to `0` to make a sensor that does broad-phase but never gets pushed. |
| `trigger_scope` | `0` | Tag bits OR'd into `collision::trigger_scope` when something is **statically overlapping** this solid (`t == 0`). |

`trigger_scope` lets you mark a solid as a damage zone, water volume, or quest area. After a swept trace, inspect `result.trigger_scope` to see which zones the moving solid ended up inside:

```cpp
auto zone = std::make_shared<solid<float>>();
zone->set_infinite_mass();
zone->set_trigger_scope(0x4);          // "this is damage zone bit 4"
zone->set_collide_with_scope(0);       // pass-through — physics ignores the volume
zone->add_shape(std::make_shared<shape<float>>(sphere<float>{{}, 2.0f}));
sim->add_solid(zone);

// Each tick, ask "which trigger zones is the player inside?"
collision<float> r;
segment<float> probe;
probe.set_start_dir(player->get_position(), {});  // zero direction = static query
sim->trace_solid(r, player.get(), probe);
if (r.trigger_scope & 0x4) {
    // player is inside a damage zone
}
```

Trigger bits work for primitive shapes and traceable meshes alike, so a `convex_solid` or trimesh trigger volume reports the same way as a sphere.

## User Data

Each `solid` carries an opaque `void *` user data pointer for associating game-engine objects with physics bodies without any allocation:

```cpp
struct GameObject { /* ... */ };
GameObject obj;

auto s = std::make_shared<solid<float>>();
s->set_user_data(&obj);

// Later, in a collision callback or query loop:
auto * go = static_cast<GameObject *>(s->get_user_data());
```

The pointer is `nullptr` by default and is cleared on `solid::reset()`. It is not interpreted or dereferenced by the simulator.

## Usage

```cpp
#include <hop/hop.h>

using namespace hop;
using tr = scalar_traits<float>;

auto sim = std::make_shared<simulator<float>>(); // gravity defaults to 9.81 m/s² down z

auto s = std::make_shared<solid<float>>();
s->set_mass(1.0f);
s->set_position({0.0f, 0.0f, 10.0f});

auto sh = std::make_shared<shape<float>>(sphere<float>{{}, 1.0f});
s->add_shape(sh);
sim->add_solid(s);

// Simulate 1 second in 10ms steps. dt is in seconds — match the gravity units.
for (int i = 0; i < 100; ++i) {
	sim->update(0.01f);
}
// s->get_position().z is now ~5.1 (freefall: 10 - 0.5 * 9.81 * 1^2)
```

Every setting, gravity included, lives in one `simulator_config` (in `simulator.h`), each field
with its default and what it does; most scenes touch only its first group. Pass it to the
constructor, or change it later (a new gravity wakes every body):

```cpp
auto config = sim->get_config();
config.gravity = {0.0f, -20.0f, 0.0f};
config.default_contact_mode = contact_mode::speculative;
sim->set_config(config);
```

For deterministic fixed-point simulation, substitute `fixed16` for `float`:

```cpp
simulator_config<fixed16> config;
config.gravity = {fixed16{}, fixed16{}, scalar_traits<fixed16>::from_milli(-9810)};
auto sim = std::make_shared<simulator<fixed16>>(config);
```

To keep rotation in a finer scalar than positions, name it second. Orientations and angular velocities are then passed in it:

```cpp
simulator<fixed16, fixed32> sim;
auto body = std::make_shared<solid<fixed16, fixed32>>();
body->set_angular_velocity({fixed32{}, fixed32{}, fixed32::from_int(3)});
```

## Swapping hop::lite and hop::simulator

A game written against `hop::lite::simulator` can be built against a `hop::simulator` by changing the simulator's type, `hop::lite::simulator<T, MaxBodies, MaxLinks, HasTraceable>` to `hop::simulator<T, Q>`, as long as it keeps to the calls the two share. `tests/test_lite_swap.cpp` runs one game on both and checks they agree:

```cpp
template <typename Simulator> struct game {
	typename Simulator::solid_ptr floor, ball;
	typename Simulator::constraint_ptr leash;

	void setup(Simulator & w) {
		floor = w.add_static_box(V(-20, -20, -1), V(20, 20, 0));
		ball = w.add_body(rounded_box<double>::sphere(0.5), V(0, 0, 3), 1);
		ball->set_restitution(0.5);
		leash = w.add_anchor_rope(ball, V(0, 0, 6), 4);
		auto config = w.get_config();
		config.gravity = V(0, 0, -4.9);
		w.set_config(config);
	}
	void tick(Simulator & w) { w.update(1.0 / 60); }
};

game<hop::lite::simulator<double, 8, 4>> on_lite;
game<hop::simulator<double, double>> on_hop;
```

### What the two share

- **Bodies.** `add_body(rounded_box, position, mass, flags)` and `add_static_box(mins, maxs)`, with the flags `body_static`, `body_trigger` and `body_no_gravity` (`hop/body_flags.h`). lite gives a `lite::solid`, the simulator and the body's index; the simulator gives a `std::shared_ptr<hop::solid>`. Both are `Simulator::solid_ptr`, both test false for no body, and both take `->get_position()`, `set_position`, `get_velocity`, `set_velocity`, `set_restitution`, `get_rounded_box`, `get_mass`, `has_infinite_mass`, `active`, `activate` and `deactivate`. The simulator gives a body lite's surface: restitution 1 combined by the minimum, and no friction. Its bodies have no inertia, so they don't spin, as in lite. `add_body` takes a `convex_solid` too, which in lite is the sphere that reaches its furthest corner.
- **Links.** `add_spring(a, b, rest, stiffness, damping)`, `add_anchor_spring(a, point, ...)`, `add_rope(a, b, length)` and `add_anchor_rope(a, point, length)`. lite gives a `lite::constraint`; the simulator a `std::shared_ptr<hop::constraint>`. Both are `Simulator::constraint_ptr` and take `->get_type()` (compare with `Simulator::constraint_type::rope`), `get_start_solid`, `get_end_solid` (none for a link to a fixed point), `get_end_point`, `get_rest_length`, `get_spring_constant`, `get_damping_constant` and `set_end_point`. `remove_constraint(link)` takes one away.
- **Settings and stepping.** `get_config()`, `set_config(config)` (or the config given to the constructor) and `update(dt)`. Each has its own `simulator_config`, `hop::simulator_config` and `hop::lite::simulator_config`, and lite's holds the fields it has under hop's names: `gravity` (both default to 9.81 m/s² down z), `micro_collision_threshold` and `max_collision_iterations` (hop's default 16, lite's 4). So `auto c = w.get_config(); c.gravity = g; w.set_config(c);` reads the same in both. hop's config has more fields, which don't build against lite.
- **Level geometry.** `set_traceable(&level)`: one `simple_traceable` serves both. The simulator makes a static solid of it, with lite's surface; `traceable_solid()` names it in both (`->set_restitution(e)` sets the level's).
- **Traces.** `trace_solid(hit, mover, seg)`, with a body of the simulator as the mover, leaving itself out, and `trace_segment(hit, seg, ignore)` for a point: each fills a `simple_trace_hit` and gives the solid it met, `traceable_solid()` for the level, or none. Test what it gives for none, not `hit.hit`: lite leaves `hit` as it was when it meets nothing.
- **Triggers.** A `body_trigger` body collides with nothing. `touched(trigger, body)` says whether a moving body touched it during the last update, wherever the body stopped in it, and `overlaps(a, b)` whether any two bodies overlap now. A body asleep in a trigger still touches it.
- **Hits.** `set_hit_callback(fn, user)`: one function pointer for the simulator, called as `fn(user, a, b, speed, normal)` with the two bodies (`const Simulator::solid_ptr &`), their closing speed and the normal out of `b`. It is called for new impacts only: a hit faster than the config's `micro_collision_threshold`, unless the two were already in contact, or a slower one if they hadn't met in the last 32 ticks or so. So a body lying on another says nothing, nor when it wakes. `b` is `traceable_solid()` for the level.

### What lite ignores

A scene that spins and grips on the simulator builds against lite as it is: lite takes these calls and does nothing with them (`hop/lite.h` lists them at its top). `Simulator::has_rotation` and `has_friction`, true in the simulator and false in lite, tell a game which it has. The scenes in `examples/scenes.h` are written this way, and the web playground runs them on either.

- `set_inertia`, `set_angular_velocity` and `set_orientation_from_quat`. `get_angular_velocity` gives zero and `get_orientation_quat` the identity.
- `set_material`, but for its restitution.
- A constraint's `set_local_anchor_a` and `_b`: lite's links hold bodies by their centres.
- The stiffness and damping `add_rope` and `add_anchor_rope` take.

### What doesn't build against a simulator yet

| lite | simulator |
|---|---|
| `trace_solid(hit, shape, seg, ignore)`: a bare `rounded_box` as the mover, not a body | A body as the mover, `trace_solid(hit, mover, seg)`, or hop's own `trace_solid(collision, solid *, seg, query)` |
| Bodies and links by index: `body_count`, `get_position(i)`, `set_velocity(i, v)`, `get_shape(i)`, `get_solid(i)`, `link_count`, `link_body_a(l)`, `link_end(l)`, `get_constraint(l)` ... and `none` and `traceable_hit` | `get_solids()` and `get_constraints()`, and the solids and constraints themselves |
| A `lite::solid` or `lite::constraint` converts to its `uint8_t` index, so a game can keep bodies as bytes | A `shared_ptr` doesn't: keep it as the `solid_ptr` |
| `lite::simulator<T, MaxBodies, MaxLinks, HasTraceable>`: the capacity in its template arguments | `simulator<T, Q>`: `Q`, the scalar for rotation, in its place |
| A rounded box with two or more half extents and a radius (a rounded cube) | No such shape: `add_body` gives no body (nullptr) for one. A sphere, a box and a capsule along an axis are made exactly |

### What builds but behaves differently

- **The solver.** lite moves each body in turn, sweeping and bouncing (leapfrog); hop solves contacts together, with manifolds, and lets still bodies sleep. Scenes come out close, not bit for bit: in the test a crate settles at 0.500 in lite and 0.501 in hop.
- **Ropes.** lite's is a hard length limit; hop's is a stiff spring that pulls only when stretched. Without a stiffness of its own, `add_rope` gets 400 times the reduced mass of its ends (20 rad/s) and a tenth of critical damping: a body hanging still on one sits 2.5 cm lower than in lite, a two-body chain's lower body about 10 cm lower, and a rope snapped taut fast comes back at about 3/4 of its speed. So the ball in the example above, dropped a metre onto the end of its rope, comes to rest on hop's within seconds, where on lite's (which snaps back elastically, whatever the body's restitution) it is still bouncing between 2.0 and 3.0 after 25 s. Without the damping a chain swayed on in hop where lite's holds still. These are tuned for small ticks: at 1/60 s and 1/20 s a chain settles, at lite's 100 ms ticks the default rope blows up. There, pass a lower stiffness or tick hop more often. In `fixed8` the default is held to what the type can hold, about 127. Both are worked out from the masses when the rope is made.
- **A static body's velocity.** In lite it is only what bounces off the body see, and the game moves the body itself; hop moves an infinite-mass body by its velocity, so a lift the game moves too would move twice.
- **Sleep.** lite's bodies never fall asleep by themselves. One put to sleep with `deactivate` wakes when something hits it, as in hop (from the next update), or at `activate`, `set_position` or `set_velocity`, but not when a body it is linked to wakes.
- **A removed link.** Its index in lite goes to the next link added, so let go of any `constraint_ptr` that holds it.
- **When the simulator is full.** lite's `add_body` and links give none past its capacity; the simulator's never run out.
- **When hits are told.** lite calls back during the update, as each happens; the simulator at its end, so there a callback may remove bodies. The simulator also has `solid::set_collision_callback`, a `std::function` on each solid, called with a whole `collision`.
- **Reading a body.** lite's getters return a copy (x, y and z are in three arrays), hop's a reference into the solid. `const auto & p = b->get_position()` works with both, but in lite `p` is where the body was, not where it is after the next update.

### The other way

lite is the subset. A game that uses what only the simulator has (other shapes and compounds, torques and drag, rigid joints and the constraints' other setters, `remove_solid`, scopes, managers) won't build against lite.

## Learned simulator (experiment)

`hop::learned::simulator` (`include/hop/learned.h`, not in `hop.h`) steps a scene with a small neural net instead of hop's solver: a world model trained on hop's own steps. It takes the same `add_solid`, `get_config`/`set_config` and `update(dt)` calls, so a scene can be built once and run by either. The net in `examples/learned/bounce.mlp` was trained on one sphere bouncing in one box (an MLP of two 256-wide SiLU layers predicting the change in position and velocity per 1/60 s tick, from 1,500 random throws), and that is all it can simulate: the box is learned, not read from the static solids.

```sh
g++ -O2 -std=c++17 -Iinclude examples/demo_learned_bounce.cpp -o demo_learned_bounce
./demo_learned_bounce examples/learned/bounce.mlp            # distance from hop over time
./demo_learned_bounce examples/learned/bounce.mlp --csv 4 2  # one throw, both trajectories
```

It follows hop closely in free flight (about 5 cm after 1 s) and drifts after bounces, by 1 to 5 m after 2 s: on a contact step, squared error rewards averaging "bounce" and "not yet", so some bounces come back too high and some die, and it stops dead at the walls (0.5% of its training steps were wall contacts). `examples/learned/` has the data generator, the training script (numpy) and the exporter that wrote the weights.

## Web Playground

**Try it in your browser: [alan.fish/hop](https://alan.fish/hop/).** Pull planks out of a tower, throw balls into a pile, and run any scene in floating or fixed point, on hop or on `hop::lite`. The scenes are those in `examples/scenes.h`, run by hop compiled to WebAssembly and drawn with three.js.

To build it yourself you need [Emscripten](https://emscripten.org):

```sh
source emsdk/emsdk_env.sh
emcmake cmake -B build-web -DHOP_BUILD_WEB=ON -DHOP_BUILD_TESTS=OFF -DHOP_BUILD_EXAMPLES=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-web
python3 -m http.server -d web 8080   # then open http://localhost:8080
```

That writes `web/hop_playground.js` and `.wasm` next to the page. Add `-DHOP_EXAMPLES_ALL_SCALARS=ON` for every scalar in its menus, at about four times the size. The `pages` workflow builds it with that on and deploys it on each push to `main`.

## Building

```sh
mkdir build && cd build
cmake ..
make
ctest
```

Requires a C++17 compiler. Header-only — link against the `hop` CMake interface library to get the include path.

### Examples

`cmake .. -DHOP_BUILD_EXAMPLES=ON` builds the raylib demos in `examples/`. Every demo opens a window; `demo_stress`, `demo_boxpile`, `demo_micro`, `demo_pi_blocks` and `demo_ragdoll` also run the same scene with `--headless` and print numbers instead (`demo_gib_floor` with `--selftest`). `demo_scenes` shows the shared scenes of `examples/scenes.h`, which the two window-less harnesses, `headless_scalars` and `headless_fingerprint`, measure across scalars and solver settings. Every example takes a scalar flag that picks the arithmetic it simulates in:

```sh
./demo_bounce --fixed      # = --fixed16
./demo_ragdoll --headless --fixed32
./demo_stress --headless 600 --double
```

The flags are `--float`, `--fixed16`, `--fixed8` and `--fixed` (an alias for `--fixed16`), and with `-DHOP_EXAMPLES_ALL_SCALARS=ON` also `--double`, `--fixed12` and `--fixed32`. Each type an example can pick is compiled into it, once per position and rotation scalar: the default three make 9 simulators per example, all six make 36 and about four times the build. A second flag, `--rot-float`, `--rot-fixed32` and so on, picks the rotation scalar (`simulator<T, Q>`; without one rotation uses the position scalar):

```sh
./demo_bounce --fixed8 --rot-fixed16
./headless_scalars           # every built pairing against double: spin drift, energy, penetration
```

Most examples default to float. `demo_gib_floor` and `demo_pi_blocks` default to double where it is built, and to float otherwise. The parsing lives in `examples/example_common.h`. Not every scene holds up in every scalar, and that is deliberate: the flags exist to find where range and resolution give out. `fixed8` positions in particular cap speeds at 6 m/s so a squared speed still fits.

`examples/c64` is built separately, with the [llvm-mos SDK](https://github.com/llvm-mos/llvm-mos-sdk): see [its README](examples/c64/README.md).

### Checking performance

`scripts/bench_compare.sh BASE [HEAD]` builds `bench/main.cpp` against two git refs' headers (HEAD defaults to the working tree), runs them interleaved and prints the median change per benchmark:

```sh
scripts/bench_compare.sh main                      # this branch vs main
scripts/bench_compare.sh -f "stress fixed16" -r 7 main
CXX=clang++ scripts/bench_compare.sh main          # codegen differs; check both compilers
```

Run it before merging anything that touches a hot path. The full_tick, stress and mesh scenes time the first 300 ticks of a fresh scene, while bodies are still falling and piling up; a scene left to settle would mostly time sleeping bodies. The mesh scene drops boxes, spheres and capsules on a 4,608-triangle trimesh, the traceable path a game level takes. `scripts/profile_stress.sh` (macOS) samples `demo_stress` for a function-level breakdown.

## Structure

```
include/hop/
  hop.h                  # umbrella header
  fixed8.h               # 8.8 fixed-point type, for hop::lite and small scenes on 8-bit targets
  fixed12.h              # 12.12 fixed-point type (24 bits), for 8-bit targets
  fixed16.h              # 16.16 fixed-point type
  fixed32.h              # 32.32 fixed-point type
  scalar_traits.h        # scalar_traits for float, double and each fixed-point type
  material.h             # a body's surface: restitution and friction
  lite.h                 # hop::lite, the translation-only simulator for 8-bit targets (not in hop.h): includes lite/
  learned.h              # hop::learned, an experiment: a trained neural net stepping a scene behind the simulator's calls (not in hop.h)
  lite/                  # hop::lite's parts, as hop's own files are
    config.h             # the names lite shares with hop, link_type and simulator_config
    sweep.h              # sweep_point_rounded_box, the one pair test
    solid.h              # lite::solid, a body as add_body gives it
    constraint.h         # lite::constraint, a link as add_spring and the rest give it
    simulator.h          # lite::simulator
    platform.h           # HOP_LITE_ build switches and the types the platform hooks take
  body_flags.h           # body_static, body_trigger, body_no_gravity: add_body's flags, lite's and the simulator's
  simulator.h            # physics simulation loop
  solid.h                # dynamic/static physics body
  shape.h                # collision geometry (box, sphere, capsule, convex)
  constraint.h           # spring/damper constraints
  collision.h            # collision result data
  collide.h              # swept-collision routines (shape-vs-segment + solid-pair dispatch)
  manager.h              # spatial partitioning interface
  bvh.h                  # bounding volume hierarchy
  bvh_manager.h          # BVH-based manager implementation
  trace_query.h          # what one trace meets: scope bits, back-face culling, a per-feature filter
  traceable.h            # custom shape interface
  traceables/            # optional, not in hop.h
    triangle_collision.h # per-triangle sweeps shared by the mesh traceables
    trimesh_traceable.h  # triangle mesh over a BVH
    heightfield_traceable.h # regular height grid
    plane_traceable.h    # infinite half-space
    simple_traceable.h   # the smallest traceable: one hit, unturned, no query; hop::lite's level geometry
    simple_traceable_adapter.h # make_traceable: a simple_traceable for a hop::shape
  fwd.h                  # forward declarations
  math/
    vec3.h               # 3D vector
    aa_box.h             # axis-aligned bounding box
    rounded_box.h        # a box grown by a radius: sphere, box and axis capsule in one; hop::lite's body shape
    sphere.h             # sphere
    capsule.h            # capsule (swept sphere)
    segment.h            # line segment
    plane.h              # half-space plane
    convex_solid.h       # convex polyhedron
    mat3.h               # 3×3 matrix
    quat.h               # quaternion
    wide.h               # SSE2/AVX2 float lanes for the coloured contact solver
    mixed.h              # arithmetic across a position and a rotation scalar (simulator<T, Q>)
    fused.h              # fixed-point sums of products, rounded once
    support.h            # support functions + convex-solid vertex enumeration
    gjk.h                # GJK closest-point distance + conservative-advancement sweep
    intersect.h          # intersection tests
    bounding.h           # bounding box computation
    project.h            # point/segment projection + segment-segment closest points
    triangle.h           # point/segment-vs-triangle closest points
```

## License

MIT License. See [LICENSE](LICENSE) for details.
