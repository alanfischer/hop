#pragma once

// hop::lite — a small translation-only simulator for 8-bit targets.
//
// The full hop::simulator needs hundreds of kilobytes of 6502 code. lite keeps hop's
// swept-collision idea and its scalar types, and gives up everything an 8-bit machine
// can't afford:
//
//   - No rotation. Bodies translate only.
//   - One body shape: a rounded axis-aligned box (hop::rounded_box), i.e. a box "core" of half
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
//   - Trigger bodies, which never collide but can be asked what they overlap, and
//     what touched them anywhere a body stopped during the last update.
//   - Optionally, one traceable: static geometry beyond the bodies (a BSP's hulls, a
//     heightfield) that they are swept against too. lite::traceable is hop's
//     simple_traceable (hop/traceables/simple_traceable.h): hop::traceable cut to what
//     lite has, which a hop::simulator takes too (make_traceable). A simulator without one
//     never calls it.
//
// It is written for the 6502 as much as C++ allows: fixed capacity, bodies stored
// as a structure of arrays indexed by uint8_t, no heap, no virtual calls. On a
// 64-bit host it is simply a small simulator; templated on the scalar type, it runs
// in double, float, fixed16, fixed12 or fixed8, and the last two give the same bits
// everywhere.
//
// So that one game or scene builds against either simulator, lite also takes hop's calls
// for what it hasn't got, and ignores them. All of them, in one place:
//
//   solid       set_inertia, set_angular_velocity, set_orientation_from_quat: nothing turns.
//               get_angular_velocity is zero and get_orientation_quat the identity.
//               set_material: only its restitution is used (combined by the minimum,
//               whatever the material says); there is no friction.
//   constraint  set_local_anchor_a and _b: a link holds its bodies by their centres, and
//               the getters give zero.
//   add_rope, add_anchor_rope    a stiffness and damping: lite's ropes are hard limits.
//
// simulator::has_rotation and has_friction (true in hop::simulator) tell a game which it has.
//
// The code is in hop/lite/, a file for each part, as hop's own are:
//
//   config.h      the names lite shares with hop, link_type and simulator_config
//   sweep.h       sweep_point_rounded_box, the one pair test
//   solid.h       lite::solid, a body as add_body gives it
//   constraint.h  lite::constraint, a link as add_spring and the rest give it
//   simulator.h   lite::simulator
//   platform.h    the HOP_LITE_ build switches and the types the platform hooks take
//
// Include this file, not those.

#include <hop/lite/platform.h>
#include <hop/lite/config.h>
#include <hop/lite/sweep.h>
#include <hop/lite/solid.h>
#include <hop/lite/constraint.h>
#include <hop/lite/simulator.h>
