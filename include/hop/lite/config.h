#pragma once

// hop::lite's names and settings: the types it shares with hop, link_type and
// simulator_config. Part of hop/lite.h.

#include <cstdint>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>
#include <hop/traceables/simple_traceable.h>
#include <hop/body_flags.h>

namespace hop {
namespace lite {

// A body's shape, the hits sweeps find, and the static geometry they're swept against
// are hop's simple ones (hop/traceables/simple_traceable.h), so a level written for lite
// serves a hop::simulator unchanged.
template <typename T> using sweep_hit = hop::simple_sweep_hit<T>;
template <typename T> using trace_hit = hop::simple_trace_hit<T>;
template <typename T> using traceable = hop::simple_traceable<T>;

// A body's flags are hop's (hop/body_flags.h), which a hop::simulator's add_body takes too.
using hop::body_flags;
using hop::body_static;
using hop::body_trigger;
using hop::body_no_gravity;

enum class link_type : uint8_t {
	spring, // pulls when stretched, pushes when compressed
	rope,   // can't be stretched past its length; slack shorter than it
	none,   // removed (simulator::remove_constraint): its index waits for the next link added
};

// A simulator's settings: hop::simulator_config's names, for the settings lite has, so a
// game sets them the same way on either simulator. Hand it to the constructor or to
// simulator::set_config; to change one, take get_config(), change it and set_config() it
// back.
template <typename T> struct simulator_config {
	using tr = scalar_traits<T>;
	// Every body's acceleration but static ones, triggers and body_no_gravity.
	vec3<T> gravity { T {}, T {}, -tr::from_milli(9810) };
	// Closing speeds at or below this get no restitution bounce: a resting body settles
	// instead of chattering.
	T micro_collision_threshold = tr::one();
	// How many times a body may hit something and sweep on within one tick (hop's
	// default is 16; lite's bodies are few and its levels plain).
	int max_collision_iterations = 4;
};

} // namespace lite
} // namespace hop
