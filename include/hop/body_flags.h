#pragma once

#include <cstdint>

namespace hop {

// What kind of body add_body makes: hop::lite::world's (where they began) and
// hop::simulator's, so one call makes the same body in either.
enum body_flags : uint8_t {
	body_static = 1,     // never moved by its world's update; infinite mass
	body_trigger = 2,    // never collides
	body_no_gravity = 4, // gravity doesn't act on it
};

} // namespace hop
