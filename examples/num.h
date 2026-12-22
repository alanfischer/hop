// num.h — numbers in any scalar type, for scenes. Light enough for the 6502 builds.

#pragma once

#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>

namespace ex {

// A literal in any scalar type: ex::num<T>(0.75). Fixed-point goes through
// float, so it inherits float's precision, which is plenty for scene setup.
template <typename T> constexpr T num(double d) {
	if constexpr (hop::is_fixed_scalar_v<T>)
		return T::from_float(static_cast<float>(d));
	else
		return static_cast<T>(d);
}

template <typename T> hop::vec3<T> vec(double x, double y, double z) { return { num<T>(x), num<T>(y), num<T>(z) }; }

} // namespace ex
