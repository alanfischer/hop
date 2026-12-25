#pragma once

#include <hop/math/vec3.h>
#include <limits>
#include <type_traits>

namespace hop {

namespace detail {
// The raw values a fixed-point T can hold: its own max_raw/min_raw where it declares
// them (fixed12 keeps 24 bits in an int32_t), else all of the storage type.
template <typename T, typename = void> struct raw_range {
	using R = decltype(T::raw);
	static constexpr R max = std::numeric_limits<R>::max();
	static constexpr R min = std::numeric_limits<R>::min();
};
template <typename T> struct raw_range<T, std::void_t<decltype(T::max_raw), decltype(T::min_raw)>> {
	static constexpr auto max = T::max_raw;
	static constexpr auto min = T::min_raw;
};
} // namespace detail

template <typename T> struct segment {
	vec3<T> origin;
	vec3<T> direction;

	constexpr segment() = default;
	constexpr segment(const segment & s) : origin(s.origin), direction(s.direction) {}

	segment & set(const segment & s) {
		origin = s.origin;
		direction = s.direction;
		return *this;
	}

	segment & set_start_end(const vec3<T> & start, const vec3<T> & end) {
		origin = start;
		direction.set(end.x - start.x, end.y - start.y, end.z - start.z);
		return *this;
	}

	segment & set_start_dir(const vec3<T> & start, const vec3<T> & dir) {
		origin = start;
		direction = dir;
		return *this;
	}

	segment & reset() {
		origin.reset();
		direction.reset();
		return *this;
	}

	vec3<T> get_end_point() const { return { origin.x + direction.x, origin.y + direction.y, origin.z + direction.z }; }

	vec3<T> & get_end_point(vec3<T> & result) const {
		result.x = origin.x + direction.x;
		result.y = origin.y + direction.y;
		result.z = origin.z + direction.z;
		return result;
	}

	bool operator==(const segment & s) const { return origin == s.origin && direction == s.direction; }
	bool operator!=(const segment & s) const { return !(*this == s); }
};

// Whether T can carry a trace of `seg`. Floating point: finite, and no displacement
// component past max_trace_component(). Fixed point: the end point doesn't wrap, which
// it otherwise does silently (fixed16 past ±32k, fixed12 past ±2k).
template <typename T> inline bool in_trace_range(const segment<T> & seg) {
	using tr = scalar_traits<T>;
	if constexpr (is_fixed_scalar_v<T>) {
		auto fits = [](T a, T b) {
			using range = detail::raw_range<T>;
			return b.raw >= 0 ? a.raw <= range::max - b.raw : a.raw >= range::min - b.raw;
		};
		return fits(seg.origin.x, seg.direction.x) && fits(seg.origin.y, seg.direction.y) &&
		       fits(seg.origin.z, seg.direction.z);
	} else {
		const T limit = tr::max_trace_component();
		return tr::is_real(seg.origin.x) && tr::is_real(seg.origin.y) && tr::is_real(seg.origin.z) &&
		       tr::abs(seg.direction.x) <= limit && tr::abs(seg.direction.y) <= limit &&
		       tr::abs(seg.direction.z) <= limit;
	}
}

} // namespace hop
