// example_common.h — shared command-line handling for the examples.
//
// Every example takes a scalar flag that picks the arithmetic it runs in:
//
//   --float    float  (the default for most examples)
//   --fixed16  16.16 fixed point
//   --fixed8   8.8 fixed point (16 bits, ±128: small scenes only)
//   --fixed    same as --fixed16
//
// and, in a build with -DHOP_EXAMPLES_ALL_SCALARS=ON:
//
//   --double   double
//   --fixed12  12.12 fixed point (24 bits; made for 8-bit targets)
//   --fixed32  32.32 fixed point
//
// That is the position scalar: positions, velocities, masses. Orientations and angular
// velocities can be kept in a second one, usually more precise (simulator<T, Q>; see
// hop/math/mixed.h):
//
//   --rot-float, --rot-fixed8, --rot-fixed16, and with all scalars built --rot-double,
//   --rot-fixed12, --rot-fixed32
//
// Without one, rotation uses the position scalar, as hop always has. Every pairing of
// the built types is available, the unpromising ones included (a rotation scalar
// coarser than the position scalar, or floating point beside fixed point, which gives
// up cross-platform determinism): the flags are there to try. Each one is a whole
// simulator compiled into every example, which is why only three types are built by
// default (9 pairings, against 36 for all six).
//
// The flags may appear anywhere on the command line; parse_scalars() removes them
// from argv, so an example's own argument handling (including positional
// arguments) never sees them. If more than one of a kind is given, the last wins.
//
// Typical main():
//
//   int main(int argc, char ** argv) {
//       const ex::scalar_pair kinds = ex::parse_scalars(argc, argv);
//       return ex::with_scalars(kinds, [&](auto t, auto q) {
//           return run<typename decltype(t)::type, typename decltype(q)::type>();
//       });
//   }
//
// Not every example behaves well in every scalar type — fixed16, in particular,
// wraps past ±32768 and has ~1.5e-5 resolution. That is intended: the flag is
// there to probe those limits, not to promise every scene survives them.

#pragma once

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/hop.h>
#include <string>
#include <type_traits>

namespace ex {

enum class scalar_kind { float_, double_, fixed8, fixed12, fixed16, fixed32 };

template <typename T> struct scalar_tag {
	using type = T;
};

template <typename T> constexpr const char * scalar_name() {
	if constexpr (std::is_same_v<T, float>)
		return "float";
	else if constexpr (std::is_same_v<T, double>)
		return "double";
	else if constexpr (std::is_same_v<T, hop::fixed8>)
		return "fixed8";
	else if constexpr (std::is_same_v<T, hop::fixed12>)
		return "fixed12";
	else if constexpr (std::is_same_v<T, hop::fixed16>)
		return "fixed16";
	else if constexpr (std::is_same_v<T, hop::fixed32>)
		return "fixed32";
	else
		static_assert(!sizeof(T), "unknown scalar type");
}

// "fixed8" when position and rotation share a type, "fixed8 / fixed32" when they don't.
template <typename T, typename Q> const char * scalar_name() {
	if constexpr (std::is_same_v<T, Q>)
		return scalar_name<T>();
	else {
		static const std::string name = std::string(scalar_name<T>()) + " / " + scalar_name<Q>();
		return name.c_str();
	}
}

// Whether double, fixed12 and fixed32 are built as well as float, fixed16 and fixed8.
// Each type an example can pick is compiled into it once per position and rotation:
// three types are 9 simulators, all six are 36. The CMake option of the same name
// sets it.
#if defined(HOP_EXAMPLES_ALL_SCALARS)
constexpr bool all_scalars = true;
#else
constexpr bool all_scalars = false;
#endif

constexpr bool scalar_built(scalar_kind kind) {
	return all_scalars || kind == scalar_kind::float_ || kind == scalar_kind::fixed16 || kind == scalar_kind::fixed8;
}

// The flag names, after "--" for position and "--rot-" for rotation.
struct scalar_flag {
	const char * name;
	scalar_kind kind;
};
inline constexpr scalar_flag scalar_flags[] = {
	{ "float", scalar_kind::float_ },  { "double", scalar_kind::double_ },   { "fixed8", scalar_kind::fixed8 },
	{ "fixed12", scalar_kind::fixed12 }, { "fixed16", scalar_kind::fixed16 }, { "fixed32", scalar_kind::fixed32 },
	{ "fixed", scalar_kind::fixed16 },
};

// The built flags with a prefix, as "--float | --fixed8 | ...".
inline std::string scalar_usage(const char * prefix = "--") {
	std::string out;
	for (const auto & f : scalar_flags)
		if (scalar_built(f.kind) && std::strcmp(f.name, "fixed") != 0)
			out += (out.empty() ? "" : " | ") + std::string(prefix) + f.name;
	return out;
}

// Reads and removes every flag `prefix` + a scalar name from argv (argc follows); the
// last one wins. `def` when there is none.
inline scalar_kind take_scalar_flag(int & argc, char ** argv, const char * prefix, scalar_kind def) {
	const size_t n = std::strlen(prefix);
	int out = 1;
	for (int i = 1; i < argc; ++i) {
		bool matched = false;
		if (std::strncmp(argv[i], prefix, n) == 0)
			for (const auto & f : scalar_flags)
				if (std::strcmp(argv[i] + n, f.name) == 0) {
					def = f.kind;
					matched = true;
					break;
				}
		if (!matched)
			argv[out++] = argv[i];
	}
	argc = out;
	argv[argc] = nullptr;
	return def;
}

// Removes every `flag` from argv (argc follows) and says whether there was one: for
// switches like --headless, so the positional arguments after it read the same.
inline bool take_flag(int & argc, char ** argv, const char * flag) {
	bool found = false;
	int out = 1;
	for (int i = 1; i < argc; ++i) {
		if (std::strcmp(argv[i], flag) == 0)
			found = true;
		else
			argv[out++] = argv[i];
	}
	argc = out;
	argv[argc] = nullptr;
	return found;
}

// Calls f(scalar_tag<T>{}) with the T that `kind` names, returning its result.
// Every instantiation must return the same type. A kind that isn't built runs float.
template <typename F> auto with_scalar(scalar_kind kind, F && f) {
	switch (kind) {
	case scalar_kind::fixed8: return f(scalar_tag<hop::fixed8> {});
	case scalar_kind::fixed16: return f(scalar_tag<hop::fixed16> {});
	case scalar_kind::double_: if constexpr (all_scalars) return f(scalar_tag<double> {}); break;
	case scalar_kind::fixed12: if constexpr (all_scalars) return f(scalar_tag<hop::fixed12> {}); break;
	case scalar_kind::fixed32: if constexpr (all_scalars) return f(scalar_tag<hop::fixed32> {}); break;
	case scalar_kind::float_: break;
	}
	return f(scalar_tag<float> {});
}

// A position scalar and a rotation scalar; `rotation` equal to `position` for one type.
struct scalar_pair {
	scalar_kind position;
	scalar_kind rotation;
};

// Reads and removes the position flag (--float, ...) and rotation flag (--rot-float,
// ...) from argv. Rotation defaults to the position scalar. An example whose own
// default isn't built (demo_pi_blocks and demo_gib_floor default to double) runs in
// float; asking for a type that isn't built says so and exits.
inline scalar_pair parse_scalars(int & argc, char ** argv, scalar_kind def = scalar_kind::float_) {
	const scalar_kind rot_flag = take_scalar_flag(argc, argv, "--rot-", scalar_kind(-1));
	const scalar_kind pos = take_scalar_flag(argc, argv, "--", scalar_built(def) ? def : scalar_kind::float_);
	const scalar_kind rot = rot_flag == scalar_kind(-1) ? pos : rot_flag;
	if (!scalar_built(pos) || !scalar_built(rot)) {
		std::fprintf(stderr, "that scalar is only built with -DHOP_EXAMPLES_ALL_SCALARS=ON; this build has %s and %s\n",
		             scalar_usage().c_str(), scalar_usage("--rot-").c_str());
		std::exit(2);
	}
	return { pos, rot };
}

// Calls f(scalar_tag<T>{}, scalar_tag<Q>{}) for the pairing `kinds` names.
template <typename F> auto with_scalars(scalar_pair kinds, F && f) {
	return with_scalar(kinds.position, [&](auto t) { return with_scalar(kinds.rotation, [&](auto q) { return f(t, q); }); });
}

// A literal in any scalar type: ex::num<T>(0.75). Fixed-point goes through
// float, so it inherits float's precision, which is plenty for scene setup.
template <typename T> constexpr T num(double d) {
	if constexpr (hop::is_fixed_scalar_v<T>)
		return T::from_float(static_cast<float>(d));
	else
		return static_cast<T>(d);
}

template <typename T> hop::vec3<T> vec(double x, double y, double z) { return { num<T>(x), num<T>(y), num<T>(z) }; }

template <typename T> double dbl(T v) {
	if constexpr (std::is_floating_point_v<T>)
		return static_cast<double>(v);
	else
		return hop::scalar_traits<T>::to_float(v);
}

} // namespace ex
