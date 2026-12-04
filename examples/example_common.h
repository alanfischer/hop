// example_common.h — shared command-line handling for the examples.
//
// Every example takes a scalar flag that picks the arithmetic it runs in:
//
//   --float    float  (the default for most examples)
//   --double   double
//   --fixed16  16.16 fixed point
//   --fixed12  12.12 fixed point (24 bits; made for 8-bit targets)
//   --fixed32  32.32 fixed point
//   --fixed8   8.8 fixed point (16 bits, ±128: small scenes only)
//   --fixed    same as --fixed16
//
// That is the position scalar: positions, velocities, masses. Orientations can be
// kept in a second, more precise one (simulator<T, Q>; see hop/math/mixed.h):
//
//   --rot-double, --rot-fixed12, --rot-fixed16, --rot-fixed32
//
// Without one, rotation uses the position scalar, as hop always has. Only pairings
// whose rotation scalar is at least as precise as the position scalar are built
// (fixed8 with fixed12/16/32, fixed12 with fixed16/32, fixed16 with fixed32, float
// with double); scalar_pairs_usage() lists them.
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
		static char buf[40];
		std::snprintf(buf, sizeof buf, "%s / %s", scalar_name<T>(), scalar_name<Q>());
		return buf;
	}
}

inline const char * scalar_usage() { return "--float | --double | --fixed8 | --fixed12 | --fixed16 | --fixed32 | --fixed (= --fixed16)"; }
inline const char * scalar_pairs_usage() {
	return "rotation: --rot-double (with --float), --rot-fixed12 (with --fixed8), --rot-fixed16 (with --fixed8, --fixed12), "
	       "--rot-fixed32 (with --fixed8, --fixed12, --fixed16)";
}

// Reads and removes any scalar flag from argv (argc is updated to match).
// Returns `def` when no scalar flag is present.
inline scalar_kind parse_scalar(int & argc, char ** argv, scalar_kind def = scalar_kind::float_) {
	static const struct {
		const char * flag;
		scalar_kind kind;
	} flags[] = {
		{ "--float", scalar_kind::float_ },     { "--double", scalar_kind::double_ },
		{ "--fixed", scalar_kind::fixed16 },    { "--fixed16", scalar_kind::fixed16 },
		{ "--fixed12", scalar_kind::fixed12 },  { "--fixed32", scalar_kind::fixed32 },
		{ "--fixed8", scalar_kind::fixed8 },
	};
	scalar_kind kind = def;
	int out = 1;
	for (int i = 1; i < argc; ++i) {
		bool matched = false;
		for (const auto & f : flags)
			if (std::strcmp(argv[i], f.flag) == 0) {
				kind = f.kind;
				matched = true;
				break;
			}
		if (!matched)
			argv[out++] = argv[i];
	}
	argc = out;
	argv[argc] = nullptr;
	return kind;
}

// Calls f(scalar_tag<T>{}) with the T that `kind` names, returning its result.
// All five instantiations must return the same type.
template <typename F> auto with_scalar(scalar_kind kind, F && f) {
	switch (kind) {
	case scalar_kind::double_: return f(scalar_tag<double> {});
	case scalar_kind::fixed8: return f(scalar_tag<hop::fixed8> {});
	case scalar_kind::fixed12: return f(scalar_tag<hop::fixed12> {});
	case scalar_kind::fixed16: return f(scalar_tag<hop::fixed16> {});
	case scalar_kind::fixed32: return f(scalar_tag<hop::fixed32> {});
	case scalar_kind::float_: break;
	}
	return f(scalar_tag<float> {});
}

// A position scalar and a rotation scalar; `rotation` equal to `position` for one type.
struct scalar_pair {
	scalar_kind position;
	scalar_kind rotation;
};

// parse_scalar for the position flag, plus any --rot-* flag (removed from argv too).
inline scalar_pair parse_scalars(int & argc, char ** argv, scalar_kind def = scalar_kind::float_) {
	static const struct {
		const char * flag;
		scalar_kind kind;
	} flags[] = {
		{ "--rot-float", scalar_kind::float_ },     { "--rot-double", scalar_kind::double_ },
		{ "--rot-fixed8", scalar_kind::fixed8 },    { "--rot-fixed12", scalar_kind::fixed12 },
		{ "--rot-fixed16", scalar_kind::fixed16 },  { "--rot-fixed32", scalar_kind::fixed32 },
	};
	bool rot_given = false;
	scalar_kind rot = def;
	int out = 1;
	for (int i = 1; i < argc; ++i) {
		bool matched = false;
		for (const auto & f : flags)
			if (std::strcmp(argv[i], f.flag) == 0) {
				rot = f.kind;
				rot_given = true;
				matched = true;
				break;
			}
		if (!matched)
			argv[out++] = argv[i];
	}
	argc = out;
	argv[argc] = nullptr;
	const scalar_kind pos = parse_scalar(argc, argv, def);
	return { pos, rot_given ? rot : pos };
}

// Calls f(scalar_tag<T>{}, scalar_tag<Q>{}) for the pairing `kinds` names. A pairing
// that is not built prints the ones that are and exits.
template <typename F> auto with_scalars(scalar_pair kinds, F && f) {
	using K = scalar_kind;
	if (kinds.rotation != kinds.position) {
		const K p = kinds.position, r = kinds.rotation;
		if (p == K::float_ && r == K::double_)
			return f(scalar_tag<float> {}, scalar_tag<double> {});
		if (p == K::fixed8 && r == K::fixed12)
			return f(scalar_tag<hop::fixed8> {}, scalar_tag<hop::fixed12> {});
		if (p == K::fixed8 && r == K::fixed16)
			return f(scalar_tag<hop::fixed8> {}, scalar_tag<hop::fixed16> {});
		if (p == K::fixed8 && r == K::fixed32)
			return f(scalar_tag<hop::fixed8> {}, scalar_tag<hop::fixed32> {});
		if (p == K::fixed12 && r == K::fixed16)
			return f(scalar_tag<hop::fixed12> {}, scalar_tag<hop::fixed16> {});
		if (p == K::fixed12 && r == K::fixed32)
			return f(scalar_tag<hop::fixed12> {}, scalar_tag<hop::fixed32> {});
		if (p == K::fixed16 && r == K::fixed32)
			return f(scalar_tag<hop::fixed16> {}, scalar_tag<hop::fixed32> {});
		std::fprintf(stderr, "that position/rotation pairing is not built; %s\n", scalar_pairs_usage());
		std::exit(2);
	}
	return with_scalar(kinds.position, [&](auto tag) { return f(tag, tag); });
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
