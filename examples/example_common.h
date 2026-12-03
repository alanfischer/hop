// example_common.h — shared command-line handling for the examples.
//
// Every example takes a scalar flag that picks the arithmetic it runs in:
//
//   --float    float  (the default for most examples)
//   --double   double
//   --fixed16  16.16 fixed point
//   --fixed12  12.12 fixed point (24 bits; made for 8-bit targets)
//   --fixed32  32.32 fixed point
//   --fixed    same as --fixed16
//
// The flag may appear anywhere on the command line; parse_scalar() removes it
// from argv, so an example's own argument handling (including positional
// arguments) never sees it. If more than one is given, the last one wins.
//
// Typical main():
//
//   int main(int argc, char ** argv) {
//       const ex::scalar_kind kind = ex::parse_scalar(argc, argv);
//       return ex::with_scalar(kind, [&](auto tag) {
//           using T = typename decltype(tag)::type;
//           return run<T>();
//       });
//   }
//
// Not every example behaves well in every scalar type — fixed16, in particular,
// wraps past ±32768 and has ~1.5e-5 resolution. That is intended: the flag is
// there to probe those limits, not to promise every scene survives them.

#pragma once

#include <cstring>
#include <hop/hop.h>
#include <type_traits>

namespace ex {

enum class scalar_kind { float_, double_, fixed12, fixed16, fixed32 };

template <typename T> struct scalar_tag {
	using type = T;
};

template <typename T> constexpr const char * scalar_name() {
	if constexpr (std::is_same_v<T, float>)
		return "float";
	else if constexpr (std::is_same_v<T, double>)
		return "double";
	else if constexpr (std::is_same_v<T, hop::fixed12>)
		return "fixed12";
	else if constexpr (std::is_same_v<T, hop::fixed16>)
		return "fixed16";
	else if constexpr (std::is_same_v<T, hop::fixed32>)
		return "fixed32";
	else
		static_assert(!sizeof(T), "unknown scalar type");
}

inline const char * scalar_usage() { return "--float | --double | --fixed12 | --fixed16 | --fixed32 | --fixed (= --fixed16)"; }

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
	case scalar_kind::fixed12: return f(scalar_tag<hop::fixed12> {});
	case scalar_kind::fixed16: return f(scalar_tag<hop::fixed16> {});
	case scalar_kind::fixed32: return f(scalar_tag<hop::fixed32> {});
	case scalar_kind::float_: break;
	}
	return f(scalar_tag<float> {});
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
