#pragma once

// For small helpers on hot paths, such as the solver's per-contact visits, which the
// sweeps call in their innermost loops: left to itself the compiler may outline them,
// and a fixed-point pile then runs ~10% slower.
#ifndef HOP_FORCE_INLINE
#if defined(_MSC_VER)
#define HOP_FORCE_INLINE __forceinline
#elif defined(__GNUC__)
#define HOP_FORCE_INLINE inline __attribute__((always_inline))
#else
#define HOP_FORCE_INLINE inline
#endif
#endif
