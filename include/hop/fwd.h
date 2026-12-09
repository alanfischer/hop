#pragma once

// The storage class of hop's per-thread scratch buffers. A single-threaded target
// without thread-local storage (a bare-metal Amiga, say) can define it as static.
#ifndef HOP_THREAD_LOCAL
#define HOP_THREAD_LOCAL thread_local
#endif

namespace hop {

struct fixed8;
struct fixed12;
struct fixed16;
struct fixed32;
template <typename T> struct vec3;
template <typename T> struct mat3;
template <typename T> struct quat;
template <typename T> struct aa_box;
template <typename T> struct sphere;
template <typename T> struct capsule;
template <typename T> struct segment;
template <typename T> struct plane;
template <typename T> struct convex_solid;
template <typename T, typename Q = T> struct collision;
template <typename T, typename Q = T> struct contact_list;
template <typename T, typename Q = T> class traceable;
template <typename T, typename Q = T> class manager;
template <typename T, typename Q = T> class shape;
template <typename T, typename Q = T> class solid;
template <typename T, typename Q = T> class constraint;
template <typename T, typename Q = T> class simulator;

} // namespace hop
