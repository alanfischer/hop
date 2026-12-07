// viewer.h — shared raylib drawing for the examples that also run headless.
//
// Draws any solid from the shapes it holds (box, sphere, capsule, convex_solid), and
// any simulator's constraints, so a demo whose scene comes from scenes.h, or one built
// inline, needs no drawing code of its own. Also an orbit camera (drag with the left
// mouse button or use the arrow keys, wheel or +/- to zoom) and a speed-to-colour ramp.
//
// demo_stress draws its 6,859 spheres itself, more cheaply.
//
// hop is Z-up and raylib Y-up: to_rl swaps Y and Z.

#pragma once

#include <algorithm>
#include <cmath>
#include <hop/hop.h>
#include <raylib.h>
#include <rlgl.h>
#include <utility>
#include <vector>
#include "example_common.h"

namespace view {

// A scalar as float, for drawing and for printed stats; exact when T is float.
template <typename T> float fl(T v) { return static_cast<float>(ex::dbl(v)); }

template <typename T> Vector3 to_rl(const hop::vec3<T> & v) { return { fl(v.x), fl(v.z), fl(v.y) }; }

// Speed to colour: blue (still), green, yellow, red at `fast` and above.
inline Color heat_color(float speed, float fast = 12.0f) {
	const float t = std::min(speed / fast, 1.0f);
	if (t < 0.5f) {
		const float s = t * 2.0f;
		return { 0, (unsigned char)(80 + 175 * s), (unsigned char)(255 - 200 * s), 255 };
	}
	const float s = (t - 0.5f) * 2.0f;
	return { (unsigned char)(255 * s), (unsigned char)(255 * (1.0f - s)), 0, 255 };
}

// What fixed solids are drawn in; moving ones go by speed, and grey asleep.
inline constexpr Color fixed_color = { 150, 120, 90, 255 };

inline Color darker(Color c, float k = 0.55f) {
	return { (unsigned char)(c.r * k), (unsigned char)(c.g * k), (unsigned char)(c.b * k), c.a };
}

// A colour lit from above and to one side, for a face whose outward direction (raylib
// frame, any length) is n: flat faces at different angles then read apart.
inline Color shaded(Color c, Vector3 n) {
	const float len = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
	const float lit = len > 0 ? (n.x * 0.32f + n.y * 0.88f + n.z * 0.36f) / len : 1;
	return darker(c, 0.45f + 0.55f * std::max(lit, 0.0f));
}

// A point in the solid's local frame, in raylib's world frame.
template <typename S, typename T> Vector3 world_point(const S & s, const hop::vec3<T> & local) {
	hop::vec3<T> w;
	hop::mul(w, s.get_orientation(), local);
	hop::add(w, s.get_position());
	return to_rl(w);
}

// draw_solid draws a solid's faces in one pass and its edges in the other, so that
// draw_solids can do every body's faces and then every body's edges: raylib starts a
// new draw call each time it switches between triangles and lines.
enum class pass { faces, edges };

template <typename S, typename T> void draw_box(const S & s, const hop::aa_box<T> & b, Color fill, pass p) {
	Vector3 c[8];
	for (int i = 0; i < 8; ++i)
		c[i] = world_point(s, hop::vec3<T>((i & 1) ? b.maxs.x : b.mins.x, (i & 2) ? b.maxs.y : b.mins.y,
		                                   (i & 4) ? b.maxs.z : b.mins.z));
	if (p == pass::edges) {
		const Color wire = darker(fill);
		for (int i = 0; i < 8; ++i)
			for (int k = 1; k < 8; k <<= 1)
				if (i < (i ^ k))
					DrawLine3D(c[i], c[i ^ k], wire);
		return;
	}
	static const int faces[6][4] = { { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 },
	                                 { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
	const Vector3 mid = { (c[0].x + c[7].x) / 2, (c[0].y + c[7].y) / 2, (c[0].z + c[7].z) / 2 };
	for (auto & f : faces) {
		const Vector3 fc = { (c[f[0]].x + c[f[2]].x) / 2, (c[f[0]].y + c[f[2]].y) / 2, (c[f[0]].z + c[f[2]].z) / 2 };
		const Color shade = shaded(fill, { fc.x - mid.x, fc.y - mid.y, fc.z - mid.z });
		DrawTriangle3D(c[f[0]], c[f[1]], c[f[2]], shade);
		DrawTriangle3D(c[f[0]], c[f[2]], c[f[3]], shade);
	}
}

// A convex_solid's faces: for each plane, the solid's vertices on it (hop caches them
// in cs.vertices, one copy per plane triple, so a vertex where four planes meet comes
// four times), each once, in order round their centre.
template <typename S, typename T> void draw_convex(const S & s, const hop::convex_solid<T> & cs, Color fill, pass p) {
	using v3 = hop::vec3<double>;
	hop::ensure_vertices(cs);
	const Color wire = darker(fill);
	for (const auto & pl : cs.planes) {
		const v3 n = hop::vec3_cast<double>(pl.normal);
		const double d = ex::dbl(pl.distance);
		std::vector<v3> face;
		for (const auto & vt : cs.vertices) {
			const v3 v = hop::vec3_cast<double>(vt);
			if (std::fabs(hop::dot(n, v) - d) > 1e-4)
				continue;
			bool seen = false;
			for (const auto & f : face) {
				v3 e;
				hop::sub(e, f, v);
				seen |= hop::dot(e, e) < 1e-8;
			}
			if (!seen)
				face.push_back(v);
		}
		if (face.size() < 3)
			continue;
		v3 c;
		for (const auto & v : face)
			hop::add(c, v);
		hop::div(c, static_cast<double>(face.size()));
		// Two axes in the plane, to sort the face's vertices by angle.
		v3 u, w;
		hop::sub(u, face[0], c);
		hop::cross(w, n, u);
		std::vector<std::pair<double, v3>> ring;
		for (const auto & v : face) {
			v3 e;
			hop::sub(e, v, c);
			ring.push_back({ std::atan2(hop::dot(e, w), hop::dot(e, u)), v });
		}
		std::sort(ring.begin(), ring.end(), [](const auto & a, const auto & b) { return a.first < b.first; });
		auto at = [&](const v3 & v) { return world_point(s, hop::vec3_cast<T>(v)); };
		const Vector3 cw = at(c);
		v3 out = c;
		hop::add(out, n);
		const Vector3 ow = at(out);
		const Color shade = shaded(fill, { ow.x - cw.x, ow.y - cw.y, ow.z - cw.z });
		for (size_t i = 0; i < ring.size(); ++i) {
			const Vector3 a = at(ring[i].second), b = at(ring[(i + 1) % ring.size()].second);
			if (p == pass::faces)
				DrawTriangle3D(cw, a, b, shade);
			else
				DrawLine3D(a, b, wire);
		}
	}
}

// One pass of every shape of a solid. Spheres carry a body-fixed axle so their spin
// shows. Faces are drawn with backface culling off (draw_solids turns it off).
template <typename T, typename Q> void draw_solid(const hop::solid<T, Q> & s, Color fill, pass p) {
	const Color wire = darker(fill);
	for (const auto & sh : s.get_shapes()) {
		switch (sh->get_type()) {
		case hop::shape_type::box:
			draw_box(s, sh->get_box(), fill, p);
			break;
		case hop::shape_type::sphere: {
			const auto & sp = sh->get_sphere();
			const float r = fl(sp.radius);
			const Vector3 c = world_point(s, sp.origin);
			if (p == pass::faces) {
				DrawSphereEx(c, r, 6, 8, fill);
				break;
			}
			DrawSphereWires(c, r * 1.002f, 6, 8, darker(fill, 0.8f));
			hop::vec3<T> pole(sp.origin.x, sp.origin.y, sp.origin.z + sp.radius), anti(sp.origin.x, sp.origin.y, sp.origin.z - sp.radius);
			DrawLine3D(world_point(s, pole), world_point(s, anti), wire);
			break;
		}
		case hop::shape_type::capsule: {
			const auto & cp = sh->get_capsule();
			hop::vec3<T> end = cp.origin;
			hop::add(end, cp.direction);
			const Vector3 a = world_point(s, cp.origin), b = world_point(s, end);
			const float r = fl(cp.radius);
			if (p == pass::faces)
				DrawCapsule(a, b, r, 8, 6, fill);
			else
				DrawCapsuleWires(a, b, r, 8, 6, wire);
			break;
		}
		case hop::shape_type::convex_solid:
			draw_convex(s, sh->get_convex_solid(), fill, p);
			break;
		default:
			break;
		}
	}
}

// Every solid in `bodies` (shared_ptrs to solids): a moving one in colour(solid), a
// fixed one see-through in fixed_color, so walls round a scene don't hide what is
// inside. The fixed ones go last, or their faces would hide what is behind them from
// the depth test.
template <typename Range, typename ColorFn> void draw_solids(const Range & bodies, ColorFn colour) {
	rlDisableBackfaceCulling();
	for (pass p : { pass::faces, pass::edges })
		for (const auto & b : bodies)
			if (!b->has_infinite_mass())
				draw_solid(*b, colour(*b), p);
	for (pass p : { pass::faces, pass::edges })
		for (const auto & b : bodies)
			if (b->has_infinite_mass())
				draw_solid(*b, p == pass::faces ? Color { fixed_color.r, fixed_color.g, fixed_color.b, 40 } : fixed_color, p);
	rlEnableBackfaceCulling();
}

// Draw a constraint as a line between two world points. Springs zigzag, ropes
// are straight; both fade to red when stretched well past their rest length.
inline void draw_constraint_line(Vector3 a, Vector3 b, float rest_length, bool is_spring) {
	float dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
	float len = sqrtf(dx * dx + dy * dy + dz * dz);
	float stretch = (rest_length > 0.0f) ? (len / rest_length) : 1.0f;
	// Slack rope: gray. Spring at rest: gray. Stretched: blend to red.
	float tension = stretch <= 1.0f ? 0.0f : fminf((stretch - 1.0f) * 1.5f, 1.0f);
	Color c = {
		(unsigned char)(180 + 75 * tension),
		(unsigned char)(180 * (1.0f - tension)),
		(unsigned char)(180 * (1.0f - tension)),
		220,
	};
	if (!is_spring) {
		DrawLine3D(a, b, c);
		return;
	}
	// Zigzag for springs: 12 segments offset perpendicular to the spring axis.
	const int segs = 14;
	// Build an arbitrary unit vector perpendicular to (dx,dy,dz).
	Vector3 axis = { dx / fmaxf(len, 1e-4f), dy / fmaxf(len, 1e-4f), dz / fmaxf(len, 1e-4f) };
	Vector3 up = fabsf(axis.y) < 0.9f ? Vector3{ 0, 1, 0 } : Vector3{ 1, 0, 0 };
	Vector3 perp = {
		axis.y * up.z - axis.z * up.y,
		axis.z * up.x - axis.x * up.z,
		axis.x * up.y - axis.y * up.x,
	};
	float pl = sqrtf(perp.x * perp.x + perp.y * perp.y + perp.z * perp.z);
	if (pl > 1e-4f) {
		perp.x /= pl; perp.y /= pl; perp.z /= pl;
	}
	float amp = 0.08f;
	Vector3 prev = a;
	for (int i = 1; i <= segs; ++i) {
		float t = (float)i / segs;
		float side = ((i & 1) == 0) ? -amp : amp;
		// Pinch amplitude near endpoints so the spring meets each anchor cleanly.
		float pinch = (i == segs) ? 0.0f : 4.0f * t * (1.0f - t);
		Vector3 pt = {
			a.x + dx * t + perp.x * side * pinch,
			a.y + dy * t + perp.y * side * pinch,
			a.z + dz * t + perp.z * side * pinch,
		};
		DrawLine3D(prev, pt, c);
		prev = pt;
	}
}

// Every constraint in a simulator, between its anchors: on the start solid, and on the
// end solid or at the end point. Springs zigzag; ropes and rigid joints are straight.
// Call it before draw_solids, whose see-through fixed solids would hide the lines.
template <typename T, typename Q> void draw_constraints(const hop::simulator<T, Q> & sim) {
	for (const auto & c : sim.get_constraints()) {
		const auto * start = c->get_start_solid();
		if (!start)
			continue;
		const Vector3 a = world_point(*start, c->get_local_anchor_a());
		const auto * end = c->get_end_solid();
		const Vector3 b = end ? world_point(*end, c->get_local_anchor_b()) : to_rl(c->get_end_point());
		draw_constraint_line(a, b, fl(c->get_rest_length()), c->get_type() == hop::constraint<T, Q>::type::spring);
	}
}

// The bottom of a demo's screen: PAUSED in the middle when paused, the keys along the
// foot.
inline void draw_footer(bool paused, const char * keys) {
	if (paused)
		DrawText("PAUSED", 580, 330, 40, { 255, 220, 60, 220 });
	DrawText(keys, 12, 694, 16, { 120, 120, 150, 255 });
}

// An orbit camera round a target, in hop's Z-up coordinates.
struct orbit {
	float tx = 0, ty = 0, tz = 0; // target
	float dist = 15, yaw = 0.6f, pitch = 0.35f;
	bool spin = false; // turn slowly on its own

	void update(float dt) {
		if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
			const Vector2 d = GetMouseDelta();
			yaw -= d.x * 0.005f;
			pitch += d.y * 0.005f;
		}
		if (IsKeyDown(KEY_LEFT)) yaw += 1.2f * dt;
		if (IsKeyDown(KEY_RIGHT)) yaw -= 1.2f * dt;
		if (IsKeyDown(KEY_UP)) pitch += 1.0f * dt;
		if (IsKeyDown(KEY_DOWN)) pitch -= 1.0f * dt;
		if (spin) yaw += 0.15f * dt;
		pitch = std::clamp(pitch, -1.4f, 1.5f);
		float zoom = GetMouseWheelMove();
		if (IsKeyDown(KEY_EQUAL) || IsKeyDown(KEY_KP_ADD)) zoom += 3 * dt;
		if (IsKeyDown(KEY_MINUS) || IsKeyDown(KEY_KP_SUBTRACT)) zoom -= 3 * dt;
		dist = std::clamp(dist * std::pow(0.9f, zoom), 0.5f, 500.0f);
	}

	Camera3D camera() const {
		Camera3D cam = {};
		cam.target = { tx, tz, ty };
		cam.position = { tx + dist * std::cos(pitch) * std::cos(yaw), tz + dist * std::sin(pitch),
			             ty + dist * std::cos(pitch) * std::sin(yaw) };
		cam.up = { 0, 1, 0 };
		cam.fovy = 50;
		cam.projection = CAMERA_PERSPECTIVE;
		return cam;
	}
};

} // namespace view
