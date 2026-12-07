// viewer.h — shared raylib drawing for the examples that also run headless.
//
// Draws any solid from the shapes it holds (box, sphere, capsule, convex_solid), so a
// demo whose scene comes from scenes.h, or one built inline, needs no drawing code of
// its own. Also an orbit camera (drag with the left mouse button or use the arrow
// keys, wheel or +/- to zoom) and a speed-to-colour ramp.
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
#include <vector>

namespace view {

template <typename T> float fl(T v) { return static_cast<float>(hop::scalar_cast<double>(v)); }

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
	const float k = 0.45f + 0.55f * std::max(lit, 0.0f);
	return { (unsigned char)(c.r * k), (unsigned char)(c.g * k), (unsigned char)(c.b * k), c.a };
}

// A point in the solid's local frame, in raylib's world frame.
template <typename S, typename T> Vector3 world_point(const S & s, const hop::vec3<T> & local) {
	hop::vec3<T> w;
	hop::mul(w, s.get_orientation(), local);
	hop::add(w, s.get_position());
	return to_rl(w);
}

template <typename S, typename T> void draw_box(const S & s, const hop::aa_box<T> & b, Color fill, Color wire, bool filled) {
	Vector3 c[8];
	for (int i = 0; i < 8; ++i)
		c[i] = world_point(s, hop::vec3<T>((i & 1) ? b.maxs.x : b.mins.x, (i & 2) ? b.maxs.y : b.mins.y,
		                                   (i & 4) ? b.maxs.z : b.mins.z));
	if (filled) {
		static const int faces[6][4] = { { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 },
		                                 { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
		const Vector3 mid = { (c[0].x + c[7].x) / 2, (c[0].y + c[7].y) / 2, (c[0].z + c[7].z) / 2 };
		rlDisableBackfaceCulling();
		for (auto & f : faces) {
			const Vector3 fc = { (c[f[0]].x + c[f[2]].x) / 2, (c[f[0]].y + c[f[2]].y) / 2, (c[f[0]].z + c[f[2]].z) / 2 };
			const Color shade = shaded(fill, { fc.x - mid.x, fc.y - mid.y, fc.z - mid.z });
			DrawTriangle3D(c[f[0]], c[f[1]], c[f[2]], shade);
			DrawTriangle3D(c[f[0]], c[f[2]], c[f[3]], shade);
		}
		rlEnableBackfaceCulling();
	}
	for (int i = 0; i < 8; ++i)
		for (int k = 1; k < 8; k <<= 1)
			if (i < (i ^ k))
				DrawLine3D(c[i], c[i ^ k], wire);
}

// A convex_solid's faces, from its planes: every vertex where three planes meet inside
// all the others, then each plane's vertices in order round their centre.
template <typename S, typename T> void draw_convex(const S & s, const hop::convex_solid<T> & cs, Color fill, Color wire) {
	struct P {
		double nx, ny, nz, d;
	};
	std::vector<P> pl;
	for (const auto & p : cs.planes)
		pl.push_back({ hop::scalar_cast<double>(p.normal.x), hop::scalar_cast<double>(p.normal.y),
		               hop::scalar_cast<double>(p.normal.z), hop::scalar_cast<double>(p.distance) });
	struct V {
		double x, y, z;
	};
	std::vector<V> verts;
	const size_t n = pl.size();
	for (size_t i = 0; i < n; ++i)
		for (size_t j = i + 1; j < n; ++j)
			for (size_t k = j + 1; k < n; ++k) {
				const P &a = pl[i], &b = pl[j], &c = pl[k];
				// Cramer's rule on [a; b; c] x = [a.d; b.d; c.d].
				const double bxc[3] = { b.ny * c.nz - b.nz * c.ny, b.nz * c.nx - b.nx * c.nz, b.nx * c.ny - b.ny * c.nx };
				const double det = a.nx * bxc[0] + a.ny * bxc[1] + a.nz * bxc[2];
				if (std::fabs(det) < 1e-9)
					continue;
				const double cxa[3] = { c.ny * a.nz - c.nz * a.ny, c.nz * a.nx - c.nx * a.nz, c.nx * a.ny - c.ny * a.nx };
				const double axb[3] = { a.ny * b.nz - a.nz * b.ny, a.nz * b.nx - a.nx * b.nz, a.nx * b.ny - a.ny * b.nx };
				V v { (a.d * bxc[0] + b.d * cxa[0] + c.d * axb[0]) / det, (a.d * bxc[1] + b.d * cxa[1] + c.d * axb[1]) / det,
					  (a.d * bxc[2] + b.d * cxa[2] + c.d * axb[2]) / det };
				bool inside = true;
				for (const auto & p : pl)
					if (p.nx * v.x + p.ny * v.y + p.nz * v.z > p.d + 1e-6)
						inside = false;
				if (inside)
					verts.push_back(v);
			}
	auto to_world = [&](const V & v) {
		return world_point(s, hop::vec3<T>(hop::scalar_cast<T>(v.x), hop::scalar_cast<T>(v.y), hop::scalar_cast<T>(v.z)));
	};
	rlDisableBackfaceCulling();
	for (const auto & p : pl) {
		std::vector<V> face;
		for (const auto & v : verts)
			if (std::fabs(p.nx * v.x + p.ny * v.y + p.nz * v.z - p.d) < 1e-5)
				face.push_back(v);
		if (face.size() < 3)
			continue;
		V c { 0, 0, 0 };
		for (const auto & v : face)
			c = { c.x + v.x, c.y + v.y, c.z + v.z };
		c = { c.x / face.size(), c.y / face.size(), c.z / face.size() };
		// Two axes in the plane, to sort the face's vertices by angle.
		V u { face[0].x - c.x, face[0].y - c.y, face[0].z - c.z };
		V w { p.ny * u.z - p.nz * u.y, p.nz * u.x - p.nx * u.z, p.nx * u.y - p.ny * u.x };
		std::sort(face.begin(), face.end(), [&](const V & a, const V & b) {
			auto ang = [&](const V & v) {
				const V d { v.x - c.x, v.y - c.y, v.z - c.z };
				return std::atan2(d.x * w.x + d.y * w.y + d.z * w.z, d.x * u.x + d.y * u.y + d.z * u.z);
			};
			return ang(a) < ang(b);
		});
		const Vector3 cw = to_world(c);
		const Vector3 out = to_world({ c.x + p.nx, c.y + p.ny, c.z + p.nz });
		const Color shade = shaded(fill, { out.x - cw.x, out.y - cw.y, out.z - cw.z });
		for (size_t i = 0; i < face.size(); ++i) {
			const Vector3 a = to_world(face[i]), b = to_world(face[(i + 1) % face.size()]);
			DrawTriangle3D(cw, a, b, shade);
			DrawLine3D(a, b, wire);
		}
	}
	rlEnableBackfaceCulling();
}

// Every shape of a solid. A fixed solid's boxes are see-through, so walls round a scene
// don't hide what is inside: draw fixed solids after the moving ones, or the walls'
// faces hide what is behind them from the depth test. Spheres carry a body-fixed axle
// so their spin shows.
template <typename T, typename Q> void draw_solid(const hop::solid<T, Q> & s, Color fill) {
	const Color wire = darker(fill);
	for (const auto & sh : s.get_shapes()) {
		switch (sh->get_type()) {
		case hop::shape_type::box:
			if (s.has_infinite_mass())
				draw_box(s, sh->get_box(), Color { fill.r, fill.g, fill.b, 40 }, wire, true);
			else
				draw_box(s, sh->get_box(), fill, wire, true);
			break;
		case hop::shape_type::sphere: {
			const auto & sp = sh->get_sphere();
			const float r = fl(sp.radius);
			const Vector3 c = world_point(s, sp.origin);
			DrawSphereEx(c, r, 6, 8, fill);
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
			DrawCapsule(a, b, r, 8, 6, fill);
			DrawCapsuleWires(a, b, r, 8, 6, wire);
			break;
		}
		case hop::shape_type::convex_solid:
			draw_convex(s, sh->get_convex_solid(), fill, wire);
			break;
		default:
			break;
		}
	}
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
