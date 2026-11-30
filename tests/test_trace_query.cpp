// trace_query reaching traceables: per-feature bits, back-face culling, the accept
// veto, and collision::user_id.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>

using namespace hop;

static bool approx(float a, float b, float tol = 0.05f) { return std::fabs(a - b) < tol; }

// Two level shelves, z = 0 (feature 0) and z = 1 (feature 1), each with its own bits.
// Front faces point up. Follows the traceable contract: a rejected shelf is skipped
// and the search goes on, and every query it is handed is recorded.
template <typename T> class shelves : public traceable<T> {
	using tr = scalar_traits<T>;

public:
	int bits[2] = { 1, 2 };
	bool seen_default = false; // some trace arrived with the default query
	int seen_bits = 0;         // OR of every collide_with_bits that arrived

	void get_bound(aa_box<T> & result) override {
		result.mins = { tr::from_int(-10), tr::from_int(-10), -tr::one() };
		result.maxs = { tr::from_int(10), tr::from_int(10), tr::from_int(2) };
	}

	void trace_segment(collision<T> & result, const vec3<T> & position, const mat3<T> &, const segment<T> & seg,
	                   const trace_query & query) override {
		note(query);
		for (int f = 0; f < 2; ++f) {
			if (!query.meets(bits[f]) || seg.direction.z == T {})
				continue;
			const bool back = seg.direction.z > T {};
			if (back && query.cull_back_faces)
				continue;
			const T h = position.z + tr::from_int(f);
			const T t = (h - seg.origin.z) / seg.direction.z;
			if (t < T {} || t > tr::one() || t >= result.time || !query.accepts(static_cast<uintptr_t>(f)))
				continue;
			result.time = t;
			mul(result.point, seg.direction, t);
			add(result.point, seg.origin);
			result.impact.set(result.point);
			result.normal = { T {}, T {}, back ? -tr::one() : tr::one() };
			result.user_id = static_cast<uintptr_t>(f);
		}
	}

	// Front side only, like a floor: the mover's lowest point against each shelf.
	int trace_solid(collision<T> out[], int max_out, solid<T> * s, const vec3<T> & position, const mat3<T> & orientation,
	                const segment<T> & seg, T margin, const trace_query & query) override {
		if (max_out < 1)
			return 0;
		out[0].reset();
		trace_one(out[0], s, position, orientation, seg, margin, query);
		return out[0].time < scalar_traits<T>::one() || out[0].depth > T {} ? 1 : 0;
	}

	void trace_one(collision<T> & result, solid<T> * s, const vec3<T> & position, const mat3<T> &,
	                 const segment<T> & seg, T margin, const trace_query & query) {
		note(query);
		const vec3<T> down(T {}, T {}, -tr::one());
		T deepest = T {};
		for (auto & sh : s->get_shapes()) {
			vec3<T> sup;
			support(sup, *sh, down);
			if (-sup.z > deepest)
				deepest = -sup.z;
		}
		for (int f = 0; f < 2; ++f) {
			if (!query.meets(bits[f]))
				continue;
			const T h = position.z + tr::from_int(f);
			const T gap = seg.origin.z - deepest - h;
			if (gap < -tr::half())
				continue; // well below this shelf: not its business
			T t;
			if (gap <= margin) {
				t = T {};
			} else {
				if (seg.direction.z >= T {})
					continue;
				t = (margin - gap) / seg.direction.z;
				if (t > tr::one())
					continue;
			}
			if (t >= result.time || !query.accepts(static_cast<uintptr_t>(f)))
				continue;
			result.time = t;
			result.depth = t == T {} ? margin - gap : T {};
			mul(result.point, seg.direction, t);
			add(result.point, seg.origin);
			result.normal = { T {}, T {}, tr::one() };
			result.impact = { result.point.x, result.point.y, h };
			result.user_id = static_cast<uintptr_t>(f);
		}
	}

private:
	void note(const trace_query & query) {
		if (query.collide_with_bits == -1)
			seen_default = true;
		else
			seen_bits |= query.collide_with_bits;
	}
};

template <typename T> static std::shared_ptr<solid<T>> add_shelves(simulator<T> & sim, shelves<T> & geom) {
	auto s = std::make_shared<solid<T>>();
	s->set_infinite_mass();
	s->set_coefficient_of_gravity(T {});
	s->set_collision_scope(1 | 2);
	s->set_collide_with_scope(0); // static: it sweeps nothing, so every query seen is a body's
	s->add_shape(std::make_shared<shape<T>>(&geom));
	sim.add_solid(s);
	return s;
}

template <typename T> static segment<T> vertical(int from, int to) {
	using tr = scalar_traits<T>;
	segment<T> seg;
	seg.set_start_end({ tr::from_milli(250), T {}, tr::from_int(from) }, { tr::from_milli(250), T {}, tr::from_int(to) });
	return seg;
}

template <typename T> static void rays_meet_what_the_query_asks(const char * label) {
	using tr = scalar_traits<T>;
	printf("  rays_meet_what_the_query_asks[%s]: ", label);
	simulator<T> sim;
	shelves<T> geom;
	add_shelves(sim, geom);
	collision<T> c;

	sim.trace_segment(c, vertical<T>(5, -5));
	assert(c.time < tr::one() && approx(tr::to_float(c.point.z), 1.0f) && c.user_id == 1);

	// The top shelf's bits are not asked for: the ray goes on to the next one.
	sim.trace_segment(c, vertical<T>(5, -5), { 1 });
	assert(c.time < tr::one() && approx(tr::to_float(c.point.z), 0.0f) && c.user_id == 0);

	// The veto does the same by feature.
	trace_query not_top;
	not_top.accept = [](uintptr_t id) { return id != 1; };
	sim.trace_segment(c, vertical<T>(5, -5), not_top);
	assert(c.time < tr::one() && approx(tr::to_float(c.point.z), 0.0f) && c.user_id == 0);

	// Bits the solid's collision_scope lacks never reach the traceable.
	sim.trace_segment(c, vertical<T>(5, -5), { 4 });
	assert(c.time >= tr::one());

	// From below the first face met is a back face; culling passes through both.
	sim.trace_segment(c, vertical<T>(-5, 5));
	assert(c.time < tr::one() && approx(tr::to_float(c.point.z), 0.0f) && c.user_id == 0);
	trace_query front;
	front.cull_back_faces = true;
	sim.trace_segment(c, vertical<T>(-5, 5), front);
	assert(c.time >= tr::one() && c.user_id == 0);
	printf("OK\n");
}

template <typename T> static void solid_traces_carry_the_query(const char * label) {
	using tr = scalar_traits<T>;
	printf("  solid_traces_carry_the_query[%s]: ", label);
	simulator<T> sim;
	shelves<T> geom;
	add_shelves(sim, geom);
	auto ball = std::make_shared<solid<T>>();
	ball->set_mass(tr::one());
	ball->add_shape(std::make_shared<shape<T>>(hop::sphere<T>(tr::half())));
	ball->set_position({ T {}, T {}, tr::from_int(4) });
	ball->set_coefficient_of_gravity(T {});
	sim.add_solid(ball);

	segment<T> seg;
	seg.set_start_end(ball->get_position(), { T {}, T {}, -tr::from_int(4) });
	collision<T> c;
	sim.trace_solid(c, ball.get(), seg);
	assert(c.time < tr::one() && c.user_id == 1);
	sim.trace_solid(c, ball.get(), seg, { 1 });
	assert(c.time < tr::one() && c.user_id == 0 && approx(tr::to_float(c.point.z), 0.5f));
	printf("OK\n");
}

// A body is traced with its own collide_with_scope, so it falls through the shelf
// whose bits it lacks — on every path, the contact manifold's probes included.
template <typename T> static void bodies_meet_their_own_scope(const char * label) {
	using tr = scalar_traits<T>;
	printf("  bodies_meet_their_own_scope[%s]: ", label);
	simulator<T> sim;
	shelves<T> geom;
	add_shelves(sim, geom);
	const T h = tr::half();
	auto make = [&](int scope, T x) {
		auto b = std::make_shared<solid<T>>();
		b->set_mass(tr::one());
		b->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec3<T>(-h, -h, -h), vec3<T>(h, h, h))));
		b->set_position({ x, T {}, tr::from_int(3) });
		b->set_collide_with_scope(scope);
		sim.add_solid(b);
		return b;
	};
	auto low = make(1, -tr::from_int(2));
	auto high = make(2, tr::from_int(2));
	for (int i = 0; i < 300; ++i)
		sim.update(tr::from_milli(10));
	const float lz = tr::to_float(low->get_position().z);
	const float hz = tr::to_float(high->get_position().z);
	printf("low z=%.3f high z=%.3f ", lz, hz);
	assert(approx(lz, 0.5f));
	assert(approx(hz, 1.5f));
	assert(!geom.seen_default && geom.seen_bits == (1 | 2));
	printf("OK\n");
}

static void user_id_follows_the_collision() {
	printf("  user_id_follows_the_collision: ");
	collision<float> a, b;
	a.user_id = 7;
	b.set(a);
	assert(b.user_id == 7);
	b.invert();
	assert(b.user_id == 7);
	b.reset();
	assert(b.user_id == 0);
	printf("OK\n");
}

int main() {
	printf("trace_query:\n");
	rays_meet_what_the_query_asks<float>("float");
	rays_meet_what_the_query_asks<fixed16>("fixed16");
	solid_traces_carry_the_query<float>("float");
	solid_traces_carry_the_query<fixed16>("fixed16");
	bodies_meet_their_own_scope<float>("float");
	bodies_meet_their_own_scope<fixed16>("fixed16");
	user_id_follows_the_collision();
	printf("All trace_query tests passed.\n");
	return 0;
}
