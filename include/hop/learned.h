#pragma once

// hop::learned — a simulator whose step is a trained neural net instead of hop's solver.
//
// It is a world-model experiment, not a physics engine: a small MLP was trained on
// hop::simulator's own steps of one sphere bouncing in a fixed box, and this class runs
// that net behind the calls a scene already makes (add_solid, update, get_solids), so a
// scene can be built once and stepped by either.
//
// What the net knows, and so what this simulator can do:
//
//   - One kind of body: a dynamic solid with a sphere shape. The net predicts the change
//     in (x, z, vx, vz) over one fixed tick from (x, z, vx, vz). y and vy are left alone.
//   - One world: the floor and walls the net was trained in are learned, not simulated.
//     Static solids may be added (so the same scene code runs), but they are not read;
//     moving them, or adding other bodies, changes nothing the net sees.
//   - One tick length: the net's. update(dt) runs as many whole ticks as dt holds and
//     carries the remainder to the next call.
//
// Errors compound: each tick's prediction is the next tick's input. See
// examples/demo_learned_bounce.cpp for how far it drifts from hop::simulator.
//
// Weights come from a plain-text file (load_mlp), written by the training script:
//
//   hop-learned-mlp 1
//   dt <seconds per tick>
//   layers <n> <size_0> ... <size_n>        e.g. layers 3 4 256 256 4
//   in_mean <size_0 values>   in_std <size_0 values>
//   out_mean <size_n values>  out_std <size_n values>
//   then for each layer i: W <size_i * size_i+1 values, row-major [in][out]> b <size_i+1 values>
//
// Hidden layers use SiLU (x * sigmoid(x)); the last layer is linear. Inputs are
// normalized by in_mean/in_std; outputs are denormalized by out_mean/out_std and added
// to the state.

#include <hop/hop.h>
#include <cmath>
#include <istream>
#include <memory>
#include <string>
#include <vector>

namespace hop {
namespace learned {

// A multilayer perceptron with SiLU hidden layers, as load_mlp reads it.
template <typename T> struct mlp {
	T dt = T{};
	std::vector<int> sizes;                    // layer widths, input first
	std::vector<std::vector<T>> W, b;          // W[i] is sizes[i] x sizes[i+1], row-major
	std::vector<T> in_mean, in_std, out_mean, out_std;

	int inputs() const { return sizes.empty() ? 0 : sizes.front(); }
	int outputs() const { return sizes.empty() ? 0 : sizes.back(); }

	// out = denormalized net(normalized in). in has inputs() values, out outputs().
	void eval(const T * in, T * out) const {
		std::vector<T> a(in, in + inputs()), z;
		for (int i = 0; i < inputs(); ++i) a[i] = (a[i] - in_mean[i]) / in_std[i];
		for (size_t l = 0; l + 1 < sizes.size(); ++l) {
			const int n = sizes[l], m = sizes[l + 1];
			z.assign(b[l].begin(), b[l].end());
			for (int i = 0; i < n; ++i) {
				const T ai = a[i];
				const T * row = &W[l][size_t(i) * m];
				for (int j = 0; j < m; ++j) z[j] += ai * row[j];
			}
			if (l + 2 < sizes.size())
				for (T & v : z) v = v / (T(1) + std::exp(-v));
			a.swap(z);
		}
		for (int j = 0; j < outputs(); ++j) out[j] = a[j] * out_std[j] + out_mean[j];
	}
};

// Reads an mlp written in the format above. Returns false, with net left unusable, on a
// malformed file.
template <typename T> bool load_mlp(std::istream & is, mlp<T> & net) {
	auto expect = [&](const char * word) { std::string s; return bool(is >> s) && s == word; };
	auto read = [&](std::vector<T> & v, size_t n) {
		v.resize(n);
		for (T & x : v) {
			double d;
			if (!(is >> d)) return false;
			x = T(d);
		}
		return true;
	};
	int version = 0, layers = 0;
	double dt = 0;
	if (!expect("hop-learned-mlp") || !(is >> version) || version != 1) return false;
	if (!expect("dt") || !(is >> dt) || !(dt > 0)) return false;
	if (!expect("layers") || !(is >> layers) || layers < 1) return false;
	net.dt = T(dt);
	net.sizes.resize(layers + 1);
	for (int & s : net.sizes)
		if (!(is >> s) || s < 1) return false;
	const size_t n_in = net.sizes.front(), n_out = net.sizes.back();
	if (!expect("in_mean") || !read(net.in_mean, n_in)) return false;
	if (!expect("in_std") || !read(net.in_std, n_in)) return false;
	if (!expect("out_mean") || !read(net.out_mean, n_out)) return false;
	if (!expect("out_std") || !read(net.out_std, n_out)) return false;
	net.W.resize(layers);
	net.b.resize(layers);
	for (int l = 0; l < layers; ++l) {
		if (!expect("W") || !read(net.W[l], size_t(net.sizes[l]) * net.sizes[l + 1])) return false;
		if (!expect("b") || !read(net.b[l], net.sizes[l + 1])) return false;
	}
	return true;
}

// Steps the dynamic spheres of a scene with a 4-in, 4-out mlp over (x, z, vx, vz).
// Takes the same solids, config and update(dt) as hop::simulator.
template <typename T, typename Q = T> class simulator {
public:
	using scalar_type = T;
	using solid_ptr = std::shared_ptr<solid<T, Q>>;

	explicit simulator(std::shared_ptr<const mlp<T>> net, const simulator_config<T, Q> & config = {})
	    : net_(std::move(net)), config_(config) {}

	// The config is kept so a scene's set_config calls still compile and read back; the
	// net ignores it (its gravity and materials were learned).
	void set_config(const simulator_config<T, Q> & config) { config_ = config; }
	const simulator_config<T, Q> & get_config() const { return config_; }

	void add_solid(const solid_ptr & s) { solids_.push_back(s); }
	void remove_solid(const solid_ptr & s) {
		for (size_t i = 0; i < solids_.size(); ++i)
			if (solids_[i] == s) { solids_.erase(solids_.begin() + i); return; }
	}
	const std::vector<solid_ptr> & get_solids() const { return solids_; }

	// Whether the net steps this solid: finite mass and a sphere shape.
	static bool steps(const solid<T, Q> & s) {
		const auto & shapes = s.get_shapes();
		return !s.has_infinite_mass() && shapes.size() == 1 && shapes[0]->get_type() == shape_type::sphere;
	}

	// Runs whole net ticks for dt plus any remainder carried from earlier calls.
	void update(T dt) {
		if (!net_ || net_->inputs() != 4 || net_->outputs() != 4) return;
		carry_ += dt;
		const T tick = net_->dt;
		while (carry_ + tick * T(1e-3) >= tick) {
			carry_ -= tick;
			for (const solid_ptr & s : solids_)
				if (steps(*s)) step_one(*s);
		}
	}

private:
	void step_one(solid<T, Q> & s) {
		vec3<T> p = s.get_position(), v = s.get_velocity();
		const T in[4] = { p.x, p.z, v.x, v.z };
		T d[4];
		net_->eval(in, d);
		p.x += d[0]; p.z += d[1]; v.x += d[2]; v.z += d[3];
		s.set_position(p);
		s.set_velocity(v);
	}

	std::shared_ptr<const mlp<T>> net_;
	simulator_config<T, Q> config_;
	std::vector<solid_ptr> solids_;
	T carry_ = T{};
};

} // namespace learned
} // namespace hop
