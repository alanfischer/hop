// hop::learned: the weights file reader, the net's arithmetic, and the simulator's
// stepping (which solids it steps, whole ticks, the carried remainder), with a
// hand-written net so no trained weights are needed.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>
#include <hop/learned.h>
#include <sstream>

using namespace hop;

// A 4-1-4 net whose hidden layer is zeroed out, so its output is out_mean: a constant
// change per tick of (dx, dz, dvx, dvz) = (0.5, 0, 0, -1).
static const char * constant_net =
    "hop-learned-mlp 1\n"
    "dt 0.25\n"
    "layers 2 4 1 4\n"
    "in_mean 0 0 0 0\n in_std 1 1 1 1\n"
    "out_mean 0.5 0 0 -1\n out_std 1 1 1 1\n"
    "W 0 0 0 0\n b 0\n"
    "W 0 0 0 0\n b 0 0 0 0\n";

static std::shared_ptr<learned::mlp<double>> load(const char * text) {
	auto net = std::make_shared<learned::mlp<double>>();
	std::istringstream is(text);
	const bool ok = learned::load_mlp(is, *net);
	assert(ok);
	(void)ok;
	return net;
}

static void test_load_and_eval() {
	auto net = load(constant_net);
	assert(net->inputs() == 4 && net->outputs() == 4);
	assert(net->dt == 0.25);
	double in[4] = { 1, 2, 3, 4 }, out[4];
	net->eval(in, out);
	assert(out[0] == 0.5 && out[1] == 0 && out[2] == 0 && out[3] == -1);

	// One hidden unit, SiLU: out = 2 * silu(x - 1) with x the first input.
	auto silu_net = load(
	    "hop-learned-mlp 1\ndt 1\nlayers 2 4 1 4\n"
	    "in_mean 1 0 0 0\nin_std 1 1 1 1\nout_mean 0 0 0 0\nout_std 2 1 1 1\n"
	    "W 1 0 0 0\nb 0\nW 1 0 0 0\nb 0 0 0 0\n");
	double x[4] = { 3, 0, 0, 0 }, y[4];
	silu_net->eval(x, y);
	const double expect = 2 * (2 / (1 + std::exp(-2.0)));
	assert(std::fabs(y[0] - expect) < 1e-12);

	std::istringstream bad("hop-learned-mlp 2\n");
	learned::mlp<double> unused;
	assert(!learned::load_mlp(bad, unused));
	std::istringstream truncated("hop-learned-mlp 1\ndt 0.25\nlayers 2 4 1 4\nin_mean 0 0\n");
	assert(!learned::load_mlp(truncated, unused));
}

static void test_steps_spheres_only() {
	learned::simulator<double> sim(load(constant_net));
	auto ball = std::make_shared<solid<double>>();
	ball->set_mass(1);
	ball->add_shape(std::make_shared<shape<double>>(sphere<double>(0.5)));
	ball->set_position({ 0, 7, 3 });
	ball->set_velocity({ 0, 2, 0 });
	auto box = std::make_shared<solid<double>>();
	box->set_mass(1);
	box->add_shape(std::make_shared<shape<double>>(aa_box<double>({ -1, -1, -1 }, { 1, 1, 1 })));
	auto floor = std::make_shared<solid<double>>();
	floor->set_infinite_mass();
	floor->add_shape(std::make_shared<shape<double>>(sphere<double>(1)));
	sim.add_solid(ball);
	sim.add_solid(box);
	sim.add_solid(floor);
	assert(sim.get_solids().size() == 3);

	sim.update(0.5); // two ticks
	assert(ball->get_position().x == 1.0 && ball->get_position().z == 3.0);
	assert(ball->get_velocity().z == -2.0);
	assert(ball->get_position().y == 7 && ball->get_velocity().y == 2); // y untouched
	assert(box->get_position().x == 0 && floor->get_position().x == 0);  // not spheres / static

	// Remainders carry: four updates of a third of a tick step one whole tick.
	for (int i = 0; i < 4; ++i) sim.update(0.25 / 3);
	assert(ball->get_position().x == 1.5);

	sim.remove_solid(ball);
	sim.update(0.25);
	assert(ball->get_position().x == 1.5);
}

int main() {
	test_load_and_eval();
	test_steps_spheres_only();
	std::printf("test_learned: all passed\n");
	return 0;
}
