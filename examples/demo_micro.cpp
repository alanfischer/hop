// demo_micro.cpp — tiny controlled tests for settling / restitution / energy.
//
//   drop               one ball (COR 0.5) dropped from z = 5: the rebound peak
//   stack [N]          N balls (4) settling into a vertical stack
//   box [n] [COR]      an n³ grid of balls (6, COR 0.75) in a closed box, under gravity
//   gas [n] [COR]      the same with gravity off (COR 1): any drift in KE is numerical
//   wedge [COR]        one ball (0.5) settling into a V between two fixed balls
//   sos [offset]       a ball dropped onto a fixed ball, offset sideways (0) by x
//
// It opens a window by default, running the named test (drop if none) one 1/60 s tick
// a frame and printing the same lines as --headless to stdout while it runs:
//   1-6 : drop, stack, box, gas, wedge, sos   R : restart   Space : pause
//   drag / arrows : orbit   wheel / +- : zoom
//
// --headless runs the test without a window and prints its lines; with no test named
// it runs drop and then stack.
//
// Usage: demo_micro [test] [args...] [--headless] [scalar flag]
// Scalar flags: --float (default), --double, --fixed16, --fixed32, --fixed (= --fixed16).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <hop/hop.h>
#include <memory>
#include <string>
#include <vector>
#include "example_common.h"
#include "viewer.h"

using ex::num;

// Read a scalar back as float for the stats; exact when T is float.
template <typename T> static float fl(T v) { return (float)ex::dbl(v); }
template <typename T> static hop::vec3<T> v3(float x, float y, float z) { return { num<T>(x), num<T>(y), num<T>(z) }; }

template <typename T, typename Q>
static std::shared_ptr<hop::solid<T, Q>> floor_solid(hop::simulator<T, Q> & sim, float cor = 1.0f) {
	auto w = std::make_shared<hop::solid<T, Q>>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(T{});
	hop::material<T> w_mat;
	w_mat.restitution = num<T>(cor);
	w_mat.static_friction = T{};
	w_mat.dynamic_friction = T{};
	w->set_material(w_mat);
	w->add_shape(std::make_shared<hop::shape<T, Q>>(hop::aa_box<T>(v3<T>(-50,-50,-1),v3<T>(50,50,0))));
	w->set_position(hop::vec3<T>());
	sim.add_solid(w);
	return w;
}

template <typename T, typename Q>
static std::shared_ptr<hop::solid<T, Q>> ball(hop::simulator<T, Q> & sim, hop::vec3<T> pos, float r=0.4f, float cor=0.5f) {
	auto s = std::make_shared<hop::solid<T, Q>>();
	s->set_mass(num<T>(1));
	hop::material<T> s_mat;
	s_mat.combine = hop::restitution_combine::minimum;
	s_mat.restitution = num<T>(cor);
	s_mat.static_friction = T{};
	s_mat.dynamic_friction = T{};
	s->set_material(s_mat);
	s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::sphere<T>(num<T>(r))));
	s->set_position(pos);
	sim.add_solid(s);
	return s;
}

// One test: a simulator, the ticks it runs for, what it prints after each tick and at
// the end, and where the window's camera looks.
template <typename T, typename Q> struct micro {
	std::string title;
	std::unique_ptr<hop::simulator<T, Q>> sim;
	int ticks = 0;
	std::function<void(int)> report; // after tick t
	std::function<void()> done = [] {};
	bool floor = false; // the first solid is the 100 m floor: draw a grid instead
	float look_z = 1, dist = 8;

	explicit micro(std::string t) : title(std::move(t)), sim(std::make_unique<hop::simulator<T, Q>>()) {}
	micro(std::string t, hop::vec3<T> gravity) : title(std::move(t)), sim(std::make_unique<hop::simulator<T, Q>>(gravity)) {}
};

template <typename... A> static std::string fmt(const char * f, A... a) {
	char buf[200];
	std::snprintf(buf, sizeof buf, f, a...);
	return buf;
}

template <typename T, typename Q>
static micro<T, Q> test_single_drop() {
	micro<T, Q> m("single ball drop, COR=0.5, drop from z=5, r=0.4");
	auto & sim = *m.sim;
	floor_solid(sim);
	auto b = ball(sim, v3<T>(0,0,5), 0.4f, 0.5f);
	auto peak_after_bounce = std::make_shared<float>(0.0f);
	auto bounced = std::make_shared<bool>(false);
	m.ticks = 600;
	m.report = [b, peak_after_bounce, bounced](int t) {
		auto pT = b->get_position(); auto vT = b->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		// detect first bounce (moving up after having been near floor)
		if (!*bounced && v.z > 0.1f && p.z < 1.5f) *bounced = true;
		if (*bounced) *peak_after_bounce = std::max(*peak_after_bounce, p.z);
		if (t % 30 == 0)
			printf("t=%3d z=%.4f vz=%.4f active=%d\n", t, p.z, v.z, (int)b->active());
	};
	// Expected: drop height above rest ~ (5-0.4)=4.6. After COR=0.5 bounce, rebound
	// height ~ 0.5^2 * 4.6 = 1.15 above rest => peak z ~ 1.55.
	m.done = [peak_after_bounce] {
		printf("peak after first bounce: z=%.3f (ideal ~1.55 for COR=0.5)\n", *peak_after_bounce);
	};
	m.floor = true;
	m.look_z = 2.5f;
	m.dist = 10;
	return m;
}

template <typename T, typename Q>
static micro<T, Q> test_stack(int N) {
	micro<T, Q> m(fmt("vertical stack settle: %d balls, COR=0.5, r=0.4", N));
	auto & sim = *m.sim;
	auto config = sim.get_config();
	config.solver_iterations = 32;
	sim.set_config(config);
	floor_solid(sim);
	std::vector<std::shared_ptr<hop::solid<T, Q>>> bs;
	for (int i = 0; i < N; ++i) bs.push_back(ball(sim, v3<T>(0,0,0.4f + i*0.85f + 0.5f), 0.4f, 0.5f));
	m.ticks = 900;
	m.report = [bs](int t) {
		if (t % 60 == 0 || t==1) {
			float ke=0; int active=0;
			for (auto&b:bs){auto v=b->get_velocity(); float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z); ke+=0.5f*(vx*vx+vy*vy+vz*vz); if(b->active())active++;}
			printf("t=%3d KE=%.4f active=%d  z=[", t, ke, active);
			for (auto&b:bs) printf("%.3f ", fl(b->get_position().z));
			printf("]\n");
		}
	};
	// ideal settled centers: 0.4, 1.2, 2.0, ... (touching, diameter 0.8)
	m.floor = true;
	m.look_z = N * 0.45f;
	m.dist = N * 1.3f + 5;
	return m;
}

template <typename T, typename Q>
static void box_walls(hop::simulator<T, Q> & sim, float half, float h) {
	auto w=[&](hop::vec3<T> mn, hop::vec3<T> mx, hop::vec3<T> p){
		auto s=std::make_shared<hop::solid<T, Q>>(); s->set_infinite_mass(); s->set_coefficient_of_gravity(T{});
		hop::material<T> m; m.restitution=num<T>(1); m.static_friction=T{}; m.dynamic_friction=T{}; s->set_material(m);
		s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::aa_box<T>(mn,mx))); s->set_position(p); sim.add_solid(s);
	};
	float o=half+1;
	w(v3<T>(-o,-o,-1),v3<T>(o,o,0),v3<T>(0,0,0));          // floor
	w(v3<T>(-o,-o,0),v3<T>(o,o,1),v3<T>(0,0,h));           // ceiling
	w(v3<T>(-1,-half,0),v3<T>(0,half,h),v3<T>(-half,0,0)); // -X
	w(v3<T>(0,-half,0),v3<T>(1,half,h),v3<T>(half,0,0));   // +X
	w(v3<T>(-half,-1,0),v3<T>(half,0,h),v3<T>(0,-half,0)); // -Y
	w(v3<T>(-half,0,0),v3<T>(half,1,h),v3<T>(0,half,0));   // +Y
}

// An n³ grid of balls in box_walls, with box and gas's pseudo-random velocities.
template <typename T, typename Q>
static std::vector<std::shared_ptr<hop::solid<T, Q>>> ball_grid(hop::simulator<T, Q> & sim, int n, float cor) {
	float r=0.28f, spacing=r*2.2f; int half=3; float h=8;
	box_walls<T, Q>(sim, half, h);
	std::vector<std::shared_ptr<hop::solid<T, Q>>> bs;
	int i=0;
	for(int z=0;z<n;z++)for(int y=0;y<n;y++)for(int x=0;x<n;x++,i++){
		auto s=ball(sim,hop::vec3<T>(),r,cor);  // ball() makes it restitution_combine::minimum
		float px=-(half-spacing*0.5f)+x*spacing, py=-(half-spacing*0.5f)+y*spacing, pz=spacing*0.5f+z*spacing;
		s->set_position(v3<T>(px,py,pz));
		float vx=((i*7+3)%21-10)*0.5f, vy=((i*13+5)%21-10)*0.5f, vz=((i*17+9)%21-10)*0.5f;
		s->set_velocity(v3<T>(vx,vy,vz));
		bs.push_back(s);
	}
	return bs;
}

template <typename T, typename Q>
static micro<T, Q> test_box(int n, float cor) {
	micro<T, Q> m(fmt("dense box: %d^3 grid, COR=%.2f, r=%.2f", n, cor, 0.28f));
	auto bs = ball_grid(*m.sim, n, cor);
	m.ticks = 1200;
	m.report = [bs](int t) {
		if(t%60==0||t==1){
			float ke=0,maxz=0,pe=0; int active=0;
			for(auto&b:bs){auto v=b->get_velocity();float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z),pz=fl(b->get_position().z);ke+=0.5f*(vx*vx+vy*vy+vz*vz);pe+=10*pz;maxz=std::max(maxz,pz);if(b->active())active++;}
			printf("t=%4d KE=%9.2f PE=%9.2f E=%9.2f active=%4d maxZ=%.3f\n",t,ke,pe,ke+pe,active,maxz);
		}
	};
	m.look_z = 3.5f;
	m.dist = 17;
	return m;
}

template <typename T, typename Q>
static micro<T, Q> test_gas(int n, float cor) {
	// Elastic gas: gravity OFF, COR=cor, frictionless. Ideal physics conserves
	// kinetic energy exactly. Any drift in KE is pure numerical injection/loss.
	micro<T, Q> m(fmt("elastic gas (no gravity): %d^3, COR=%.2f", n, cor), hop::vec3<T>{});
	auto bs = ball_grid(*m.sim, n, cor);
	m.ticks = 600;
	m.report = [bs](int t) {
		if(t%60==0||t==1){
			float ke=0,maxv=0; for(auto&b:bs){auto v=b->get_velocity();float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z);float s2=vx*vx+vy*vy+vz*vz;ke+=0.5f*s2;maxv=std::max(maxv,std::sqrt(s2));}
			printf("t=%4d KE=%9.2f maxV=%.3f\n",t,ke,maxv);
		}
	};
	m.look_z = 4;
	m.dist = 17;
	return m;
}

template <typename T, typename Q>
static micro<T, Q> test_wedge(float cor) {
	// One dynamic ball settling into a frictionless V between two fixed balls.
	// Should lose all KE and rest. Any sustained KE is injection.
	micro<T, Q> m(fmt("wedge: dynamic ball into fixed-ball V, COR=%.2f", cor));
	auto & sim = *m.sim;
	float r=0.4f;
	auto fixedb=[&](hop::vec3<T> p){ auto s=ball(sim,p,r,1.0f); s->set_infinite_mass(); s->set_coefficient_of_gravity(T{}); };
	fixedb(v3<T>(-0.5f,0,1)); fixedb(v3<T>(0.5f,0,1));  // two fixed balls forming a valley
	auto d = ball(sim, v3<T>(0.02f,0,2.2f), r, cor); // slightly off-center so it isn't perfectly symmetric
	m.ticks = 400;
	m.report = [d](int t) {
		auto pT=d->get_position(); auto vT=d->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		float ke=0.5f*(v.x*v.x+v.y*v.y+v.z*v.z);
		if(t<=12||t%40==0) printf("t=%3d pos=(%.4f,%.4f,%.4f) vel=(%.4f,%.4f,%.4f) KE=%.5f act=%d\n",
			t,p.x,p.y,p.z,v.x,v.y,v.z,ke,(int)d->active());
	};
	m.look_z = 1.4f;
	m.dist = 5;
	return m;
}

template <typename T, typename Q>
static micro<T, Q> test_sphere_on_sphere(float offset) {
	micro<T, Q> m(fmt("dynamic sphere dropped onto fixed sphere, x-offset=%.2f", offset));
	auto & sim = *m.sim;
	float r=0.4f;
	auto fx = ball(sim,v3<T>(0,0,1),r,1.0f); fx->set_infinite_mass(); fx->set_coefficient_of_gravity(T{});
	auto d = ball(sim,v3<T>(offset,0,2.5f),r,0.0f);
	m.ticks = 200;
	m.report = [d](int t) {
		auto pT=d->get_position(); auto vT=d->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		if(t%10==0) printf("t=%3d pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f)\n",t,p.x,p.y,p.z,v.x,v.y,v.z);
	};
	m.look_z = 1.5f;
	m.dist = 6;
	return m;
}

static const char * const test_names[] = { "drop", "stack", "box", "gas", "wedge", "sos" };

// The test `name` (drop for an unknown one), reading its parameters from args when
// given.
template <typename T, typename Q>
static micro<T, Q> make_test(const std::string & name, const std::vector<std::string> & args) {
	auto i = [&](size_t k, int d) { return args.size() > k ? std::atoi(args[k].c_str()) : d; };
	auto f = [&](size_t k, float d) { return args.size() > k ? (float)std::atof(args[k].c_str()) : d; };
	if (name == "sos") return test_sphere_on_sphere<T, Q>(f(0, 0.0f));
	if (name == "wedge") return test_wedge<T, Q>(f(0, 0.5f));
	if (name == "gas") return test_gas<T, Q>(i(0, 6), f(1, 1.0f));
	if (name == "stack") return test_stack<T, Q>(i(0, 4));
	if (name == "box") return test_box<T, Q>(i(0, 6), f(1, 0.75f));
	return test_single_drop<T, Q>();
}

template <typename T, typename Q> static void run_headless(micro<T, Q> m) {
	printf("\n=== %s ===\n", m.title.c_str());
	for (int t = 1; t <= m.ticks; ++t) {
		m.sim->update(num<T>(1.0f/60.0f));
		m.report(t);
	}
	m.done();
}

template <typename T, typename Q> static void run_window(std::string name, std::vector<std::string> args) {
	auto m = std::make_unique<micro<T, Q>>(make_test<T, Q>(name, args));
	printf("\n=== %s ===\n", m->title.c_str());
	InitWindow(1280, 720, "hop — micro tests");
	SetTargetFPS(60);
	view::orbit cam;
	auto aim = [&] {
		cam.tz = m->look_z;
		cam.dist = m->dist;
	};
	aim();
	cam.pitch = 0.25f;
	bool paused = false;
	int tick = 0;
	while (!WindowShouldClose()) {
		const float frame = std::min(GetFrameTime(), 0.1f);
		cam.update(frame);
		if (IsKeyPressed(KEY_SPACE)) paused = !paused;
		std::string next;
		for (int k = 0; k < 6; ++k)
			if (IsKeyPressed(KEY_ONE + k)) next = test_names[k];
		if (IsKeyPressed(KEY_R)) next = name;
		if (!next.empty()) {
			// The command line's parameters belong to the test it named.
			m = std::make_unique<micro<T, Q>>(make_test<T, Q>(next, next == name ? args : std::vector<std::string> {}));
			if (next != name) {
				name = next;
				args.clear();
			}
			printf("\n=== %s ===\n", m->title.c_str());
			aim();
			tick = 0;
		}
		if (!paused) {
			m->sim->update(num<T>(1.0f/60.0f));
			++tick;
			if (tick <= m->ticks) m->report(tick);
			if (tick == m->ticks) m->done();
		}

		BeginDrawing();
		ClearBackground({ 18, 18, 26, 255 });
		BeginMode3D(cam.camera());
		DrawGrid(20, 1.0f);
		const auto & solids = m->sim->get_solids();
		float ke = 0;
		int active = 0, dynamic = 0;
		for (size_t i = m->floor ? 1 : 0; i < solids.size(); ++i) {
			const auto & s = *solids[i];
			if (s.has_infinite_mass())
				continue;
			const float speed = view::fl(hop::length(s.get_velocity()));
			ke += 0.5f * view::fl(s.get_mass()) * speed * speed;
			++dynamic;
			if (s.active()) ++active;
			view::draw_solid(s, s.active() ? view::heat_color(speed, 8.0f) : GRAY);
		}
		for (size_t i = m->floor ? 1 : 0; i < solids.size(); ++i)
			if (solids[i]->has_infinite_mass())
				view::draw_solid(*solids[i], view::fixed_color);
		EndMode3D();

		DrawText(m->title.c_str(), 12, 12, 20, RAYWHITE);
		DrawText(TextFormat("tick %d / %d   KE %.4f   active %d / %d   %s", tick, m->ticks, (double)ke, active, dynamic,
		                    ex::scalar_name<T, Q>()),
		         12, 38, 20, tick <= m->ticks ? GREEN : GRAY);
		if (paused)
			DrawText("PAUSED", 580, 330, 40, { 255, 220, 60, 220 });
		DrawText("1-6: drop stack box gas wedge sos   R: restart   Space: pause   drag/arrows: orbit   wheel/+-: zoom", 12,
		         694, 16, { 120, 120, 150, 255 });
		EndDrawing();
	}
	CloseWindow();
}

int main(int argc, char**argv) {
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	bool headless = false;
	std::vector<std::string> args;
	for (int i = 1; i < argc; ++i)
		if (!strcmp(argv[i], "--headless")) headless = true;
		else args.push_back(argv[i]);
	const std::string name = args.empty() ? "" : args[0];
	if (!args.empty()) args.erase(args.begin());
	ex::with_scalars(kind, [&](auto tag, auto qtag) {
		using T = typename decltype(tag)::type;
		using Q = typename decltype(qtag)::type;
		if (!headless) {
			run_window<T, Q>(name.empty() ? "drop" : name, args);
			return;
		}
		printf("scalar: %s\n", ex::scalar_name<T, Q>());
		bool known = false;
		for (auto n : test_names) known |= name == n;
		if (known) run_headless(make_test<T, Q>(name, args));
		else { run_headless(test_single_drop<T, Q>()); run_headless(test_stack<T, Q>(4)); }
	});
	return 0;
}
