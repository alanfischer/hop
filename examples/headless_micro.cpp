// headless_micro.cpp — tiny controlled tests for settling / restitution / energy.
//
// Usage: headless_micro [sos|wedge|gas|drop|stack|box] [args...] [scalar flag]
// Scalar flags: --float (default), --double, --fixed16, --fixed32, --fixed (= --fixed16).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/hop.h>
#include <vector>
#include "example_common.h"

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

template <typename T, typename Q>
static void test_single_drop() {
	printf("\n=== single ball drop, COR=0.5, drop from z=5, r=0.4 ===\n");
	hop::simulator<T, Q> sim;
	floor_solid(sim);
	auto b = ball(sim, v3<T>(0,0,5), 0.4f, 0.5f);
	float peak_after_bounce = 0;
	bool bounced = false;
	float prev_z = 5;
	for (int t = 1; t <= 600; ++t) {
		sim.update(num<T>(1.0f/60.0f));
		auto pT = b->get_position(); auto vT = b->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		// detect first bounce (moving up after having been near floor)
		if (!bounced && v.z > 0.1f && p.z < 1.5f) bounced = true;
		if (bounced && v.z <= 0 && p.z > peak_after_bounce) {} // captured below
		if (bounced) peak_after_bounce = std::max(peak_after_bounce, p.z);
		if (t % 30 == 0)
			printf("t=%3d z=%.4f vz=%.4f active=%d\n", t, p.z, v.z, (int)b->active());
		prev_z = p.z;
	}
	// Expected: drop height above rest ~ (5-0.4)=4.6. After COR=0.5 bounce, rebound
	// height ~ 0.5^2 * 4.6 = 1.15 above rest => peak z ~ 1.55.
	printf("peak after first bounce: z=%.3f (ideal ~1.55 for COR=0.5)\n", peak_after_bounce);
}

template <typename T, typename Q>
static void test_stack(int N) {
	printf("\n=== vertical stack settle: %d balls, COR=0.5, r=0.4 ===\n", N);
	hop::simulator<T, Q> sim;
	auto config = sim.get_config();
	config.solver_iterations = 32;
	sim.set_config(config);
	floor_solid(sim);
	std::vector<std::shared_ptr<hop::solid<T, Q>>> bs;
	for (int i = 0; i < N; ++i) bs.push_back(ball(sim, v3<T>(0,0,0.4f + i*0.85f + 0.5f), 0.4f, 0.5f));
	for (int t = 1; t <= 900; ++t) {
		sim.update(num<T>(1.0f/60.0f));
		if (t % 60 == 0 || t==1) {
			float ke=0; int active=0;
			for (auto&b:bs){auto v=b->get_velocity(); float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z); ke+=0.5f*(vx*vx+vy*vy+vz*vz); if(b->active())active++;}
			printf("t=%3d KE=%.4f active=%d  z=[", t, ke, active);
			for (auto&b:bs) printf("%.3f ", fl(b->get_position().z));
			printf("]\n");
		}
	}
	// ideal settled centers: 0.4, 1.2, 2.0, ... (touching, diameter 0.8)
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

template <typename T, typename Q>
static void test_box(int n, float cor) {
	float r=0.28f, spacing=r*2.2f; int half=3; float h=8;
	printf("\n=== dense box: %d^3 grid, COR=%.2f, r=%.2f ===\n", n, cor, r);
	hop::simulator<T, Q> sim;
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
	for(int t=1;t<=1200;t++){
		sim.update(num<T>(1.0f/60.0f));
		if(t%60==0||t==1){
			float ke=0,maxz=0,pe=0; int active=0;
			for(auto&b:bs){auto v=b->get_velocity();float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z),pz=fl(b->get_position().z);ke+=0.5f*(vx*vx+vy*vy+vz*vz);pe+=10*pz;maxz=std::max(maxz,pz);if(b->active())active++;}
			printf("t=%4d KE=%9.2f PE=%9.2f E=%9.2f active=%4d maxZ=%.3f\n",t,ke,pe,ke+pe,active,maxz);
		}
	}
}

template <typename T, typename Q>
static void test_gas(int n, float cor) {
	// Elastic gas: gravity OFF, COR=cor, frictionless. Ideal physics conserves
	// kinetic energy exactly. Any drift in KE is pure numerical injection/loss.
	float r=0.28f, spacing=r*2.2f; int half=3; float h=8;
	printf("\n=== elastic gas (no gravity): %d^3, COR=%.2f ===\n", n, cor);
	hop::simulator<T, Q> sim(hop::vec3<T>{});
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
	for(int t=1;t<=600;t++){
		sim.update(num<T>(1.0f/60.0f));
		if(t%60==0||t==1){
			float ke=0,maxv=0; for(auto&b:bs){auto v=b->get_velocity();float vx=fl(v.x),vy=fl(v.y),vz=fl(v.z);float s2=vx*vx+vy*vy+vz*vz;ke+=0.5f*s2;maxv=std::max(maxv,std::sqrt(s2));}
			printf("t=%4d KE=%9.2f maxV=%.3f\n",t,ke,maxv);
		}
	}
}

template <typename T, typename Q>
static void test_wedge(float cor) {
	// One dynamic ball settling into a frictionless V between two fixed balls.
	// Should lose all KE and rest. Any sustained KE is injection.
	printf("\n=== wedge: dynamic ball into fixed-ball V, COR=%.2f ===\n", cor);
	hop::simulator<T, Q> sim;
	float r=0.4f;
	auto fixedb=[&](hop::vec3<T> p){ auto s=ball(sim,p,r,1.0f); s->set_infinite_mass(); s->set_coefficient_of_gravity(T{}); };
	fixedb(v3<T>(-0.5f,0,1)); fixedb(v3<T>(0.5f,0,1));  // two fixed balls forming a valley
	auto d = ball(sim, v3<T>(0.02f,0,2.2f), r, cor); // slightly off-center so it isn't perfectly symmetric
	for(int t=1;t<=400;t++){
		sim.update(num<T>(1.0f/60.0f));
		auto pT=d->get_position(); auto vT=d->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		float ke=0.5f*(v.x*v.x+v.y*v.y+v.z*v.z);
		if(t<=12||t%40==0) printf("t=%3d pos=(%.4f,%.4f,%.4f) vel=(%.4f,%.4f,%.4f) KE=%.5f act=%d\n",
			t,p.x,p.y,p.z,v.x,v.y,v.z,ke,(int)d->active());
	}
}

template <typename T, typename Q>
static void test_sphere_on_sphere(float offset) {
	printf("\n=== dynamic sphere dropped onto fixed sphere, x-offset=%.2f ===\n", offset);
	hop::simulator<T, Q> sim;
	float r=0.4f;
	auto fx = ball(sim,v3<T>(0,0,1),r,1.0f); fx->set_infinite_mass(); fx->set_coefficient_of_gravity(T{});
	auto d = ball(sim,v3<T>(offset,0,2.5f),r,0.0f);
	for(int t=1;t<=200;t++){
		sim.update(num<T>(1.0f/60.0f));
		auto pT=d->get_position(); auto vT=d->get_velocity();
		struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
		if(t%10==0) printf("t=%3d pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f)\n",t,p.x,p.y,p.z,v.x,v.y,v.z);
	}
}

template <typename T, typename Q> static void run(int argc, char ** argv) {
	printf("scalar: %s\n", ex::scalar_name<T, Q>());
	if (argc>1 && !strcmp(argv[1],"sos")) test_sphere_on_sphere<T, Q>(argc>2?atof(argv[2]):0.0f);
	else if (argc>1 && !strcmp(argv[1],"wedge")) test_wedge<T, Q>(argc>2?atof(argv[2]):0.5f);
	else if (argc>1 && !strcmp(argv[1],"gas")) test_gas<T, Q>(argc>2?atoi(argv[2]):6, argc>3?atof(argv[3]):1.0f);
	else if (argc>1 && !strcmp(argv[1],"drop")) test_single_drop<T, Q>();
	else if (argc>1 && !strcmp(argv[1],"stack")) test_stack<T, Q>(argc>2?atoi(argv[2]):4);
	else if (argc>1 && !strcmp(argv[1],"box")) test_box<T, Q>(argc>2?atoi(argv[2]):6, argc>3?atof(argv[3]):0.75f);
	else { test_single_drop<T, Q>(); test_stack<T, Q>(4); }
}

int main(int argc, char**argv) {
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	ex::with_scalars(kind, [&](auto tag, auto qtag) { run<typename decltype(tag)::type, typename decltype(qtag)::type>(argc, argv); });
	return 0;
}
