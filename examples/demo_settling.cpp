// demo_settling.cpp — Visual proof of settling and deactivation.
// A dense grid of 150 spheres falls into a box.
// Active spheres are colored; sleeping spheres turn gray.
//
// Pass a scalar flag to pick the arithmetic: --float (default), --double,
// --fixed16, --fixed32, or --fixed (= --fixed16). See example_common.h.

#include <hop/hop.h>
#include "example_common.h"
#include <raylib.h>
#include <vector>
#include <iostream>

using namespace std;

template <typename T, typename Q> static void run() {
    using ex::num;
    using ex::vec;
    const int screenWidth = 1280;
    const int screenHeight = 720;

    InitWindow(screenWidth, screenHeight, "Hop Physics — Settling & Deactivation Demo");
    SetTargetFPS(60);

    hop::simulator<T, Q> sim;
    { auto cfg = sim.get_config(); cfg.gravity = vec<T>(0, 0, -10); sim.set_config(cfg); }
    
    // Increased iterations for the dense pile
    auto config = sim.get_config();
    config.solver_iterations = 32;
    sim.set_config(config);

    // 1. Create the Box (Floor + 4 Walls)
    auto create_wall = [&](hop::vec3<T> mins, hop::vec3<T> maxs) {
        auto wall = std::make_shared<hop::solid<T, Q>>();
        wall->set_infinite_mass();
        wall->set_coefficient_of_gravity(T{});
        wall->add_shape(std::make_shared<hop::shape<T, Q>>(hop::aa_box<T>(mins, maxs)));
        sim.add_solid(wall);
    };

    create_wall(vec<T>(-5, -5, -1), vec<T>(5, 5, 0));    // Floor
    create_wall(vec<T>(-5, -5, 0), vec<T>(-4.5, 5, 10)); // Wall X-
    create_wall(vec<T>(4.5, -5, 0), vec<T>(5, 5, 10));   // Wall X+
    create_wall(vec<T>(-5, -5, 0), vec<T>(5, -4.5, 10)); // Wall Y-
    create_wall(vec<T>(-5, 4.5, 0), vec<T>(5, 5, 10));   // Wall Y+

    // 2. Create the Spheres (150 in a grid)
    std::vector<std::shared_ptr<hop::solid<T, Q>>> spheres;
    int count = 0;
    for (int z = 0; z < 6; ++z) {
        for (int y = 0; y < 5; ++y) {
            for (int x = 0; x < 5; ++x) {
                if (count >= 150) break;
                auto s = std::make_shared<hop::solid<T, Q>>();
                s->set_mass(num<T>(1));
                hop::material<T> s_mat;
                s_mat.restitution = num<T>(0.5);
                s_mat.combine = hop::restitution_combine::minimum;
                s->set_material(s_mat);
                s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::sphere<T>(num<T>(0.4))));
                s->set_position(vec<T>(x * 1.0f - 2.0f, y * 1.0f - 2.0f, 2.0f + z * 1.2f));
                sim.add_solid(s);
                spheres.push_back(s);
                count++;
            }
        }
    }

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 15.0f, 15.0f, 15.0f };
    camera.target = (Vector3){ 0.0f, 0.0f, 2.0f };
    camera.up = (Vector3){ 0.0f, 0.0f, 1.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    int frames = 0;
    while (!WindowShouldClose()) {
        if (!IsKeyDown(KEY_SPACE)) {
            sim.update(num<T>(1.0f / 60.0f));
        }
        
        frames++;
        if (frames % 60 == 0) {
            std::cout << "Active: " << sim.count_active_solids() << " / " << spheres.size() << std::endl;
        }

        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);
        
        // Draw Box
        DrawCubeWires((Vector3){0, 0, 5}, 10, 10, 10, DARKGRAY);

        // Draw Spheres
        for (auto& s : spheres) {
            auto pos = s->get_position();
            Vector3 p = { (float)ex::dbl(pos.x), (float)ex::dbl(pos.y), (float)ex::dbl(pos.z) };
            Color color = s->active() ? MAROON : GRAY;
            DrawSphere(p, 0.4f, color);
            DrawSphereWires(p, 0.41f, 8, 8, DARKGRAY);
        }

        EndMode3D();

        DrawText("MAROON = Active, GRAY = Sleeping", 10, 10, 20, DARKGRAY);
        DrawText(TextFormat("Active: %d / %d", sim.count_active_solids(), (int)spheres.size()), 10, 40, 20, BLUE);
        DrawText("Space: Pause", 10, 70, 20, DARKGRAY);
        DrawText(TextFormat("Scalar: %s", ex::scalar_name<T, Q>()), 10, 100, 20, DARKGRAY);

        EndDrawing();
    }

    CloseWindow();
}

int main(int argc, char ** argv) {
    const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
    ex::with_scalars(kind, [](auto tag, auto qtag) { run<typename decltype(tag)::type, typename decltype(qtag)::type>(); });
    return 0;
}
