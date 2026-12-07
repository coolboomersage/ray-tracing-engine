#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "constant_medium.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace scattering_medium_scene {
    void setup_scattering_medium(camera& cam, hittable_list& world,
                                 hittable_list& lights,
                                 std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 12;
        cam.background        = color(0.02, 0.03, 0.05);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2, -10);
        cam.lookat            = point3(0, 1.5, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto ground = make_shared<lambertian>(color(0.4, 0.4, 0.42));
        auto glass = make_shared<dielectric>(1.5);
        auto light = make_shared<diffuse_light>(color(15, 15, 15));

        world.add(make_shared<sphere>(point3(0, -100, 0), 100, ground));

        auto blue_boundary =
            make_shared<sphere>(point3(-1.8, 1.6, 0), 1.6, glass);
        world.add(make_shared<constant_medium>(
            blue_boundary, 0.65, color(0.15, 0.35, 0.85), 0u));
        world.add(blue_boundary);

        auto red_boundary =
            make_shared<sphere>(point3(1.8, 1.2, 0.5), 1.2, glass);
        world.add(make_shared<constant_medium>(
            red_boundary, 1.1, color(0.85, 0.2, 0.12), 1u));
        world.add(red_boundary);

        world.add(make_shared<quad>(point3(-2, 7, -2), vec3(4, 0, 0),
                                    vec3(0, 0, 4), light));
        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(2, 7, 2), vec3(-4, 0, 0),
                                     vec3(0, 0, -4), empty_material));
    }

    const scene_registration registration("scattering_medium",
                                           setup_scattering_medium);
}
