#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace scattering_dielectric_scene {
    void setup_scattering_dielectric(
        camera& cam, hittable_list& world, hittable_list& lights,
        std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 16;
        cam.background        = color(0.05, 0.08, 0.12);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2.5, -10);
        cam.lookat            = point3(0, 1.2, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto ground = make_shared<lambertian>(color(0.45, 0.45, 0.45));
        auto red = make_shared<lambertian>(color(0.75, 0.12, 0.1));
        auto blue = make_shared<lambertian>(color(0.12, 0.25, 0.75));
        auto ordinary_glass = make_shared<dielectric>(1.5);
        auto high_index_glass = make_shared<dielectric>(2.2);
        auto light = make_shared<diffuse_light>(color(14, 14, 14));

        world.add(make_shared<sphere>(point3(0, -100, 0), 100, ground));
        world.add(make_shared<quad>(point3(-5, 0, 2), vec3(10, 0, 0),
                                    vec3(0, 5, 0), red));
        world.add(make_shared<sphere>(point3(-1.8, 1, 0), 1, ordinary_glass));
        world.add(make_shared<sphere>(point3(1.8, 1, 0), 1, high_index_glass));
        world.add(make_shared<sphere>(
            point3(0, 0.65, 2), 0.65,
            make_shared<metal>(color(0.8, 0.85, 0.9), 0.0)));
        world.add(make_shared<quad>(point3(-1.5, 5, -1), vec3(3, 0, 0),
                                    vec3(0, 0, 3), light));
        world.add(make_shared<quad>(point3(-5, 0, 2), vec3(0, 5, 0),
                                    vec3(0, 0, -7), blue));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(1.5, 5, 2), vec3(-3, 0, 0),
                                     vec3(0, 0, -3), empty_material));
    }

    const scene_registration registration("scattering_dielectric",
                                           setup_scattering_dielectric);
}
