#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace scattering_metal_scene {
    void setup_scattering_metal(camera& cam, hittable_list& world,
                                hittable_list& lights,
                                std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 12;
        cam.background        = color(0.12, 0.16, 0.22);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2.5, -10);
        cam.lookat            = point3(0, 1, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto ground = make_shared<lambertian>(color(0.35, 0.35, 0.38));
        auto metal0 = make_shared<metal>(color(0.9, 0.8, 0.55), 0.0);
        auto metal1 = make_shared<metal>(color(0.8, 0.85, 0.9), 0.12);
        auto metal2 = make_shared<metal>(color(0.85, 0.35, 0.15), 0.35);
        auto metal3 = make_shared<metal>(color(0.25, 0.55, 0.85), 0.7);
        auto light = make_shared<diffuse_light>(color(14, 14, 14));

        world.add(make_shared<sphere>(point3(0, -100, 0), 100, ground));
        world.add(make_shared<sphere>(point3(-3, 0.8, 0), 0.8, metal0));
        world.add(make_shared<sphere>(point3(-1, 0.8, 0), 0.8, metal1));
        world.add(make_shared<sphere>(point3(1, 0.8, 0), 0.8, metal2));
        world.add(make_shared<sphere>(point3(3, 0.8, 0), 0.8, metal3));
        world.add(make_shared<quad>(point3(-4, 6, -2), vec3(8, 0, 0),
                                    vec3(0, 0, 4), light));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(4, 6, 2), vec3(-8, 0, 0),
                                     vec3(0, 0, -4), empty_material));
    }

    const scene_registration registration("scattering_metal",
                                           setup_scattering_metal);
}
