#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace primitive_quads_scene {
    void setup_primitive_quads(camera& cam, hittable_list& world,
                               hittable_list& lights,
                               std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 8;
        cam.background        = color(0.08, 0.08, 0.1);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2, -9);
        cam.lookat            = point3(0, 1.5, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto red = make_shared<lambertian>(color(0.75, 0.15, 0.12));
        auto green = make_shared<lambertian>(color(0.15, 0.65, 0.2));
        auto blue = make_shared<lambertian>(color(0.15, 0.25, 0.75));
        auto white = make_shared<lambertian>(color(0.7, 0.7, 0.7));
        auto light = make_shared<diffuse_light>(color(10, 10, 10));

        world.add(make_shared<quad>(point3(-4, 0, 2), vec3(8, 0, 0),
                                    vec3(0, 0, -8), white));
        world.add(make_shared<quad>(point3(-4, 0, 2), vec3(0, 0, -8),
                                    vec3(0, 5, 0), red));
        world.add(make_shared<quad>(point3(4, 0, 2), vec3(0, 0, 8),
                                    vec3(0, 5, 0), green));
        world.add(make_shared<quad>(point3(-4, 0, 2), vec3(8, 0, 0),
                                    vec3(0, 5, 0), blue));
        world.add(make_shared<sphere>(point3(0, 1, -1), 1, white));
        world.add(make_shared<quad>(point3(-2, 4.8, -2), vec3(4, 0, 0),
                                    vec3(0, 0, 3), light));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(2, 4.8, 1), vec3(-4, 0, 0),
                                     vec3(0, 0, -3), empty_material));
    }

    const scene_registration registration("primitive_quads",
                                           setup_primitive_quads);
}
