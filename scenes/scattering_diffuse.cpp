#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"
#include "texture.h"

namespace scattering_diffuse_scene {
    void setup_scattering_diffuse(camera& cam, hittable_list& world,
                                  hittable_list& lights,
                                  std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 12;
        cam.background        = color(0.02, 0.02, 0.03);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2.2, -9);
        cam.lookat            = point3(0, 1.2, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto checker = make_shared<checker_texture>(
            1.2, color(0.75, 0.75, 0.75), color(0.15, 0.18, 0.22));
        auto floor = make_shared<lambertian>(checker);
        auto red = make_shared<lambertian>(color(0.75, 0.12, 0.1));
        auto green = make_shared<lambertian>(color(0.12, 0.65, 0.2));
        auto white = make_shared<lambertian>(color(0.7, 0.7, 0.7));
        auto light = make_shared<diffuse_light>(color(12, 12, 12));

        world.add(make_shared<quad>(point3(-5, 0, 3), vec3(10, 0, 0),
                                    vec3(0, 0, -10), floor));
        world.add(make_shared<quad>(point3(-5, 0, 2), vec3(10, 0, 0),
                                    vec3(0, 5, 0), white));
        world.add(make_shared<quad>(point3(-5, 0, 2), vec3(0, 0, -7),
                                    vec3(0, 5, 0), red));
        world.add(make_shared<quad>(point3(5, 0, 2), vec3(0, 0, 7),
                                    vec3(0, 5, 0), green));
        world.add(make_shared<sphere>(point3(-1.5, 1, 0), 1, white));
        world.add(make_shared<sphere>(point3(1.5, 1, 0), 1, red));
        world.add(make_shared<quad>(point3(-1.5, 4.8, -1), vec3(3, 0, 0),
                                    vec3(0, 0, 3), light));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(1.5, 4.8, 2), vec3(-3, 0, 0),
                                     vec3(0, 0, -3), empty_material));
    }

    const scene_registration registration("scattering_diffuse",
                                           setup_scattering_diffuse);
}
