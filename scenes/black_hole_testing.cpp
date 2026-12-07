#include "rtweekend.h"
#include "camera.h"
#include "blackHole.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"
#include "texture.h"

namespace black_hole_testing_scene {
    void setup_black_hole_testing(camera& cam, hittable_list& world,
                                  hittable_list& lights,
                                  std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 4;
        cam.max_depth         = 10;
        cam.background        = color(1, 1, 1);
        cam.vfov              = 40;
        cam.lookfrom          = point3(5, 15, -60);
        cam.lookat            = point3(0, 5, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = true;
        cam.numThreads        = 16;

        auto check = make_shared<checker_texture>(100, color(1, 0, 0),
                                                   color(0, 0, 1));
        auto light = make_shared<diffuse_light>(color(15, 15, 15));
        auto empty_material = shared_ptr<material>();

        world.add(make_shared<sphere>(point3(0, -1000, 0), 1000,
                                      make_shared<lambertian>(check)));

        black_hole_ptr = make_shared<black_hole>(point3(0, 5, 0), 0.5, 0.5);

        world.add(make_shared<quad>(point3(-5, 20, -5), vec3(10, 0, 0),
                                    vec3(0, 0, 10), light));
        lights.add(make_shared<quad>(point3(5, 20, 5), vec3(-10, 0, 0),
                                     vec3(0, 0, -10), empty_material));
        cam.bh = black_hole_ptr.get();
    }

    void finalize_black_hole_testing(
        camera& cam, hittable_list& world,
        const std::shared_ptr<black_hole>& black_hole_ptr) {
        if (!cam.gr_mode)
            world.add(black_hole_ptr);
    }

    const scene_registration registration(
        "black_hole_testing", setup_black_hole_testing,
        finalize_black_hole_testing);
}
