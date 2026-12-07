#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace template_scene {
    void setup_scene_template(camera& cam, hittable_list& world,
                              hittable_list& lights,
                              std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 16.0 / 9.0;
        cam.image_width       = 640;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 20;
        cam.background        = color(0.7, 0.8, 1.0);
        cam.vfov              = 40;
        cam.lookfrom          = point3(8, 5, -12);
        cam.lookat            = point3(0, 1, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto ground = make_shared<lambertian>(color(0.45, 0.45, 0.45));
        auto red = make_shared<lambertian>(color(0.8, 0.15, 0.1));
        auto blue = make_shared<lambertian>(color(0.1, 0.25, 0.8));
        auto gold = make_shared<metal>(color(0.8, 0.65, 0.25), 0.15);
        auto glass = make_shared<dielectric>(1.5);
        auto light = make_shared<diffuse_light>(color(8, 8, 8));

        world.add(make_shared<sphere>(point3(0, -1000, 0), 1000, ground));
        world.add(make_shared<sphere>(point3(-3, 0.8, 1), 0.8, red));
        world.add(make_shared<sphere>(point3(-1, 0.6, 2), 0.6, glass));
        world.add(make_shared<sphere>(point3(1.2, 0.7, 1.5), 0.7, gold));
        world.add(make_shared<sphere>(point3(3, 0.9, 0.5), 0.9, blue));
        world.add(make_shared<sphere>(point3(-2, 0.35, -1.8), 0.35,
                                      make_shared<lambertian>(color(0.2, 0.7, 0.3))));
        world.add(make_shared<sphere>(point3(0.4, 0.45, -2), 0.45,
                                      make_shared<metal>(color(0.85, 0.85, 0.85),
                                                         0.05)));

        world.add(make_shared<quad>(point3(-3, 7, -4), vec3(6, 0, 0),
                                    vec3(0, 0, 5), light));
        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(3, 7, 1), vec3(-6, 0, 0),
                                     vec3(0, 0, -5), empty_material));
    }

    const scene_registration registration("template", setup_scene_template);
}
