#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"

namespace primitive_spheres_scene {
    void setup_primitive_spheres(camera& cam, hittable_list& world,
                                 hittable_list& lights,
                                 std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 8;
        cam.background        = color(0.7, 0.8, 1.0);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2, -9);
        cam.lookat            = point3(0, 1, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto ground = make_shared<lambertian>(color(0.5, 0.5, 0.5));
        auto diffuse = make_shared<lambertian>(color(0.2, 0.65, 0.3));
        auto metal_material =
            make_shared<metal>(color(0.8, 0.75, 0.65), 0.05);
        auto glass = make_shared<dielectric>(1.5);
        auto light = make_shared<diffuse_light>(color(8, 8, 8));

        world.add(make_shared<sphere>(point3(0, -100, 0), 100, ground));
        world.add(make_shared<sphere>(point3(-2, 0.8, 0), 0.8, diffuse));
        world.add(make_shared<sphere>(point3(0, 0.8, 0), 0.8, metal_material));
        world.add(make_shared<sphere>(point3(2, 0.8, 0), 0.8, glass));
        world.add(make_shared<quad>(point3(-3, 6, -3), vec3(6, 0, 0),
                                    vec3(0, 0, 4), light));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(3, 6, 1), vec3(-6, 0, 0),
                                     vec3(0, 0, -4), empty_material));
    }

    const scene_registration registration("primitive_spheres",
                                           setup_primitive_spheres);
}
