#include "rtweekend.h"
#include "camera.h"
#include "color.h"
#include "disk.h"
#include "hittable.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "scene.h"
#include "sphere.h"
#include "tri.h"

namespace primitive_mixed_scene {
    void setup_primitive_mixed(camera& cam, hittable_list& world,
                               hittable_list& lights,
                               std::shared_ptr<black_hole>& black_hole_ptr) {
        cam.aspect_ratio      = 1.0;
        cam.image_width       = 64;
        cam.samples_per_pixel = 16;
        cam.max_depth         = 8;
        cam.background        = color(0.08, 0.08, 0.1);
        cam.vfov              = 40;
        cam.lookfrom          = point3(0, 2.5, -11);
        cam.lookat            = point3(0, 1.5, 0);
        cam.vup               = vec3(0, 1, 0);
        cam.defocus_angle     = 0;
        cam.gr_mode           = false;
        cam.numThreads        = 16;
        cam.bh                = nullptr;
        black_hole_ptr.reset();

        auto floor = make_shared<lambertian>(color(0.5, 0.5, 0.5));
        auto red = make_shared<lambertian>(color(0.8, 0.15, 0.12));
        auto blue = make_shared<metal>(color(0.2, 0.35, 0.8), 0.1);
        auto glass = make_shared<dielectric>(1.5);
        auto light = make_shared<diffuse_light>(color(10, 10, 10));

        world.add(make_shared<quad>(point3(-5, 0, 2), vec3(10, 0, 0),
                                    vec3(0, 0, -10), floor));
        world.add(make_shared<sphere>(point3(-2.2, 1, 0), 1, glass));
        world.add(make_shared<disk>(point3(0.4, 0.3, 0), vec3(2.4, 0, 0),
                                    vec3(0, 2.8, 0), blue));
        world.add(make_shared<tri>(point3(-1.5, 0.2, 1), vec3(3, 0, 0),
                                   vec3(1.5, 3.2, 0), red));
        shared_ptr<hittable> box_object =
            box(point3(0, 0, 0), point3(1.5, 2, 1.5), blue);
        box_object = make_shared<rotate_y>(box_object, 20);
        box_object = make_shared<translate>(box_object, vec3(2, 0, 0.5));
        world.add(box_object);
        world.add(make_shared<quad>(point3(-2, 7, -3), vec3(4, 0, 0),
                                    vec3(0, 0, 4), light));

        auto empty_material = shared_ptr<material>();
        lights.add(make_shared<quad>(point3(2, 7, 1), vec3(-4, 0, 0),
                                     vec3(0, 0, -4), empty_material));
    }

    const scene_registration registration("primitive_mixed",
                                           setup_primitive_mixed);
}
