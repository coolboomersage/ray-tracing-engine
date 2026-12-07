#include "rtweekend.h"
#include "gpu_scene.h"

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#define CHECK(expression) \
    do { if (!(expression)) throw std::runtime_error("GPU scene test failed: " #expression); } while (false)

namespace {
    bool close(double left, double right) {
        return std::fabs(left - right) < 1e-9;
    }

    void test_flattening() {
        hittable_list world;
        hittable_list lights;

        auto diffuse = make_shared<lambertian>(color(0.2, 0.3, 0.4));
        auto checker = make_shared<checker_texture>(2.0, color(1, 0, 0), color(0, 0, 1));
        auto checker_material = make_shared<lambertian>(checker);
        auto metal_material = make_shared<metal>(color(0.8, 0.7, 0.6), 0.25);
        auto glass = make_shared<dielectric>(1.5);
        auto light = make_shared<diffuse_light>(color(4, 5, 6));
        auto volume = make_shared<isotropic>(color(0.5, 0.6, 0.7));

        world.add(make_shared<sphere>(point3(0, 0, 0), 1.0, diffuse));
        world.add(make_shared<sphere>(point3(1, 2, 3), point3(3, 2, 3), 0.5, glass));

        shared_ptr<hittable> transformed_quad = make_shared<quad>(
            point3(0, 0, 0), vec3(2, 0, 0), vec3(0, 0, 2), checker_material);
        transformed_quad = make_shared<rotate_y>(transformed_quad, 90);
        transformed_quad = make_shared<translate>(transformed_quad, vec3(2, 0, 0));
        world.add(transformed_quad);

        world.add(make_shared<tri>(point3(0, 0, 0), vec3(1, 0, 0),
                                   vec3(0, 1, 0), metal_material));
        world.add(make_shared<disk>(point3(0, 0, 0), vec3(1, 0, 0),
                                    vec3(0, 1, 0), volume));
        world.add(make_shared<quad>(point3(0, 2, 0), vec3(1, 0, 0),
                                    vec3(0, 0, 1), light));
        lights.add(make_shared<quad>(point3(2, 4, 6), vec3(1, 0, 0),
                                     vec3(0, 0, 1), shared_ptr<material>()));

        const gpu_scene scene = flatten_gpu_scene(world, lights);
        CHECK(scene.primitives.size() == 7);
        CHECK(scene.materials.size() == 6);
        CHECK(scene.light_primitive_indices.size() == 1);
        CHECK(scene.light_primitive_indices[0] == 6);

        CHECK(scene.primitives[0].metadata[0] ==
               static_cast<std::uint32_t>(gpu_primitive_type::sphere));
        CHECK(scene.primitives[1].metadata[0] ==
               static_cast<std::uint32_t>(gpu_primitive_type::sphere));
        CHECK(close(scene.primitives[1].p0.x, 1.0));
        CHECK(close(scene.primitives[1].p1.x, 2.0));
        CHECK(close(scene.primitives[1].p2.w, 0.5));

        const gpu_primitive& moved_quad = scene.primitives[2];
        CHECK(moved_quad.metadata[0] == static_cast<std::uint32_t>(gpu_primitive_type::quad));
        CHECK(close(moved_quad.p0.x, 2.0));
        CHECK(close(moved_quad.p1.z, -2.0));
        CHECK(moved_quad.metadata[1] == scene.primitives[2].metadata[1]);
        const gpu_material& checker_record = scene.materials[moved_quad.metadata[1]];
        CHECK(checker_record.metadata[0] ==
               static_cast<std::uint32_t>(gpu_material_type::lambertian));
        const gpu_texture& checker_texture_record =
            scene.textures[checker_record.metadata[1]];
        CHECK(checker_texture_record.metadata[0] ==
               static_cast<std::uint32_t>(gpu_texture_type::checker));
        CHECK(close(checker_texture_record.parameters.x, 0.5));
        CHECK(scene.textures[checker_texture_record.metadata[1]].metadata[0] ==
              static_cast<std::uint32_t>(gpu_texture_type::solid));
        CHECK(close(scene.textures[checker_texture_record.metadata[1]].color0.x, 1.0));
        CHECK(close(scene.textures[checker_texture_record.metadata[2]].color0.z, 1.0));

        CHECK(scene.primitives[3].metadata[0] ==
               static_cast<std::uint32_t>(gpu_primitive_type::triangle));
        CHECK(scene.primitives[4].metadata[0] ==
               static_cast<std::uint32_t>(gpu_primitive_type::disk));
        CHECK(scene.primitives[6].metadata[1] == gpu_no_material);

        CHECK(scene.materials[scene.primitives[1].metadata[1]].metadata[0] ==
               static_cast<std::uint32_t>(gpu_material_type::dielectric));
        CHECK(scene.materials[scene.primitives[3].metadata[1]].metadata[0] ==
               static_cast<std::uint32_t>(gpu_material_type::metal));
        CHECK(scene.materials[scene.primitives[4].metadata[1]].metadata[0] ==
               static_cast<std::uint32_t>(gpu_material_type::isotropic));
    }

    void test_checker_texture_stabilizes_plane_boundaries() {
        checker_texture checker(1.0, color(1, 0, 0), color(0, 0, 1));
        const color on_plane = checker.value(0, 0, point3(0, 0, 0));
        const color slightly_above = checker.value(0, 0, point3(0, 1e-15, 0));
        const color slightly_below = checker.value(0, 0, point3(0, -1e-15, 0));
        const color below_boundary = checker.value(0, 0, point3(0, -1e-9, 0));

        CHECK(close(on_plane.x(), slightly_above.x()));
        CHECK(close(on_plane.z(), slightly_above.z()));
        CHECK(close(on_plane.x(), slightly_below.x()));
        CHECK(close(on_plane.z(), slightly_below.z()));
        CHECK(close(below_boundary.x(), 0.0));
        CHECK(close(below_boundary.z(), 1.0));
    }

    void test_flattening_transformed_object_lists() {
        hittable_list world;
        hittable_list lights;
        auto box_material = make_shared<lambertian>(color(0.3, 0.4, 0.5));

        shared_ptr<hittable> transformed_box =
            box(point3(0, 0, 0), point3(1, 1, 1), box_material);
        transformed_box = make_shared<rotate_y>(transformed_box, 90);
        transformed_box = make_shared<translate>(transformed_box, vec3(3, 0, 0));
        world.add(transformed_box);

        const gpu_scene scene = flatten_gpu_scene(world, lights);
        CHECK(scene.primitives.size() == 6);
        CHECK(scene.world_primitive_count == 6);
        CHECK(scene.materials.size() == 1);
        for (const gpu_primitive& primitive : scene.primitives) {
            CHECK(primitive.metadata[0] ==
                  static_cast<std::uint32_t>(gpu_primitive_type::quad));
            CHECK(primitive.metadata[1] == 0);
        }
        CHECK(close(scene.primitives[0].p0.x, 4.0));
        CHECK(close(scene.primitives[0].p0.z, 0.0));
    }

    void test_noise_texture_serialization() {
        seed_random(0x1020304050607080ull);
        hittable_list world;
        hittable_list lights;
        auto noise = make_shared<noise_texture>(2.5);
        world.add(make_shared<sphere>(point3(0, 0, 0), 1.0,
                                      make_shared<lambertian>(noise)));

        const gpu_scene scene = flatten_gpu_scene(world, lights);
        const gpu_material& material = scene.materials[scene.primitives[0].metadata[1]];
        const gpu_texture& texture = scene.textures[material.metadata[1]];
        CHECK(texture.metadata[0] == static_cast<std::uint32_t>(gpu_texture_type::noise));
        CHECK(close(texture.parameters.x, 2.5));
        CHECK(scene.noise_gradients.size() == 256);
        CHECK(scene.noise_permutations.size() == 768);
        for (int axis = 0; axis < 3; ++axis) {
            std::vector<bool> seen(256, false);
            for (int i = 0; i < 256; ++i) {
                const std::uint32_t value =
                    scene.noise_permutations[texture.metadata[2] + axis * 256 + i];
                CHECK(value < 256);
                CHECK(!seen[value]);
                seen[value] = true;
            }
        }
    }

    void test_image_texture_serialization() {
        const std::filesystem::path image_path =
            std::filesystem::temp_directory_path() / "gpu_scene_texture_test.ppm";
        {
            std::ofstream image(image_path, std::ios::binary);
            CHECK(static_cast<bool>(image));
            image << "P6\n2 2\n255\n";
            const unsigned char pixels[] = {
                255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255
            };
            image.write(reinterpret_cast<const char*>(pixels), sizeof(pixels));
        }

        {
            hittable_list world;
            hittable_list lights;
            auto image = make_shared<image_texture>(image_path.string().c_str());
            CHECK(image->width() == 2);
            CHECK(image->height() == 2);
            world.add(make_shared<sphere>(
                point3(0, 0, 0), 1.0, make_shared<lambertian>(image)));

            const gpu_scene scene = flatten_gpu_scene(world, lights);
            const gpu_material& material = scene.materials[scene.primitives[0].metadata[1]];
            const gpu_texture& texture = scene.textures[material.metadata[1]];
            CHECK(texture.metadata[0] == static_cast<std::uint32_t>(gpu_texture_type::image));
            CHECK(texture.metadata[2] == 2);
            CHECK(texture.metadata[3] == 2);
            CHECK(scene.image_pixels.size() == 4);
            CHECK(scene.image_pixels[texture.metadata[1]] == 0xff0000u);
            CHECK(scene.image_pixels[texture.metadata[1] + 1] == 0x00ff00u);
            CHECK(scene.image_pixels[texture.metadata[1] + 2] == 0x0000ffu);
            CHECK(scene.image_pixels[texture.metadata[1] + 3] == 0xffffffu);
        }
        std::filesystem::remove(image_path);
    }

    bool hit_flat_bvh(const gpu_scene& scene, const hittable_list& world,
                      const ray& input, interval ray_t, hit_record& closest) {
        if (scene.bvh_nodes.empty())
            return false;
        std::vector<std::uint32_t> stack{0};
        bool found = false;
        while (!stack.empty()) {
            const std::uint32_t index = stack.back();
            stack.pop_back();
            const gpu_bvh_node& node = scene.bvh_nodes[index];
            const aabb bounds(
                point3(node.bounds_min.x, node.bounds_min.y, node.bounds_min.z),
                point3(node.bounds_max.x, node.bounds_max.y, node.bounds_max.z));
            if (!bounds.hit(input, interval(ray_t.min, found ? closest.t : ray_t.max)))
                continue;

            if (node.metadata[3] == 0) {
                stack.push_back(node.metadata[0]);
                stack.push_back(node.metadata[1]);
                continue;
            }
            for (std::uint32_t child = 0; child < node.metadata[3]; ++child) {
                const std::uint32_t primitive_index =
                    scene.bvh_primitive_indices[node.metadata[2] + child];
                hit_record candidate;
                if (world.objects[primitive_index]->hit(
                        input, interval(ray_t.min, found ? closest.t : ray_t.max), candidate)) {
                    closest = candidate;
                    found = true;
                }
            }
        }
        return found;
    }

    void test_flat_bvh_matches_world_hits() {
        hittable_list world;
        hittable_list lights;
        auto matte = make_shared<lambertian>(color(0.4, 0.5, 0.6));
        for (int x = -4; x <= 4; ++x)
            world.add(make_shared<sphere>(point3(x, 0, 0), 0.4, matte));

        const gpu_scene scene = flatten_gpu_scene(world, lights);
        CHECK(scene.bvh_nodes.size() > 1);
        CHECK(scene.bvh_primitive_indices.size() == world.objects.size());
        std::vector<bool> seen(world.objects.size(), false);
        for (std::uint32_t index : scene.bvh_primitive_indices) {
            CHECK(index < seen.size());
            CHECK(!seen[index]);
            seen[index] = true;
        }

        std::vector<ray> rays;
        for (int x = -5; x <= 5; ++x)
            rays.emplace_back(point3(x, 0, -5), vec3(0, 0, 1));
        rays.emplace_back(point3(0, 3, -5), vec3(0, 0, 1));
        rays.emplace_back(point3(0, 0, -5), vec3(0.2, 0.1, 1));
        for (const ray& input : rays) {
            hit_record reference;
            hit_record flattened;
            const bool expected = world.hit(input, interval(0.001, infinity), reference);
            const bool actual = hit_flat_bvh(
                scene, world, input, interval(0.001, infinity), flattened);
            CHECK(actual == expected);
            if (expected) {
                CHECK(close(flattened.t, reference.t));
                CHECK(close(flattened.p.x(), reference.p.x()));
                CHECK(close(flattened.p.y(), reference.p.y()));
                CHECK(close(flattened.p.z(), reference.p.z()));
            }
        }
    }

    void test_light_mixture_pdf_uses_flattened_light_indices() {
        hittable_list world;
        hittable_list lights;
        auto emitter = make_shared<diffuse_light>(color(4, 4, 4));
        auto light = make_shared<quad>(
            point3(-1, 3, -1), vec3(2, 0, 0), vec3(0, 0, 2), emitter);
        world.add(light);
        lights.add(light);
        const gpu_scene scene = flatten_gpu_scene(world, lights);
        CHECK(scene.light_primitive_indices.size() == 1);
        CHECK(scene.light_primitive_indices[0] == scene.world_primitive_count);
        CHECK(scene.light_primitive_indices[0] < scene.primitives.size());

        const point3 origin(0, 0, 0);
        const vec3 direction(0, 3, 0);
        auto light_pdf = make_shared<hittable_pdf>(lights, origin);
        auto bsdf_pdf = make_shared<cosine_pdf>(vec3(0, 1, 0));
        mixture_pdf mixture(light_pdf, bsdf_pdf);
        const double expected =
            0.5 * (lights.pdf_value(origin, direction) + bsdf_pdf->value(direction));
        CHECK(expected > 0.0);
        CHECK(close(mixture.value(direction), expected));
    }

    void test_constant_medium_serialization() {
        hittable_list world;
        hittable_list lights;

        auto sphere_boundary = make_shared<sphere>(
            point3(0, 0, 0), 1.0, shared_ptr<material>());
        auto sphere_medium = make_shared<constant_medium>(
            sphere_boundary, 0.5, color(0.2, 0.3, 0.4), 3u);
        world.add(make_shared<translate>(sphere_medium, vec3(3, 0, 0)));

        auto box_boundary = make_shared<hittable_list>();
        box_boundary->add(make_shared<quad>(
            point3(-1, -1, -1), vec3(2, 0, 0), vec3(0, 2, 0), shared_ptr<material>()));
        box_boundary->add(make_shared<quad>(
            point3(1, -1, 1), vec3(-2, 0, 0), vec3(0, 2, 0), shared_ptr<material>()));
        box_boundary->add(make_shared<quad>(
            point3(-1, -1, 1), vec3(0, 0, -2), vec3(0, 2, 0), shared_ptr<material>()));
        box_boundary->add(make_shared<quad>(
            point3(1, -1, -1), vec3(0, 0, 2), vec3(0, 2, 0), shared_ptr<material>()));
        box_boundary->add(make_shared<quad>(
            point3(-1, -1, 1), vec3(2, 0, 0), vec3(0, 0, -2), shared_ptr<material>()));
        box_boundary->add(make_shared<quad>(
            point3(-1, 1, -1), vec3(2, 0, 0), vec3(0, 0, 2), shared_ptr<material>()));
        world.add(make_shared<constant_medium>(
            box_boundary, 2.0, make_shared<solid_color>(color(0.5, 0.6, 0.7)), 4u));

        const gpu_scene scene = flatten_gpu_scene(world, lights);
        CHECK(scene.primitives.size() == 2);
        CHECK(scene.world_primitive_count == 2);
        CHECK(scene.medium_boundary_primitives.size() == 7);
        CHECK(scene.primitives[0].metadata[0] ==
              static_cast<std::uint32_t>(gpu_primitive_type::constant_medium));
        CHECK(scene.primitives[0].metadata[3] == 0);
        CHECK(scene.primitives[0].metadata[4] == 1);
        CHECK(scene.primitives[0].metadata[5] == 3);
        CHECK(close(scene.primitives[0].bounds_min.w, -2.0));
        CHECK(close(scene.medium_boundary_primitives[0].p0.x, 3.0));
        CHECK(scene.primitives[1].metadata[0] ==
              static_cast<std::uint32_t>(gpu_primitive_type::constant_medium));
        CHECK(scene.primitives[1].metadata[3] == 1);
        CHECK(scene.primitives[1].metadata[4] == 6);
        CHECK(scene.primitives[1].metadata[5] == 4);
        CHECK(close(scene.primitives[1].bounds_min.w, -0.5));

        const gpu_material& phase =
            scene.materials[scene.primitives[0].metadata[1]];
        CHECK(phase.metadata[0] ==
              static_cast<std::uint32_t>(gpu_material_type::isotropic));
        const gpu_texture& albedo = scene.textures[phase.metadata[1]];
        CHECK(albedo.metadata[0] == static_cast<std::uint32_t>(gpu_texture_type::solid));
        CHECK(close(albedo.color0.y, 0.3));
    }

    void test_constant_medium_rejects_invalid_density() {
        bool rejected = false;
        try {
            make_shared<constant_medium>(
                make_shared<sphere>(point3(0, 0, 0), 1.0, shared_ptr<material>()),
                std::numeric_limits<double>::infinity(), color(1, 1, 1));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        CHECK(rejected);
    }

    #undef CHECK
}

int main() {
    test_flattening();
    test_checker_texture_stabilizes_plane_boundaries();
    test_flattening_transformed_object_lists();
    test_noise_texture_serialization();
    test_image_texture_serialization();
    test_flat_bvh_matches_world_hits();
    test_light_mixture_pdf_uses_flattened_light_indices();
    test_constant_medium_serialization();
    test_constant_medium_rejects_invalid_density();
    return 0;
}
