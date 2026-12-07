#include "rtweekend.h"
#include "gpu_scene.h"
#include "vulkan_renderer.h"

#include <cmath>
#include <stdexcept>
#include <vector>

#define CHECK(expression) \
    do { if (!(expression)) throw std::runtime_error("GPU BVH test failed: " #expression); } while (false)

namespace {
    bool close(double left, double right) {
        return std::fabs(left - right) < 1e-8;
    }

    void test_gpu_bvh_matches_cpu_hits() {
        hittable_list world;
        hittable_list lights;
        auto matte = make_shared<lambertian>(color(0.4, 0.5, 0.6));
        for (int x = -4; x <= 4; ++x)
            world.add(make_shared<sphere>(point3(x, 0, 0), 0.4, matte));

        std::vector<ray> rays;
        for (int x = -5; x <= 5; ++x)
            rays.emplace_back(point3(x, 0, -5), vec3(0, 0, 1));
        rays.emplace_back(point3(0, 3, -5), vec3(0, 0, 1));
        rays.emplace_back(point3(0, 0, -5), vec3(0.2, 0.1, 1));

        const std::vector<gpu_scene_hit_result> gpu_hits =
            trace_gpu_scene_hits(world, lights, rays);
        CHECK(gpu_hits.size() == rays.size());
        for (std::size_t ray_index = 0; ray_index < rays.size(); ++ray_index) {
            double closest_t = infinity;
            std::uint32_t closest_index = 0;
            hit_record closest;
            bool expected_hit = false;
            for (std::uint32_t primitive_index = 0;
                 primitive_index < world.objects.size(); ++primitive_index) {
                hit_record candidate;
                if (world.objects[primitive_index]->hit(
                        rays[ray_index], interval(0.001, closest_t), candidate)) {
                    expected_hit = true;
                    closest_t = candidate.t;
                    closest_index = primitive_index;
                    closest = candidate;
                }
            }

            const gpu_scene_hit_result& actual = gpu_hits[ray_index];
            CHECK(actual.hit == expected_hit);
            if (!expected_hit)
                continue;
            CHECK(actual.primitive_index == closest_index);
            CHECK(actual.front_face == closest.front_face);
            CHECK(close(actual.t, closest.t));
            CHECK(close(actual.normal[0], closest.normal.x()));
            CHECK(close(actual.normal[1], closest.normal.y()));
            CHECK(close(actual.normal[2], closest.normal.z()));
        }
    }

    void test_gpu_primitive_hits_match_cpu() {
        hittable_list world;
        hittable_list lights;
        auto matte = make_shared<lambertian>(color(0.4, 0.5, 0.6));
        world.add(make_shared<sphere>(point3(0, 0, 3), 1.0, matte));
        world.add(make_shared<sphere>(
            point3(-3, 0, 3), point3(-3, 1, 3), 1.0, matte));
        world.add(make_shared<quad>(
            point3(-1, 2, 6), vec3(2, 0, 0), vec3(0, 2, 0), matte));
        world.add(make_shared<tri>(
            point3(2, -1, 6), vec3(2, 0, 0), vec3(0, 2, 0), matte));
        world.add(make_shared<disk>(
            point3(-7, -1, 6), vec3(2, 0, 0), vec3(0, 2, 0), matte));

        const std::vector<ray> rays = {
            ray(point3(0, 0, 0), vec3(0, 0, 1)),
            ray(point3(-3, 0.5, 0), vec3(0, 0, 1), 0.5),
            ray(point3(0, 3, 0), vec3(0, 0, 1)),
            ray(point3(3, 0, 0), vec3(0, 0, 1)),
            ray(point3(-6, 0, 0), vec3(0, 0, 1))
        };
        const std::vector<gpu_scene_hit_result> gpu_hits =
            trace_gpu_scene_hits(world, lights, rays);
        CHECK(gpu_hits.size() == rays.size());
        for (std::size_t ray_index = 0; ray_index < rays.size(); ++ray_index) {
            hit_record cpu_hit;
            const bool expected = world.hit(
                rays[ray_index], interval(0.001, infinity), cpu_hit);
            const gpu_scene_hit_result& actual = gpu_hits[ray_index];
            CHECK(actual.hit == expected);
            CHECK(expected);
            CHECK(actual.primitive_index == ray_index);
            CHECK(actual.front_face == cpu_hit.front_face);
            CHECK(close(actual.t, cpu_hit.t));
            CHECK(close(actual.normal[0], cpu_hit.normal.x()));
            CHECK(close(actual.normal[1], cpu_hit.normal.y()));
            CHECK(close(actual.normal[2], cpu_hit.normal.z()));
        }
    }

    void test_gpu_mixture_pdf_matches_cpu() {
        hittable_list world;
        hittable_list lights;
        auto emitter = make_shared<diffuse_light>(color(4, 4, 4));
        auto light = make_shared<quad>(
            point3(-1, 3, -1), vec3(2, 0, 0), vec3(0, 0, 2), emitter);
        world.add(light);
        lights.add(light);

        const point3 origin(0, 0, 0);
        const vec3 normal(0, 1, 0);
        const std::vector<ray> rays = {
            ray(origin, vec3(0, 3, 0)),
            ray(origin, vec3(0.5, 3, 0.2)),
            ray(origin, vec3(2.5, 3, 0))
        };
        const std::vector<gpu_pdf_test_result> gpu_values =
            evaluate_gpu_mixture_pdfs(world, lights, rays, normal);
        auto light_pdf = make_shared<hittable_pdf>(lights, origin);
        auto bsdf_pdf = make_shared<cosine_pdf>(normal);
        mixture_pdf mixture(light_pdf, bsdf_pdf);
        CHECK(gpu_values.size() == rays.size());
        for (std::size_t index = 0; index < rays.size(); ++index) {
            const double expected_light =
                lights.pdf_value(origin, rays[index].direction());
            const double expected_bsdf = bsdf_pdf->value(rays[index].direction());
            CHECK(close(gpu_values[index].light, expected_light));
            CHECK(close(gpu_values[index].cosine, expected_bsdf));
            CHECK(close(gpu_values[index].mixture, mixture.value(rays[index].direction())));
        }
    }

    void test_gpu_constant_medium_matches_cpu_hits() {
        const std::uint64_t seed = 0x7f4a7c159e3779b9ull;
        seed_random(seed);

        hittable_list world;
        hittable_list lights;
        auto boundary = make_shared<sphere>(
            point3(0, 0, 0), 1.0, shared_ptr<material>());
        world.add(make_shared<constant_medium>(boundary, 1.0, color(0.7, 0.8, 0.9)));

        const std::size_t sample_count = 1024;
        const ray test_ray(point3(-2, 0, 0), vec3(1, 0, 0));
        const std::vector<ray> rays(sample_count, test_ray);
        const std::vector<gpu_scene_hit_result> gpu_hits =
            trace_gpu_scene_hits(world, lights, rays);
        CHECK(gpu_hits.size() == sample_count);

        std::size_t cpu_hit_count = 0;
        std::size_t gpu_hit_count = 0;
        for (std::size_t index = 0; index < sample_count; ++index) {
            seed_random_for_sample(static_cast<std::uint32_t>(index), 0u, 0u);
            hit_record cpu_hit;
            const bool expected = world.hit(
                rays[index], interval(0.001, infinity), cpu_hit);
            const gpu_scene_hit_result& actual = gpu_hits[index];
            CHECK(actual.hit == expected);
            if (!expected)
                continue;

            ++cpu_hit_count;
            ++gpu_hit_count;
            CHECK(actual.primitive_index == 0u);
            CHECK(actual.front_face);
            CHECK(actual.t >= 1.0 && actual.t <= 3.0);
            CHECK(close(actual.t, cpu_hit.t));
        }
        CHECK(cpu_hit_count > sample_count * 3 / 4);
        CHECK(cpu_hit_count == gpu_hit_count);
    }

    void test_gpu_multiple_media_match_cpu_hits_with_reordered_bvh() {
        const std::uint64_t seed = 0x6a09e667f3bcc909ull;
        seed_random(seed);

        hittable_list world;
        hittable_list lights;
        auto boundary_material = make_shared<dielectric>(1.5);
        auto filler_material = make_shared<lambertian>(color(0.3, 0.4, 0.5));
        auto positive_boundary = make_shared<sphere>(
            point3(1, 0, 0), 1.5, boundary_material);
        auto negative_boundary = make_shared<sphere>(
            point3(-1, 0, 0), 1.5, boundary_material);
        world.add(make_shared<constant_medium>(
            positive_boundary, 1.0, color(0.7, 0.8, 0.9), 10u));
        world.add(make_shared<constant_medium>(
            negative_boundary, 1.0, color(0.8, 0.7, 0.6), 20u));
        for (double x : {-100.0, -90.0, 90.0, 100.0})
            world.add(make_shared<sphere>(
                point3(x, 0, 0), 0.5, filler_material));

        const std::size_t sample_count = 128;
        const ray test_ray(point3(-5, 0, 0), vec3(1, 0, 0));
        const std::vector<ray> rays(sample_count, test_ray);
        const std::vector<gpu_scene_hit_result> gpu_hits =
            trace_gpu_scene_hits(world, lights, rays);
        CHECK(gpu_hits.size() == sample_count);

        for (std::size_t index = 0; index < sample_count; ++index) {
            seed_random_for_sample(static_cast<std::uint32_t>(index), 0u, 0u);
            hit_record cpu_hit;
            const bool expected = world.hit(
                rays[index], interval(0.001, infinity), cpu_hit);
            const gpu_scene_hit_result& actual = gpu_hits[index];
            CHECK(actual.hit == expected);
            if (expected)
                CHECK(close(actual.t, cpu_hit.t));
        }
    }
}

int main() {
    test_gpu_bvh_matches_cpu_hits();
    test_gpu_primitive_hits_match_cpu();
    test_gpu_mixture_pdf_matches_cpu();
    test_gpu_constant_medium_matches_cpu_hits();
    test_gpu_multiple_media_match_cpu_hits_with_reordered_bvh();
    return 0;
}
