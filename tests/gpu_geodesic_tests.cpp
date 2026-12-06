#include "rtweekend.h"
#include "gpu_scene.h"
#include "blackHole.h"
#include "geodesic.h"
#include "quad.h"
#include "vulkan_renderer.h"

#include <cmath>
#include <stdexcept>
#include <vector>

#define CHECK(expression) \
    do { if (!(expression)) throw std::runtime_error("GPU geodesic test failed: " #expression); } while (false)

namespace {
    bool close(double left, double right, double tolerance = 1e-5) {
        return std::fabs(left - right) <= tolerance;
    }

    void test_gpu_geodesics_match_cpu() {
        seed_random(0x3141592653589793ull);
        const black_hole black_hole(point3(0, 0, 0), 2.0, 1.0);
        const std::vector<ray> rays = {
            ray(point3(0, 0, -12), vec3(0, 0, 1)),
            ray(point3(1, 0, -12), vec3(0, 0, 1)),
            ray(point3(3, 0, -12), vec3(0, 0, 1)),
            ray(point3(4, 0, -12), vec3(0, 0, 1)),
            ray(point3(6, 0, -12), vec3(0, 0, 1)),
            ray(point3(8, 0, -12), vec3(0, 0, 1))
        };
        const std::vector<gpu_geodesic_result> gpu_results =
            trace_gpu_geodesics(black_hole, rays);
        CHECK(gpu_results.size() == rays.size());

        bool saw_capture = false;
        bool saw_escape = false;
        for (std::size_t index = 0; index < rays.size(); ++index) {
            seed_random(0x3141592653589793ull + index);
            const GeodesicResult cpu_result = trace_null_geodesic_schwarzschild(
                rays[index].origin(), rays[index].direction(), black_hole);
            const gpu_geodesic_result& gpu_result = gpu_results[index];
            CHECK(gpu_result.captured == cpu_result.black);
            CHECK(gpu_result.loops == static_cast<std::uint32_t>(cpu_result.loops));
            if (cpu_result.black) {
                saw_capture = true;
                continue;
            }
            saw_escape = true;

            CHECK(cpu_result.out_ray.has_value());
            const ray& cpu_ray = *cpu_result.out_ray;
            CHECK(close(gpu_result.origin[0], cpu_ray.origin().x()));
            CHECK(close(gpu_result.origin[1], cpu_ray.origin().y()));
            CHECK(close(gpu_result.origin[2], cpu_ray.origin().z()));
            CHECK(close(gpu_result.direction[0], cpu_ray.direction().x()));
            CHECK(close(gpu_result.direction[1], cpu_ray.direction().y()));
            CHECK(close(gpu_result.direction[2], cpu_ray.direction().z()));
        }
        CHECK(saw_capture);
        CHECK(saw_escape);
    }

    void test_geodesic_stops_at_scene_intersection() {
        const black_hole black_hole(point3(0, 0, 0), 2.0, 1.0);
        hittable_list world;
        world.add(make_shared<quad>(
            point3(-20, -20, -8), vec3(40, 0, 0), vec3(0, 40, 0),
            make_shared<lambertian>(color(1, 1, 1))));

        const GeodesicResult result = trace_null_geodesic_schwarzschild(
            point3(0, 0, -12), vec3(0, 0, 1), black_hole,
            1e-3, 20'000, 100.0, &world);
        CHECK(!result.black);
        CHECK(result.out_ray.has_value());
        CHECK(result.first_hit.has_value());
        CHECK(close(result.first_hit->p.z(), -8.0));
    }

    void test_camera_shadow_stays_near_the_black_hole() {
        const int image_width = 64;
        const point3 camera_origin(5, 15, -60);
        const point3 look_at(0, 5, 0);
        const vec3 w = unit_vector(camera_origin - look_at);
        const vec3 u = unit_vector(cross(vec3(0, 1, 0), w));
        const vec3 v = cross(w, u);
        const double viewport_height =
            2.0 * std::tan(degrees_to_radians(40.0) / 2.0) * 10.0;
        const vec3 viewport_u = viewport_height * u;
        const vec3 viewport_v = viewport_height * -v;
        const vec3 pixel_delta_u = viewport_u / image_width;
        const vec3 pixel_delta_v = viewport_v / image_width;
        const point3 pixel00 = camera_origin - 10.0 * w -
            viewport_u / 2.0 - viewport_v / 2.0 +
            0.5 * (pixel_delta_u + pixel_delta_v);

        std::vector<ray> rays;
        rays.reserve(image_width * image_width);
        for (int y = 0; y < image_width; ++y) {
            for (int x = 0; x < image_width; ++x) {
                const point3 pixel = pixel00 + x * pixel_delta_u + y * pixel_delta_v;
                rays.emplace_back(camera_origin, pixel - camera_origin);
            }
        }

        const black_hole black_hole(point3(0, 5, 0), 0.5, 0.5);
        const std::vector<gpu_geodesic_result> results =
            trace_gpu_geodesics(black_hole, rays);
        std::size_t captured_count = 0;
        for (const gpu_geodesic_result& result : results)
            captured_count += result.captured ? 1u : 0u;
        CHECK(captured_count * 20u < results.size());
    }
}

int main() {
    test_gpu_geodesics_match_cpu();
    test_geodesic_stops_at_scene_intersection();
    test_camera_shadow_stays_near_the_black_hole();
    return 0;
}
