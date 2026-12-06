#ifndef VULKAN_RENDERER_H
#define VULKAN_RENDERER_H

#include <array>
#include <cstdint>
#include <string>
#include <vector>

class camera;
class hittable_list;
class black_hole;
class ray;
class vec3;

struct gpu_geodesic_result {
    bool captured;
    std::uint32_t loops;
    std::array<double, 3> origin;
    std::array<double, 3> direction;
};

struct gpu_scene_hit_result {
    bool hit;
    std::uint32_t primitive_index;
    bool front_face;
    double t;
    std::array<double, 3> normal;
};

struct gpu_pdf_test_result {
    double mixture;
    double light;
    double cosine;
};

void render_gpu(const camera& cam,
                const hittable_list& world,
                const hittable_list& lights,
                const std::string& output_name,
                std::string* device_name = nullptr,
                int throttle_percent = 100);

std::vector<gpu_geodesic_result> trace_gpu_geodesics(
    const black_hole& black_hole, const std::vector<ray>& rays);

std::vector<gpu_scene_hit_result> trace_gpu_scene_hits(
    const hittable_list& world, const hittable_list& lights,
    const std::vector<ray>& rays);

std::vector<gpu_pdf_test_result> evaluate_gpu_mixture_pdfs(
    const hittable_list& world, const hittable_list& lights,
    const std::vector<ray>& rays, const vec3& normal);

#endif
