#ifndef GPU_SCENE_TYPES_H
#define GPU_SCENE_TYPES_H

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>

enum class gpu_primitive_type : std::uint32_t {
    sphere = 1,
    quad = 2,
    triangle = 3,
    disk = 4,
    black_hole = 5,
    constant_medium = 6
};

enum class gpu_material_type : std::uint32_t {
    lambertian = 1,
    metal = 2,
    dielectric = 3,
    diffuse_light = 4,
    isotropic = 5
};

enum class gpu_texture_type : std::uint32_t {
    solid = 0,
    checker = 1,
    noise = 2,
    image = 3
};

enum class gpu_pdf_type : std::uint32_t {
    none = 0,
    cosine = 1,
    sphere = 2,
    hittable = 3,
    mixture = 4
};

struct alignas(32) gpu_vec4 {
    double x = 0;
    double y = 0;
    double z = 0;
    double w = 0;
};

struct alignas(32) gpu_primitive {
    std::uint32_t metadata[8]{};
    gpu_vec4 p0;
    gpu_vec4 p1;
    gpu_vec4 p2;
    gpu_vec4 normal;
    gpu_vec4 auxiliary;
    gpu_vec4 bounds_min;
    gpu_vec4 bounds_max;
};

struct alignas(32) gpu_material {
    std::uint32_t metadata[8]{};
    gpu_vec4 color0;
    gpu_vec4 color1;
    gpu_vec4 parameters;
};

struct alignas(32) gpu_texture {
    std::uint32_t metadata[8]{};
    gpu_vec4 color0;
    gpu_vec4 color1;
    gpu_vec4 parameters;
};

struct alignas(32) gpu_bvh_node {
    std::uint32_t metadata[8]{};
    gpu_vec4 bounds_min;
    gpu_vec4 bounds_max;
};

struct alignas(32) gpu_ray {
    gpu_vec4 origin;
    gpu_vec4 direction;
    double time = 0;
    double padding[3]{};
};

struct alignas(32) gpu_black_hole {
    gpu_vec4 center;
    gpu_vec4 parameters;
};

struct alignas(32) gpu_hit_record {
    gpu_vec4 point;
    gpu_vec4 normal;
    gpu_vec4 t_uv;
    std::uint32_t metadata[8]{};
};

struct alignas(32) gpu_camera {
    std::uint32_t metadata[16]{};
    gpu_vec4 center;
    gpu_vec4 pixel00;
    gpu_vec4 pixel_delta_u;
    gpu_vec4 pixel_delta_v;
    gpu_vec4 defocus_u;
    gpu_vec4 defocus_v;
    gpu_vec4 background;
    gpu_black_hole black_hole;
};

struct gpu_scene {
    std::vector<gpu_primitive> primitives;
    std::vector<gpu_material> materials;
    std::vector<gpu_texture> textures;
    std::vector<gpu_vec4> noise_gradients;
    std::vector<std::uint32_t> noise_permutations;
    std::vector<std::uint32_t> image_pixels;
    std::vector<gpu_primitive> medium_boundary_primitives;
    std::vector<std::uint32_t> light_primitive_indices;
    std::vector<gpu_bvh_node> bvh_nodes;
    std::vector<std::uint32_t> bvh_primitive_indices;
    std::uint32_t world_primitive_count = 0;
};

constexpr std::uint32_t gpu_no_material =
    (std::numeric_limits<std::uint32_t>::max)();

static_assert(std::is_standard_layout<gpu_vec4>::value &&
              std::is_trivially_copyable<gpu_vec4>::value &&
              sizeof(gpu_vec4) == 32 && alignof(gpu_vec4) == 32,
              "GPU vec4 data must match std430 dvec4 layout");
static_assert(std::is_standard_layout<gpu_primitive>::value &&
              std::is_trivially_copyable<gpu_primitive>::value &&
              sizeof(gpu_primitive) == 256 && alignof(gpu_primitive) == 32,
              "GPU primitive must have a stable std430 array layout");
static_assert(offsetof(gpu_primitive, p0) == 32 &&
              offsetof(gpu_primitive, bounds_min) == 192,
              "GPU primitive offsets must match the shader record");
static_assert(std::is_standard_layout<gpu_material>::value &&
              std::is_trivially_copyable<gpu_material>::value &&
              sizeof(gpu_material) == 128 && alignof(gpu_material) == 32,
              "GPU material must have a stable std430 array layout");
static_assert(std::is_standard_layout<gpu_texture>::value &&
              std::is_trivially_copyable<gpu_texture>::value &&
              sizeof(gpu_texture) == 128 && alignof(gpu_texture) == 32,
              "GPU texture must have a stable std430 array layout");
static_assert(std::is_standard_layout<gpu_bvh_node>::value &&
              std::is_trivially_copyable<gpu_bvh_node>::value &&
              sizeof(gpu_bvh_node) == 96 && alignof(gpu_bvh_node) == 32 &&
              offsetof(gpu_bvh_node, bounds_min) == 32,
              "GPU BVH node must have a stable std430 array layout");
static_assert(std::is_standard_layout<gpu_ray>::value &&
              std::is_trivially_copyable<gpu_ray>::value &&
              sizeof(gpu_ray) == 96 && alignof(gpu_ray) == 32,
              "GPU ray must have a stable std430 array layout");
static_assert(std::is_standard_layout<gpu_black_hole>::value &&
              std::is_trivially_copyable<gpu_black_hole>::value &&
              sizeof(gpu_black_hole) == 64 && alignof(gpu_black_hole) == 32,
              "GPU black hole must have a stable std430 layout");
static_assert(std::is_standard_layout<gpu_hit_record>::value &&
              std::is_trivially_copyable<gpu_hit_record>::value &&
              sizeof(gpu_hit_record) == 128 && alignof(gpu_hit_record) == 32,
              "GPU hit record must have a stable std430 layout");
static_assert(std::is_standard_layout<gpu_camera>::value &&
              std::is_trivially_copyable<gpu_camera>::value &&
              sizeof(gpu_camera) == 352 && alignof(gpu_camera) == 32 &&
              offsetof(gpu_camera, center) == 64,
              "GPU camera must have a stable std430 layout");

#endif
