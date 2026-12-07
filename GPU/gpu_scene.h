#ifndef GPU_SCENE_H
#define GPU_SCENE_H

#include "rtweekend.h"
#include "disk.h"
#include "gpu_scene_types.h"
#include "hittable_list.h"
#include "material.h"
#include "blackHole.h"
#include "constant_medium.h"
#include "quad.h"
#include "sphere.h"
#include "tri.h"

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <stdexcept>
#include <unordered_map>
#include <utility>

class gpu_scene_builder {
  public:
    void append(const hittable_list& objects, bool are_lights = false) {
        if (objects.objects.size() >
            std::numeric_limits<std::uint32_t>::max() - scene.primitives.size()) {
            throw std::runtime_error("GPU scene contains too many primitives");
        }
        for (const auto& object : objects.objects)
            append_object(*object, transform{}, are_lights);
        if (!are_lights)
            scene.world_primitive_count = static_cast<std::uint32_t>(scene.primitives.size());
    }

    gpu_scene finish() && {
        build_bvh();
        return std::move(scene);
    }

  private:
    struct transform {
        double cosine = 1;
        double sine = 0;
        vec3 translation = vec3(0, 0, 0);

        point3 point(const point3& value) const {
            return vec3(cosine * value.x() + sine * value.z(),
                        value.y(),
                        -sine * value.x() + cosine * value.z()) + translation;
        }

        vec3 vector(const vec3& value) const {
            return vec3(cosine * value.x() + sine * value.z(),
                        value.y(),
                        -sine * value.x() + cosine * value.z());
        }
    };

    gpu_scene scene;
    std::unordered_map<const material*, std::uint32_t> material_indices;
    std::unordered_map<const texture*, std::uint32_t> texture_indices;

    static gpu_vec4 gpu_vector(const vec3& value, double w = 0) {
        return {value.x(), value.y(), value.z(), w};
    }

    static gpu_vec4 gpu_bounds(const point3& value) {
        return gpu_vector(value);
    }

    static transform compose_rotation(const transform& outer, double cosine, double sine) {
        transform result;
        result.cosine = outer.cosine * cosine - outer.sine * sine;
        result.sine = outer.cosine * sine + outer.sine * cosine;
        result.translation = outer.translation;
        return result;
    }

    static aabb transformed_bounds(const aabb& bounds, const transform& xf) {
        point3 minimum(infinity, infinity, infinity);
        point3 maximum(-infinity, -infinity, -infinity);
        for (int x = 0; x != 2; ++x) {
            for (int y = 0; y != 2; ++y) {
                for (int z = 0; z != 2; ++z) {
                    const point3 corner(
                        x ? bounds.x.max : bounds.x.min,
                        y ? bounds.y.max : bounds.y.min,
                        z ? bounds.z.max : bounds.z.min);
                    const point3 transformed = xf.point(corner);
                    for (int axis = 0; axis != 3; ++axis) {
                        minimum[axis] = std::fmin(minimum[axis], transformed[axis]);
                        maximum[axis] = std::fmax(maximum[axis], transformed[axis]);
                    }
                }
            }
        }
        return aabb(minimum, maximum);
    }

    static void set_bounds(gpu_primitive& primitive, const aabb& bounds) {
        primitive.bounds_min = gpu_bounds(point3(bounds.x.min, bounds.y.min, bounds.z.min));
        primitive.bounds_max = gpu_bounds(point3(bounds.x.max, bounds.y.max, bounds.z.max));
    }

    static gpu_vec4 color_value(const color& value) {
        return {value.x(), value.y(), value.z(), 0};
    }

    template <typename T>
    static std::uint32_t append_offset(const std::vector<T>& values, std::size_t count,
                                       const char* description) {
        if (values.size() > std::numeric_limits<std::uint32_t>::max() ||
            count > std::numeric_limits<std::uint32_t>::max() - values.size()) {
            throw std::runtime_error(std::string("GPU ") + description +
                                     " data exceeds 32-bit indexing");
        }
        return static_cast<std::uint32_t>(values.size());
    }

    std::uint32_t texture_index(const texture& source) {
        const auto found = texture_indices.find(&source);
        if (found != texture_indices.end())
            return found->second;
        if (scene.textures.size() >= std::numeric_limits<std::uint32_t>::max())
            throw std::runtime_error("GPU scene contains too many textures");

        const auto index = static_cast<std::uint32_t>(scene.textures.size());
        texture_indices.emplace(&source, index);
        scene.textures.emplace_back();
        gpu_texture record{};
        if (const auto* solid = dynamic_cast<const solid_color*>(&source)) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_texture_type::solid);
            record.color0 = color_value(solid->albedo_value());
        } else if (const auto* checker = dynamic_cast<const checker_texture*>(&source)) {
            if (!checker->even_texture() || !checker->odd_texture())
                throw std::runtime_error("GPU checker texture has a null child texture");
            record.metadata[0] = static_cast<std::uint32_t>(gpu_texture_type::checker);
            record.metadata[1] = texture_index(*checker->even_texture());
            record.metadata[2] = texture_index(*checker->odd_texture());
            record.parameters.x = checker->inverse_scale();
        } else if (const auto* noise = dynamic_cast<const noise_texture*>(&source)) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_texture_type::noise);
            record.metadata[1] = append_offset(
                scene.noise_gradients, 256, "Perlin gradient");
            record.metadata[2] = append_offset(
                scene.noise_permutations, 768, "Perlin permutation");
            record.parameters.x = noise->scale_value();
            for (int i = 0; i < 256; ++i) {
                const vec3& gradient = noise->noise_data().gradient(i);
                scene.noise_gradients.push_back(gpu_vector(gradient));
            }
            for (int axis = 0; axis < 3; ++axis) {
                for (int i = 0; i < 256; ++i)
                    scene.noise_permutations.push_back(
                        static_cast<std::uint32_t>(noise->noise_data().permutation(axis, i)));
            }
        } else if (const auto* image = dynamic_cast<const image_texture*>(&source)) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_texture_type::image);
            const int width = image->width();
            const int height = image->height();
            record.metadata[1] = append_offset(
                scene.image_pixels,
                width > 0 && height > 0
                    ? static_cast<std::size_t>(width) * static_cast<std::size_t>(height)
                    : 0,
                "image texture");
            record.metadata[2] = static_cast<std::uint32_t>(width);
            record.metadata[3] = static_cast<std::uint32_t>(height);
            if (width > 0 && height > 0) {
                for (int y = 0; y < height; ++y) {
                    for (int x = 0; x < width; ++x) {
                        const unsigned char* pixel = image->pixel_data(x, y);
                        scene.image_pixels.push_back(
                            (std::uint32_t(pixel[0]) << 16u) |
                            (std::uint32_t(pixel[1]) << 8u) |
                            std::uint32_t(pixel[2]));
                    }
                }
            }
        } else {
            throw std::runtime_error("GPU scene flattening encountered an unsupported texture");
        }
        scene.textures[index] = record;
        return index;
    }

    std::uint32_t material_index(const shared_ptr<material>& source) {
        if (!source)
            return gpu_no_material;

        const auto found = material_indices.find(source.get());
        if (found != material_indices.end())
            return found->second;

        gpu_material record{};
        if (const auto* value = dynamic_cast<const lambertian*>(source.get())) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_material_type::lambertian);
            record.metadata[1] = texture_index(*value->texture_ptr());
        } else if (const auto* value = dynamic_cast<const metal*>(source.get())) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_material_type::metal);
            record.color0 = gpu_vector(value->albedo_value());
            record.parameters.x = value->fuzz_value();
        } else if (const auto* value = dynamic_cast<const dielectric*>(source.get())) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_material_type::dielectric);
            record.parameters.x = value->refraction_index_value();
        } else if (const auto* value = dynamic_cast<const diffuse_light*>(source.get())) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_material_type::diffuse_light);
            record.metadata[1] = texture_index(*value->texture_ptr());
        } else if (const auto* value = dynamic_cast<const isotropic*>(source.get())) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_material_type::isotropic);
            record.metadata[1] = texture_index(*value->texture_ptr());
        } else {
            throw std::runtime_error("GPU scene flattening encountered an unsupported material");
        }

        const auto index = static_cast<std::uint32_t>(scene.materials.size());
        scene.materials.push_back(record);
        material_indices.emplace(source.get(), index);
        return index;
    }

    void append_object(const hittable& object, const transform& xf, bool are_lights) {
        if (const auto* translated = dynamic_cast<const translate*>(&object)) {
            transform composed = xf;
            composed.translation = xf.point(translated->offset_value());
            append_object(*translated->object_ptr(), composed, are_lights);
            return;
        }
        if (const auto* rotated = dynamic_cast<const rotate_y*>(&object)) {
            const transform composed = compose_rotation(
                xf, rotated->cos_theta_value(), rotated->sin_theta_value());
            append_object(*rotated->object_ptr(), composed, are_lights);
            return;
        }
        if (const auto* list = dynamic_cast<const hittable_list*>(&object)) {
            for (const auto& child : list->objects)
                append_object(*child, xf, are_lights);
            return;
        }

        gpu_primitive record{};
        std::shared_ptr<material> object_material;
        if (const auto* medium = dynamic_cast<const constant_medium*>(&object)) {
            if (are_lights)
                throw std::runtime_error("Constant media cannot be used as GPU light sources");

            std::vector<gpu_primitive> boundary_records;
            append_boundary_geometry(*medium->boundary_ptr(), xf, boundary_records);
            if (boundary_records.empty())
                throw std::runtime_error("GPU constant medium boundary has no primitives");

            record.metadata[0] =
                static_cast<std::uint32_t>(gpu_primitive_type::constant_medium);
            record.metadata[3] = append_offset(
                scene.medium_boundary_primitives, boundary_records.size(),
                "constant-medium boundary");
            record.metadata[4] = static_cast<std::uint32_t>(boundary_records.size());
            record.metadata[5] = medium->rng_stream_id_value();
            set_bounds(record, transformed_bounds(medium->bounding_box(), xf));
            record.bounds_min.w = medium->neg_inv_density_value();
            scene.medium_boundary_primitives.insert(
                scene.medium_boundary_primitives.end(),
                boundary_records.begin(), boundary_records.end());
            object_material = medium->phase_function_ptr();
        } else {
            record = encode_surface(object, xf, object_material);
        }

        record.metadata[1] = material_index(object_material);
        if (scene.primitives.size() >=
            std::numeric_limits<std::uint32_t>::max()) {
            throw std::runtime_error("GPU scene contains too many primitives");
        }
        const auto index = static_cast<std::uint32_t>(scene.primitives.size());
        record.metadata[2] = index;
        scene.primitives.push_back(record);
        if (are_lights)
            scene.light_primitive_indices.push_back(index);
    }

    void append_boundary_geometry(const hittable& object, const transform& xf,
                                  std::vector<gpu_primitive>& output) {
        if (const auto* translated = dynamic_cast<const translate*>(&object)) {
            transform composed = xf;
            composed.translation = xf.point(translated->offset_value());
            append_boundary_geometry(*translated->object_ptr(), composed, output);
            return;
        }
        if (const auto* rotated = dynamic_cast<const rotate_y*>(&object)) {
            const transform composed = compose_rotation(
                xf, rotated->cos_theta_value(), rotated->sin_theta_value());
            append_boundary_geometry(*rotated->object_ptr(), composed, output);
            return;
        }
        if (const auto* list = dynamic_cast<const hittable_list*>(&object)) {
            for (const auto& child : list->objects)
                append_boundary_geometry(*child, xf, output);
            return;
        }

        std::shared_ptr<material> ignored_material;
        output.push_back(encode_surface(object, xf, ignored_material));
    }

    gpu_primitive encode_surface(const hittable& object, const transform& xf,
                                 std::shared_ptr<material>& object_material) const {
        gpu_primitive record{};
        if (const auto* value = dynamic_cast<const sphere*>(&object)) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_primitive_type::sphere);
            record.p0 = gpu_vector(xf.point(value->center_at(0)));
            record.p1 = gpu_vector(xf.vector(value->center_delta()));
            record.p2.w = value->radius_value();
            object_material = value->material_ptr();
        } else if (const auto* value = dynamic_cast<const quad*>(&object)) {
            set_planar_record(record, gpu_primitive_type::quad,
                              value->corner(), value->edge_u(), value->edge_v(), xf);
            object_material = value->material_ptr();
        } else if (const auto* value = dynamic_cast<const tri*>(&object)) {
            set_planar_record(record, gpu_primitive_type::triangle,
                              value->corner(), value->edge_u(), value->edge_v(), xf);
            object_material = value->material_ptr();
        } else if (const auto* value = dynamic_cast<const disk*>(&object)) {
            set_planar_record(record, gpu_primitive_type::disk,
                              value->corner(), value->edge_u(), value->edge_v(), xf);
            object_material = value->material_ptr();
        } else if (const auto* value = dynamic_cast<const black_hole*>(&object)) {
            record.metadata[0] = static_cast<std::uint32_t>(gpu_primitive_type::black_hole);
            record.p0 = gpu_vector(xf.point(value->getCenter()));
            record.p2.w = value->getRadius();
        } else {
            throw std::runtime_error(
                "GPU scene flattening encountered an unsupported surface primitive");
        }

        const aabb bounds = transformed_bounds(object.bounding_box(), xf);
        set_bounds(record, bounds);
        return record;
    }

    static void set_planar_record(gpu_primitive& record,
                                  gpu_primitive_type type,
                                  const point3& corner,
                                  const vec3& edge_u,
                                  const vec3& edge_v,
                                  const transform& xf) {
        const vec3 u = xf.vector(edge_u);
        const vec3 v = xf.vector(edge_v);
        const vec3 cross_product = cross(u, v);
        const vec3 normal = unit_vector(cross_product);
        const vec3 plane_coordinates = cross_product / dot(cross_product, cross_product);
        const point3 q = xf.point(corner);

        record.metadata[0] = static_cast<std::uint32_t>(type);
        record.p0 = gpu_vector(q);
        record.p1 = gpu_vector(u);
        record.p2 = gpu_vector(v);
        record.normal = gpu_vector(normal);
        record.auxiliary = gpu_vector(plane_coordinates, dot(normal, q));
    }

    static point3 primitive_centroid(const gpu_primitive& primitive) {
        return point3(
            (primitive.bounds_min.x + primitive.bounds_max.x) * 0.5,
            (primitive.bounds_min.y + primitive.bounds_max.y) * 0.5,
            (primitive.bounds_min.z + primitive.bounds_max.z) * 0.5);
    }

    std::uint32_t build_bvh_node(std::vector<std::uint32_t>& indices,
                                 std::size_t begin, std::size_t end) {
        if (scene.bvh_nodes.size() >= std::numeric_limits<std::uint32_t>::max())
            throw std::runtime_error("GPU BVH contains too many nodes");
        const auto node_index = static_cast<std::uint32_t>(scene.bvh_nodes.size());
        scene.bvh_nodes.emplace_back();
        gpu_bvh_node node{};

        point3 bounds_min(infinity, infinity, infinity);
        point3 bounds_max(-infinity, -infinity, -infinity);
        for (std::size_t i = begin; i < end; ++i) {
            const gpu_primitive& primitive = scene.primitives[indices[i]];
            for (int axis = 0; axis < 3; ++axis) {
                const double primitive_min = axis == 0 ? primitive.bounds_min.x
                                           : axis == 1 ? primitive.bounds_min.y
                                                       : primitive.bounds_min.z;
                const double primitive_max = axis == 0 ? primitive.bounds_max.x
                                           : axis == 1 ? primitive.bounds_max.y
                                                       : primitive.bounds_max.z;
                bounds_min[axis] = std::fmin(bounds_min[axis], primitive_min);
                bounds_max[axis] = std::fmax(bounds_max[axis], primitive_max);
            }
        }
        node.bounds_min = gpu_vector(bounds_min);
        node.bounds_max = gpu_vector(bounds_max);

        const std::size_t count = end - begin;
        if (count <= 4) {
            if (scene.bvh_primitive_indices.size() >
                std::numeric_limits<std::uint32_t>::max() - count) {
                throw std::runtime_error("GPU BVH primitive index array exceeds 32-bit indexing");
            }
            node.metadata[2] =
                static_cast<std::uint32_t>(scene.bvh_primitive_indices.size());
            node.metadata[3] = static_cast<std::uint32_t>(count);
            scene.bvh_primitive_indices.insert(
                scene.bvh_primitive_indices.end(), indices.begin() + begin, indices.begin() + end);
        } else {
            const vec3 extent = bounds_max - bounds_min;
            const int axis = extent.x() > extent.y()
                           ? (extent.x() > extent.z() ? 0 : 2)
                           : (extent.y() > extent.z() ? 1 : 2);
            const std::size_t middle = begin + count / 2;
            std::nth_element(
                indices.begin() + begin, indices.begin() + middle, indices.begin() + end,
                [this, axis](std::uint32_t left, std::uint32_t right) {
                    return primitive_centroid(scene.primitives[left])[axis] <
                           primitive_centroid(scene.primitives[right])[axis];
                });
            node.metadata[0] = build_bvh_node(indices, begin, middle);
            node.metadata[1] = build_bvh_node(indices, middle, end);
        }
        scene.bvh_nodes[node_index] = node;
        return node_index;
    }

    void build_bvh() {
        if (scene.world_primitive_count == 0)
            return;
        std::vector<std::uint32_t> indices(scene.world_primitive_count);
        for (std::uint32_t index = 0; index < scene.world_primitive_count; ++index)
            indices[index] = index;
        build_bvh_node(indices, 0, indices.size());
    }
};

inline gpu_scene flatten_gpu_scene(const hittable_list& world,
                                  const hittable_list& lights) {
    gpu_scene_builder builder;
    builder.append(world);
    builder.append(lights, true);
    return std::move(builder).finish();
}

#endif
