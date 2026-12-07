#ifndef CONSTANT_MEDIUM_H
#define CONSTANT_MEDIUM_H

#include "hittable.h"
#include "material.h"
#include "texture.h"

#include <cmath>
#include <cstdint>
#include <stdexcept>

class constant_medium : public hittable {
  public:
    // Use distinct stream IDs for media that may be intersected by the same ray.
    constant_medium(shared_ptr<hittable> boundary, double density,
                    shared_ptr<texture> tex, std::uint32_t rng_stream_id = 0u)
      : boundary(checked_boundary(boundary)), neg_inv_density(checked_neg_inv_density(density)),
        phase_function(make_shared<isotropic>(tex)), rng_stream_id(rng_stream_id)
    {}

    constant_medium(shared_ptr<hittable> boundary, double density, const color& albedo,
                    std::uint32_t rng_stream_id = 0u)
      : boundary(checked_boundary(boundary)), neg_inv_density(checked_neg_inv_density(density)),
        phase_function(make_shared<isotropic>(albedo)), rng_stream_id(rng_stream_id)
    {}

    bool hit(const ray& r, interval ray_t, hit_record& rec) const override {
        hit_record rec1, rec2;

        if (!boundary->hit(r, interval::universe, rec1))
            return false;

        if (!boundary->hit(r, interval(rec1.t+0.0001, infinity), rec2))
            return false;

        if (rec1.t < ray_t.min) rec1.t = ray_t.min;
        if (rec2.t > ray_t.max) rec2.t = ray_t.max;

        if (rec1.t >= rec2.t)
            return false;

        if (rec1.t < 0)
            rec1.t = 0;

        auto ray_length = r.direction().length();
        auto distance_inside_boundary = (rec2.t - rec1.t) * ray_length;
        auto hit_distance = neg_inv_density * std::log(
            random_double_for_stream(thread_random_state(), rng_stream_id));

        if (hit_distance > distance_inside_boundary)
            return false;

        rec.t = rec1.t + hit_distance / ray_length;
        rec.p = r.at(rec.t);

        rec.normal = vec3(1,0,0);  // arbitrary
        rec.front_face = true;     // also arbitrary
        rec.mat = phase_function;

        return true;
    }

    aabb bounding_box() const override { return boundary->bounding_box(); }

    const shared_ptr<hittable>& boundary_ptr() const { return boundary; }
    double neg_inv_density_value() const { return neg_inv_density; }
    const shared_ptr<material>& phase_function_ptr() const { return phase_function; }
    std::uint32_t rng_stream_id_value() const { return rng_stream_id; }

  private:
    static shared_ptr<hittable> checked_boundary(shared_ptr<hittable> value) {
        if (!value)
            throw std::invalid_argument("Constant medium boundary cannot be null");
        return value;
    }

    static double checked_neg_inv_density(double density) {
        if (!std::isfinite(density) || density <= 0.0)
            throw std::invalid_argument("Constant medium density must be finite and positive");
        return -1.0 / density;
    }

    shared_ptr<hittable> boundary;
    double neg_inv_density;
    shared_ptr<material> phase_function;
    std::uint32_t rng_stream_id;
};

#endif
