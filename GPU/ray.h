#ifndef RAY_H
#define RAY_H

#include "vec3.h"
#include <type_traits>

class ray {
  public:
    ray() {}

    ray(const point3& origin, const vec3& direction, double time)
      : orig(origin), dir(direction), tm(time) {}

    ray(const point3& origin, const vec3& direction)
      : ray(origin, direction, 0) {}

    const point3& origin() const  { return orig; }
    const vec3& direction() const { return dir; }

    double time() const { return tm; }

    point3 at(double t) const {
        return orig + t*dir;
    }

  private:
    point3 orig;
    vec3 dir;
    double tm;
};

static_assert(std::is_standard_layout<ray>::value, "ray must have a stable GPU data layout");
static_assert(std::is_trivially_copyable<ray>::value, "ray must be safe to copy to a GPU buffer");
static_assert(sizeof(ray) == 96 && alignof(ray) == 32,
              "ray layout must match two std430 dvec3 values and a double");

#endif