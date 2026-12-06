#include "rtweekend.h"
#include "hittable_list.h"
#include "sphere.h"
#include "constant_medium.h"

#include <cmath>
#include <limits>
#include <stdexcept>

int main() {
    const auto boundary = make_shared<sphere>(
        point3(0, 0, 0), 1.0, shared_ptr<material>());
    const double invalid_densities[] = {
        0.0, -1.0, std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()
    };

    for (double density : invalid_densities) {
        bool rejected = false;
        try {
            constant_medium medium(boundary, density, color(1, 1, 1));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        if (!rejected)
            throw std::runtime_error("CPU constant medium accepted an invalid density");
    }

    bool rejected_null_boundary = false;
    try {
        constant_medium medium(shared_ptr<hittable>(), 1.0, color(1, 1, 1));
    } catch (const std::invalid_argument&) {
        rejected_null_boundary = true;
    }
    if (!rejected_null_boundary)
        throw std::runtime_error("CPU constant medium accepted a null boundary");

    const constant_medium medium(boundary, 2.0, color(0.2, 0.3, 0.4));
    if (std::fabs(medium.neg_inv_density_value() + 0.5) > 1e-12 ||
        medium.boundary_ptr() != boundary) {
        throw std::runtime_error("CPU constant medium accessors returned invalid data");
    }
    return 0;
}
