#ifndef GEODESIC_H
#define GEODESIC_H

#include "vec3.h"
#include "ray.h"
#include "blackHole.h"
#include "rtweekend.h"
#include <cmath>
#include <optional>

struct plane_basis {
    vec3 e_r0;
    vec3 e_phi0;
};

// Safe normalize with fallback
inline vec3 safe_unit(const vec3& v) {
    auto n = v.length();
    return (n > 0) ? (v / n) : vec3(1,0,0);
}

inline plane_basis make_plane_basis(const point3& O, const vec3& D, const point3& C) {
    vec3 R0 = O - C;
    vec3 d  = safe_unit(D);

    vec3 N = cross(R0, d);
    double nlen = N.length();
    if (nlen < 1e-12) {
        N = fabs(d.x()) < 0.9 ? cross(d, vec3(1,0,0)) : cross(d, vec3(0,1,0));
    }
    N = safe_unit(N);

    vec3 e_r0   = safe_unit(R0);
    vec3 e_phi0 = safe_unit(cross(N, e_r0));

    return {e_r0, e_phi0};
}

// Convert (r, phi) in the plane to world coordinates and plane tangents
inline void plane_to_world(
    const plane_basis& B, const point3& C, double r, double phi,
    point3& out_pos, vec3& rhat, vec3& phihat
) {
    double cph = std::cos(phi), sph = std::sin(phi);
    vec3 pos   = r * (cph * B.e_r0 + sph * B.e_phi0);
    out_pos    = C + pos;
    rhat       = safe_unit(cph * B.e_r0 + sph * B.e_phi0);
    phihat     = safe_unit(-sph * B.e_r0 + cph * B.e_phi0);
}

struct GeodesicResult {
    bool black;                     // true => ray captured or perfect loop -> "black"
    std::optional<ray> out_ray;     // valid when black == false (escaped)
    int  loops;
    std::optional<hit_record> first_hit;

    GeodesicResult(bool captured, std::optional<ray> output, int loop_count)
        : black(captured), out_ray(output), loops(loop_count) {}
};

inline GeodesicResult trace_null_geodesic_schwarzschild(
    const point3& camO, const vec3& dir, const black_hole& bh,
    double dphi = 1e-3,
    int max_steps = 20'000,      // Increase max steps
    double R_far = 100.0,        // Reduce escape radius for your scene
    const hittable* scene = nullptr
) {
    const double M  = bh.getMass();
    const double rs = bh.rs();

    auto B = make_plane_basis(camO, dir, bh.getCenter());

    vec3 R0v = camO - bh.getCenter();
    double r0 = R0v.length();

    vec3 e_r0 = safe_unit(R0v);
    vec3 e_phi0 = B.e_phi0;

    vec3 v0 = safe_unit(dir);
    double v_r   = dot(v0, e_r0);
    double v_phi = dot(v0, e_phi0);

    double phi = 0.0;
    double u = 1.0 / r0;
    double du_dphi = (std::fabs(v_phi) > 1e-8) ? (- (1.0/r0) * (v_r / v_phi)) : - (1.0/r0) * v_r;

    int loops = 0;
    const double scene_check_radius = R_far;
    constexpr int scene_check_stride = 1;
    point3 last_scene_check_position = camO;
    int scene_check_steps = 0;

    auto acc = [&](double u_) { return 3.0 * M * u_ * u_ - u_; };

    for (int i = 0; i < max_steps; ++i) {
        double r = (u > 1e-30) ? 1.0 / u : R_far;

        // Absorbed by the event horizon
        const double epsilon = 1e-6;
        if (r <= rs * (1.0 - epsilon)) {
            return GeodesicResult{ true, std::nullopt, loops };
        }

        // Count loops
        loops = int(std::floor(std::fabs(phi) / (2.0 * pi)));
        if (loops >= 5) return GeodesicResult{ true, std::nullopt, loops };

        // Escaped to “far away” (for debug, just R_far ~ 100)
        if (r >= R_far) {
            point3 posW;
            vec3 rhat, phihat;
            plane_to_world(B, bh.getCenter(), r, phi, posW, rhat, phihat);
            double dr_dphi = - (r * r) * du_dphi;
            vec3 tangent = safe_unit(dr_dphi * rhat + r * phihat);
            ray escaped_ray(posW, tangent , random_double());
            return GeodesicResult{ false, escaped_ray, loops };
        }

        point3 previous_position;
        vec3 previous_radial;
        vec3 previous_azimuthal;
        plane_to_world(B, bh.getCenter(), r, phi, previous_position,
                       previous_radial, previous_azimuthal);

        // RK4 integration
        double v = du_dphi;
        double k1_u = v;
        double k1_v = acc(u);

        double k2_u = v + 0.5 * dphi * k1_v;
        double k2_v = acc(u + 0.5 * dphi * k1_u);

        double k3_u = v + 0.5 * dphi * k2_v;
        double k3_v = acc(u + 0.5 * dphi * k2_u);

        double k4_u = v + dphi * k3_v;
        double k4_v = acc(u + dphi * k3_u);

        const double next_u =
            u + (dphi/6.0) * (k1_u + 2*k2_u + 2*k3_u + k4_u);
        const double next_du_dphi =
            du_dphi + (dphi/6.0) * (k1_v + 2*k2_v + 2*k3_v + k4_v);
        const double next_phi = phi + dphi;
        const double next_radius = std::min(
            (next_u > 1e-30) ? 1.0 / next_u : R_far, R_far);

        point3 next_position;
        vec3 next_radial;
        vec3 next_azimuthal;
        plane_to_world(B, bh.getCenter(), next_radius, next_phi,
                       next_position, next_radial, next_azimuthal);
        if (scene != nullptr) {
            const bool inside_scene_radius =
                std::min(r, next_radius) <= scene_check_radius;
            if (inside_scene_radius) {
                const bool entering_scene_radius = r > scene_check_radius;
                const bool leaving_scene_radius = next_radius > scene_check_radius;
                if (entering_scene_radius)
                    last_scene_check_position = previous_position;
                ++scene_check_steps;

                if (entering_scene_radius || leaving_scene_radius ||
                    scene_check_steps >= scene_check_stride) {
                    const vec3 checked_segment =
                        next_position - last_scene_check_position;
                    if (checked_segment.length_squared() > 0.0) {
                        const ray segment(
                            last_scene_check_position, checked_segment, 0.0);
                        hit_record scene_hit;
                        if (scene->hit(
                                segment, interval(0.001, 1.0), scene_hit)) {
                            GeodesicResult result{
                                false, ray(scene_hit.p,
                                          safe_unit(checked_segment), 0.0),
                                loops
                            };
                            result.first_hit = scene_hit;
                            return result;
                        }
                    }
                    last_scene_check_position = next_position;
                    scene_check_steps = 0;
                }
            } else {
                last_scene_check_position = next_position;
                scene_check_steps = 0;
            }
        }

        if (next_radius <= rs * (1.0 - 1e-6))
            return GeodesicResult{ true, std::nullopt, loops };

        u = next_u;
        du_dphi = next_du_dphi;
        phi = next_phi;
    }

    const double r_final = std::min(
        (u > 1e-30) ? 1.0 / u : R_far, R_far);
    if (r_final <= rs * (1.0 - 1e-6))
        return GeodesicResult{ true, std::nullopt, loops };

    point3 posW;
    vec3 rhat, phihat;
    plane_to_world(B, bh.getCenter(), r_final, phi, posW, rhat, phihat);
    const double dr_dphi = -(r_final * r_final) * du_dphi;
    const vec3 tangent = safe_unit(dr_dphi * rhat + r_final * phihat);
    return GeodesicResult{
        false, ray(posW, tangent, random_double()), loops
    };
}

#endif