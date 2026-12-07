#ifndef GPU_SCENE_GLSL
#define GPU_SCENE_GLSL

#extension GL_EXT_shader_explicit_arithmetic_types_float64 : require

struct GpuRay {
    dvec4 origin;
    dvec4 direction;
    double time;
};

struct GpuPrimitive {
    uint metadata[8];
    dvec4 p0;
    dvec4 p1;
    dvec4 p2;
    dvec4 normal;
    dvec4 auxiliary;
    dvec4 bounds_min;
    dvec4 bounds_max;
};

struct GpuMaterial {
    uint metadata[8];
    dvec4 color0;
    dvec4 color1;
    dvec4 parameters;
};

struct GpuTexture {
    uint metadata[8];
    dvec4 color0;
    dvec4 color1;
    dvec4 parameters;
};

struct GpuBvhNode {
    uint metadata[8];
    dvec4 bounds_min;
    dvec4 bounds_max;
};

struct GpuBlackHole {
    dvec4 center;
    dvec4 parameters;
};

struct GpuPlaneBasis {
    dvec3 e_r0;
    dvec3 e_phi0;
};

struct GpuHitRecord {
    dvec4 point;
    dvec4 normal;
    dvec4 t_uv;
    uint metadata[8];
};

struct GpuCamera {
    uint metadata[16];
    dvec4 center;
    dvec4 pixel00;
    dvec4 pixel_delta_u;
    dvec4 pixel_delta_v;
    dvec4 defocus_u;
    dvec4 defocus_v;
    dvec4 background;
    GpuBlackHole black_hole;
};

struct GpuRngState {
    uint key;
    uint counter;
};

struct GpuScatterRecord {
    dvec4 attenuation;
    GpuRay skip_ray;
    uint pdf_type;
    bool skip_pdf;
};

struct GpuPdf {
    uint metadata[4];
    dvec4 origin;
    dvec4 normal;
};

const uint GPU_PRIMITIVE_SPHERE = 1u;
const uint GPU_PRIMITIVE_QUAD = 2u;
const uint GPU_PRIMITIVE_TRIANGLE = 3u;
const uint GPU_PRIMITIVE_DISK = 4u;
const uint GPU_PRIMITIVE_BLACK_HOLE = 5u;
const uint GPU_PRIMITIVE_CONSTANT_MEDIUM = 6u;

const uint GPU_MATERIAL_LAMBERTIAN = 1u;
const uint GPU_MATERIAL_METAL = 2u;
const uint GPU_MATERIAL_DIELECTRIC = 3u;
const uint GPU_MATERIAL_DIFFUSE_LIGHT = 4u;
const uint GPU_MATERIAL_ISOTROPIC = 5u;

const uint GPU_TEXTURE_SOLID = 0u;
const uint GPU_TEXTURE_CHECKER = 1u;
const uint GPU_TEXTURE_NOISE = 2u;
const uint GPU_TEXTURE_IMAGE = 3u;

const uint GPU_PDF_NONE = 0u;
const uint GPU_PDF_COSINE = 1u;
const uint GPU_PDF_SPHERE = 2u;
const uint GPU_PDF_HITTABLE = 3u;
const uint GPU_PDF_MIXTURE = 4u;
const double GPU_PI = 3.1415926535897932384626433832795;
const uint GPU_GEODESIC_TEST_MODE = 0xffffffffu;
const uint GPU_BVH_TEST_MODE = 0xfffffffeu;
const uint GPU_PDF_TEST_MODE = 0xfffffffdu;
const uint GPU_PERLIN_POINT_COUNT = 256u;

uint gpu_pcg_hash(uint input_value) {
    uint state = input_value * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

GpuRngState gpu_make_rng(uint seed_low, uint seed_high,
                         uint pixel_x, uint pixel_y, uint sample_index) {
    uint key = gpu_pcg_hash(seed_low ^ gpu_pcg_hash(seed_high));
    key = gpu_pcg_hash(key ^ gpu_pcg_hash(pixel_x + 0x9e3779b9u));
    key = gpu_pcg_hash(key ^ gpu_pcg_hash(pixel_y + 0x85ebca6bu));
    key = gpu_pcg_hash(key ^ gpu_pcg_hash(sample_index + 0xc2b2ae35u));
    return GpuRngState(key, 0u);
}

double gpu_random_double(inout GpuRngState rng) {
    uint value = gpu_pcg_hash(rng.key + rng.counter * 0x9e3779b9u);
    rng.counter += 1u;
    return double(value) * (1.0 / 4294967296.0);
}

double gpu_random_double_for_stream(GpuRngState rng, uint stream_id) {
    uint stream_counter = rng.counter + stream_id * 0x9e3779b9u;
    uint value = gpu_pcg_hash(rng.key ^ gpu_pcg_hash(stream_counter));
    return double(value) * (1.0 / 4294967296.0);
}

double gpu_log(double value) {
    if (value <= 0.0)
        return -1e300;

    int exponent = 0;
    while (value < 0.7071067811865475244) {
        value *= 2.0;
        --exponent;
    }

    double ratio = (value - 1.0) / (value + 1.0);
    double ratio_squared = ratio * ratio;
    double term = ratio;
    double sum = ratio;
    for (int index = 1; index < 20; ++index) {
        term *= ratio_squared;
        sum += term / double(2 * index + 1);
    }
    return 2.0 * sum + double(exponent) * 0.69314718055994530942;
}

dvec3 gpu_unit_vector(dvec3 value) {
    return value / length(value);
}

dvec3 gpu_reflect(dvec3 value, dvec3 normal) {
    return value - 2.0 * dot(value, normal) * normal;
}

dvec3 gpu_refract(dvec3 direction, dvec3 normal, double ratio) {
    double cos_theta = min(dot(-direction, normal), 1.0);
    dvec3 perpendicular = ratio * (direction + cos_theta * normal);
    dvec3 parallel = -sqrt(abs(1.0 - dot(perpendicular, perpendicular))) * normal;
    return perpendicular + parallel;
}

double gpu_schlick_reflectance(double cosine, double refraction_index) {
    double r0 = (1.0 - refraction_index) / (1.0 + refraction_index);
    r0 *= r0;
    double complement = 1.0 - cosine;
    double fifth_power = complement * complement;
    fifth_power *= fifth_power * complement;
    return r0 + (1.0 - r0) * fifth_power;
}

double gpu_atan_small(double value) {
    double square = value * value;
    double term = value;
    double sum = value;
    for (int index = 1; index < 20; ++index) {
        term *= -square;
        sum += term / double(2 * index + 1);
    }
    return sum;
}

double gpu_atan_unit(double value) {
    if (value > 0.4142135623730950488)
        return GPU_PI * 0.25
             + gpu_atan_small((value - 1.0) / (value + 1.0));
    return gpu_atan_small(value);
}

double gpu_atan(double value) {
    double magnitude = abs(value);
    double angle;
    if (magnitude > 1.0)
        angle = GPU_PI * 0.5 - gpu_atan_unit(1.0 / magnitude);
    else
        angle = gpu_atan_unit(magnitude);
    return value < 0.0 ? -angle : angle;
}

double gpu_atan2(double y, double x) {
    if (x > 0.0)
        return gpu_atan(y / x);
    if (x < 0.0)
        return y >= 0.0 ? gpu_atan(y / x) + GPU_PI
                        : gpu_atan(y / x) - GPU_PI;
    if (y > 0.0)
        return GPU_PI * 0.5;
    if (y < 0.0)
        return -GPU_PI * 0.5;
    return 0.0;
}

double gpu_acos(double value) {
    double bounded = clamp(value, -1.0, 1.0);
    return gpu_atan2(sqrt(max(0.0, 1.0 - bounded * bounded)), bounded);
}

double gpu_sin(double angle) {
    double x = mod(angle + GPU_PI, 2.0 * GPU_PI) - GPU_PI;
    double square = x * x;
    double term = x;
    double sum = x;
    for (int index = 1; index < 10; ++index) {
        term *= -square / (double(2 * index) * double(2 * index + 1));
        sum += term;
    }
    return sum;
}

double gpu_cos(double angle) {
    double x = mod(angle + GPU_PI, 2.0 * GPU_PI) - GPU_PI;
    double square = x * x;
    double term = 1.0;
    double sum = 1.0;
    for (int index = 1; index < 11; ++index) {
        term *= -square / (double(2 * index - 1) * double(2 * index));
        sum += term;
    }
    return sum;
}

dvec3 gpu_random_in_unit_sphere(inout GpuRngState rng) {
    for (;;) {
        double x = gpu_random_double(rng);
        double y = gpu_random_double(rng);
        double z = gpu_random_double(rng);
        dvec3 point = dvec3(x, y, z) * 2.0 - 1.0;
        if (dot(point, point) < 1.0)
            return point;
    }
}

dvec3 gpu_random_unit_vector(inout GpuRngState rng) {
    for (;;) {
        dvec3 point = gpu_random_in_unit_sphere(rng);
        double length_squared = dot(point, point);
        if (length_squared > 1e-160)
            return point / sqrt(length_squared);
    }
}

dvec3 gpu_random_cosine_direction(inout GpuRngState rng) {
    double r1 = gpu_random_double(rng);
    double r2 = gpu_random_double(rng);
    double phi = 2.0 * GPU_PI * r1;
    return dvec3(gpu_cos(phi) * sqrt(r2), gpu_sin(phi) * sqrt(r2),
                 sqrt(1.0 - r2));
}

dvec3 gpu_onb_transform(dvec3 normal, dvec3 value) {
    dvec3 w = gpu_unit_vector(normal);
    dvec3 a = abs(w.x) > 0.9 ? dvec3(0.0, 1.0, 0.0) : dvec3(1.0, 0.0, 0.0);
    dvec3 v = gpu_unit_vector(cross(w, a));
    dvec3 u = cross(w, v);
    return value.x * u + value.y * v + value.z * w;
}

bool gpu_hit_sphere(GpuPrimitive primitive, GpuRay ray,
                    double t_min, double t_max, inout GpuHitRecord hit) {
    dvec3 center = primitive.p0.xyz + ray.time * primitive.p1.xyz;
    dvec3 offset = center - ray.origin.xyz;
    double a = dot(ray.direction.xyz, ray.direction.xyz);
    double h = dot(ray.direction.xyz, offset);
    double c = dot(offset, offset) - primitive.p2.w * primitive.p2.w;
    double discriminant = h * h - a * c;
    if (discriminant < 0.0)
        return false;

    double root = (h - sqrt(discriminant)) / a;
    if (root <= t_min || root >= t_max) {
        root = (h + sqrt(discriminant)) / a;
        if (root <= t_min || root >= t_max)
            return false;
    }

    dvec3 point = ray.origin.xyz + root * ray.direction.xyz;
    dvec3 outward = (point - center) / primitive.p2.w;
    bool front_face = dot(ray.direction.xyz, outward) < 0.0;
    dvec3 normal = front_face ? outward : -outward;
    double theta = gpu_acos(-outward.y);
    double phi = gpu_atan2(-outward.z, outward.x) + GPU_PI;

    hit.point = dvec4(point, 0.0);
    hit.normal = dvec4(normal, 0.0);
    hit.t_uv = dvec4(root, phi / (2.0 * GPU_PI), theta / GPU_PI, 0.0);
    hit.metadata[0] = front_face ? 1u : 0u;
    hit.metadata[1] = primitive.metadata[1];
    hit.metadata[2] = primitive.metadata[2];
    return true;
}

bool gpu_hit_planar(GpuPrimitive primitive, GpuRay ray,
                    double t_min, double t_max, uint shape,
                    inout GpuHitRecord hit) {
    double denominator = dot(primitive.normal.xyz, ray.direction.xyz);
    if (abs(denominator) < 1e-8)
        return false;

    double t = (primitive.auxiliary.w - dot(primitive.normal.xyz, ray.origin.xyz))
             / denominator;
    if (t < t_min || t > t_max)
        return false;

    dvec3 point = ray.origin.xyz + t * ray.direction.xyz;
    dvec3 planar = point - primitive.p0.xyz;
    double alpha = dot(primitive.auxiliary.xyz, cross(planar, primitive.p2.xyz));
    double beta = dot(primitive.auxiliary.xyz, cross(primitive.p1.xyz, planar));
    if (alpha < 0.0 || alpha > 1.0 || beta < 0.0 || beta > 1.0)
        return false;
    if (shape == GPU_PRIMITIVE_TRIANGLE && alpha + beta > 1.0)
        return false;
    if (shape == GPU_PRIMITIVE_DISK &&
        (alpha - 0.5) * (alpha - 0.5) + (beta - 0.5) * (beta - 0.5) >= 0.25)
        return false;

    bool front_face = denominator < 0.0;
    hit.point = dvec4(point, 0.0);
    hit.normal = dvec4(front_face ? primitive.normal.xyz : -primitive.normal.xyz, 0.0);
    hit.t_uv = dvec4(t, alpha, beta, 0.0);
    hit.metadata[0] = front_face ? 1u : 0u;
    hit.metadata[1] = primitive.metadata[1];
    hit.metadata[2] = primitive.metadata[2];
    return true;
}

bool gpu_hit_primitive(GpuPrimitive primitive, GpuRay ray,
                       double t_min, double t_max, inout GpuHitRecord hit) {
    uint type = primitive.metadata[0];
    if (type == GPU_PRIMITIVE_SPHERE || type == GPU_PRIMITIVE_BLACK_HOLE)
        return gpu_hit_sphere(primitive, ray, t_min, t_max, hit);
    if (type == GPU_PRIMITIVE_QUAD || type == GPU_PRIMITIVE_TRIANGLE ||
        type == GPU_PRIMITIVE_DISK)
        return gpu_hit_planar(primitive, ray, t_min, t_max, type, hit);
    return false;
}

bool gpu_hit_bounds(GpuPrimitive primitive, GpuRay ray, double t_min, double t_max) {
    for (int axis = 0; axis < 3; ++axis) {
        double origin = ray.origin[axis];
        double direction = ray.direction[axis];
        double lower = primitive.bounds_min[axis];
        double upper = primitive.bounds_max[axis];
        if (abs(direction) < 1e-300) {
            if (origin < lower || origin > upper)
                return false;
            continue;
        }
        double inverse = 1.0 / direction;
        double t0 = (lower - origin) * inverse;
        double t1 = (upper - origin) * inverse;
        if (t0 > t1) {
            double temporary = t0;
            t0 = t1;
            t1 = temporary;
        }
        t_min = max(t_min, t0);
        t_max = min(t_max, t1);
        if (t_max <= t_min)
            return false;
    }
    return true;
}

bool gpu_hit_bounds(GpuBvhNode node, GpuRay ray, double t_min, double t_max) {
    for (int axis = 0; axis < 3; ++axis) {
        double origin = ray.origin[axis];
        double direction = ray.direction[axis];
        double lower = node.bounds_min[axis];
        double upper = node.bounds_max[axis];
        if (abs(direction) < 1e-300) {
            if (origin < lower || origin > upper)
                return false;
            continue;
        }
        double inverse = 1.0 / direction;
        double t0 = (lower - origin) * inverse;
        double t1 = (upper - origin) * inverse;
        if (t0 > t1) {
            double temporary = t0;
            t0 = t1;
            t1 = temporary;
        }
        t_min = max(t_min, t0);
        t_max = min(t_max, t1);
        if (t_max <= t_min)
            return false;
    }
    return true;
}

dvec3 gpu_texture_value(uint texture_index, dvec2 uv, dvec3 point);

dvec3 gpu_emitted(GpuMaterial material, GpuHitRecord hit) {
    if (material.metadata[0] != GPU_MATERIAL_DIFFUSE_LIGHT || hit.metadata[0] == 0u)
        return dvec3(0.0);
    return gpu_texture_value(material.metadata[1], hit.t_uv.yz, hit.point.xyz);
}

double gpu_scattering_pdf(GpuMaterial material, GpuHitRecord hit, dvec3 scattered) {
    uint type = material.metadata[0];
    if (type == GPU_MATERIAL_LAMBERTIAN)
        return max(0.0, dot(hit.normal.xyz, gpu_unit_vector(scattered))) / GPU_PI;
    if (type == GPU_MATERIAL_ISOTROPIC)
        return 1.0 / (4.0 * GPU_PI);
    return 0.0;
}

bool gpu_scatter(GpuMaterial material, GpuHitRecord hit, GpuRay incoming,
                 inout GpuRngState rng, out GpuScatterRecord scatter) {
    uint type = material.metadata[0];
    scatter.attenuation = dvec4(0.0);
    scatter.skip_ray = incoming;
    scatter.pdf_type = GPU_PDF_NONE;
    scatter.skip_pdf = false;

    if (type == GPU_MATERIAL_LAMBERTIAN) {
        scatter.attenuation = dvec4(gpu_texture_value(
            material.metadata[1], hit.t_uv.yz, hit.point.xyz), 0.0);
        scatter.pdf_type = GPU_PDF_COSINE;
        return true;
    }
    if (type == GPU_MATERIAL_ISOTROPIC) {
        scatter.attenuation = dvec4(gpu_texture_value(
            material.metadata[1], hit.t_uv.yz, hit.point.xyz), 0.0);
        scatter.pdf_type = GPU_PDF_SPHERE;
        return true;
    }
    if (type == GPU_MATERIAL_METAL) {
        dvec3 reflected = gpu_unit_vector(gpu_reflect(incoming.direction.xyz, hit.normal.xyz));
        reflected += material.parameters.x * gpu_random_unit_vector(rng);
        scatter.attenuation = material.color0;
        scatter.skip_pdf = true;
        scatter.skip_ray = GpuRay(hit.point, dvec4(reflected, 0.0), incoming.time);
        return true;
    }
    if (type == GPU_MATERIAL_DIELECTRIC) {
        double index = hit.metadata[0] != 0u
                     ? 1.0 / material.parameters.x : material.parameters.x;
        dvec3 direction = gpu_unit_vector(incoming.direction.xyz);
        double cosine = min(dot(-direction, hit.normal.xyz), 1.0);
        double sine = sqrt(1.0 - cosine * cosine);
        bool total_internal_reflection = index * sine > 1.0;
        if (total_internal_reflection ||
            gpu_schlick_reflectance(cosine, index) > gpu_random_double(rng))
            direction = gpu_reflect(direction, hit.normal.xyz);
        else
            direction = gpu_refract(direction, hit.normal.xyz, index);
        scatter.attenuation = dvec4(1.0);
        scatter.skip_pdf = true;
        scatter.skip_ray = GpuRay(hit.point, dvec4(direction, 0.0), incoming.time);
        return true;
    }
    return false;
}

double gpu_pdf_value(uint pdf_type, dvec3 direction, dvec3 normal) {
    if (pdf_type == GPU_PDF_SPHERE)
        return 1.0 / (4.0 * GPU_PI);
    if (pdf_type == GPU_PDF_COSINE)
        return max(0.0, dot(gpu_unit_vector(direction), gpu_unit_vector(normal))) / GPU_PI;
    return 0.0;
}

dvec3 gpu_pdf_generate(uint pdf_type, dvec3 normal, inout GpuRngState rng) {
    if (pdf_type == GPU_PDF_SPHERE)
        return gpu_random_unit_vector(rng);
    if (pdf_type == GPU_PDF_COSINE)
        return gpu_onb_transform(normal, gpu_random_cosine_direction(rng));
    return dvec3(1.0, 0.0, 0.0);
}

bool gpu_safe_unit(dvec3 value, out dvec3 unit) {
    double magnitude = length(value);
    if (magnitude <= 0.0) {
        unit = dvec3(1.0, 0.0, 0.0);
        return false;
    }
    unit = value / magnitude;
    return true;
}

GpuPlaneBasis gpu_make_plane_basis(dvec3 origin, dvec3 direction, dvec3 center) {
    dvec3 radial = origin - center;
    dvec3 unit_direction;
    gpu_safe_unit(direction, unit_direction);
    dvec3 normal = cross(radial, unit_direction);
    if (length(normal) < 1e-12)
        normal = abs(unit_direction.x) < 0.9
               ? cross(unit_direction, dvec3(1.0, 0.0, 0.0))
               : cross(unit_direction, dvec3(0.0, 1.0, 0.0));
    dvec3 plane_normal;
    gpu_safe_unit(normal, plane_normal);
    dvec3 radial_unit;
    gpu_safe_unit(radial, radial_unit);
    dvec3 azimuth_unit;
    gpu_safe_unit(cross(plane_normal, radial_unit), azimuth_unit);
    return GpuPlaneBasis(radial_unit, azimuth_unit);
}

void gpu_plane_to_world(dvec3 center, dvec3 radial_basis, dvec3 azimuth_basis,
                        double radius, double phi, out dvec3 position,
                        out dvec3 radial, out dvec3 azimuthal) {
    double cosine = gpu_cos(phi);
    double sine = gpu_sin(phi);
    position = center + radius * (cosine * radial_basis + sine * azimuth_basis);
    gpu_safe_unit(cosine * radial_basis + sine * azimuth_basis, radial);
    gpu_safe_unit(-sine * radial_basis + cosine * azimuth_basis, azimuthal);
}

#endif
