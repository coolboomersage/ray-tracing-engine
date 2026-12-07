#ifndef GPU_TEXTURES_GLSL
#define GPU_TEXTURES_GLSL

double gpu_perlin_noise(uint gradient_offset, uint permutation_offset, dvec3 point) {
    dvec3 cell = floor(point);
    dvec3 fraction = point - cell;
    ivec3 lattice = ivec3(cell);
    dvec3 smoothing = fraction * fraction * (3.0 - 2.0 * fraction);
    double result = 0.0;
    for (int x = 0; x < 2; ++x) {
        for (int y = 0; y < 2; ++y) {
            for (int z = 0; z < 2; ++z) {
                uint px = noise_permutations[
                    permutation_offset + uint((lattice.x + x) & 255)];
                uint py = noise_permutations[
                    permutation_offset + GPU_PERLIN_POINT_COUNT +
                    uint((lattice.y + y) & 255)];
                uint pz = noise_permutations[
                    permutation_offset + 2u * GPU_PERLIN_POINT_COUNT +
                    uint((lattice.z + z) & 255)];
                dvec3 gradient =
                    noise_gradients[gradient_offset + (px ^ py ^ pz)].xyz;
                dvec3 weight = fraction - dvec3(x, y, z);
                double blend_x = x == 1 ? smoothing.x : 1.0 - smoothing.x;
                double blend_y = y == 1 ? smoothing.y : 1.0 - smoothing.y;
                double blend_z = z == 1 ? smoothing.z : 1.0 - smoothing.z;
                result += blend_x * blend_y * blend_z * dot(gradient, weight);
            }
        }
    }
    return result;
}

double gpu_perlin_turbulence(uint gradient_offset, uint permutation_offset,
                             dvec3 point, int depth) {
    double result = 0.0;
    double weight = 1.0;
    dvec3 sample_point = point;
    for (int octave = 0; octave < depth; ++octave) {
        result += weight * gpu_perlin_noise(
            gradient_offset, permutation_offset, sample_point);
        weight *= 0.5;
        sample_point *= 2.0;
    }
    return abs(result);
}

double gpu_checker_cell(double scaled_coordinate) {
    double nearest_integer = round(scaled_coordinate);
    double tolerance = 32.0 * 2.2204460492503131e-16 *
                       max(1.0, abs(scaled_coordinate));
    if (abs(scaled_coordinate - nearest_integer) <= tolerance)
        scaled_coordinate = nearest_integer;
    return floor(scaled_coordinate);
}

dvec3 gpu_texture_value(uint texture_index, dvec2 uv, dvec3 point) {
    for (uint step = 0u; step < textures.length(); ++step) {
        if (texture_index >= textures.length())
            return dvec3(0.0);
        GpuTexture texture = textures[texture_index];
        uint type = texture.metadata[0];
        if (type == GPU_TEXTURE_SOLID)
            return texture.color0.xyz;
        if (type == GPU_TEXTURE_CHECKER) {
            dvec3 cell = dvec3(
                gpu_checker_cell(texture.parameters.x * point.x),
                gpu_checker_cell(texture.parameters.x * point.y),
                gpu_checker_cell(texture.parameters.x * point.z));
            double parity = mod(cell.x + cell.y + cell.z, 2.0);
            texture_index = parity == 0.0
                          ? texture.metadata[1] : texture.metadata[2];
            continue;
        }
        if (type == GPU_TEXTURE_NOISE) {
            double phase = texture.parameters.x * point.z
                         + 10.0 * gpu_perlin_turbulence(
                               texture.metadata[1], texture.metadata[2], point, 7);
            return dvec3(0.5 * (1.0 + gpu_sin(phase)));
        }
        if (type == GPU_TEXTURE_IMAGE) {
            uint width = texture.metadata[2];
            uint height = texture.metadata[3];
            if (width == 0u || height == 0u)
                return dvec3(0.0, 1.0, 1.0);
            double u = clamp(uv.x, 0.0, 1.0);
            double v = 1.0 - clamp(uv.y, 0.0, 1.0);
            uint x = min(uint(u * double(width)), width - 1u);
            uint y = min(uint(v * double(height)), height - 1u);
            uint packed = image_pixels[texture.metadata[1] + y * width + x];
            return dvec3(double((packed >> 16u) & 255u),
                         double((packed >> 8u) & 255u),
                         double(packed & 255u)) / 255.0;
        }
        return dvec3(0.0);
    }
    return dvec3(0.0);
}

#endif
