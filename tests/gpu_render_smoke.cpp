#include "rtweekend.h"
#include "gpu_scene.h"
#include "camera.h"
#include "disk.h"
#include "hittable_list.h"
#include "material.h"
#include "quad.h"
#include "sphere.h"
#include "vulkan_renderer.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

int main() {
    const std::string output =
        (std::filesystem::temp_directory_path() / "ray_tracing_gpu_smoke").string();
    const std::filesystem::path ppm_path = output + ".ppm";
    const std::filesystem::path png_path = output + ".png";
    const std::filesystem::path texture_path =
        std::filesystem::temp_directory_path() / "ray_tracing_gpu_smoke_texture.ppm";

    try {
        {
            std::ofstream texture_file(texture_path, std::ios::binary);
            if (!texture_file)
                throw std::runtime_error("Could not create the GPU smoke texture");
            texture_file << "P6\n2 2\n255\n";
            const unsigned char pixels[] = {
                255, 40, 20, 20, 255, 40, 20, 40, 255, 255, 255, 255
            };
            texture_file.write(reinterpret_cast<const char*>(pixels), sizeof(pixels));
        }

        seed_random(0x123456789abcdef0ull);
        hittable_list world;
        hittable_list lights;
        auto checker = make_shared<checker_texture>(
            2.0, color(0.7, 0.7, 0.7), color(0.2, 0.3, 0.4));
        auto ground = make_shared<lambertian>(checker);
        auto image = make_shared<image_texture>(texture_path.string().c_str());
        if (image->width() != 2 || image->height() != 2)
            throw std::runtime_error("GPU smoke image texture could not be loaded");
        auto noisy = make_shared<lambertian>(
            make_shared<noise_texture>(1.5));
        auto red = make_shared<lambertian>(color(0.8, 0.15, 0.1));
        auto light = make_shared<diffuse_light>(color(8.0, 8.0, 8.0));

        world.add(make_shared<quad>(point3(-4, -1, -4), vec3(8, 0, 0),
                                    vec3(0, 0, 8), ground));
        world.add(make_shared<sphere>(point3(0, 0, 0), 1.0,
                                      make_shared<lambertian>(image)));
        world.add(make_shared<sphere>(point3(-1.5, 0, 0), 0.65, noisy));
        world.add(make_shared<sphere>(point3(1.5, 0, 0), 0.65, red));
        world.add(make_shared<quad>(point3(-1, 4, -1), vec3(2, 0, 0),
                                    vec3(0, 0, 2), light));
        lights.add(make_shared<quad>(point3(-1, 4, -1), vec3(2, 0, 0),
                                     vec3(0, 0, 2), shared_ptr<material>()));

        camera cam;
        cam.aspect_ratio = 1.0;
        cam.image_width = 32;
        cam.samples_per_pixel = 4;
        cam.max_depth = 5;
        cam.background = color(0.5, 0.7, 1.0);
        cam.vfov = 40;
        cam.lookfrom = point3(3, 2, -6);
        cam.lookat = point3(0, 0, 0);
        cam.vup = vec3(0, 1, 0);
        cam.defocus_angle = 0;
        cam.gr_mode = false;

        render_gpu(cam, world, lights, output);

        std::ifstream ppm(ppm_path);
        if (!ppm || !std::filesystem::exists(png_path) ||
            std::filesystem::file_size(png_path) == 0)
            throw std::runtime_error("Vulkan render did not produce both PPM and PNG output");
        std::string format;
        int width = 0;
        int height = 0;
        int max_value = 0;
        if (!(ppm >> format >> width >> height >> max_value) ||
            format != "P3" || width != 32 || height != 32 || max_value != 255) {
            throw std::runtime_error("GPU render PPM has an invalid header");
        }

        int first_red = -1;
        int first_green = -1;
        int first_blue = -1;
        bool has_varying_pixels = false;
        for (int pixel = 0; pixel < width * height; ++pixel) {
            int red_value = 0;
            int green_value = 0;
            int blue_value = 0;
            if (!(ppm >> red_value >> green_value >> blue_value))
                throw std::runtime_error("GPU render PPM has incomplete pixel data");
            if (pixel == 0) {
                first_red = red_value;
                first_green = green_value;
                first_blue = blue_value;
            } else if (red_value != first_red || green_value != first_green ||
                       blue_value != first_blue) {
                has_varying_pixels = true;
            }
        }
        if (!has_varying_pixels)
            throw std::runtime_error("GPU render PPM contains only one pixel value");

        ppm.close();
        std::filesystem::remove(ppm_path);
        std::filesystem::remove(png_path);
        std::filesystem::remove(texture_path);
        std::cout << "Vulkan render smoke test passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::error_code ignored;
        std::filesystem::remove(ppm_path, ignored);
        std::filesystem::remove(png_path, ignored);
        std::filesystem::remove(texture_path, ignored);
        std::cerr << "Vulkan render smoke test failed: " << error.what() << "\n";
        return 1;
    }
}
