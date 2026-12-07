#include "rtweekend.h"
#include "bvh.h"
#include "camera.h"
#include "color.h"
#include "ray.h"
#include "vec3.h"
#include "hittable.h"
#include "hittable_list.h"
#include "material.h"
#include "sphere.h"
#include "texture.h"
#include "quad.h"
#include "disk.h"
#include "tri.h"
#include "constant_medium.h"
#include "blackHole.h"
#include "scene.h"
#include "generated_scene_sources.h"
#ifdef BACKEND_GPU
#include "vulkan_renderer.h"
#endif

#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
    std::string available_scene_names() {
        std::string names;
        for (const scene_definition& scene : registered_scenes()) {
            if (!names.empty())
                names += ", ";
            names += scene.name;
        }
        return names;
    }

    const scene_definition& find_scene(const std::string& name) {
        const std::filesystem::path scene_path =
            std::filesystem::path(RAY_TRACING_SCENE_DIRECTORY) / (name + ".cpp");
        if (!std::filesystem::is_regular_file(scene_path)) {
            throw std::invalid_argument("scene file not found: " +
                                        scene_path.string());
        }

        for (const scene_definition& scene : registered_scenes()) {
            if (name == scene.name)
                return scene;
        }

        throw std::invalid_argument("scene file is not registered in this build: " +
                                    name + ".cpp");
    }

    std::string next_string(int& index, int argc, char** argv,
                            const char* option) {
        if (index + 1 >= argc ||
            std::string(argv[index + 1]).rfind("--", 0) == 0) {
            throw std::invalid_argument(std::string(option) + " requires a value");
        }
        return argv[++index];
    }

    std::string selected_scene_name(int argc, char** argv) {
        std::string name = default_scene_file_stem;
        for (int index = 1; index < argc; ++index) {
            if (std::string(argv[index]) == "--scene")
                name = normalize_scene_filename(
                    next_string(index, argc, argv, "--scene"));
        }
        return name;
    }

}

#ifdef _WIN32
extern "C" __declspec(dllexport) int get_registered_scene_names(
    char* output, std::size_t output_capacity) {
#else
extern "C" int get_registered_scene_names(char* output,
                                           std::size_t output_capacity) {
#endif
    if (output == nullptr || output_capacity == 0)
        return EXIT_FAILURE;

    std::string names;
    for (const scene_definition& scene : registered_scenes()) {
        if (!names.empty())
            names.push_back('\n');
        names += scene.name;
    }
    if (names.size() + 1 > output_capacity)
        return EXIT_FAILURE;
    std::memcpy(output, names.c_str(), names.size() + 1);
    return EXIT_SUCCESS;
}

namespace {
    void print_usage(const char* program_name) {
        std::cout << "Usage: " << program_name << " [options]\n"
                  << "  --scene VALUE (default: " << default_scene_file_stem
                      << "; available: " << available_scene_names() << ")\n"
                      << "      Use ALL or a comma-separated list; spaces and underscores are interchangeable.\n"
                  << "  --aspect-ratio VALUE\n"
                  << "  --image-width VALUE (default: 64)\n"
                  << "  --samples-per-pixel VALUE (default: 4) (use a square number)\n"
                  << "  --max-depth VALUE (default: 10)\n"
                  << "  --background R G B\n"
                  << "  --vfov VALUE\n"
                  << "  --lookfrom X Y Z\n"
                  << "  --lookat X Y Z\n"
                  << "  --vup X Y Z\n"
                  << "  --defocus-angle VALUE\n"
                  << "  --gr-mode true|false\n"
                  << "  --num-threads VALUE\n"
                  << "  --Hardware CPU|GPU|COMPARE (default: GPU)\n"
                  << "  --throttle VALUE (1-100%; GPU dispatch sizing; default: 100)\n"
                  << "  --seed VALUE\n"
                  << "  --help\n";
    }

    double parse_finite_double(const std::string& value, const char* option) {
        std::size_t parsed_characters = 0;
        const double parsed_value = std::stod(value, &parsed_characters);
        if (parsed_characters != value.size() || !std::isfinite(parsed_value))
            throw std::invalid_argument(std::string(option) + " requires a finite number");
        return parsed_value;
    }

    double next_double(int& index, int argc, char** argv, const char* option) {
        if (index + 1 >= argc) {
            throw std::invalid_argument(std::string(option) + " requires a value");
        }
        return parse_finite_double(argv[++index], option);
    }

    int next_int(int& index, int argc, char** argv, const char* option) {
        if (index + 1 >= argc) {
            throw std::invalid_argument(std::string(option) + " requires a value");
        }
        const std::string value = argv[++index];
        std::size_t parsed_characters = 0;
        const int parsed_value = std::stoi(value, &parsed_characters);
        if (parsed_characters != value.size())
            throw std::invalid_argument(std::string(option) + " requires an integer");
        return parsed_value;
    }

    vec3 next_vec3(int& index, int argc, char** argv, const char* option) {
        if (index + 3 >= argc) {
            throw std::invalid_argument(std::string(option) + " requires three values");
        }
        const double x = parse_finite_double(argv[++index], option);
        const double y = parse_finite_double(argv[++index], option);
        const double z = parse_finite_double(argv[++index], option);
        return vec3(x, y, z);
    }

    std::uint64_t next_seed(int& index, int argc, char** argv) {
        if (index + 1 >= argc)
            throw std::invalid_argument("--seed requires an unsigned integer");
        const std::string value = argv[++index];
        std::uint64_t seed = 0;
        const char* begin = value.data();
        const char* end = begin + value.size();
        const auto result = std::from_chars(begin, end, seed);
        if (result.ec != std::errc() || result.ptr != end)
            throw std::invalid_argument("--seed requires an unsigned decimal integer");
        return seed;
    }

    bool next_bool(int& index, int argc, char** argv, const char* option) {
        if (index + 1 >= argc) {
            throw std::invalid_argument(std::string(option) + " requires true or false");
        }
        std::string value = argv[++index];
        if (value == "true" || value == "1") return true;
        if (value == "false" || value == "0") return false;
        throw std::invalid_argument(std::string(option) + " requires true or false");
    }

    void parse_camera_options(int argc, char** argv, camera& cam,
                              std::uint64_t& render_seed,
                              int& throttle_percent) {
        for (int index = 1; index < argc; ++index) {
            std::string option = argv[index];
            if (option == "--help") {
                print_usage(argv[0]);
                std::exit(EXIT_SUCCESS);
            } else if (option == "--scene") {
                next_string(index, argc, argv, "--scene");
            } else if (option == "--aspect-ratio") {
                cam.aspect_ratio = next_double(index, argc, argv, "--aspect-ratio");
            } else if (option == "--image-width") {
                cam.image_width = next_int(index, argc, argv, "--image-width");
            } else if (option == "--samples-per-pixel") {
                cam.samples_per_pixel = next_int(index, argc, argv, "--samples-per-pixel");
            } else if (option == "--max-depth") {
                cam.max_depth = next_int(index, argc, argv, "--max-depth");
            } else if (option == "--background") {
                cam.background = next_vec3(index, argc, argv, "--background");
            } else if (option == "--vfov") {
                cam.vfov = next_double(index, argc, argv, "--vfov");
            } else if (option == "--lookfrom") {
                cam.lookfrom = next_vec3(index, argc, argv, "--lookfrom");
            } else if (option == "--lookat") {
                cam.lookat = next_vec3(index, argc, argv, "--lookat");
            } else if (option == "--vup") {
                cam.vup = next_vec3(index, argc, argv, "--vup");
            } else if (option == "--defocus-angle") {
                cam.defocus_angle = next_double(index, argc, argv, "--defocus-angle");
            } else if (option == "--gr-mode") {
                cam.gr_mode = next_bool(index, argc, argv, "--gr-mode");
            } else if (option == "--num-threads") {
                cam.numThreads = next_int(index, argc, argv, "--num-threads");
            } else if (option == "--throttle") {
                throttle_percent = next_int(index, argc, argv, "--throttle");
                if (throttle_percent < 1 || throttle_percent > 100) {
                    throw std::invalid_argument(
                        "--throttle must be between 1 and 100");
                }
            } else if (option == "--seed") {
                render_seed = next_seed(index, argc, argv);
            } else {
                throw std::invalid_argument("unknown option: " + option);
            }
        }
    }

    void validate_camera_options(const camera& cam) {
        if (cam.image_width <= 0 || !std::isfinite(cam.aspect_ratio) ||
            cam.aspect_ratio <= 0.0 || cam.samples_per_pixel <= 0 ||
            cam.max_depth <= 0 || cam.numThreads <= 0) {
            throw std::invalid_argument(
                "image width, aspect ratio, samples, depth, and thread count must be positive");
        }
        const int sqrt_samples =
            static_cast<int>(std::sqrt(cam.samples_per_pixel));
        if (sqrt_samples * sqrt_samples != cam.samples_per_pixel) {
            throw std::invalid_argument(
                "samples per pixel must be a perfect square for stratified sampling");
        }
        if (!std::isfinite(cam.vfov) || cam.vfov <= 0.0 || cam.vfov >= 180.0 ||
            !std::isfinite(cam.defocus_angle) ||
            cam.defocus_angle < 0.0 || cam.defocus_angle >= 180.0 ||
            !std::isfinite(cam.focus_dist) || cam.focus_dist <= 0.0) {
            throw std::invalid_argument("camera angles and focus distance are out of range");
        }
        const double image_height = cam.image_width / cam.aspect_ratio;
        if (!std::isfinite(image_height) ||
            image_height > std::numeric_limits<int>::max()) {
            throw std::invalid_argument("camera image dimensions are out of range");
        }
        const vec3 view_direction = cam.lookfrom - cam.lookat;
        if (view_direction.length_squared() == 0.0 ||
            cross(cam.vup, view_direction).length_squared() == 0.0) {
            throw std::invalid_argument("camera look direction and up vector must be independent");
        }
    }
}

#ifdef _WIN32
extern "C" __declspec(dllexport) int BACKEND_ENTRYPOINT(
    int argc, char** argv, const char* output_name, double* render_seconds,
    char* device_name, std::size_t device_name_capacity) {
#else
extern "C" int BACKEND_ENTRYPOINT(
    int argc, char** argv, const char* output_name, double* render_seconds,
    char* device_name, std::size_t device_name_capacity) {
#endif
    if (render_seconds)
        *render_seconds = 0.0;
    if (device_name && device_name_capacity > 0)
        device_name[0] = '\0';

    std::uint64_t render_seed = seed_random_from_system_clock();
    hittable_list world;
    hittable_list lights;
    camera cam;
    shared_ptr<black_hole> black_hole_ptr;
    int throttle_percent = 100;

    try {
        const std::string scene_name = selected_scene_name(argc, argv);
        const scene_definition& scene = find_scene(scene_name);
        scene.setup(cam, world, lights, black_hole_ptr);
        parse_camera_options(argc, argv, cam, render_seed, throttle_percent);
        if (scene.finalize)
            scene.finalize(cam, world, black_hole_ptr);
        validate_camera_options(cam);
        seed_random(render_seed);
    } catch (const std::exception& error) {
        std::cerr << "Argument error: " << error.what() << "\n";
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    
    try {
        std::string selected_device;
        const auto render_start = std::chrono::steady_clock::now();
#ifdef BACKEND_GPU
        render_gpu(cam, world, lights, output_name, &selected_device,
                   throttle_percent);
#else
        (void)throttle_percent;
        const char* processor_identifier = std::getenv("PROCESSOR_IDENTIFIER");
        selected_device = processor_identifier && processor_identifier[0] != '\0'
                        ? processor_identifier
                        : "CPU (pthreads)";
        cam.render(world, lights, output_name);
#endif
        if (render_seconds) {
            *render_seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - render_start).count();
        }
        if (device_name && device_name_capacity > 0) {
            std::snprintf(device_name, device_name_capacity, "%s",
                          selected_device.c_str());
        }
    } catch (const std::exception& error) {
        std::cerr << "Rendering terminated: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
