#include "scene.h"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cstdlib>
#include <iostream>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <stdexcept>
#include <utility>
#include <vector>
#include <windows.h>

namespace {
    using backend_function = int (*)(int, char**, const char*, double*,
                                     char*, std::size_t);
    using scene_list_function = int (*)(char*, std::size_t);

    struct image {
        int width = 0;
        int height = 0;
        std::vector<std::array<int, 3>> pixels;
    };

    struct comparison_metrics {
        double psnr = 0.0;
        std::size_t exact_pixels = 0;
        std::size_t forgiven_pixels = 0;
        std::size_t total_pixels = 0;
    };

    enum class hardware_mode {
        cpu,
        gpu,
        compare
    };

    void print_usage(const char* program_name) {
        std::cout << "Usage: " << program_name << " [options]\n"
                  << "  --scene VALUE (scene name, ALL, *, or comma-separated glob patterns; default: "
                  << default_scene_file_stem << ")\n"
                  << "      Use ALL or '*' to render every scene; '*' matches any characters.\n"
                  << "      Spaces and underscores are interchangeable.\n"
                  << "  --scene-folder PATH (relative paths resolve from the executable directory)\n"
                  << "      Default search is limited to the executable directory and its descendants.\n"
                  << "  --aspect-ratio VALUE\n"
                  << "  --image-width VALUE (default: 64)\n"
                  << "  --samples-per-pixel VALUE (default: 4)\n"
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
                  << "  --correctness-forgiveness VALUE (0-100; default: 0)\n"
                  << "  --throttle VALUE (1-100%; GPU dispatch sizing; default: 100)\n"
                  << "  --seed VALUE (unsigned decimal; repeatable rendering seed)\n"
                  << "  Image outputs are saved in images/; temporary PPM files are removed on exit.\n"
                  << "  COMPARE also writes images/CPU_GPU_Comparison.txt.\n"
                  << "  --help\n";
    }

    bool parse_forgiveness(const char* text, double& forgiveness) {
        try {
            std::size_t parsed_characters = 0;
            const double parsed_value = std::stod(text, &parsed_characters);
            if (parsed_characters != std::strlen(text) ||
                !std::isfinite(parsed_value) || parsed_value < 0.0 ||
                parsed_value > 100.0) {
                return false;
            }
            forgiveness = parsed_value;
            return true;
        } catch (const std::exception&) {
            return false;
        }
    }

    bool parse_seed(const char* text, std::uint64_t& seed) {
        const char* end = text + std::strlen(text);
        const auto result = std::from_chars(text, end, seed);
        return result.ec == std::errc() && result.ptr == end;
    }

    std::vector<std::string> registered_scene_names() {
        std::array<char, MAX_PATH> executable_path{};
        const DWORD path_length = GetModuleFileNameA(
            nullptr, executable_path.data(),
            static_cast<DWORD>(executable_path.size()));
        if (path_length == 0 ||
            path_length >= static_cast<DWORD>(executable_path.size())) {
            throw std::runtime_error(
                "Failed to locate the executable directory for scene discovery");
        }

        const std::filesystem::path library_path =
            std::filesystem::path(executable_path.data()).parent_path() /
            "cpu_backend.dll";
        HMODULE library = LoadLibraryW(library_path.c_str());
        if (library == nullptr)
            throw std::runtime_error(
                "Failed to load CPU backend for scene discovery: " +
                library_path.string());

        const FARPROC entrypoint =
            GetProcAddress(library, "get_registered_scene_names");
        if (entrypoint == nullptr) {
            FreeLibrary(library);
            throw std::runtime_error("Scene-list entry point is missing from CPU backend");
        }

        scene_list_function get_names = nullptr;
        static_assert(sizeof(get_names) == sizeof(entrypoint),
                      "Windows function pointers must have matching sizes");
        std::memcpy(&get_names, &entrypoint, sizeof(get_names));
        std::array<char, 4096> names_buffer{};
        const int result = get_names(names_buffer.data(), names_buffer.size());
        FreeLibrary(library);
        if (result != EXIT_SUCCESS)
            throw std::runtime_error("Failed to retrieve registered scene names");

        std::vector<std::string> names;
        const std::string names_text = names_buffer.data();
        std::size_t start = 0;
        while (start < names_text.size()) {
            const std::size_t end = names_text.find('\n', start);
            names.push_back(names_text.substr(
                start, end == std::string::npos ? std::string::npos : end - start));
            if (end == std::string::npos)
                break;
            start = end + 1;
        }
        if (names.empty())
            throw std::runtime_error("No scenes are registered in the CPU backend");
        return names;
    }

    std::string normalize_scene_pattern(const std::string& value) {
        std::string pattern;
        bool previous_was_separator = true;
        for (const unsigned char character : value) {
            if (character == '*') {
                pattern.push_back('*');
                previous_was_separator = false;
            } else if (character == ' ' || character == '_') {
                if (!previous_was_separator)
                    pattern.push_back('_');
                previous_was_separator = true;
            } else if ((character >= 'a' && character <= 'z') ||
                       (character >= 'A' && character <= 'Z') ||
                       (character >= '0' && character <= '9') ||
                       character == '-') {
                pattern.push_back(static_cast<char>(character));
                previous_was_separator = false;
            } else {
                throw std::invalid_argument(
                    "--scene patterns accept only letters, numbers, spaces, underscores, hyphens, and *");
            }
        }
        while (!pattern.empty() && pattern.back() == '_')
            pattern.pop_back();
        if (pattern.empty())
            throw std::invalid_argument("--scene requires a valid scene pattern");
        return pattern;
    }

    bool scene_matches_pattern(const std::string& scene,
                               const std::string& pattern) {
        std::size_t scene_index = 0;
        std::size_t pattern_index = 0;
        std::size_t last_star = std::string::npos;
        std::size_t last_star_match = 0;

        while (scene_index < scene.size()) {
            if (pattern_index < pattern.size() &&
                pattern[pattern_index] != '*' &&
                pattern[pattern_index] == scene[scene_index]) {
                ++scene_index;
                ++pattern_index;
            } else if (pattern_index < pattern.size() &&
                       pattern[pattern_index] == '*') {
                last_star = pattern_index++;
                last_star_match = scene_index;
            } else if (last_star != std::string::npos) {
                pattern_index = last_star + 1;
                scene_index = ++last_star_match;
            } else {
                return false;
            }
        }

        while (pattern_index < pattern.size() && pattern[pattern_index] == '*')
            ++pattern_index;
        return pattern_index == pattern.size();
    }

    std::vector<std::string> parse_scene_selection(
        const std::string& value,
        const std::vector<std::string>& available_scenes) {
        std::string upper_value = value;
        std::transform(upper_value.begin(), upper_value.end(), upper_value.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::toupper(character));
                       });
        if (upper_value == "ALL" || upper_value == "*")
            return available_scenes;

        std::vector<std::string> scenes;
        std::size_t start = 0;
        while (start <= value.size()) {
            const std::size_t comma = value.find(',', start);
            const std::size_t end =
                comma == std::string::npos ? value.size() : comma;
            std::string item = value.substr(start, end - start);
            const std::size_t first = item.find_first_not_of(" \t");
            if (first == std::string::npos)
                throw std::invalid_argument("--scene list contains an empty scene name");
            const std::size_t last = item.find_last_not_of(" \t");
            item = item.substr(first, last - first + 1);

            if (item.find('*') == std::string::npos) {
                const std::string scene_name = normalize_scene_filename(item);
                if (std::find(scenes.begin(), scenes.end(), scene_name) !=
                    scenes.end()) {
                    throw std::invalid_argument(
                        "--scene list contains duplicate scene: " + scene_name);
                }
                scenes.push_back(scene_name);
            } else {
                const std::string pattern = normalize_scene_pattern(item);
                bool matched_scene = false;
                for (const std::string& scene : available_scenes) {
                    if (!scene_matches_pattern(scene, pattern))
                        continue;
                    if (std::find(scenes.begin(), scenes.end(), scene) !=
                        scenes.end()) {
                        throw std::invalid_argument(
                            "--scene list contains duplicate scene: " + scene);
                    }
                    scenes.push_back(scene);
                    matched_scene = true;
                }
                if (!matched_scene)
                    throw std::invalid_argument(
                        "--scene pattern matched no scenes: " + item);
            }
            if (comma == std::string::npos)
                break;
            start = comma + 1;
        }
        return scenes;
    }

    std::string joined_scene_names(const std::vector<std::string>& scenes) {
        std::string result;
        for (const std::string& scene : scenes) {
            if (!result.empty())
                result += ", ";
            result += scene;
        }
        return result;
    }

    int run_backend(const char* library_name, const char* entrypoint_name,
                    int argc, char** argv, const char* output_name,
                    double& render_seconds, std::string& device_name) {
        std::array<char, MAX_PATH> executable_path{};
        const DWORD path_length = GetModuleFileNameA(
            nullptr, executable_path.data(), static_cast<DWORD>(executable_path.size()));
        if (path_length == 0 || path_length >= static_cast<DWORD>(executable_path.size())) {
            std::cerr << "Failed to locate the executable directory for " << library_name << "\n";
            return EXIT_FAILURE;
        }

        const std::filesystem::path library_path =
            std::filesystem::path(executable_path.data()).parent_path() / library_name;
        HMODULE library = LoadLibraryW(library_path.c_str());
        if (library == nullptr) {
            std::cerr << "Failed to load backend library: " << library_path.string() << "\n";
            return EXIT_FAILURE;
        }

        const FARPROC entrypoint = GetProcAddress(library, entrypoint_name);
        if (entrypoint == nullptr) {
            std::cerr << "Backend entry point not found: " << entrypoint_name << "\n";
            FreeLibrary(library);
            return EXIT_FAILURE;
        }

        backend_function backend = nullptr;
        static_assert(sizeof(backend) == sizeof(entrypoint),
                      "Windows backend function pointers must have matching sizes");
        std::memcpy(&backend, &entrypoint, sizeof(backend));

        std::array<char, 256> backend_device_name{};
        const int result = backend(argc, argv, output_name, &render_seconds,
                                   backend_device_name.data(),
                                   backend_device_name.size());
        if (result == EXIT_SUCCESS)
            device_name = backend_device_name.data();
        FreeLibrary(library);
        return result;
    }

    int run_backend_for_scene(const char* library_name,
                              const char* entrypoint_name,
                              const std::vector<std::string>& base_arguments,
                              const std::string& scene_name,
                              const std::string& output_name,
                              double& render_seconds,
                              std::string& device_name) {
        std::vector<std::string> arguments = base_arguments;
        arguments.push_back("--scene");
        arguments.push_back(scene_name);
        std::vector<char*> argument_pointers;
        argument_pointers.reserve(arguments.size() + 1);
        for (std::string& argument : arguments)
            argument_pointers.push_back(argument.data());
        argument_pointers.push_back(nullptr);
        return run_backend(
            library_name, entrypoint_name,
            static_cast<int>(arguments.size()), argument_pointers.data(),
            output_name.c_str(), render_seconds, device_name);
    }

    image read_ppm(const std::filesystem::path& path) {
        std::ifstream input(path);
        std::string format;
        int maximum = 0;
        image result;
        if (!(input >> format >> result.width >> result.height >> maximum) ||
            format != "P3" || result.width <= 0 || result.height <= 0 ||
            maximum != 255) {
            throw std::runtime_error("Invalid PPM image: " + path.string());
        }

        const std::size_t width = static_cast<std::size_t>(result.width);
        const std::size_t height = static_cast<std::size_t>(result.height);
        if (width > std::numeric_limits<std::size_t>::max() / height)
            throw std::runtime_error("PPM image dimensions are too large: " + path.string());
        result.pixels.resize(width * height);
        for (auto& pixel : result.pixels) {
            if (!(input >> pixel[0] >> pixel[1] >> pixel[2]) ||
                pixel[0] < 0 || pixel[0] > maximum ||
                pixel[1] < 0 || pixel[1] > maximum ||
                pixel[2] < 0 || pixel[2] > maximum) {
                throw std::runtime_error("Incomplete or invalid PPM pixels: " +
                                         path.string());
            }
        }
        return result;
    }

    comparison_metrics compare_images(const image& cpu, const image& gpu,
                                      double forgiveness_percent,
                                      image& correctness_mask) {
        if (cpu.width != gpu.width || cpu.height != gpu.height ||
            cpu.pixels.size() != gpu.pixels.size()) {
            throw std::runtime_error("CPU and GPU image dimensions differ");
        }

        comparison_metrics metrics;
        metrics.total_pixels = cpu.pixels.size();
        correctness_mask.width = cpu.width;
        correctness_mask.height = cpu.height;
        correctness_mask.pixels.resize(metrics.total_pixels);
        double squared_error_sum = 0.0;
        const double channel_tolerance = 255.0 * forgiveness_percent / 100.0;
        for (std::size_t index = 0; index < metrics.total_pixels; ++index) {
            bool exact = true;
            bool within_tolerance = true;
            for (std::size_t channel = 0; channel < 3; ++channel) {
                const int difference = std::abs(cpu.pixels[index][channel] -
                                                gpu.pixels[index][channel]);
                exact = exact && difference == 0;
                within_tolerance =
                    within_tolerance && difference <= channel_tolerance;
                const double normalized_difference = difference / 255.0;
                squared_error_sum += normalized_difference * normalized_difference;
            }
            metrics.exact_pixels += exact ? 1u : 0u;
            metrics.forgiven_pixels += within_tolerance ? 1u : 0u;
            const int mask_value = exact ? 255 : (within_tolerance ? 128 : 0);
            correctness_mask.pixels[index] = {
                mask_value, mask_value, mask_value
            };
        }

        const double mse = squared_error_sum /
            (static_cast<double>(metrics.total_pixels) * 3.0);
        metrics.psnr = mse == 0.0
                     ? std::numeric_limits<double>::infinity()
                     : 10.0 * std::log10(1.0 / mse);
        return metrics;
    }

    void write_correctness_mask_png(const std::filesystem::path& path,
                                    const image& mask) {
        cv::Mat png(mask.height, mask.width, CV_8UC3);
        for (int y = 0; y < mask.height; ++y) {
            for (int x = 0; x < mask.width; ++x) {
                const auto& pixel = mask.pixels[
                    static_cast<std::size_t>(y) * mask.width + x];
                png.at<cv::Vec3b>(y, x) = cv::Vec3b(
                    static_cast<unsigned char>(pixel[0]),
                    static_cast<unsigned char>(pixel[1]),
                    static_cast<unsigned char>(pixel[2]));
            }
        }
        if (!cv::imwrite(path.string(), png))
            throw std::runtime_error("Failed to save correctness mask: " + path.string());
    }

    void print_comparison_table(const std::string& cpu_device,
                                const std::string& gpu_device,
                                double cpu_seconds, double gpu_seconds,
                                const comparison_metrics& metrics,
                                double forgiveness_percent,
                                std::ostream& output) {
        const int device_column_width = static_cast<int>(
            std::max<std::size_t>(34,
                std::max(cpu_device.size(), gpu_device.size()) + 2));
        const double speedup = gpu_seconds > 0.0
                             ? cpu_seconds / gpu_seconds
                             : std::numeric_limits<double>::infinity();
        const double exact_percent =
            100.0 * metrics.exact_pixels / metrics.total_pixels;
        const double forgiven_percent =
            100.0 * metrics.forgiven_pixels / metrics.total_pixels;

        output << "\nCPU/GPU comparison\n"
               << std::left << std::setw(18) << "Backend"
               << std::setw(device_column_width) << "Device"
               << std::right << std::setw(16) << "Render Time"
               << std::setw(20) << "Speedup vs CPU"
               << std::setw(20) << "PSNR vs CPU Ref.\n"
               << std::left << std::setw(18) << "CPU (pthreads)"
               << std::setw(device_column_width) << cpu_device
               << std::right << std::setw(13) << std::fixed
               << std::setprecision(3) << cpu_seconds << " s"
               << std::setw(19) << "1.0x"
               << std::setw(20) << "N/A\n"
               << std::left << std::setw(18) << "GPU"
               << std::setw(device_column_width) << gpu_device
               << std::right << std::setw(13) << std::fixed
               << std::setprecision(3) << gpu_seconds << " s"
               << std::setw(19) << std::setprecision(2) << speedup << "x"
               << std::setw(20) << std::setprecision(3) << metrics.psnr
               << " dB\n"
               << "Correctness (exact match): " << std::fixed
               << std::setprecision(2) << exact_percent << "% ("
               << metrics.exact_pixels << " / " << metrics.total_pixels
               << " pixels)\n"
               << "Correctness (within " << forgiveness_percent
               << "% per 8-bit RGB channel): " << forgiven_percent << "% ("
               << metrics.forgiven_pixels << " / " << metrics.total_pixels
               << " pixels)\n";
    }

    std::filesystem::path prepare_image_directory() {
        const std::filesystem::path directory = "images";
        std::error_code error;
        const std::filesystem::file_status status =
            std::filesystem::symlink_status(directory, error);
        if (error && error != std::errc::no_such_file_or_directory)
            throw std::filesystem::filesystem_error(
                "Could not inspect image output directory", directory, error);

        if (!error && std::filesystem::exists(status)) {
            if (std::filesystem::is_symlink(status) ||
                !std::filesystem::is_directory(status)) {
                throw std::runtime_error(
                    "Image output path must be a directory, not a file or symlink: " +
                    directory.string());
            }
            for (const auto& entry : std::filesystem::directory_iterator(directory)) {
                std::filesystem::remove_all(entry.path());
            }
        } else {
            std::filesystem::create_directories(directory);
        }
        return directory;
    }

    class ppm_output_cleanup {
    public:
        explicit ppm_output_cleanup(std::filesystem::path directory)
            : directory_(std::move(directory)) {}

        ~ppm_output_cleanup() noexcept {
            try {
                std::vector<std::filesystem::path> ppm_files;
                for (const auto& entry :
                     std::filesystem::recursive_directory_iterator(directory_)) {
                    if (!entry.is_regular_file())
                        continue;
                    std::string extension = entry.path().extension().string();
                    std::transform(extension.begin(), extension.end(),
                                   extension.begin(), [](unsigned char character) {
                                       return static_cast<char>(
                                           std::tolower(character));
                                   });
                    if (extension == ".ppm")
                        ppm_files.push_back(entry.path());
                }

                for (const std::filesystem::path& path : ppm_files) {
                    std::error_code error;
                    std::filesystem::remove(path, error);
                    if (error) {
                        std::cerr << "Failed to remove temporary PPM image "
                                  << path.string() << ": " << error.message()
                                  << '\n';
                    }
                }
            } catch (const std::exception& error) {
                std::cerr << "Failed to clean up temporary PPM images: "
                          << error.what() << '\n';
            } catch (...) {
                std::cerr << "Failed to clean up temporary PPM images\n";
            }
        }

    private:
        std::filesystem::path directory_;
    };
}

int main(int argc, char** argv) {
    hardware_mode hardware = hardware_mode::gpu;
    bool hardware_was_set = false;
    bool seed_was_set = false;
    bool scene_was_set = false;
    double forgiveness_percent = 0.0;
    std::string scene_selection = default_scene_file_stem;
    std::uint64_t render_seed = static_cast<std::uint64_t>(
        std::chrono::system_clock::now().time_since_epoch().count());
    std::vector<std::string> backend_arguments;
    backend_arguments.emplace_back(argv[0]);

    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--help") {
            print_usage(argv[0]);
            return EXIT_SUCCESS;
        }
        if (argument == "--seed") {
            if (seed_was_set || index + 1 >= argc ||
                !parse_seed(argv[index + 1], render_seed)) {
                std::cerr << "Argument error: --seed requires one unsigned decimal integer\n";
                print_usage(argv[0]);
                return EXIT_FAILURE;
            }
            ++index;
            seed_was_set = true;
            continue;
        }
        if (argument == "--scene") {
            if (scene_was_set || index + 1 >= argc ||
                std::string(argv[index + 1]).rfind("--", 0) == 0) {
                std::cerr << "Argument error: --scene requires one value and may only be specified once\n";
                print_usage(argv[0]);
                return EXIT_FAILURE;
            }
            scene_selection = argv[++index];
            scene_was_set = true;
            continue;
        }
        if (argument == "--correctness-forgiveness") {
            if (index + 1 >= argc ||
                !parse_forgiveness(argv[index + 1], forgiveness_percent)) {
                std::cerr << "Argument error: " << argument
                          << " requires a percentage from 0 to 100\n";
                print_usage(argv[0]);
                return EXIT_FAILURE;
            }
            ++index;
            continue;
        }
        if (argument != "--Hardware") {
            backend_arguments.push_back(argument);
            continue;
        }

        if (hardware_was_set) {
            std::cerr << "Argument error: --Hardware may only be specified once\n";
            print_usage(argv[0]);
            return EXIT_FAILURE;
        }
        if (index + 1 >= argc) {
            std::cerr << "Argument error: --Hardware requires CPU, GPU, or COMPARE\n";
            print_usage(argv[0]);
            return EXIT_FAILURE;
        }

        const std::string value = argv[++index];
        if (value == "CPU") {
            hardware = hardware_mode::cpu;
        } else if (value == "GPU") {
            hardware = hardware_mode::gpu;
        } else if (value == "COMPARE") {
            hardware = hardware_mode::compare;
        } else {
            std::cerr << "Argument error: --Hardware requires CPU, GPU, or COMPARE\n";
            print_usage(argv[0]);
            return EXIT_FAILURE;
        }
        hardware_was_set = true;
    }

    std::vector<std::string> scene_names;
    try {
        if (scene_was_set) {
            const std::vector<std::string> available_scenes =
                registered_scene_names();
            scene_names = parse_scene_selection(scene_selection,
                                                available_scenes);
            for (const std::string& scene_name : scene_names) {
                if (std::find(available_scenes.begin(), available_scenes.end(),
                              scene_name) == available_scenes.end()) {
                    throw std::invalid_argument(
                        "unknown scene '" + scene_name + "'. Available scenes: " +
                        joined_scene_names(available_scenes));
                }
            }
        } else {
            scene_names.push_back(default_scene_file_stem);
        }
    } catch (const std::exception& error) {
        std::cerr << "Argument error: " << error.what() << '\n';
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    std::filesystem::path image_directory;
    try {
        image_directory = prepare_image_directory();
    } catch (const std::exception& error) {
        std::cerr << "Image output setup failed: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
    ppm_output_cleanup cleanup_ppm_outputs(image_directory);
    std::ofstream comparison_report;
    if (hardware == hardware_mode::compare) {
        comparison_report.open(image_directory / "CPU_GPU_Comparison.txt",
                               std::ios::out | std::ios::trunc);
        if (!comparison_report) {
            std::cerr << "Could not create CPU/GPU comparison report in "
                      << image_directory.string() << '\n';
            return EXIT_FAILURE;
        }
        comparison_report << "CPU/GPU comparison report\n";
    }

    backend_arguments.push_back("--seed");
    backend_arguments.push_back(std::to_string(render_seed));

    for (const std::string& scene_name : scene_names) {
        std::cout << "Running scene: " << scene_name << '\n';
        if (hardware == hardware_mode::cpu) {
            double render_seconds = 0.0;
            std::string device_name;
            const int result = run_backend_for_scene(
                "cpu_backend.dll", "run_cpu", backend_arguments,
                scene_name, (image_directory / scene_name).string(),
                render_seconds, device_name);
            if (result != EXIT_SUCCESS)
                return result;
            continue;
        }
        if (hardware == hardware_mode::gpu) {
#if !RAY_TRACING_GPU_AVAILABLE
            std::cerr << "GPU backend is disabled in this build; configure with "
                         "-DBUILD_VULKAN_GPU=ON\n";
            return EXIT_FAILURE;
#else
            double render_seconds = 0.0;
            std::string device_name;
            const int result = run_backend_for_scene(
                "gpu_backend.dll", "run_gpu", backend_arguments,
                scene_name, (image_directory / scene_name).string(),
                render_seconds, device_name);
            if (result != EXIT_SUCCESS)
                return result;
            continue;
#endif
        }

#if !RAY_TRACING_GPU_AVAILABLE
        std::cerr << "COMPARE mode requires the GPU backend; configure with "
                     "-DBUILD_VULKAN_GPU=ON\n";
        return EXIT_FAILURE;
#else
        double gpu_seconds = 0.0;
        double cpu_seconds = 0.0;
        std::string gpu_device;
        std::string cpu_device;
        const std::string gpu_output_name = scene_name + "_gpu";
        const std::string cpu_output_name = scene_name + "_cpu";
        const int gpu_result = run_backend_for_scene(
            "gpu_backend.dll", "run_gpu", backend_arguments,
            scene_name, (image_directory / gpu_output_name).string(),
            gpu_seconds, gpu_device);
        if (gpu_result != EXIT_SUCCESS)
            return gpu_result;

        const int cpu_result = run_backend_for_scene(
            "cpu_backend.dll", "run_cpu", backend_arguments,
            scene_name, (image_directory / cpu_output_name).string(),
            cpu_seconds, cpu_device);
        if (cpu_result != EXIT_SUCCESS)
            return cpu_result;

        try {
            const image cpu_image = read_ppm(
                image_directory / (cpu_output_name + ".ppm"));
            const image gpu_image = read_ppm(
                image_directory / (gpu_output_name + ".ppm"));
            image correctness_mask;
            const comparison_metrics metrics =
                compare_images(cpu_image, gpu_image, forgiveness_percent,
                               correctness_mask);
            const std::string mask_name = scene_names.size() == 1
                ? "Correctness Mask.png"
                : "Correctness Mask_" + scene_name + ".png";
            write_correctness_mask_png(image_directory / mask_name,
                                       correctness_mask);
            print_comparison_table(cpu_device, gpu_device, cpu_seconds,
                                   gpu_seconds, metrics, forgiveness_percent,
                                   std::cout);
            comparison_report << "\nScene: " << scene_name << '\n';
            print_comparison_table(cpu_device, gpu_device, cpu_seconds,
                                   gpu_seconds, metrics, forgiveness_percent,
                                   comparison_report);
            std::cout << "GPU output: "
                      << (image_directory / (gpu_output_name + ".png")).string()
                      << '\n' << "CPU output: "
                      << (image_directory / (cpu_output_name + ".png")).string()
                      << '\n' << "Correctness mask: "
                      << (image_directory / mask_name).string() << '\n';
            comparison_report << "GPU output: "
                              << (image_directory / (gpu_output_name + ".png")).string()
                              << '\n' << "CPU output: "
                              << (image_directory / (cpu_output_name + ".png")).string()
                              << '\n' << "Correctness mask: "
                              << (image_directory / mask_name).string() << "\n\n";
            comparison_report.flush();
            if (!comparison_report)
                throw std::runtime_error("Failed to write CPU/GPU comparison report");
        } catch (const std::exception& error) {
            std::cerr << "Image comparison failed for scene " << scene_name
                      << ": " << error.what() << '\n';
            return EXIT_FAILURE;
        }
#endif
    }
    if (hardware == hardware_mode::compare) {
        std::cout << "Comparison report: "
                  << (image_directory / "CPU_GPU_Comparison.txt").string()
                  << '\n';
    }
    return EXIT_SUCCESS;
}
