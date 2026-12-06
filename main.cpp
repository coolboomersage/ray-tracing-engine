#include <cstdlib>
#include <iostream>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <stdexcept>
#include <vector>
#include <windows.h>

namespace {
    using backend_function = int (*)(int, char**, const char*, double*,
                                     char*, std::size_t);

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
                                      double forgiveness_percent) {
        if (cpu.width != gpu.width || cpu.height != gpu.height ||
            cpu.pixels.size() != gpu.pixels.size()) {
            throw std::runtime_error("CPU and GPU image dimensions differ");
        }

        comparison_metrics metrics;
        metrics.total_pixels = cpu.pixels.size();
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
        }

        const double mse = squared_error_sum /
            (static_cast<double>(metrics.total_pixels) * 3.0);
        metrics.psnr = mse == 0.0
                     ? std::numeric_limits<double>::infinity()
                     : 10.0 * std::log10(1.0 / mse);
        return metrics;
    }

    void print_comparison_table(const std::string& cpu_device,
                                const std::string& gpu_device,
                                double cpu_seconds, double gpu_seconds,
                                const comparison_metrics& metrics,
                                double forgiveness_percent) {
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

        std::cout << "\nCPU/GPU comparison\n"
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
}

int main(int argc, char** argv) {
    hardware_mode hardware = hardware_mode::gpu;
    bool hardware_was_set = false;
    bool seed_was_set = false;
    double forgiveness_percent = 0.0;
    std::uint64_t render_seed = static_cast<std::uint64_t>(
        std::chrono::system_clock::now().time_since_epoch().count());
    std::vector<char*> backend_argv;
    backend_argv.push_back(argv[0]);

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
            backend_argv.push_back(argv[index]);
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

    char seed_option[] = "--seed";
    std::string seed_text = std::to_string(render_seed);
    backend_argv.push_back(seed_option);
    backend_argv.push_back(seed_text.data());
    backend_argv.push_back(nullptr);
    const int backend_argc = static_cast<int>(backend_argv.size()) - 1;
    if (hardware == hardware_mode::cpu) {
        double render_seconds = 0.0;
        std::string device_name;
        return run_backend("cpu_backend.dll", "run_cpu", backend_argc,
                           backend_argv.data(), "black_hole_testing_cpu",
                           render_seconds, device_name);
    }
    if (hardware == hardware_mode::gpu) {
#if !RAY_TRACING_GPU_AVAILABLE
        std::cerr << "GPU backend is disabled in this build; configure with "
                     "-DBUILD_VULKAN_GPU=ON\n";
        return EXIT_FAILURE;
#else
        double render_seconds = 0.0;
        std::string device_name;
        return run_backend("gpu_backend.dll", "run_gpu", backend_argc,
                           backend_argv.data(), "black_hole_testing",
                           render_seconds, device_name);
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
    const int gpu_result = run_backend("gpu_backend.dll", "run_gpu", backend_argc,
                                       backend_argv.data(), "black_hole_testing_gpu",
                                       gpu_seconds, gpu_device);
    if (gpu_result != EXIT_SUCCESS) {
        return gpu_result;
    }

    const int cpu_result = run_backend("cpu_backend.dll", "run_cpu", backend_argc,
                                       backend_argv.data(), "black_hole_testing_cpu",
                                       cpu_seconds, cpu_device);
    if (cpu_result != EXIT_SUCCESS) {
        return cpu_result;
    }

    try {
        const image cpu_image = read_ppm("black_hole_testing_cpu.ppm");
        const image gpu_image = read_ppm("black_hole_testing_gpu.ppm");
        const comparison_metrics metrics =
            compare_images(cpu_image, gpu_image, forgiveness_percent);
        print_comparison_table(cpu_device, gpu_device, cpu_seconds, gpu_seconds,
                               metrics, forgiveness_percent);
        std::cout << "GPU output: black_hole_testing_gpu.png\n"
                  << "CPU output: black_hole_testing_cpu.png\n";
    } catch (const std::exception& error) {
        std::cerr << "Image comparison failed: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
#endif
}
