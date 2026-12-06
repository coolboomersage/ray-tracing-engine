#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
    struct image {
        int width = 0;
        int height = 0;
        std::vector<std::array<int, 3>> pixels;
    };

    struct image_metrics {
        double mse = 0.0;
        double psnr = 0.0;
        double ssim = 0.0;
    };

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

        const std::size_t pixel_count =
            static_cast<std::size_t>(result.width) * result.height;
        result.pixels.resize(pixel_count);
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

    image_metrics compare(const image& reference, const image& candidate) {
        if (reference.width != candidate.width ||
            reference.height != candidate.height ||
            reference.pixels.size() != candidate.pixels.size()) {
            throw std::runtime_error("CPU and GPU image dimensions differ");
        }

        image_metrics metrics;
        const double channel_count = static_cast<double>(reference.pixels.size()) * 3.0;
        std::array<double, 3> reference_mean{};
        std::array<double, 3> candidate_mean{};
        for (std::size_t pixel_index = 0;
             pixel_index < reference.pixels.size(); ++pixel_index) {
            for (std::size_t channel = 0; channel < 3; ++channel) {
                const double difference =
                    (reference.pixels[pixel_index][channel] -
                     candidate.pixels[pixel_index][channel]) / 255.0;
                metrics.mse += difference * difference / channel_count;
                reference_mean[channel] +=
                    reference.pixels[pixel_index][channel] / 255.0;
                candidate_mean[channel] +=
                    candidate.pixels[pixel_index][channel] / 255.0;
            }
        }
        for (double& value : reference_mean)
            value /= static_cast<double>(reference.pixels.size());
        for (double& value : candidate_mean)
            value /= static_cast<double>(candidate.pixels.size());

        constexpr double c1 = 0.01 * 0.01;
        constexpr double c2 = 0.03 * 0.03;
        for (std::size_t channel = 0; channel < 3; ++channel) {
            double reference_variance = 0.0;
            double candidate_variance = 0.0;
            double covariance = 0.0;
            for (std::size_t pixel_index = 0;
                 pixel_index < reference.pixels.size(); ++pixel_index) {
                const double left =
                    reference.pixels[pixel_index][channel] / 255.0 -
                    reference_mean[channel];
                const double right =
                    candidate.pixels[pixel_index][channel] / 255.0 -
                    candidate_mean[channel];
                reference_variance += left * left;
                candidate_variance += right * right;
                covariance += left * right;
            }
            const double pixel_count =
                static_cast<double>(reference.pixels.size());
            reference_variance /= pixel_count;
            candidate_variance /= pixel_count;
            covariance /= pixel_count;

            const double luminance =
                (2.0 * reference_mean[channel] * candidate_mean[channel] + c1) /
                (reference_mean[channel] * reference_mean[channel] +
                 candidate_mean[channel] * candidate_mean[channel] + c1);
            const double contrast =
                (2.0 * covariance + c2) /
                (reference_variance + candidate_variance + c2);
            metrics.ssim += luminance * contrast / 3.0;
        }

        metrics.psnr = metrics.mse == 0.0
                     ? INFINITY
                     : 10.0 * std::log10(1.0 / metrics.mse);
        return metrics;
    }

    void run_default_gpu_case(const std::filesystem::path& executable,
                              const std::filesystem::path& working_directory) {
        std::filesystem::create_directory(working_directory);
        const auto previous_directory = std::filesystem::current_path();
        try {
            std::filesystem::current_path(working_directory);
            const std::string command =
                "\"" + executable.string() + "\" --Hardware GPU";
            if (std::system(command.c_str()) != 0)
                throw std::runtime_error("Default GPU render command failed");

            const image rendered = read_ppm("black_hole_testing.ppm");
            if (rendered.width != 64 || rendered.height != 64)
                throw std::runtime_error("GPU default render dimensions changed");
        } catch (...) {
            std::filesystem::current_path(previous_directory);
            throw;
        }
        std::filesystem::current_path(previous_directory);
    }

    void run_parity_case(const std::filesystem::path& executable,
                         const std::filesystem::path& working_directory,
                         bool gr_mode, int width = 16,
                         int samples_per_pixel = 16, int max_depth = 3,
                         int throttle_percent = 100) {
        std::filesystem::create_directory(working_directory);
        const auto previous_directory = std::filesystem::current_path();
        try {
            std::filesystem::current_path(working_directory);
            const std::string command =
                "\"" + executable.string() +
                "\" --Hardware COMPARE --image-width " + std::to_string(width) +
                " --aspect-ratio 1 --samples-per-pixel " +
                std::to_string(samples_per_pixel) + " --max-depth " +
                std::to_string(max_depth) + " --num-threads 1 --throttle " +
                std::to_string(throttle_percent) +
                " --defocus-angle 0.2 --seed 123456789 --gr-mode " +
                (gr_mode ? "true" : "false");
            if (std::system(command.c_str()) != 0)
                throw std::runtime_error("CPU/GPU render command failed");

            const image cpu = read_ppm("black_hole_testing_cpu.ppm");
            const image gpu = read_ppm("black_hole_testing_gpu.ppm");
            const image_metrics metrics = compare(cpu, gpu);
            std::cout << (gr_mode ? "GR" : "Monte Carlo")
                      << " parity: MSE=" << metrics.mse
                      << ", PSNR=" << metrics.psnr
                      << " dB, SSIM=" << metrics.ssim << '\n';
            if (metrics.mse > 0.001 || metrics.psnr < 30.0 ||
                metrics.ssim < 0.95) {
                throw std::runtime_error("CPU/GPU image difference exceeded tolerance");
            }
        } catch (...) {
            std::filesystem::current_path(previous_directory);
            throw;
        }
        std::filesystem::current_path(previous_directory);
    }
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Expected the ray_tracing_engine executable path\n";
        return EXIT_FAILURE;
    }

    const auto executable = std::filesystem::absolute(argv[1]);
    const auto unique_suffix =
        std::chrono::steady_clock::now().time_since_epoch().count();
    const auto temporary_directory =
        std::filesystem::temp_directory_path() /
        ("ray-tracing-render-parity-" + std::to_string(unique_suffix));
    bool owns_temporary_directory = false;

    try {
        owns_temporary_directory =
            std::filesystem::create_directory(temporary_directory);
        if (!owns_temporary_directory)
            throw std::runtime_error("Could not create a unique parity test directory");
        run_default_gpu_case(executable, temporary_directory / "default-gpu");
        run_parity_case(executable, temporary_directory / "monte-carlo", false);
        run_parity_case(executable, temporary_directory / "gr", true,
                        16, 64, 3);
        run_parity_case(executable, temporary_directory / "tile-batch", false,
                        130, 9, 3, 50);
        std::filesystem::remove_all(temporary_directory);
        owns_temporary_directory = false;
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::error_code ignored;
        if (owns_temporary_directory)
            std::filesystem::remove_all(temporary_directory, ignored);
        std::cerr << "Render parity test failed: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
