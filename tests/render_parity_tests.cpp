#include <opencv2/imgcodecs.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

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

    int run_process(const std::filesystem::path& executable,
                    const std::vector<std::string>& arguments) {
        std::vector<std::string> complete_arguments = {
            "--scene-folder", RAY_TRACING_TEST_SCENE_DIRECTORY
        };
        complete_arguments.insert(complete_arguments.end(),
                                  arguments.begin(), arguments.end());
#ifdef _WIN32
        auto to_wide = [](const std::string& value) {
            const int length = MultiByteToWideChar(
                CP_UTF8, MB_ERR_INVALID_CHARS, value.c_str(), -1, nullptr, 0);
            if (length == 0)
                throw std::runtime_error("Could not convert process argument to UTF-16");
            std::wstring result(static_cast<std::size_t>(length), L'\0');
            if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, value.c_str(),
                                    -1, result.data(), length) == 0) {
                throw std::runtime_error("Could not convert process argument to UTF-16");
            }
            result.pop_back();
            return result;
        };
        auto quote = [](const std::wstring& value) {
            std::wstring result = L"\"";
            std::size_t backslashes = 0;
            for (wchar_t character : value) {
                if (character == L'\\') {
                    ++backslashes;
                } else if (character == L'\"') {
                    result.append(backslashes * 2 + 1, L'\\');
                    result.push_back(character);
                    backslashes = 0;
                } else {
                    result.append(backslashes, L'\\');
                    result.push_back(character);
                    backslashes = 0;
                }
            }
            result.append(backslashes * 2, L'\\');
            result.push_back(L'\"');
            return result;
        };

        const std::wstring executable_path = executable.wstring();
        std::wstring command_line = quote(executable_path);
        for (const std::string& argument : complete_arguments)
            command_line += L" " + quote(to_wide(argument));
        std::vector<wchar_t> mutable_command_line(
            command_line.begin(), command_line.end());
        mutable_command_line.push_back(L'\0');

        STARTUPINFOW startup_info{};
        startup_info.cb = sizeof(startup_info);
        PROCESS_INFORMATION process_info{};
        if (!CreateProcessW(executable_path.c_str(), mutable_command_line.data(),
                            nullptr, nullptr, FALSE, 0, nullptr, nullptr,
                            &startup_info, &process_info)) {
            throw std::runtime_error(
                "CreateProcessW failed with Windows error " +
                std::to_string(GetLastError()));
        }

        CloseHandle(process_info.hThread);
        const DWORD wait_result = WaitForSingleObject(process_info.hProcess, INFINITE);
        DWORD exit_code = 1;
        const BOOL got_exit_code =
            wait_result == WAIT_OBJECT_0 &&
            GetExitCodeProcess(process_info.hProcess, &exit_code);
        CloseHandle(process_info.hProcess);
        if (!got_exit_code)
            throw std::runtime_error("Could not obtain child process exit code");
        return static_cast<int>(exit_code);
#else
        std::string command = "\"" + executable.string() + "\"";
        for (const std::string& argument : complete_arguments)
            command += " \"" + argument + "\"";
        return std::system(command.c_str());
#endif
    }

    image read_png(const std::filesystem::path& path) {
        const cv::Mat png = cv::imread(path.string(), cv::IMREAD_COLOR);
        if (png.empty())
            throw std::runtime_error("Could not read PNG image: " + path.string());

        image result;
        result.width = png.cols;
        result.height = png.rows;
        result.pixels.resize(static_cast<std::size_t>(result.width) *
                             result.height);
        for (int y = 0; y < result.height; ++y) {
            for (int x = 0; x < result.width; ++x) {
                const cv::Vec3b pixel = png.at<cv::Vec3b>(y, x);
                result.pixels[static_cast<std::size_t>(y) * result.width + x] = {
                    pixel[2], pixel[1], pixel[0]
                };
            }
        }
        return result;
    }

    void verify_no_ppm_files(const std::filesystem::path& directory) {
        for (const auto& entry :
             std::filesystem::recursive_directory_iterator(directory)) {
            if (entry.is_regular_file() &&
                entry.path().extension() == ".ppm") {
                throw std::runtime_error(
                    "Temporary PPM file was not removed: " +
                    entry.path().string());
            }
        }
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

    void verify_correctness_mask(const image& cpu, const image& gpu,
                                 double forgiveness_percent) {
        const cv::Mat mask = cv::imread(
            "images/Correctness Mask.png", cv::IMREAD_COLOR);
        if (mask.empty() || mask.cols != cpu.width || mask.rows != cpu.height)
            throw std::runtime_error("Correctness mask is missing or has incorrect dimensions");

        const int channel_tolerance =
            static_cast<int>(255.0 * forgiveness_percent / 100.0);
        for (std::size_t index = 0; index < cpu.pixels.size(); ++index) {
            bool exact = true;
            bool within_tolerance = true;
            for (std::size_t channel = 0; channel < 3; ++channel) {
                const int difference = std::abs(
                    cpu.pixels[index][channel] - gpu.pixels[index][channel]);
                exact = exact && difference == 0;
                within_tolerance =
                    within_tolerance && difference <= channel_tolerance;
            }

            const unsigned char expected = exact ? 255
                : (within_tolerance ? 128 : 0);
            const cv::Vec3b actual = mask.at<cv::Vec3b>(
                static_cast<int>(index / static_cast<std::size_t>(cpu.width)),
                static_cast<int>(index % static_cast<std::size_t>(cpu.width)));
            if (actual[0] != expected || actual[1] != expected ||
                actual[2] != expected) {
                throw std::runtime_error(
                    "Correctness mask pixel classification does not match image comparison");
            }
        }
    }

    void run_default_gpu_case(const std::filesystem::path& executable,
                              const std::filesystem::path& working_directory) {
        std::filesystem::create_directory(working_directory);
        const auto previous_directory = std::filesystem::current_path();
        try {
            std::filesystem::current_path(working_directory);
            std::filesystem::create_directory("images");
            std::ofstream("images/stale.txt") << "stale";
            if (run_process(executable, {"--Hardware", "GPU"}) != 0)
                throw std::runtime_error("Default GPU render command failed");

            const image rendered = read_png("images/black_hole_testing.png");
            if (rendered.width != 64 || rendered.height != 64)
                throw std::runtime_error("GPU default render dimensions changed");
            if (std::filesystem::exists("images/stale.txt"))
                throw std::runtime_error("Stale image output was not cleared");
            if (std::filesystem::exists(
                    "images/CPU_GPU_Comparison.txt")) {
                throw std::runtime_error(
                    "Non-COMPARE render unexpectedly created a comparison report");
            }
            verify_no_ppm_files("images");
        } catch (...) {
            std::filesystem::current_path(previous_directory);
            throw;
        }
        std::filesystem::current_path(previous_directory);
    }

    void run_parity_case(const std::filesystem::path& executable,
                         const std::filesystem::path& working_directory,
                         const std::string& scene, bool gr_mode, int width = 16,
                         int samples_per_pixel = 16, int max_depth = 3,
                         int throttle_percent = 100,
                         double forgiveness_percent = 0.0,
                         bool require_close_match = true) {
        std::filesystem::create_directory(working_directory);
        const auto previous_directory = std::filesystem::current_path();
        try {
            std::filesystem::current_path(working_directory);
            const std::vector<std::string> arguments = {
                "--Hardware", "COMPARE", "--image-width", std::to_string(width),
                "--scene", scene,
                "--aspect-ratio", "1", "--samples-per-pixel",
                std::to_string(samples_per_pixel), "--max-depth",
                std::to_string(max_depth), "--num-threads", "1", "--throttle",
                std::to_string(throttle_percent), "--correctness-forgiveness",
                std::to_string(forgiveness_percent), "--defocus-angle", "0.2",
                "--seed", "123456789", "--gr-mode",
                gr_mode ? "true" : "false"};
            if (run_process(executable, arguments) != 0)
                throw std::runtime_error("CPU/GPU render command failed");

            const image cpu = read_png("images/" + scene + "_cpu.png");
            const image gpu = read_png("images/" + scene + "_gpu.png");
            const image_metrics metrics = compare(cpu, gpu);
            verify_correctness_mask(cpu, gpu, forgiveness_percent);
            std::ifstream report("images/CPU_GPU_Comparison.txt");
            if (!report)
                throw std::runtime_error("COMPARE did not create its text report");
            const std::string report_contents{
                std::istreambuf_iterator<char>(report),
                std::istreambuf_iterator<char>()};
            if (report_contents.find("CPU/GPU comparison") == std::string::npos ||
                report_contents.find("Correctness (exact match):") ==
                    std::string::npos ||
                report_contents.find("Correctness (within ") ==
                    std::string::npos ||
                report_contents.find("GPU output: ") == std::string::npos ||
                report_contents.find(scene + "_gpu.png") ==
                    std::string::npos) {
                throw std::runtime_error(
                    "COMPARE report is missing expected table or correctness output");
            }
            verify_no_ppm_files("images");
            std::cout << (gr_mode ? "GR" : "Monte Carlo")
                      << " parity: MSE=" << metrics.mse
                      << ", PSNR=" << metrics.psnr
                      << " dB, SSIM=" << metrics.ssim << '\n';
            if (require_close_match &&
                (metrics.mse > 0.001 || metrics.psnr < 30.0 ||
                 metrics.ssim < 0.95)) {
                throw std::runtime_error("CPU/GPU image difference exceeded tolerance");
            }
        } catch (...) {
            std::filesystem::current_path(previous_directory);
            throw;
        }
        std::filesystem::current_path(previous_directory);
    }

    void run_scene_selection_case(
        const std::filesystem::path& executable,
        const std::filesystem::path& working_directory,
        const std::string& selection,
        const std::vector<std::string>& expected_scenes) {
        std::filesystem::create_directory(working_directory);
        const auto previous_directory = std::filesystem::current_path();
        try {
            std::filesystem::current_path(working_directory);
            const std::vector<std::string> arguments = {
                "--Hardware", "CPU", "--scene", selection, "--image-width",
                "8", "--samples-per-pixel", "1", "--max-depth", "1",
                "--num-threads", "1", "--seed", "123"};
            if (run_process(executable, arguments) != 0)
                throw std::runtime_error(
                    "Multiple-scene render command failed for selection: " +
                    selection);

            for (const std::string& scene : expected_scenes) {
                if (!std::filesystem::is_regular_file(
                        std::filesystem::path("images") / (scene + ".png")) ||
                    std::filesystem::exists(
                        std::filesystem::path("images") / (scene + ".ppm"))) {
                    throw std::runtime_error(
                        "Expected outputs were not produced for scene " + scene);
                }
            }
            std::size_t rendered_scene_count = 0;
            for (const auto& entry :
                 std::filesystem::directory_iterator("images")) {
                if (entry.is_regular_file() &&
                    entry.path().extension() == ".png") {
                    ++rendered_scene_count;
                }
            }
            if (rendered_scene_count != expected_scenes.size())
                throw std::runtime_error(
                    "Scene selection produced an unexpected number of images: " +
                    selection);
            verify_no_ppm_files("images");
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
        run_parity_case(executable, temporary_directory / "monte-carlo",
                        "black_hole_testing", false);
        run_parity_case(executable, temporary_directory / "gr",
                        "black_hole_testing", true,
                        16, 64, 3);
        run_parity_case(executable, temporary_directory / "tile-batch",
                        "black_hole_testing", false,
                        130, 9, 3, 50, 10.0);
        run_parity_case(executable, temporary_directory / "primitive-spheres",
                        "primitive_spheres", false, 16, 256);
        run_parity_case(executable, temporary_directory / "primitive-quads",
                        "primitive_quads", false, 16, 256);
        run_parity_case(executable, temporary_directory / "primitive-triangles",
                        "primitive_triangles", false, 16, 256);
        run_parity_case(executable, temporary_directory / "primitive-disks",
                        "primitive_disks", false, 16, 256);
        run_parity_case(executable, temporary_directory / "primitive-mixed",
                        "primitive_mixed", false, 16, 256);
        // These scattering tests verify that matching RNG draw order produces
        // matching paths across both backends.
        run_parity_case(executable, temporary_directory / "scattering-diffuse",
                        "scattering_diffuse", false, 16, 144, 6, 100, 0.0);
        run_parity_case(executable, temporary_directory / "scattering-metal",
                        "scattering_metal", false, 16, 144, 6, 100, 0.0);
        run_parity_case(executable, temporary_directory / "scattering-dielectric",
                        "scattering_dielectric", false, 16, 144, 6, 100, 0.0);
        // Lighting and medium retain backend-specific differences, so these
        // comparisons validate the report without enforcing close pixel parity.
        run_parity_case(executable, temporary_directory / "scattering-lighting",
                        "scattering_lighting", false, 16, 144, 6, 100, 0.0,
                        false);
        run_parity_case(executable, temporary_directory / "scattering-medium",
                        "scattering_medium", false, 16, 144, 6, 100, 0.0,
                        false);
        run_scene_selection_case(
            executable, temporary_directory / "scene-list",
            "black hole testing, cornell box",
            {"black_hole_testing", "cornell_box"});
        const std::vector<std::string> all_scenes = {
            "black_hole_testing", "cornell_box", "primitive_disks",
            "primitive_mixed", "primitive_quads", "primitive_spheres",
            "primitive_triangles", "scattering_dielectric",
            "scattering_diffuse", "scattering_lighting", "scattering_medium",
            "scattering_metal", "template"};
        run_scene_selection_case(
            executable, temporary_directory / "all-scenes-keyword", "ALL",
            all_scenes);
        run_scene_selection_case(
            executable, temporary_directory / "all-scenes-wildcard", "*",
            all_scenes);
        run_scene_selection_case(
            executable, temporary_directory / "primitive-scenes-wildcard",
            "primitive_*",
            {"primitive_disks", "primitive_mixed", "primitive_quads",
             "primitive_spheres", "primitive_triangles"});
        run_scene_selection_case(
            executable, temporary_directory / "scattering-scenes-wildcard",
            "scattering_*",
            {"scattering_dielectric", "scattering_diffuse",
             "scattering_lighting", "scattering_medium", "scattering_metal"});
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
