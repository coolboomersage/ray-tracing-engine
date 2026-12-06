#include "vulkan_renderer.h"

#include "rtweekend.h"
#include "gpu_scene.h"
#include "gpu_scene_types.h"
#include "camera.h"

#include <vulkan/vulkan.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace {
    constexpr std::uint32_t render_tile_size = 128;
    constexpr std::uint32_t render_sample_batch_size = 4;

    struct gpu_render_pixel {
        float r;
        float g;
        float b;
        float padding;
    };

    struct dispatch_parameters {
        std::uint32_t tile_origin_x;
        std::uint32_t tile_origin_y;
        std::uint32_t tile_width;
        std::uint32_t tile_height;
        std::uint32_t sample_start;
        std::uint32_t sample_count;
    };

    static_assert(sizeof(gpu_render_pixel) == 16,
                  "Host render pixels must use compact RGBA32F storage");
    static_assert(sizeof(dispatch_parameters) == 24,
                  "Dispatch parameters must match the shader push-constant layout");

    void require_vk(VkResult result, const char* operation) {
        if (result != VK_SUCCESS) {
            throw std::runtime_error(std::string(operation) + " failed with VkResult " +
                                     std::to_string(static_cast<int>(result)));
        }
    }

    struct gpu_buffer {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkDeviceSize size = 0;
        void* mapped = nullptr;
    };

    class vulkan_renderer {
      public:
        vulkan_renderer() = default;
        vulkan_renderer(const vulkan_renderer&) = delete;
        vulkan_renderer& operator=(const vulkan_renderer&) = delete;

        ~vulkan_renderer() { destroy(); }

        void initialize(const gpu_scene& scene, const gpu_camera& camera,
                        std::size_t output_element_count,
                        const std::vector<gpu_ray>& test_rays,
                        bool render_mode,
                        std::uint32_t throttle_percent = 100u) {
            create_instance();
            select_device();
            create_device();
            create_buffers(scene, camera, output_element_count, test_rays, render_mode);
            create_pipeline();
            dispatch(camera, render_mode, throttle_percent);
        }

        const gpu_vec4* pixels() const {
            return static_cast<const gpu_vec4*>(buffers[3].mapped);
        }

        const std::vector<gpu_render_pixel>& rendered_pixels() const {
            return image_pixels;
        }

        const char* device_name() const { return properties.deviceName; }

      private:
        VkInstance instance = VK_NULL_HANDLE;
        VkPhysicalDevice physical_device = VK_NULL_HANDLE;
        VkPhysicalDeviceProperties properties{};
        VkDevice device = VK_NULL_HANDLE;
        std::uint32_t queue_family = 0;
        VkQueue queue = VK_NULL_HANDLE;
        VkCommandPool command_pool = VK_NULL_HANDLE;
        VkFence dispatch_fence = VK_NULL_HANDLE;
        VkDescriptorSetLayout descriptor_layout = VK_NULL_HANDLE;
        VkDescriptorPool descriptor_pool = VK_NULL_HANDLE;
        VkDescriptorSet descriptor_set = VK_NULL_HANDLE;
        VkPipelineLayout pipeline_layout = VK_NULL_HANDLE;
        VkPipeline pipeline = VK_NULL_HANDLE;
        std::array<gpu_buffer, 13> buffers{};
        std::vector<gpu_render_pixel> image_pixels;

        void create_instance() {
            VkApplicationInfo application{};
            application.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
            application.pApplicationName = "Ray tracing engine";
            application.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
            application.pEngineName = "Ray tracing engine";
            application.engineVersion = VK_MAKE_VERSION(1, 0, 0);
            application.apiVersion = VK_API_VERSION_1_2;

            VkInstanceCreateInfo create_info{};
            create_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
            create_info.pApplicationInfo = &application;
            require_vk(vkCreateInstance(&create_info, nullptr, &instance),
                       "vkCreateInstance");
        }

        void select_device() {
            std::uint32_t device_count = 0;
            require_vk(vkEnumeratePhysicalDevices(instance, &device_count, nullptr),
                       "vkEnumeratePhysicalDevices");
            if (device_count == 0)
                throw std::runtime_error("No Vulkan physical device was found");

            std::vector<VkPhysicalDevice> devices(device_count);
            require_vk(vkEnumeratePhysicalDevices(instance, &device_count, devices.data()),
                       "vkEnumeratePhysicalDevices");

            int best_score = -1;
            for (VkPhysicalDevice candidate : devices) {
                VkPhysicalDeviceFeatures features{};
                VkPhysicalDeviceProperties candidate_properties{};
                vkGetPhysicalDeviceFeatures(candidate, &features);
                vkGetPhysicalDeviceProperties(candidate, &candidate_properties);
                if (features.shaderFloat64 != VK_TRUE)
                    continue;

                std::uint32_t family_count = 0;
                vkGetPhysicalDeviceQueueFamilyProperties(candidate, &family_count, nullptr);
                std::vector<VkQueueFamilyProperties> families(family_count);
                vkGetPhysicalDeviceQueueFamilyProperties(candidate, &family_count,
                                                          families.data());
                for (std::uint32_t index = 0; index < family_count; ++index) {
                    if ((families[index].queueFlags & VK_QUEUE_COMPUTE_BIT) == 0)
                        continue;
                    const int score =
                        candidate_properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU
                            ? 2 : 1;
                    if (score > best_score) {
                        best_score = score;
                        physical_device = candidate;
                        properties = candidate_properties;
                        queue_family = index;
                    }
                    break;
                }
            }
            if (physical_device == VK_NULL_HANDLE) {
                throw std::runtime_error(
                    "No Vulkan compute device with shaderFloat64 support was found");
            }
            if (properties.limits.maxStorageBufferRange <
                static_cast<std::uint32_t>(sizeof(gpu_primitive))) {
                throw std::runtime_error("Vulkan device storage-buffer limit is too small");
            }
        }

        void create_device() {
            const float priority = 1.0f;
            VkDeviceQueueCreateInfo queue_info{};
            queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
            queue_info.queueFamilyIndex = queue_family;
            queue_info.queueCount = 1;
            queue_info.pQueuePriorities = &priority;

            VkPhysicalDeviceFeatures features{};
            features.shaderFloat64 = VK_TRUE;
            VkDeviceCreateInfo device_info{};
            device_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
            device_info.queueCreateInfoCount = 1;
            device_info.pQueueCreateInfos = &queue_info;
            device_info.pEnabledFeatures = &features;
            require_vk(vkCreateDevice(physical_device, &device_info, nullptr, &device),
                       "vkCreateDevice");
            vkGetDeviceQueue(device, queue_family, 0, &queue);

            VkCommandPoolCreateInfo pool_info{};
            pool_info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
            pool_info.queueFamilyIndex = queue_family;
            pool_info.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT |
                              VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
            require_vk(vkCreateCommandPool(device, &pool_info, nullptr, &command_pool),
                       "vkCreateCommandPool");
        }

        std::uint32_t host_memory_type(std::uint32_t type_bits) const {
            VkPhysicalDeviceMemoryProperties memory_properties{};
            vkGetPhysicalDeviceMemoryProperties(physical_device, &memory_properties);
            const VkMemoryPropertyFlags required =
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
            std::uint32_t selected_type = std::numeric_limits<std::uint32_t>::max();
            VkDeviceSize largest_heap = 0;
            for (std::uint32_t index = 0; index < memory_properties.memoryTypeCount; ++index) {
                const bool type_matches = (type_bits & (1u << index)) != 0;
                const bool flags_match =
                    (memory_properties.memoryTypes[index].propertyFlags & required) == required;
                if (!type_matches || !flags_match)
                    continue;
                const std::uint32_t heap_index =
                    memory_properties.memoryTypes[index].heapIndex;
                const VkDeviceSize heap_size =
                    memory_properties.memoryHeaps[heap_index].size;
                if (heap_size > largest_heap) {
                    selected_type = index;
                    largest_heap = heap_size;
                }
            }
            if (selected_type != std::numeric_limits<std::uint32_t>::max())
                return selected_type;
            throw std::runtime_error(
                "Vulkan device has no host-visible coherent memory for storage buffers");
        }

        gpu_buffer create_storage_buffer(VkDeviceSize size, const void* initial_data) {
            if (size == 0 || size > properties.limits.maxStorageBufferRange) {
                throw std::runtime_error(
                    "GPU storage buffer request exceeds maxStorageBufferRange");
            }
            gpu_buffer result;
            result.size = size;
            try {
                VkBufferCreateInfo buffer_info{};
                buffer_info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
                buffer_info.size = size;
                buffer_info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
                buffer_info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                require_vk(vkCreateBuffer(device, &buffer_info, nullptr, &result.buffer),
                           "vkCreateBuffer");

                VkMemoryRequirements requirements{};
                vkGetBufferMemoryRequirements(device, result.buffer, &requirements);
                VkMemoryAllocateInfo allocation{};
                allocation.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
                allocation.allocationSize = requirements.size;
                allocation.memoryTypeIndex = host_memory_type(requirements.memoryTypeBits);
                VkPhysicalDeviceMemoryProperties memory_properties{};
                vkGetPhysicalDeviceMemoryProperties(physical_device, &memory_properties);
                const std::uint32_t heap_index =
                    memory_properties.memoryTypes[allocation.memoryTypeIndex].heapIndex;
                if (requirements.size > memory_properties.memoryHeaps[heap_index].size) {
                    throw std::runtime_error(
                        "GPU buffer requires " + std::to_string(requirements.size) +
                        " bytes, exceeding the selected Vulkan memory heap");
                }
                const VkResult allocation_result =
                    vkAllocateMemory(device, &allocation, nullptr, &result.memory);
                if (allocation_result != VK_SUCCESS) {
                    throw std::runtime_error(
                        "vkAllocateMemory failed for a " +
                        std::to_string(requirements.size) +
                        "-byte GPU buffer with VkResult " +
                        std::to_string(static_cast<int>(allocation_result)));
                }
                require_vk(vkBindBufferMemory(device, result.buffer, result.memory, 0),
                           "vkBindBufferMemory");
                require_vk(vkMapMemory(device, result.memory, 0, VK_WHOLE_SIZE, 0,
                                       &result.mapped),
                           "vkMapMemory");

                std::memset(result.mapped, 0, static_cast<std::size_t>(size));
                if (initial_data != nullptr)
                    std::memcpy(result.mapped, initial_data, static_cast<std::size_t>(size));
                return result;
            } catch (...) {
                if (result.mapped != nullptr)
                    vkUnmapMemory(device, result.memory);
                if (result.memory != VK_NULL_HANDLE)
                    vkFreeMemory(device, result.memory, nullptr);
                if (result.buffer != VK_NULL_HANDLE)
                    vkDestroyBuffer(device, result.buffer, nullptr);
                throw;
            }
        }

        template <typename T>
        gpu_buffer create_array_buffer(const std::vector<T>& values) {
            const std::size_t count = std::max<std::size_t>(values.size(), 1);
            if (count > std::numeric_limits<VkDeviceSize>::max() / sizeof(T))
                throw std::runtime_error("GPU storage buffer size overflow");
            const VkDeviceSize size = static_cast<VkDeviceSize>(count * sizeof(T));
            if (size > properties.limits.maxStorageBufferRange)
                throw std::runtime_error("GPU storage buffer exceeds device limits");
            return create_storage_buffer(size, values.empty() ? nullptr : values.data());
        }

        void create_buffers(const gpu_scene& scene, const gpu_camera& camera,
                            std::size_t output_element_count,
                            const std::vector<gpu_ray>& test_rays,
                            bool render_mode) {
            if (properties.limits.maxPerStageDescriptorStorageBuffers < buffers.size() ||
                properties.limits.maxDescriptorSetStorageBuffers < buffers.size()) {
                throw std::runtime_error(
                    "Vulkan device does not support the renderer storage-buffer layout");
            }
            buffers[0] = create_array_buffer(scene.primitives);
            buffers[1] = create_array_buffer(scene.materials);
            buffers[2] = create_array_buffer(scene.light_primitive_indices);
            std::size_t output_buffer_elements = output_element_count;
            if (render_mode) {
                if (output_element_count >
                    std::numeric_limits<std::size_t>::max() / sizeof(gpu_render_pixel)) {
                    throw std::runtime_error("Host image buffer size overflow");
                }
                try {
                    image_pixels.resize(output_element_count);
                } catch (const std::bad_alloc&) {
                    throw std::runtime_error(
                        "Could not allocate " +
                        std::to_string(output_element_count * sizeof(gpu_render_pixel)) +
                        " bytes for the host image buffer");
                } catch (const std::length_error&) {
                    throw std::runtime_error(
                        "Host image buffer exceeds the maximum supported vector size");
                }
                output_buffer_elements =
                    static_cast<std::size_t>(std::min(camera.metadata[0], render_tile_size)) *
                    std::min(camera.metadata[1], render_tile_size);
            }
            if (output_buffer_elements >
                std::numeric_limits<VkDeviceSize>::max() / sizeof(gpu_vec4)) {
                throw std::runtime_error("GPU output buffer size overflow");
            }
            const VkDeviceSize output_buffer_size =
                static_cast<VkDeviceSize>(output_buffer_elements * sizeof(gpu_vec4));
            if (output_buffer_size > properties.limits.maxStorageBufferRange) {
                throw std::runtime_error(
                    "GPU output scratch buffer requires " +
                    std::to_string(output_buffer_size) +
                    " bytes, exceeding maxStorageBufferRange (" +
                    std::to_string(properties.limits.maxStorageBufferRange) + ")");
            }
            buffers[3] = create_storage_buffer(output_buffer_size, nullptr);
            buffers[4] = create_storage_buffer(sizeof(gpu_camera), &camera);
            buffers[5] = create_array_buffer(scene.textures);
            buffers[6] = create_array_buffer(scene.noise_gradients);
            buffers[7] = create_array_buffer(scene.noise_permutations);
            buffers[8] = create_array_buffer(scene.image_pixels);
            buffers[9] = create_array_buffer(scene.bvh_nodes);
            buffers[10] = create_array_buffer(scene.bvh_primitive_indices);
            buffers[11] = create_array_buffer(test_rays);
            buffers[12] = create_array_buffer(scene.medium_boundary_primitives);

            std::array<VkDescriptorSetLayoutBinding, 13> bindings{};
            for (std::uint32_t index = 0; index < bindings.size(); ++index) {
                bindings[index].binding = index;
                bindings[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
                bindings[index].descriptorCount = 1;
                bindings[index].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
            }

            VkDescriptorSetLayoutCreateInfo layout_info{};
            layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
            layout_info.bindingCount = static_cast<std::uint32_t>(bindings.size());
            layout_info.pBindings = bindings.data();
            require_vk(vkCreateDescriptorSetLayout(device, &layout_info, nullptr,
                                                    &descriptor_layout),
                       "vkCreateDescriptorSetLayout");

            VkDescriptorPoolSize pool_size{};
            pool_size.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            pool_size.descriptorCount = static_cast<std::uint32_t>(bindings.size());
            VkDescriptorPoolCreateInfo pool_info{};
            pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
            pool_info.maxSets = 1;
            pool_info.poolSizeCount = 1;
            pool_info.pPoolSizes = &pool_size;
            require_vk(vkCreateDescriptorPool(device, &pool_info, nullptr, &descriptor_pool),
                       "vkCreateDescriptorPool");

            VkDescriptorSetAllocateInfo set_info{};
            set_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
            set_info.descriptorPool = descriptor_pool;
            set_info.descriptorSetCount = 1;
            set_info.pSetLayouts = &descriptor_layout;
            require_vk(vkAllocateDescriptorSets(device, &set_info, &descriptor_set),
                       "vkAllocateDescriptorSets");

            std::array<VkDescriptorBufferInfo, 13> buffer_info{};
            std::array<VkWriteDescriptorSet, 13> writes{};
            for (std::uint32_t index = 0; index < writes.size(); ++index) {
                buffer_info[index].buffer = buffers[index].buffer;
                buffer_info[index].offset = 0;
                buffer_info[index].range = buffers[index].size;
                writes[index].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[index].dstSet = descriptor_set;
                writes[index].dstBinding = index;
                writes[index].descriptorCount = 1;
                writes[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
                writes[index].pBufferInfo = &buffer_info[index];
            }
            vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()),
                                   writes.data(), 0, nullptr);
        }

        static std::vector<std::uint32_t> read_shader() {
            std::array<char, MAX_PATH> executable_path{};
            const DWORD path_length = GetModuleFileNameA(
                nullptr, executable_path.data(),
                static_cast<DWORD>(executable_path.size()));
            if (path_length == 0 || path_length >= executable_path.size())
                throw std::runtime_error("Could not locate the executable for the GPU shader");

            const std::filesystem::path shader_path =
                std::filesystem::path(executable_path.data()).parent_path() /
                "gpu_render.comp.spv";
            std::ifstream input(shader_path, std::ios::binary | std::ios::ate);
            if (!input)
                throw std::runtime_error("Could not open GPU shader: " + shader_path.string());
            const std::streamsize byte_count = input.tellg();
            if (byte_count <= 0 || byte_count % sizeof(std::uint32_t) != 0)
                throw std::runtime_error("GPU shader has an invalid SPIR-V size");
            input.seekg(0, std::ios::beg);
            std::vector<std::uint32_t> words(
                static_cast<std::size_t>(byte_count) / sizeof(std::uint32_t));
            input.read(reinterpret_cast<char*>(words.data()), byte_count);
            if (!input)
                throw std::runtime_error("Could not read GPU shader: " + shader_path.string());
            return words;
        }

        void create_pipeline() {
            const std::vector<std::uint32_t> code = read_shader();
            VkShaderModuleCreateInfo shader_info{};
            shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
            shader_info.codeSize = code.size() * sizeof(std::uint32_t);
            shader_info.pCode = code.data();
            VkShaderModule shader = VK_NULL_HANDLE;
            require_vk(vkCreateShaderModule(device, &shader_info, nullptr, &shader),
                       "vkCreateShaderModule");

            VkPipelineLayoutCreateInfo layout_info{};
            layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
            layout_info.setLayoutCount = 1;
            layout_info.pSetLayouts = &descriptor_layout;
            VkPushConstantRange push_constant_range{};
            push_constant_range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
            push_constant_range.size = sizeof(dispatch_parameters);
            layout_info.pushConstantRangeCount = 1;
            layout_info.pPushConstantRanges = &push_constant_range;
            require_vk(vkCreatePipelineLayout(device, &layout_info, nullptr, &pipeline_layout),
                       "vkCreatePipelineLayout");

            VkPipelineShaderStageCreateInfo stage{};
            stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
            stage.module = shader;
            stage.pName = "main";

            VkComputePipelineCreateInfo pipeline_info{};
            pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
            pipeline_info.stage = stage;
            pipeline_info.layout = pipeline_layout;
            const VkResult pipeline_result =
                vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipeline_info,
                                         nullptr, &pipeline);
            vkDestroyShaderModule(device, shader, nullptr);
            require_vk(pipeline_result, "vkCreateComputePipelines");
        }

        void dispatch(const gpu_camera& camera, bool render_mode,
                      std::uint32_t throttle_percent) {
            const std::uint32_t image_width = camera.metadata[0];
            const std::uint32_t image_height = camera.metadata[1];
            if (image_width == 0 || image_height == 0)
                throw std::invalid_argument("Vulkan dispatch dimensions must be positive");
            if (throttle_percent < 1u || throttle_percent > 100u)
                throw std::invalid_argument("GPU dispatch throttle must be between 1 and 100");

            const std::uint32_t tile_size = std::max(
                1u, render_tile_size * throttle_percent / 100u);
            const std::uint32_t sample_batch_size = std::max(
                1u, render_sample_batch_size * throttle_percent / 100u);

            const std::uint32_t tile_count_x =
                (image_width + tile_size - 1u) / tile_size;
            const std::uint32_t tile_count_y =
                (image_height + tile_size - 1u) / tile_size;
            const std::uint32_t tile_workgroups_x =
                (std::min(image_width, tile_size) + 7u) / 8u;
            const std::uint32_t tile_workgroups_y =
                (std::min(image_height, tile_size) + 7u) / 8u;
            if (tile_workgroups_x > properties.limits.maxComputeWorkGroupCount[0] ||
                tile_workgroups_y > properties.limits.maxComputeWorkGroupCount[1]) {
                throw std::runtime_error(
                    "GPU tile dimensions exceed Vulkan compute workgroup-count limits");
            }

            const std::uint32_t total_samples =
                camera.metadata[2] * camera.metadata[2];
            const std::uint32_t batch_count = render_mode
                ? (total_samples + sample_batch_size - 1u) /
                      sample_batch_size
                : 1u;
            const std::uint64_t total_dispatches =
                static_cast<std::uint64_t>(tile_count_x) * tile_count_y * batch_count;
            std::uint64_t completed_dispatches = 0;
            std::uint32_t last_progress = 0;
            const auto progress_start = std::chrono::steady_clock::now();

            VkCommandBufferAllocateInfo allocation{};
            allocation.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
            allocation.commandPool = command_pool;
            allocation.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
            allocation.commandBufferCount = 1;
            VkCommandBuffer command = VK_NULL_HANDLE;
            require_vk(vkAllocateCommandBuffers(device, &allocation, &command),
                       "vkAllocateCommandBuffers");

            VkFenceCreateInfo fence_info{};
            fence_info.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
            require_vk(vkCreateFence(device, &fence_info, nullptr, &dispatch_fence),
                       "vkCreateFence");
            bool command_submitted = false;

            for (std::uint32_t tile_y = 0; tile_y < image_height;
                 tile_y += tile_size) {
                const std::uint32_t tile_height =
                    std::min(tile_size, image_height - tile_y);
                for (std::uint32_t tile_x = 0; tile_x < image_width;
                     tile_x += tile_size) {
                    const std::uint32_t tile_width =
                        std::min(tile_size, image_width - tile_x);
                    if (render_mode) {
                        const std::size_t tile_pixel_count =
                            static_cast<std::size_t>(tile_width) * tile_height;
                        std::memset(buffers[3].mapped, 0,
                                    tile_pixel_count * sizeof(gpu_vec4));
                    }

                    for (std::uint32_t sample_start = 0;
                         sample_start < (render_mode ? total_samples : 1u);
                         sample_start += render_mode
                             ? sample_batch_size : 1u) {
                        const std::uint32_t sample_count = render_mode
                            ? std::min(sample_batch_size,
                                       total_samples - sample_start)
                            : 0u;
                        if (command_submitted) {
                            require_vk(vkResetFences(device, 1, &dispatch_fence),
                                       "vkResetFences");
                            require_vk(vkResetCommandBuffer(command, 0),
                                       "vkResetCommandBuffer");
                        }

                        VkCommandBufferBeginInfo begin{};
                        begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                        require_vk(vkBeginCommandBuffer(command, &begin),
                                   "vkBeginCommandBuffer");
                        vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
                        vkCmdBindDescriptorSets(
                            command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout,
                            0, 1, &descriptor_set, 0, nullptr);

                        const dispatch_parameters parameters{
                            tile_x, tile_y, tile_width, tile_height,
                            sample_start, sample_count
                        };
                        vkCmdPushConstants(
                            command, pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                            0, sizeof(parameters), &parameters);
                        vkCmdDispatch(command, (tile_width + 7u) / 8u,
                                      (tile_height + 7u) / 8u, 1);

                        VkMemoryBarrier memory_barrier{};
                        memory_barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
                        memory_barrier.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
                        memory_barrier.dstAccessMask =
                            VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
                            VK_ACCESS_HOST_READ_BIT;
                        vkCmdPipelineBarrier(
                            command, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                                VK_PIPELINE_STAGE_HOST_BIT,
                            0, 1, &memory_barrier, 0, nullptr, 0, nullptr);
                        require_vk(vkEndCommandBuffer(command), "vkEndCommandBuffer");

                        VkSubmitInfo submit{};
                        submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
                        submit.commandBufferCount = 1;
                        submit.pCommandBuffers = &command;
                        require_vk(vkQueueSubmit(queue, 1, &submit, dispatch_fence),
                                   "vkQueueSubmit");
                        command_submitted = true;
                        const VkResult wait_result =
                            vkWaitForFences(device, 1, &dispatch_fence, VK_TRUE,
                                            std::numeric_limits<std::uint64_t>::max());
                        if (wait_result != VK_SUCCESS) {
                            throw std::runtime_error(
                                "GPU dispatch failed at tile (" +
                                std::to_string(tile_x) + ", " +
                                std::to_string(tile_y) + "), sample range [" +
                                std::to_string(sample_start) + ", " +
                                std::to_string(sample_start + sample_count) +
                                "): vkWaitForFences returned VkResult " +
                                std::to_string(static_cast<int>(wait_result)));
                        }
                        ++completed_dispatches;

                        if (render_mode) {
                            const std::uint32_t progress = static_cast<std::uint32_t>(
                                completed_dispatches * 100u / total_dispatches);
                            if (progress != last_progress && progress < 100u) {
                                const double elapsed =
                                    std::chrono::duration<double>(
                                        std::chrono::steady_clock::now() -
                                        progress_start).count();
                                std::cout << "\rGPU render: " << progress
                                          << "% (" << elapsed << " s)" << std::flush;
                                last_progress = progress;
                            }
                        }
                    }

                    if (render_mode) {
                        const gpu_vec4* tile_pixels = pixels();
                        for (std::uint32_t local_y = 0;
                             local_y < tile_height; ++local_y) {
                            for (std::uint32_t local_x = 0;
                                 local_x < tile_width; ++local_x) {
                                const std::size_t tile_index =
                                    static_cast<std::size_t>(local_y) * tile_width +
                                    local_x;
                                const std::size_t image_index =
                                    static_cast<std::size_t>(tile_y + local_y) *
                                    image_width + tile_x + local_x;
                                image_pixels[image_index] = {
                                    static_cast<float>(tile_pixels[tile_index].x),
                                    static_cast<float>(tile_pixels[tile_index].y),
                                    static_cast<float>(tile_pixels[tile_index].z),
                                    1.0f
                                };
                            }
                        }
                    }
                }
            }

            if (render_mode) {
                const double elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - progress_start).count();
                std::cout << "\rGPU render: 100% (" << elapsed << " s)\n";
            }
        }

        void destroy() {
            if (device != VK_NULL_HANDLE) {
                if (pipeline != VK_NULL_HANDLE)
                    vkDestroyPipeline(device, pipeline, nullptr);
                if (dispatch_fence != VK_NULL_HANDLE)
                    vkDestroyFence(device, dispatch_fence, nullptr);
                if (pipeline_layout != VK_NULL_HANDLE)
                    vkDestroyPipelineLayout(device, pipeline_layout, nullptr);
                if (descriptor_pool != VK_NULL_HANDLE)
                    vkDestroyDescriptorPool(device, descriptor_pool, nullptr);
                if (descriptor_layout != VK_NULL_HANDLE)
                    vkDestroyDescriptorSetLayout(device, descriptor_layout, nullptr);
                for (gpu_buffer& buffer : buffers) {
                    if (buffer.mapped != nullptr)
                        vkUnmapMemory(device, buffer.memory);
                    if (buffer.buffer != VK_NULL_HANDLE)
                        vkDestroyBuffer(device, buffer.buffer, nullptr);
                    if (buffer.memory != VK_NULL_HANDLE)
                        vkFreeMemory(device, buffer.memory, nullptr);
                }
                if (command_pool != VK_NULL_HANDLE)
                    vkDestroyCommandPool(device, command_pool, nullptr);
                vkDestroyDevice(device, nullptr);
            }
            if (instance != VK_NULL_HANDLE)
                vkDestroyInstance(instance, nullptr);
        }
    };

    gpu_vec4 to_gpu_vec4(const vec3& value) {
        return {value.x(), value.y(), value.z(), 0.0};
    }

    gpu_camera make_gpu_camera(const camera& cam, const gpu_scene& scene) {
        if (cam.image_width <= 0 || !std::isfinite(cam.aspect_ratio) ||
            cam.aspect_ratio <= 0.0 ||
            cam.samples_per_pixel <= 0 || cam.max_depth <= 0) {
            throw std::invalid_argument(
                "GPU rendering requires positive image width, aspect ratio, samples, and depth");
        }

        const double image_height_value = cam.image_width / cam.aspect_ratio;
        if (!std::isfinite(image_height_value) ||
            image_height_value > std::numeric_limits<int>::max()) {
            throw std::invalid_argument("GPU image height is outside the supported range");
        }
        const int image_height =
            std::max(1, static_cast<int>(image_height_value));
        const int sqrt_samples = static_cast<int>(std::sqrt(cam.samples_per_pixel));
        if (sqrt_samples <= 0)
            throw std::invalid_argument("GPU rendering requires at least one sample");
        if (sqrt_samples * sqrt_samples != cam.samples_per_pixel)
            throw std::invalid_argument("GPU samples per pixel must be a perfect square");

        gpu_camera result{};
        result.metadata[0] = static_cast<std::uint32_t>(cam.image_width);
        result.metadata[1] = static_cast<std::uint32_t>(image_height);
        result.metadata[2] = static_cast<std::uint32_t>(sqrt_samples);
        result.metadata[3] = static_cast<std::uint32_t>(cam.max_depth);
        const std::uint64_t seed = current_random_seed();
        result.metadata[4] = static_cast<std::uint32_t>(seed);
        result.metadata[5] = static_cast<std::uint32_t>(seed >> 32u);
        result.metadata[6] = cam.gr_mode && cam.bh != nullptr ? 1u : 0u;
        result.metadata[7] = cam.defocus_angle > 0.0 ? 1u : 0u;
        result.metadata[8] = scene.world_primitive_count;
        result.metadata[9] = static_cast<std::uint32_t>(scene.light_primitive_indices.size());
        result.metadata[10] = static_cast<std::uint32_t>(scene.materials.size());
        result.metadata[11] = static_cast<std::uint32_t>(scene.textures.size());
        result.metadata[12] = static_cast<std::uint32_t>(scene.noise_gradients.size());
        result.metadata[13] = static_cast<std::uint32_t>(scene.noise_permutations.size());
        result.metadata[14] = static_cast<std::uint32_t>(scene.image_pixels.size());
        result.metadata[15] = static_cast<std::uint32_t>(scene.primitives.size());

        const point3 center = cam.lookfrom;
        const double theta = degrees_to_radians(cam.vfov);
        const double viewport_height = 2.0 * std::tan(theta / 2.0) * cam.focus_dist;
        const double viewport_width = viewport_height *
            (static_cast<double>(cam.image_width) / image_height);
        const vec3 w = unit_vector(cam.lookfrom - cam.lookat);
        const vec3 u = unit_vector(cross(cam.vup, w));
        const vec3 v = cross(w, u);
        const vec3 viewport_u = viewport_width * u;
        const vec3 viewport_v = viewport_height * -v;
        const vec3 pixel_delta_u = viewport_u / cam.image_width;
        const vec3 pixel_delta_v = viewport_v / image_height;
        const point3 pixel00 = center - cam.focus_dist * w -
                               viewport_u / 2.0 - viewport_v / 2.0 +
                               0.5 * (pixel_delta_u + pixel_delta_v);
        const double defocus_radius =
            cam.focus_dist * std::tan(degrees_to_radians(cam.defocus_angle / 2.0));

        result.center = to_gpu_vec4(center);
        result.pixel00 = to_gpu_vec4(pixel00);
        result.pixel_delta_u = to_gpu_vec4(pixel_delta_u);
        result.pixel_delta_v = to_gpu_vec4(pixel_delta_v);
        result.defocus_u = to_gpu_vec4(u * defocus_radius);
        result.defocus_v = to_gpu_vec4(v * defocus_radius);
        result.background = to_gpu_vec4(cam.background);
        if (cam.bh != nullptr) {
            result.black_hole.center = to_gpu_vec4(cam.bh->getCenter());
            result.black_hole.parameters = {
                cam.bh->getMass(), cam.bh->rs(), cam.bh->getRadius(), 0.0
            };
        }
        return result;
    }
}

void render_gpu(const camera& cam,
                const hittable_list& world,
                const hittable_list& lights,
                const std::string& output_name,
                std::string* device_name,
                int throttle_percent) {
    if (output_name.empty())
        throw std::invalid_argument("GPU output name cannot be empty");

    const gpu_scene scene = flatten_gpu_scene(world, lights);
    const gpu_camera gpu_cam = make_gpu_camera(cam, scene);
    const std::size_t width = gpu_cam.metadata[0];
    const std::size_t height = gpu_cam.metadata[1];
    if (height != 0 &&
        width > std::numeric_limits<std::size_t>::max() / height) {
        throw std::runtime_error("GPU image dimensions overflow host address space");
    }
    const std::size_t pixel_count = width * height;
    if (pixel_count >
        std::numeric_limits<std::size_t>::max() / sizeof(gpu_render_pixel)) {
        throw std::runtime_error("GPU host image buffer size overflow");
    }

    const auto start = std::chrono::steady_clock::now();
    vulkan_renderer renderer;
    if (throttle_percent < 1 || throttle_percent > 100)
        throw std::invalid_argument("GPU dispatch throttle must be between 1 and 100");
    renderer.initialize(scene, gpu_cam, pixel_count, {}, true,
                        static_cast<std::uint32_t>(throttle_percent));
    if (device_name)
        *device_name = renderer.device_name();
    const auto elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    std::cout << "Rendered on Vulkan device " << renderer.device_name()
              << " in " << elapsed << " seconds.\n";

    std::ofstream ppm(output_name + ".ppm");
    if (!ppm)
        throw std::runtime_error("Could not open GPU image output: " + output_name + ".ppm");
    ppm << "P3\n" << gpu_cam.metadata[0] << ' ' << gpu_cam.metadata[1] << "\n255\n";
    const std::vector<gpu_render_pixel>& pixels = renderer.rendered_pixels();
    for (std::uint32_t y = 0; y < gpu_cam.metadata[1]; ++y) {
        for (std::uint32_t x = 0; x < gpu_cam.metadata[0]; ++x) {
            const gpu_render_pixel& pixel = pixels[static_cast<std::size_t>(y) *
                                                   gpu_cam.metadata[0] + x];
            write_color_checked(ppm, color(pixel.r, pixel.g, pixel.b),
                                static_cast<int>(x), static_cast<int>(y),
                                output_name.c_str());
        }
    }
    ppm.close();
    if (!ppm)
        throw std::runtime_error("Failed to finish GPU image output: " + output_name + ".ppm");
    convertppm(output_name);
}

std::vector<gpu_geodesic_result> trace_gpu_geodesics(
    const black_hole& black_hole, const std::vector<ray>& rays) {
    if (rays.empty())
        throw std::invalid_argument("GPU geodesic validation requires at least one ray");
    if (rays.size() > std::numeric_limits<std::uint32_t>::max() / 3u)
        throw std::invalid_argument("GPU geodesic validation ray count is too large");

    std::vector<gpu_ray> input_rays;
    input_rays.reserve(rays.size());
    for (const ray& input : rays) {
        input_rays.push_back({
            to_gpu_vec4(input.origin()), to_gpu_vec4(input.direction()), input.time(), {0, 0, 0}
        });
    }

    gpu_camera gpu_cam{};
    gpu_cam.metadata[0] = static_cast<std::uint32_t>(rays.size());
    gpu_cam.metadata[1] = 1u;
    gpu_cam.metadata[2] = 1u;
    gpu_cam.metadata[3] = 1u;
    const std::uint64_t seed = current_random_seed();
    gpu_cam.metadata[4] = static_cast<std::uint32_t>(seed);
    gpu_cam.metadata[5] = static_cast<std::uint32_t>(seed >> 32u);
    gpu_cam.metadata[15] = std::numeric_limits<std::uint32_t>::max();
    gpu_cam.black_hole.center = to_gpu_vec4(black_hole.getCenter());
    gpu_cam.black_hole.parameters = {
        black_hole.getMass(), black_hole.rs(), black_hole.getRadius(), 0.0
    };

    const gpu_scene scene{};
    vulkan_renderer renderer;
    renderer.initialize(scene, gpu_cam, rays.size() * 3u, input_rays, false);
    const gpu_vec4* output = renderer.pixels();

    std::vector<gpu_geodesic_result> results;
    results.reserve(rays.size());
    for (std::size_t index = 0; index < rays.size(); ++index) {
        const gpu_vec4& state = output[index * 3u];
        const gpu_vec4& origin = output[index * 3u + 1u];
        const gpu_vec4& direction = output[index * 3u + 2u];
        results.push_back({
            state.x != 0.0,
            static_cast<std::uint32_t>(state.y),
            {origin.x, origin.y, origin.z},
            {direction.x, direction.y, direction.z}
        });
    }
    return results;
}

std::vector<gpu_scene_hit_result> trace_gpu_scene_hits(
    const hittable_list& world, const hittable_list& lights,
    const std::vector<ray>& rays) {
    if (rays.empty())
        throw std::invalid_argument("GPU BVH validation requires at least one ray");
    if (rays.size() > std::numeric_limits<std::uint32_t>::max() / 2u)
        throw std::invalid_argument("GPU BVH validation ray count is too large");

    const gpu_scene scene = flatten_gpu_scene(world, lights);
    std::vector<gpu_ray> input_rays;
    input_rays.reserve(rays.size());
    for (const ray& input : rays) {
        input_rays.push_back({
            to_gpu_vec4(input.origin()), to_gpu_vec4(input.direction()), input.time(), {0, 0, 0}
        });
    }

    gpu_camera gpu_cam{};
    gpu_cam.metadata[0] = static_cast<std::uint32_t>(rays.size());
    gpu_cam.metadata[1] = 1u;
    gpu_cam.metadata[2] = 1u;
    gpu_cam.metadata[3] = 1u;
    const std::uint64_t seed = current_random_seed();
    gpu_cam.metadata[4] = static_cast<std::uint32_t>(seed);
    gpu_cam.metadata[5] = static_cast<std::uint32_t>(seed >> 32u);
    gpu_cam.metadata[8] = scene.world_primitive_count;
    gpu_cam.metadata[9] = static_cast<std::uint32_t>(scene.light_primitive_indices.size());
    gpu_cam.metadata[10] = static_cast<std::uint32_t>(scene.materials.size());
    gpu_cam.metadata[15] = std::numeric_limits<std::uint32_t>::max() - 1u;

    vulkan_renderer renderer;
    renderer.initialize(scene, gpu_cam, rays.size() * 2u, input_rays, false);
    const gpu_vec4* output = renderer.pixels();

    std::vector<gpu_scene_hit_result> results;
    results.reserve(rays.size());
    for (std::size_t index = 0; index < rays.size(); ++index) {
        const gpu_vec4& state = output[index * 2u];
        const gpu_vec4& normal = output[index * 2u + 1u];
        const bool found = state.w != 0.0;
        results.push_back({
            found,
            found ? static_cast<std::uint32_t>(state.y) : 0u,
            found && state.z != 0.0,
            state.x,
            {normal.x, normal.y, normal.z}
        });
    }
    return results;
}

std::vector<gpu_pdf_test_result> evaluate_gpu_mixture_pdfs(
    const hittable_list& world, const hittable_list& lights,
    const std::vector<ray>& rays, const vec3& normal) {
    if (rays.empty())
        throw std::invalid_argument("GPU PDF validation requires at least one ray");
    if (rays.size() > std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("GPU PDF validation ray count is too large");

    const gpu_scene scene = flatten_gpu_scene(world, lights);
    std::vector<gpu_ray> input_rays;
    input_rays.reserve(rays.size());
    for (const ray& input : rays) {
        input_rays.push_back({
            to_gpu_vec4(input.origin()), to_gpu_vec4(input.direction()), input.time(), {0, 0, 0}
        });
    }

    gpu_camera gpu_cam{};
    gpu_cam.metadata[0] = static_cast<std::uint32_t>(rays.size());
    gpu_cam.metadata[1] = 1u;
    gpu_cam.metadata[2] = 1u;
    gpu_cam.metadata[3] = 1u;
    gpu_cam.metadata[7] = std::numeric_limits<std::uint32_t>::max() - 2u;
    gpu_cam.metadata[8] = scene.world_primitive_count;
    gpu_cam.metadata[9] = static_cast<std::uint32_t>(scene.light_primitive_indices.size());
    gpu_cam.metadata[10] = static_cast<std::uint32_t>(scene.materials.size());
    gpu_cam.metadata[15] = static_cast<std::uint32_t>(scene.primitives.size());
    gpu_cam.center = to_gpu_vec4(normal);

    vulkan_renderer renderer;
    renderer.initialize(scene, gpu_cam, rays.size(), input_rays, false);
    const gpu_vec4* output = renderer.pixels();

    std::vector<gpu_pdf_test_result> results;
    results.reserve(rays.size());
    for (std::size_t index = 0; index < rays.size(); ++index) {
        results.push_back({output[index].x, output[index].y, output[index].z});
    }
    return results;
}
