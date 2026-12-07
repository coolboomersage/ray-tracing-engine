cmake_minimum_required(VERSION 3.24)

project(ray_tracing_engine LANGUAGES C CXX)

include(CTest)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_VULKAN_GPU "Build the Vulkan GPU backend" ON)
if(BUILD_VULKAN_GPU)
    find_package(Vulkan REQUIRED)
    find_program(GLSLC_EXECUTABLE
        NAMES glslc
        HINTS "$ENV{VULKAN_SDK}/Bin"
        REQUIRED
    )
endif()

if(MINGW)
    get_filename_component(MINGW_RUNTIME_DIR "${CMAKE_CXX_COMPILER}" DIRECTORY)
    function(copy_mingw_runtime target)
        foreach(runtime_dll libstdc++-6.dll libgcc_s_seh-1.dll libwinpthread-1.dll)
            if(EXISTS "${MINGW_RUNTIME_DIR}/${runtime_dll}")
                add_custom_command(TARGET ${target} POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different
                            "${MINGW_RUNTIME_DIR}/${runtime_dll}"
                            "$<TARGET_FILE_DIR:${target}>"
                    VERBATIM
                )
            endif()
        endforeach()
    endfunction()
endif()

set(BUILD_LIST core,imgcodecs CACHE STRING "OpenCV modules required by this project")
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_PERF_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_opencv_apps OFF CACHE BOOL "" FORCE)
set(BUILD_opencv_python_bindings_generator OFF CACHE BOOL "" FORCE)
set(BUILD_JAVA OFF CACHE BOOL "" FORCE)
set(WITH_OPENEXR OFF CACHE BOOL "" FORCE)

set(ASSIMP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_ASSIMP_TOOLS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(ASSIMP_INSTALL OFF CACHE BOOL "" FORCE)
set(ASSIMP_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)

add_subdirectory(external/opencv-5.0.0 external/opencv-build EXCLUDE_FROM_ALL)
add_subdirectory(external/assimp-6.0.5 external/assimp-build EXCLUDE_FROM_ALL)

file(GLOB RAY_TRACING_SCENE_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/scenes/*.cpp"
)
# Compile scene files into one backend translation unit to avoid duplicate header definitions.
set(RAY_TRACING_SCENE_INCLUDES "")
foreach(scene_source IN LISTS RAY_TRACING_SCENE_SOURCES)
    file(TO_CMAKE_PATH "${scene_source}" scene_include_path)
    string(APPEND RAY_TRACING_SCENE_INCLUDES
        "#include \"${scene_include_path}\"\n"
    )
endforeach()
file(WRITE "${CMAKE_BINARY_DIR}/generated_scene_sources.h"
    "${RAY_TRACING_SCENE_INCLUDES}"
)

# Keep the backend implementations in separate DLLs to isolate their duplicate header symbols.
add_library(cpu_backend SHARED backend.cpp scene_registry.cpp)
target_compile_definitions(cpu_backend PRIVATE
    BACKEND_ENTRYPOINT=run_cpu
)
set_target_properties(cpu_backend PROPERTIES
    PREFIX ""
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
)
target_include_directories(cpu_backend PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/CPU
    ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
    ${CMAKE_BINARY_DIR}
)

target_link_libraries(cpu_backend PRIVATE
    opencv_core
    opencv_imgcodecs
    assimp::assimp
)
if(MINGW)
    copy_mingw_runtime(cpu_backend)
endif()

if(BUILD_VULKAN_GPU)
    set(GPU_RNG_SMOKE_SPV ${CMAKE_BINARY_DIR}/bin/gpu_rng_smoke.comp.spv)
    set(GPU_SCENE_SMOKE_SPV ${CMAKE_BINARY_DIR}/bin/gpu_scene_smoke.comp.spv)
    set(GPU_RENDER_SPV ${CMAKE_BINARY_DIR}/bin/gpu_render.comp.spv)
    add_custom_command(
        OUTPUT ${GPU_RNG_SMOKE_SPV}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/bin
        COMMAND ${GLSLC_EXECUTABLE} --target-env=vulkan1.2
                ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/rng_smoke.comp
                -o ${GPU_RNG_SMOKE_SPV}
        DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/rng_smoke.comp
        VERBATIM
    )
    add_custom_command(
        OUTPUT ${GPU_SCENE_SMOKE_SPV}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/bin
        COMMAND ${GLSLC_EXECUTABLE} --target-env=vulkan1.2
                -I${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders
                ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/scene_smoke.comp
                -o ${GPU_SCENE_SMOKE_SPV}
        DEPENDS
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/scene_smoke.comp
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_scene.glsl
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_textures.glsl
        VERBATIM
    )
    add_custom_command(
        OUTPUT ${GPU_RENDER_SPV}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/bin
        COMMAND ${GLSLC_EXECUTABLE} --target-env=vulkan1.2
                -I${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders
                ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_render.comp
                -o ${GPU_RENDER_SPV}
        DEPENDS
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_render.comp
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_scene.glsl
            ${CMAKE_CURRENT_SOURCE_DIR}/GPU/shaders/gpu_textures.glsl
        VERBATIM
    )
    add_custom_target(gpu_shaders ALL DEPENDS
        ${GPU_RNG_SMOKE_SPV} ${GPU_SCENE_SMOKE_SPV} ${GPU_RENDER_SPV})

    add_library(gpu_backend SHARED
        backend.cpp
        scene_registry.cpp
        GPU/vulkan_renderer.cpp
        GPU/stb_image.cpp
    )
    target_compile_definitions(gpu_backend PRIVATE
        BACKEND_ENTRYPOINT=run_gpu
        BACKEND_GPU=1
    )
    set_target_properties(gpu_backend PROPERTIES
        PREFIX ""
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    )
    target_include_directories(gpu_backend PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/GPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
        ${CMAKE_BINARY_DIR}
    )
    target_link_libraries(gpu_backend PRIVATE
        Vulkan::Vulkan
        opencv_core
        opencv_imgcodecs
        assimp::assimp
    )
    if(MINGW)
        copy_mingw_runtime(gpu_backend)
    endif()
    add_dependencies(gpu_backend gpu_shaders)

    add_executable(gpu_render_smoke
        tests/gpu_render_smoke.cpp
        GPU/vulkan_renderer.cpp
        GPU/stb_image.cpp
    )
    target_include_directories(gpu_render_smoke PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/GPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
        ${CMAKE_BINARY_DIR}
    )
    target_link_libraries(gpu_render_smoke PRIVATE
        Vulkan::Vulkan
        opencv_core
        opencv_imgcodecs
        assimp::assimp
    )
    if(MINGW)
        copy_mingw_runtime(gpu_render_smoke)
    endif()
    add_dependencies(gpu_render_smoke gpu_shaders)
    if(BUILD_TESTING)
        add_test(NAME gpu_render_smoke COMMAND gpu_render_smoke)

        add_executable(render_parity_tests tests/render_parity_tests.cpp)
        target_compile_definitions(render_parity_tests PRIVATE
            RAY_TRACING_TEST_SCENE_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/scenes"
        )
        target_include_directories(render_parity_tests PRIVATE
            ${CMAKE_BINARY_DIR}
            ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
            ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
            ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
        )
        target_link_libraries(render_parity_tests PRIVATE
            opencv_core
            opencv_imgcodecs
        )
        add_test(NAME cpu_gpu_render_parity
            COMMAND render_parity_tests $<TARGET_FILE:ray_tracing_engine>)
    endif()

    add_executable(gpu_geodesic_tests
        tests/gpu_geodesic_tests.cpp
        GPU/vulkan_renderer.cpp
        GPU/stb_image.cpp
    )
    target_include_directories(gpu_geodesic_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/GPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
        ${CMAKE_BINARY_DIR}
    )
    target_link_libraries(gpu_geodesic_tests PRIVATE
        Vulkan::Vulkan
        opencv_core
        opencv_imgcodecs
        assimp::assimp
    )
    if(MINGW)
        copy_mingw_runtime(gpu_geodesic_tests)
    endif()
    add_dependencies(gpu_geodesic_tests gpu_shaders)
    if(BUILD_TESTING)
        add_test(NAME gpu_geodesic_parity COMMAND gpu_geodesic_tests)
    endif()

    add_executable(gpu_bvh_tests
        tests/gpu_bvh_tests.cpp
        GPU/vulkan_renderer.cpp
        GPU/stb_image.cpp
    )
    target_include_directories(gpu_bvh_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/GPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
        ${CMAKE_BINARY_DIR}
    )
    target_link_libraries(gpu_bvh_tests PRIVATE
        Vulkan::Vulkan
        opencv_core
        opencv_imgcodecs
        assimp::assimp
    )
    if(MINGW)
        copy_mingw_runtime(gpu_bvh_tests)
    endif()
    add_dependencies(gpu_bvh_tests gpu_shaders)
    if(BUILD_TESTING)
        add_test(NAME gpu_bvh_pdf_parity COMMAND gpu_bvh_tests)
    endif()
endif()

if(BUILD_TESTING)
    add_executable(gpu_scene_tests tests/gpu_scene_tests.cpp GPU/stb_image.cpp)
    target_include_directories(gpu_scene_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/GPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
    )
    target_link_libraries(gpu_scene_tests PRIVATE assimp::assimp)
    if(MINGW)
        copy_mingw_runtime(gpu_scene_tests)
    endif()
    add_test(NAME gpu_scene_serialization COMMAND gpu_scene_tests)

    add_executable(cpu_medium_tests tests/cpu_medium_tests.cpp)
    target_include_directories(cpu_medium_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/CPU
        ${CMAKE_CURRENT_SOURCE_DIR}/external/assimp-6.0.5/contrib/stb
    )
    target_link_libraries(cpu_medium_tests PRIVATE assimp::assimp)
    add_test(NAME cpu_medium_validation COMMAND cpu_medium_tests)
endif()

add_executable(ray_tracing_engine main.cpp)
target_include_directories(ray_tracing_engine PRIVATE
    ${CMAKE_BINARY_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/opencv-5.0.0/modules/imgcodecs/include
)
target_link_libraries(ray_tracing_engine PRIVATE
    opencv_core
    opencv_imgcodecs
)
if(BUILD_VULKAN_GPU)
    target_compile_definitions(ray_tracing_engine PRIVATE RAY_TRACING_GPU_AVAILABLE=1)
else()
    target_compile_definitions(ray_tracing_engine PRIVATE RAY_TRACING_GPU_AVAILABLE=0)
endif()
set_target_properties(ray_tracing_engine PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
)
if(MINGW)
    copy_mingw_runtime(ray_tracing_engine)
endif()

if(MSVC)
    target_compile_options(ray_tracing_engine PRIVATE /W4)
    target_compile_options(cpu_backend PRIVATE /W4)
    if(BUILD_VULKAN_GPU)
        target_compile_options(gpu_backend PRIVATE /W4)
    endif()
else()
    target_compile_options(ray_tracing_engine PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(cpu_backend PRIVATE -Wall -Wextra -Wpedantic)
    if(BUILD_VULKAN_GPU)
        target_compile_options(gpu_backend PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()