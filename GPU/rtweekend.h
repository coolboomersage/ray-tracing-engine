#ifndef RTWEEKEND_H
#define RTWEEKEND_H

#include <cmath>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <type_traits>


// C++ Std Usings

using std::make_shared;
using std::shared_ptr;

// Constants

const double infinity = std::numeric_limits<double>::infinity();
const double pi = 3.1415926535897932385;

struct gpu_rng_state {
    std::uint32_t key;
    std::uint32_t counter;
};

static_assert(std::is_standard_layout<gpu_rng_state>::value,
              "RNG state must have a stable GPU data layout");
static_assert(std::is_trivially_copyable<gpu_rng_state>::value,
              "RNG state must be safe to copy to a GPU buffer");
static_assert(sizeof(gpu_rng_state) == 2 * sizeof(std::uint32_t),
              "RNG state must contain only its key and counter");

inline std::uint32_t pcg_hash(std::uint32_t input) {
    const std::uint32_t state = input * 747796405u + 2891336453u;
    const std::uint32_t word =
        ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

inline std::uint32_t fold_seed(std::uint64_t seed) {
    const auto low = static_cast<std::uint32_t>(seed);
    const auto high = static_cast<std::uint32_t>(seed >> 32u);
    return pcg_hash(low ^ pcg_hash(high));
}

inline gpu_rng_state make_sample_rng_state(std::uint64_t seed,
                                           std::uint32_t pixel_x,
                                           std::uint32_t pixel_y,
                                           std::uint32_t sample_index) {
    std::uint32_t key = fold_seed(seed);
    key = pcg_hash(key ^ pcg_hash(pixel_x + 0x9e3779b9u));
    key = pcg_hash(key ^ pcg_hash(pixel_y + 0x85ebca6bu));
    key = pcg_hash(key ^ pcg_hash(sample_index + 0xc2b2ae35u));
    return {key, 0};
}

inline std::uint32_t next_random_u32(gpu_rng_state& state) {
    const std::uint32_t counter = state.counter++;
    return pcg_hash(state.key + counter * 0x9e3779b9u);
}

inline double random_double(gpu_rng_state& state) {
    return static_cast<double>(next_random_u32(state)) * (1.0 / 4294967296.0);
}

inline double random_double_for_stream(const gpu_rng_state& state,
                                      std::uint32_t stream_id) {
    const std::uint32_t stream_counter =
        state.counter + stream_id * 0x9e3779b9u;
    const std::uint32_t value =
        pcg_hash(state.key ^ pcg_hash(stream_counter));
    return static_cast<double>(value) * (1.0 / 4294967296.0);
}

inline double random_double(double min, double max, gpu_rng_state& state) {
    return min + (max - min) * random_double(state);
}

inline std::atomic<std::uint64_t>& random_seed_storage() {
    static std::atomic<std::uint64_t> seed{static_cast<std::uint64_t>(
        std::chrono::system_clock::now().time_since_epoch().count())};
    return seed;
}

inline void seed_random(std::uint64_t seed) {
    random_seed_storage().store(seed, std::memory_order_relaxed);
}

inline std::uint64_t current_random_seed() {
    return random_seed_storage().load(std::memory_order_relaxed);
}

inline std::uint64_t seed_random_from_system_clock() {
    const auto seed = static_cast<std::uint64_t>(
        std::chrono::system_clock::now().time_since_epoch().count());
    seed_random(seed);
    return seed;
}

inline gpu_rng_state& thread_random_state() {
    static std::atomic<std::uint32_t> next_thread_id{0};
    thread_local gpu_rng_state state = make_sample_rng_state(
        current_random_seed(), 0, 0, next_thread_id.fetch_add(1, std::memory_order_relaxed));
    return state;
}

inline void seed_random_for_sample(std::uint32_t pixel_x,
                                   std::uint32_t pixel_y,
                                   std::uint32_t sample_index) {
    thread_random_state() =
        make_sample_rng_state(current_random_seed(), pixel_x, pixel_y, sample_index);
}

// Utility Functions

inline double degrees_to_radians(double degrees) {
    return degrees * pi / 180.0;
}

inline double random_double() {
    return random_double(thread_random_state());
}

inline double random_double(double min, double max) {
    // Returns a random real in [min,max).
    return min + (max-min)*random_double();
}

inline int random_int(int min, int max, gpu_rng_state& state) {
    return int(random_double(double(min), double(max) + 1.0, state));
}

inline int random_int(int min, int max) {
    // Returns a random integer in [min,max].
    return int(random_double(min, max+1));
}

// Common Headers

#include "color.h"
#include "interval.h"
#include "ray.h"
#include "vec3.h"

#endif