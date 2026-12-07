#pragma once

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

inline constexpr char default_scene_file_stem[] = "black_hole_testing";

inline std::string normalize_scene_filename(const std::string& value) {
    std::string name;
    bool previous_was_separator = true;
    for (const unsigned char character : value) {
        if (character == ' ' || character == '_') {
            if (!previous_was_separator)
                name.push_back('_');
            previous_was_separator = true;
        } else if ((character >= 'a' && character <= 'z') ||
                   (character >= 'A' && character <= 'Z') ||
                   (character >= '0' && character <= '9') ||
                   character == '-') {
            name.push_back(static_cast<char>(character));
            previous_was_separator = false;
        } else {
            throw std::invalid_argument(
                "--scene accepts only letters, numbers, spaces, underscores, and hyphens");
        }
    }
    while (!name.empty() && name.back() == '_')
        name.pop_back();
    if (name.empty())
        throw std::invalid_argument("--scene requires a valid scene name");
    return name;
}

class black_hole;
class camera;
class hittable_list;

using scene_setup = void (*)(camera&, hittable_list&, hittable_list&,
                             std::shared_ptr<black_hole>&);
using scene_finalize = void (*)(camera&, hittable_list&,
                                const std::shared_ptr<black_hole>&);

struct scene_definition {
    std::string name;
    scene_setup setup;
    scene_finalize finalize;
};

class scene_registration {
public:
    scene_registration(const char* name, scene_setup setup,
                       scene_finalize finalize = nullptr);
};

const std::vector<scene_definition>& registered_scenes();
