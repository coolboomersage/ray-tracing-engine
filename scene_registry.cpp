#include "scene.h"

namespace {
    std::vector<scene_definition>& mutable_scene_registry() {
        static std::vector<scene_definition> scenes;
        return scenes;
    }
}

scene_registration::scene_registration(const char* name, scene_setup setup,
                                       scene_finalize finalize) {
    mutable_scene_registry().push_back({name, setup, finalize});
}

const std::vector<scene_definition>& registered_scenes() {
    return mutable_scene_registry();
}
