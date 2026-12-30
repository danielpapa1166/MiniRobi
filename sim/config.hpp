#pragma once

#include <fstream>
#include <map>
#include <stdexcept>
#include <string>

#include "plant.hpp"

namespace minirobi {

using Config = std::map<std::string, double>;

// Reads `key = value` lines; `#` starts a comment.
inline Config read_config(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("cannot open config: " + path);
    }
    Config values;
    std::string line;
    while (std::getline(in, line)) {
        line = line.substr(0, line.find('#'));
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        std::string key = line.substr(0, eq);
        key.erase(key.find_last_not_of(" \t") + 1);
        key.erase(0, key.find_first_not_of(" \t"));
        values[key] = std::stod(line.substr(eq + 1));
    }
    return values;
}

inline double get(const Config& cfg, const std::string& key) {
    const auto it = cfg.find(key);
    if (it == cfg.end()) {
        throw std::runtime_error("missing config key: " + key);
    }
    return it->second;
}

inline Params load_params(const Config& cfg) {
    Params p;
    p.wheel_mass = get(cfg, "wheel_mass");
    p.wheel_radius = get(cfg, "wheel_radius");
    p.wheel_inertia = get(cfg, "wheel_inertia");
    p.body_mass = get(cfg, "body_mass");
    p.body_com_height = get(cfg, "body_com_height");
    p.body_inertia = get(cfg, "body_inertia");
    p.gravity = get(cfg, "gravity");
    return p;
}

}  // namespace minirobi
