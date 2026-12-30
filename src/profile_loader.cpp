#include "profile_loader.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace ice {
namespace {

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

bool parse_float(const std::string& s, float& out) {
    std::string t = trim(s);
    if (t.empty()) return false;
    try {
        std::istringstream iss(t);
        iss.imbue(std::locale::classic());
        float v = 0.0f;
        if (iss >> v) { out = v; return true; }
    } catch (...) {}
    return false;
}

bool parse_bool(const std::string& s, bool& out) {
    std::string t = to_lower(trim(s));
    if (t == "1" || t == "true" || t == "yes" || t == "on")  { out = true;  return true; }
    if (t == "0" || t == "false" || t == "no" || t == "off") { out = false; return true; }
    return false;
}

std::string basename_of(const std::string& path) {
    size_t pos = path.find_last_of("/\\");
    return (pos == std::string::npos) ? path : path.substr(pos + 1);
}

void merge_ini_file(const std::string& path, AircraftProfile& prof) {
    std::ifstream in(path);
    if (!in.is_open()) return;
    prof.loaded_any = true;
    prof.applied_files.push_back(basename_of(path));

    std::string line;
    while (std::getline(in, line)) {
        // Strip comments starting with # or ;
        size_t hash = line.find('#');
        size_t semi = line.find(';');
        size_t cpos = (std::min)(hash, semi);
        if (cpos != std::string::npos) line = line.substr(0, cpos);

        line = trim(line);
        if (line.empty() || line.front() == '[') continue;

        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = to_lower(trim(line.substr(0, eq)));
        std::string val = trim(line.substr(eq + 1));
        if (val.empty()) continue;

        if (key == "offset_mm") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.offset_mm = v; prof.has_offset_mm = true; }
        } else if (key == "tile_scale") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.tile_scale = v; prof.has_tile_scale = true; }
        } else if (key == "ground_tile_scale") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.ground_tile = v; prof.has_ground_tile = true; }
        } else if (key == "windward_min") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.windward_min = v; prof.has_windward_min = true; }
        } else if (key == "ground_up_min") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.ground_up_min = v; prof.has_ground_up_min = true; }
        } else if (key == "curvature_boost") {
            float v = 0.0f;
            if (parse_float(val, v)) { prof.curvature_boost = v; prof.has_curvature_boost = true; }
        } else if (key == "ice_scale") {
            float v = 0.0f;
            if (parse_float(val, v) && v > 0.0f) { prof.ice_scale = v; prof.has_ice_scale = true; }
        } else if (key == "enable_glass_ice") {
            bool b = true;
            if (parse_bool(val, b)) { prof.enable_glass = b; prof.has_enable_glass = true; }
        } else if (key == "glass_double_sided") {
            bool b = false;
            if (parse_bool(val, b)) { prof.glass_double = b; prof.has_glass_double = true; }
        } else if (key == "engine") {
            std::string tval = val;
            std::replace(tval.begin(), tval.end(), ',', ' ');
            std::istringstream iss(tval);
            iss.imbue(std::locale::classic());
            EngineNacelle en;
            if (iss >> en.x >> en.y >> en.z >> en.radius && en.radius > 0.05f) {
                prof.engines.push_back(en);
            }
        } else if (key == "probe_pos") {
            std::string t = val;
            std::replace(t.begin(), t.end(), ',', ' ');
            std::istringstream iss(t);
            iss.imbue(std::locale::classic());
            float px = 0.0f, py = 0.0f, pz = 0.0f;
            if (iss >> px >> py >> pz) {
                prof.probe_x_m = px; prof.probe_y_m = py; prof.probe_z_m = pz;
                prof.has_probe_pos = true;
            }
        } else if (key == "nudge_default") {
            size_t comma = val.find(',');
            if (comma != std::string::npos) {
                float y_cm = 0.0f, z_cm = 0.0f;
                if (parse_float(val.substr(0, comma), y_cm) && parse_float(val.substr(comma + 1), z_cm)) {
                    prof.nudge_y_m = y_cm / 100.0f;
                    prof.nudge_z_m = z_cm / 100.0f;
                    prof.has_nudge_default = true;
                }
            }
        } else if (key == "wing_heat_dataref") {
            prof.wing_heat_dataref = val;
        } else if (key == "inlet_heat_dataref") {
            prof.inlet_heat_dataref = val;
        } else if (key == "window_heat_dataref") {
            prof.window_heat_dataref = val;
        } else if (key == "include_obj") {
            prof.include_obj.push_back(to_lower(val));
        } else if (key == "exclude_obj") {
            prof.exclude_obj.push_back(to_lower(val));
        }
    }
}

} // namespace

bool glob_match_ci(const std::string& pattern, const std::string& text) {
    const std::string p = to_lower(pattern);
    const std::string t = to_lower(text);
    size_t pi = 0, ti = 0;
    size_t star = std::string::npos, match = 0;
    while (ti < t.size()) {
        if (pi < p.size() && (p[pi] == '?' || p[pi] == t[ti])) {
            ++pi; ++ti;
        } else if (pi < p.size() && p[pi] == '*') {
            star = pi++;
            match = ti;
        } else if (star != std::string::npos) {
            pi = star + 1;
            ti = ++match;
        } else {
            return false;
        }
    }
    while (pi < p.size() && p[pi] == '*') ++pi;
    return pi == p.size();
}

bool AircraftProfile::allows_obj(const std::string& basename) const {
    const std::string base = basename_of(basename);
    for (const auto& pat : exclude_obj) {
        if (glob_match_ci(pat, base)) return false;
    }
    if (!include_obj.empty()) {
        for (const auto& pat : include_obj) {
            if (glob_match_ci(pat, base)) return true;
        }
        return false;
    }
    return true;
}

AircraftProfile load_aircraft_profile(const std::string& profiles_dir,
                                      const std::string& aircraft_id,
                                      const std::string& acf_path) {
    AircraftProfile prof;
    if (profiles_dir.empty()) return prof;

    std::error_code ec;
    if (!std::filesystem::exists(profiles_dir, ec) || !std::filesystem::is_directory(profiles_dir, ec)) {
        return prof;
    }

    auto try_load = [&](const std::string& filename) {
        std::filesystem::path p = std::filesystem::path(profiles_dir) / filename;
        std::error_code fec;
        if (std::filesystem::exists(p, fec) && std::filesystem::is_regular_file(p, fec)) {
            merge_ini_file(p.string(), prof);
        }
    };

    // 1. Global defaults
    try_load("defaults.ini");

    // 2. Family profiles
    const std::string id_lo   = to_lower(aircraft_id);
    const std::string path_lo = to_lower(acf_path);
    const bool is_toliss =
        path_lo.find("toliss") != std::string::npos ||
        id_lo.find("a319") != std::string::npos ||
        id_lo.find("a320") != std::string::npos ||
        id_lo.find("a321") != std::string::npos ||
        id_lo.find("a339") != std::string::npos ||
        id_lo.find("a346") != std::string::npos;
    if (is_toliss) {
        try_load("toliss_airbus.ini");
    }
    const bool is_b738 =
        id_lo.find("b738") != std::string::npos ||
        id_lo.find("737-800") != std::string::npos ||
        path_lo.find("b737-800") != std::string::npos;
    if (is_b738) {
        try_load("b738.ini");
    }

    // 3. Exact aircraft ID match (overrides family)
    if (!aircraft_id.empty()) {
        const std::string target = id_lo + ".ini";
        for (const auto& entry : std::filesystem::directory_iterator(profiles_dir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const std::string name = entry.path().filename().string();
            const std::string name_lo = to_lower(name);
            if (name_lo == target &&
                std::find(prof.applied_files.begin(), prof.applied_files.end(), name) == prof.applied_files.end()) {
                merge_ini_file(entry.path().string(), prof);
                break;
            }
        }
    }

    return prof;
}

} // namespace ice
