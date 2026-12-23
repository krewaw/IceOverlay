#include "acf_parser.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>

namespace ice {
namespace {

constexpr float kFeetToMeters = 0.3048f;

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

std::string dirname_of(const std::string& p) {
    size_t pos = p.find_last_of("/\\");
    if (pos == std::string::npos) return ".";
    return p.substr(0, pos);
}

std::string basename_stem(const std::string& p) {
    size_t slash = p.find_last_of("/\\");
    std::string name = (slash == std::string::npos) ? p : p.substr(slash + 1);
    size_t dot = name.find_last_of('.');
    if (dot != std::string::npos) name = name.substr(0, dot);
    std::string clean;
    clean.reserve(name.size());
    for (unsigned char c : name) {
        if (std::isalnum(c) || c == '-' || c == '_') clean.push_back(static_cast<char>(c));
        else clean.push_back('_');
    }
    return clean.empty() ? "aircraft" : clean;
}

std::string normalize_join(const std::string& dir, const std::string& rel) {
    std::string r = rel;
    std::replace(r.begin(), r.end(), '\\', '/');
    if (dir.empty() || dir == ".") return r;
    if (dir.back() == '/' || dir.back() == '\\') return dir + r;
    return dir + "/" + r;
}

bool contains_any(const std::string& haystack, const std::vector<std::string>& needles) {
    for (const auto& n : needles) {
        if (haystack.find(n) != std::string::npos) return true;
    }
    return false;
}

bool file_exists(const std::string& path) {
    std::ifstream in(path);
    return in.good();
}

// Locale independent number parsing compatible with macOS libc++ (avoids float std::from_chars).
bool parse_float(const std::string& s, float& out) {
    std::istringstream iss(s);
    iss.imbue(std::locale::classic());
    float v = 0.0f;
    if (iss >> v) {
        out = v;
        return true;
    }
    return false;
}

bool parse_int(const std::string& s, int& out) {
    const char* b = s.c_str();
    const char* e = b + s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(*b))) ++b;
    if (b < e && *b == '+') ++b;
    auto r = std::from_chars(b, e, out);
    return r.ec == std::errc();
}

std::string basename_of(const std::string& p) {
    size_t slash = p.find_last_of("/\\");
    return (slash == std::string::npos) ? p : p.substr(slash + 1);
}

} // namespace

AcfScanResult scan_acf(const std::string& acf_path) {
    AcfScanResult result;
    result.acf_path = acf_path;
    result.acf_dir = dirname_of(acf_path);
    result.aircraft_id = basename_stem(acf_path);

    std::ifstream in(acf_path);
    if (!in.is_open()) return result;

    std::map<int, AttachedObj> entries;

    std::string line;
    while (std::getline(in, line)) {
        if (line.size() < 8) continue;

        // Parse aircraft CG reference (feet -> meters).
        // local_x/y/z in X-Plane is located at the CG, whereas attached OBJ8 files have (0,0,0) at the nose.
        if (line.rfind("P acf/_cg", 0) == 0) {
            std::istringstream iss(line);
            std::string p_tok, key, val;
            if (iss >> p_tok >> key >> val) {
                float f = 0.0f;
                if (parse_float(val, f)) {
                    if (key == "acf/_cgX") result.cg_x_m = f * kFeetToMeters;
                    else if (key == "acf/_cgY") result.cg_y_m = f * kFeetToMeters;
                    else if (key == "acf/_cgZ") result.cg_z_m = f * kFeetToMeters;
                }
            }
            continue;
        }

        if (line.rfind("P _obja/", 0) != 0) continue;

        std::istringstream iss(line);
        std::string p_tok, key;
        if (!(iss >> p_tok >> key)) continue;

        size_t s1 = key.find('/');
        if (s1 == std::string::npos) continue;
        size_t s2 = key.find('/', s1 + 1);
        if (s2 == std::string::npos) continue;

        int idx = 0;
        if (!parse_int(key.substr(s1 + 1, s2 - s1 - 1), idx)) continue;
        std::string prop = key.substr(s2 + 1);

        std::string rest;
        std::getline(iss, rest);
        size_t first_non_space = rest.find_first_not_of(" \t\r\n");
        if (first_non_space == std::string::npos) continue;
        size_t last_non_space = rest.find_last_not_of(" \t\r\n");
        std::string val = rest.substr(first_non_space, last_non_space - first_non_space + 1);

        AttachedObj& obj = entries[idx];
        float f = 0.0f;
        int   iv = 0;
        if (prop == "_v10_att_file_stl") {
            obj.rel_path = val;
        } else if (prop == "_v10_att_x_acf_prt_ref" || prop == "_v10_att_xyz_0") {
            if (parse_float(val, f)) obj.tx = f * kFeetToMeters;
        } else if (prop == "_v10_att_y_acf_prt_ref" || prop == "_v10_att_xyz_1") {
            if (parse_float(val, f)) obj.ty = f * kFeetToMeters;
        } else if (prop == "_v10_att_z_acf_prt_ref" || prop == "_v10_att_xyz_2") {
            if (parse_float(val, f)) obj.tz = f * kFeetToMeters;
        } else if (prop == "_v10_att_phi_ref") {
            if (parse_float(val, f)) obj.phi_deg = f;
        } else if (prop == "_v10_att_psi_ref") {
            if (parse_float(val, f)) obj.psi_deg = f;
        } else if (prop == "_v10_att_the_ref") {
            if (parse_float(val, f)) obj.the_deg = f;
        } else if (prop == "_obj_flags") {
            if (parse_int(val, iv)) obj.obj_flags = iv;
        } else if (prop == "_obj_hide_dataref") {
            obj.hide_dataref = val;
        }
    }

    const std::vector<std::string> glass_keywords = {
        "glass", "windshield", "windscreen", "window", "canopy"
    };
    const std::vector<std::string> skip_glass_keywords = {
        "interior", "_inn", "cabin", "wings_glass", "gauge", "instrument", "display",
        "screen", "efis", "pfd", "fms", "cdu", "radio", "light", "strobe", "beacon", "nav", "dirt"
    };
    // Skip non-icing exterior parts (rotating fan blades, tires, gear struts, decals, particles, lights)
    const std::vector<std::string> skip_exterior_keywords = {
        "cockpit", "cabin", "interior", "_inn", "seat", "panel", "pedestal", "overhead",
        "yoke", "throttle", "knob", "switch", "instrument", "gauge", "pilot", "crew",
        "stairs", "gpu", "chock", "cone", "ground", "catering", "loader", "pushback",
        "prop_disc", "propdisc", "blur", "shadow", "volumetric", "particle", "rain",
        "gear", "wheel", "tire", "blade", "leapfast", "decal", "_light", "light_", "lights", "lamp", "slide",
        "prefill", "alpha", "fuzz", "dirt", "ext_cab"
    };

    for (auto& kv : entries) {
        AttachedObj& obj = kv.second;
        if (obj.rel_path.empty()) continue;

        std::string lower_rel = to_lower(obj.rel_path);
        std::string candidate1 = normalize_join(result.acf_dir + "/objects", obj.rel_path);
        std::string candidate2 = normalize_join(result.acf_dir, obj.rel_path);
        if (file_exists(candidate1)) obj.abs_path = candidate1;
        else if (file_exists(candidate2)) obj.abs_path = candidate2;
        else {
            result.skipped_objs.push_back(obj.rel_path + " (not found)");
            continue;
        }

        if (lower_rel.size() < 4 || lower_rel.substr(lower_rel.size() - 4) != ".obj") {
            result.skipped_objs.push_back(obj.rel_path + " (not .obj)");
            continue;
        }

        // X-Plane _obj_flags bit 0 (1) marks internal/cockpit/cabin objects!
        // This accurately separates cabin/cockpit meshes on B738, ToLiss A320, etc.
        bool is_internal_flag = (obj.obj_flags & 1) != 0;

        // Match keywords on the FILE NAME only: directory names such as "cabin/" must not reject
        // "cabin/737_glass_exterior.obj" (exterior passenger windows).
        const std::string lower_name = to_lower(basename_of(obj.rel_path));
        bool name_is_glass = contains_any(lower_name, glass_keywords);
        bool name_is_skip_glass = contains_any(lower_name, skip_glass_keywords);

        if (name_is_glass && !name_is_skip_glass && !is_internal_flag) {
            obj.is_glass = true;
            result.glass_objs.push_back(obj);
            continue;
        }

        if (is_internal_flag) {
            obj.is_interior_only = true;
            result.skipped_objs.push_back(obj.rel_path + " (internal flag)");
            continue;
        }

        // Glass-like objects that were rejected above (wings_glass, GlassInterior...) must not
        // become an opaque exterior shell either.
        if (name_is_glass) {
            result.skipped_objs.push_back(obj.rel_path + " (glass, not exterior window)");
            continue;
        }

        // Cargo-hold interiors (ToLiss "cargo320.obj") are named after the hold, not flagged internal.
        const bool cargo_hold = lower_name.rfind("cargo", 0) == 0 && lower_name.find("door") == std::string::npos;
        if (cargo_hold || contains_any(lower_name, skip_exterior_keywords)) {
            result.skipped_objs.push_back(obj.rel_path + " (aux/gear/blades)");
            continue;
        }

        result.exterior_objs.push_back(obj);
    }

    return result;
}

} // namespace ice
