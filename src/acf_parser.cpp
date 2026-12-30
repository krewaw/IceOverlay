#include "acf_parser.h"
#include "obj8_builder.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <thread>
#include <filesystem>
#include <iomanip>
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
        if (lower_name.rfind("iceoverlay", 0) == 0) {
            result.skipped_objs.push_back(obj.rel_path + " (IceOverlay generated)");
            continue;
        }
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


namespace {
std::vector<std::string> split_lines_no_cr(const std::string& raw) {
    std::vector<std::string> lines;
    size_t pos = 0;
    while (pos < raw.size()) {
        size_t nl = raw.find('\n', pos);
        std::string ln = (nl == std::string::npos) ? raw.substr(pos) : raw.substr(pos, nl - pos);
        if (!ln.empty() && ln.back() == '\r') ln.pop_back();
        lines.push_back(std::move(ln));
        if (nl == std::string::npos) break;
        pos = nl + 1;
    }
    return lines;
}

bool verify_file_matches(const std::string& path, const std::string& expected) {
    std::ifstream in(std::filesystem::u8path(path), std::ios::binary);
    if (!in.is_open()) return false;
    std::string actual((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return actual == expected;
}

static bool g_force_rename_fail_for_tests = false;

bool write_file_atomic(const std::string& target, const std::string& data, std::string& out_error,
                       bool allow_inplace_fallback = false) {
    const std::string tmp_path = target + ".iceoverlay.tmp";
    {
        std::ofstream out(std::filesystem::u8path(tmp_path), std::ios::binary | std::ios::trunc);
        if (!out.is_open()) {
            out_error = "cannot open temp file for writing";
            return false;
        }
        out.write(data.data(), static_cast<std::streamsize>(data.size()));
        out.flush();
        out.close();
        if (!out.good()) {
            std::error_code rm_ec;
            std::filesystem::remove(std::filesystem::u8path(tmp_path), rm_ec);
            out_error = "failed writing temp file";
            return false;
        }
    }
    std::error_code ec;
    for (int attempt = 0; attempt < 3; ++attempt) {
        const bool sim_fail = g_force_rename_fail_for_tests &&
            target.size() >= 4 && target.compare(target.size() - 4, 4, ".acf") == 0;
        if (sim_fail) {
            ec = std::make_error_code(std::errc::permission_denied);
        } else {
            ec.clear();
            std::filesystem::rename(std::filesystem::u8path(tmp_path), std::filesystem::u8path(target), ec);
        }
        if (!ec) return true;
        if (!sim_fail) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    // Rename failed (e.g. Windows sharing lock / AV scan). Only overwrite in-place if backup is verified.
    if (allow_inplace_fallback) {
        bool direct_ok = false;
        {
            std::ofstream direct(std::filesystem::u8path(target), std::ios::binary | std::ios::trunc);
            if (direct.is_open()) {
                direct.write(data.data(), static_cast<std::streamsize>(data.size()));
                direct.flush();
                direct.close();
                direct_ok = direct.good();
            }
        }
        if (direct_ok && verify_file_matches(target, data)) {
            std::error_code rm_ec;
            std::filesystem::remove(std::filesystem::u8path(tmp_path), rm_ec);
            return true;
        }
        // Keep tmp_path intact so the user can recover the complete file manually.
        out_error = "in-place overwrite failed or verification mismatch; complete temp file preserved at: " + tmp_path;
        return false;
    }
    std::error_code rm_ec;
    std::filesystem::remove(std::filesystem::u8path(tmp_path), rm_ec);
    out_error = "failed renaming temp file into place (code " + std::to_string(ec.value()) + "): " + ec.message();
    return false;
}

struct ObjaScan {
    std::vector<int> io_slots;       // slots whose _v10_att_file_stl basename starts with "iceoverlay"
    int highest_non_io_slot = -1;    // highest index across ALL non-IceOverlay P _obja/<idx>/ lines
    int old_count = 0;               // existing P _obja/count value (0 if missing)
};

ObjaScan scan_obja_slots(const std::vector<std::string>& lines) {
    ObjaScan info;
    std::map<int, std::string> slot_file;
    std::vector<int> all_slots;
    for (const std::string& ln : lines) {
        if (ln.rfind("P _obja/count ", 0) == 0) {
            int c = 0;
            if (parse_int(ln.substr(14), c) && c > info.old_count) info.old_count = c;
            continue;
        }
        if (ln.rfind("P _obja/", 0) != 0) continue;
        std::istringstream iss(ln);
        std::string p_tok, key;
        if (!(iss >> p_tok >> key)) continue;
        size_t s1 = key.find('/');
        size_t s2 = (s1 == std::string::npos) ? std::string::npos : key.find('/', s1 + 1);
        if (s1 == std::string::npos || s2 == std::string::npos) continue;
        int idx = -1;
        if (!parse_int(key.substr(s1 + 1, s2 - s1 - 1), idx) || idx < 0) continue;
        all_slots.push_back(idx);
        std::string prop = key.substr(s2 + 1);
        if (prop == "_v10_att_file_stl") {
            std::string rest;
            std::getline(iss, rest);
            size_t a = rest.find_first_not_of(" \t\r\n");
            size_t b = rest.find_last_not_of(" \t\r\n");
            if (a != std::string::npos) slot_file[idx] = rest.substr(a, b - a + 1);
        }
    }
    for (const auto& kv : slot_file) {
        const std::string lower_base = to_lower(basename_of(kv.second));
        if (lower_base.rfind("iceoverlay", 0) == 0) info.io_slots.push_back(kv.first);
    }
    auto is_io = [&](int idx) {
        return std::find(info.io_slots.begin(), info.io_slots.end(), idx) != info.io_slots.end();
    };
    for (int idx : all_slots) {
        if (!is_io(idx) && idx > info.highest_non_io_slot) info.highest_non_io_slot = idx;
    }
    return info;
}

bool line_is_slot_in(const std::string& ln, const std::vector<int>& slots) {
    if (ln.rfind("P _obja/", 0) != 0) return false;
    size_t s1 = ln.find('/');
    size_t s2 = (s1 == std::string::npos) ? std::string::npos : ln.find('/', s1 + 1);
    if (s1 == std::string::npos || s2 == std::string::npos) return false;
    int idx = -1;
    if (!parse_int(ln.substr(s1 + 1, s2 - s1 - 1), idx)) return false;
    return std::find(slots.begin(), slots.end(), idx) != slots.end();
}
} // namespace

bool patch_acf_attach_objs(const std::string& acf_path,
                           const std::vector<std::string>& rel_obj_paths,
                           float cg_x_m, float cg_y_m, float cg_z_m,
                           std::string& out_error) {
    out_error.clear();
    if (acf_path.empty() || rel_obj_paths.empty()) {
        out_error = "invalid arguments";
        return false;
    }

    std::ifstream in(std::filesystem::u8path(acf_path), std::ios::binary);
    if (!in.is_open()) {
        out_error = "cannot open .acf for reading";
        return false;
    }
    std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();

    const bool has_crlf = raw.find("\r\n") != std::string::npos;
    const std::string eol = has_crlf ? "\r\n" : "\n";
    const std::vector<std::string> lines = split_lines_no_cr(raw);
    const ObjaScan scan = scan_obja_slots(lines);

    // Refresh emergency .acf.bak whenever the .acf currently has NO IceOverlay entries
    // (so aircraft updates and Plane-Maker edits are never overwritten by a stale backup).
    const std::string bak_path = acf_path + ".bak";
    bool bak_verified = false;
    if (scan.io_slots.empty()) {
        std::string bak_err;
        if (!write_file_atomic(bak_path, raw, bak_err) || !verify_file_matches(bak_path, raw)) {
            out_error = "cannot verify .acf.bak backup: " + bak_err;
            return false;
        }
        bak_verified = true;
    } else {
        // Save and verify a fresh copy of the current .acf before allowing in-place overwrite.
        const std::string prev_path = acf_path + ".iceoverlay.prev";
        std::string prev_err;
        bak_verified = write_file_atomic(prev_path, raw, prev_err) && verify_file_matches(prev_path, raw);
    }

    std::vector<std::string> out_lines;
    out_lines.reserve(lines.size() + rel_obj_paths.size() * 12);
    size_t insert_at = lines.size();
    bool count_found = false;
    for (const std::string& ln : lines) {
        if (ln.rfind("P _obja/count ", 0) == 0) {
            if (!count_found) { insert_at = out_lines.size(); count_found = true; }
            continue;
        }
        if (line_is_slot_in(ln, scan.io_slots)) continue;
        out_lines.push_back(ln);
    }

    int next_slot = scan.highest_non_io_slot + 1;
    auto fmt_ft = [](float meters) {
        std::ostringstream oss;
        oss.imbue(std::locale::classic());
        oss << std::fixed << std::setprecision(6) << (meters / kFeetToMeters);
        return oss.str();
    };
    std::vector<std::string> new_blocks;
    for (const std::string& rel : rel_obj_paths) {
        const std::string prefix = "P _obja/" + std::to_string(next_slot) + "/";
        new_blocks.push_back(prefix + "_obj_flags 0");
        new_blocks.push_back(prefix + "_v10_att_file_stl " + rel);
        new_blocks.push_back(prefix + "_v10_att_part -1");
        new_blocks.push_back(prefix + "_v10_att_phi_ref 0.0");
        new_blocks.push_back(prefix + "_v10_att_psi_ref 0.0");
        new_blocks.push_back(prefix + "_v10_att_the_ref 0.0");
        new_blocks.push_back(prefix + "_v10_att_x_acf_prt_ref " + fmt_ft(cg_x_m));
        new_blocks.push_back(prefix + "_v10_att_y_acf_prt_ref " + fmt_ft(cg_y_m));
        new_blocks.push_back(prefix + "_v10_att_z_acf_prt_ref " + fmt_ft(cg_z_m));
        new_blocks.push_back(prefix + "_v10_is_internal 0");
        new_blocks.push_back(prefix + "_v10_steers_with_gear 0");
        ++next_slot;
    }
    const int new_count = (std::max)(scan.old_count, next_slot);
    new_blocks.push_back("P _obja/count " + std::to_string(new_count));

    if (insert_at > out_lines.size()) insert_at = out_lines.size();
    out_lines.insert(out_lines.begin() + static_cast<std::ptrdiff_t>(insert_at),
                     new_blocks.begin(), new_blocks.end());

    std::string out_raw;
    for (const std::string& ln : out_lines) {
        out_raw += ln;
        out_raw += eol;
    }
    return write_file_atomic(acf_path, out_raw, out_error, bak_verified);
}

bool rollback_acf_backup(const std::string& acf_path, std::string& out_error) {
    out_error.clear();
    if (acf_path.empty()) {
        out_error = "invalid .acf path";
        return false;
    }
    std::ifstream in(std::filesystem::u8path(acf_path), std::ios::binary);
    if (!in.is_open()) {
        out_error = "cannot open .acf for reading";
        return false;
    }
    std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();

    const bool has_crlf = raw.find("\r\n") != std::string::npos;
    const std::string eol = has_crlf ? "\r\n" : "\n";
    const std::vector<std::string> lines = split_lines_no_cr(raw);
    const ObjaScan scan = scan_obja_slots(lines);
    if (scan.io_slots.empty()) return true;   // already clean

    std::string out_raw;
    for (const std::string& ln : lines) {
        if (line_is_slot_in(ln, scan.io_slots)) continue;
        out_raw += ln;
        out_raw += eol;
    }
    // Save and verify a fresh copy of the current .acf so rollback can safely use in-place fallback.
    const std::string prev_path = acf_path + ".iceoverlay.prev";
    std::string prev_err;
    const bool prev_verified = write_file_atomic(prev_path, raw, prev_err) && verify_file_matches(prev_path, raw);
    return write_file_atomic(acf_path, out_raw, out_error, prev_verified);
}


void set_acf_rename_fail_for_tests(bool fail) {
    g_force_rename_fail_for_tests = fail;
}

bool acf_has_iceoverlay_objs(const std::string& acf_path) {
    if (acf_path.empty()) return false;
    std::ifstream in(std::filesystem::u8path(acf_path), std::ios::binary);
    if (!in.is_open()) return false;
    std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto lines = split_lines_no_cr(raw);
    return !scan_obja_slots(lines).io_slots.empty();
}


namespace {
std::string rewrite_attached_line(std::string line,
                                  const std::string& tex_subdir,
                                  const std::string& stage_dref,
                                  const std::vector<std::string>& native_drefs) {
    if (line.rfind("TEXTURE ", 0) == 0 || line.rfind("TEXTURE_NORMAL ", 0) == 0) {
        const size_t sp = line.find(' ');
        const std::string key = line.substr(0, sp);
        std::string val = line.substr(sp + 1);
        const size_t sl = val.find_last_of("/\\");
        const std::string fname = (sl == std::string::npos) ? val : val.substr(sl + 1);
        return key + " " + tex_subdir + "/" + fname;
    }
    const std::string stagetok = "iceoverlay/stage_level";
    size_t pos = 0;
    while ((pos = line.find(stagetok, pos)) != std::string::npos) {
        line.replace(pos, stagetok.size(), stage_dref);
        pos += stage_dref.size();
    }
    for (size_t i = 0; i < native_drefs.size(); ++i) {
        if (native_drefs[i].empty()) continue;
        const std::string ptok = anim_proxy_name(static_cast<int>(i));
        size_t ap = 0;
        while ((ap = line.find(ptok, ap)) != std::string::npos) {
            const size_t endp = ap + ptok.size();
            const bool boundary = (endp == line.size() || line[endp] == ' ' || line[endp] == '\t');
            if (boundary) {
                line.replace(ap, ptok.size(), native_drefs[i]);
                ap += native_drefs[i].size();
            } else {
                ap = endp;
            }
        }
    }
    return line;
}

bool is_res_line(const std::string& line) {
    return line.find("iceoverlay/res_x") != std::string::npos ||
           line.find("iceoverlay/res_y") != std::string::npos ||
           line.find("iceoverlay/res_z") != std::string::npos;
}
} // namespace

bool export_attached_zone_obj(const std::vector<std::string>& src_paths,
                              const std::string& dst_obj,
                              const std::string& tex_subdir,
                              const std::string& stage_dref,
                              const std::vector<std::string>& native_drefs) {
    if (src_paths.empty() || dst_obj.empty()) return false;

    std::string out_buf;
    int anim_depth = 0;

    auto emit_line = [&](const std::string& ln) {
        if (ln == "ANIM_begin") ++anim_depth;
        else if (ln == "ANIM_end") --anim_depth;
        out_buf += ln;
        out_buf.push_back('\n');
    };

    if (src_paths.size() == 1) {
        // Ring-clipped single OBJ8 (already contains 16 ANIM_hide blocks on iceoverlay/stage_level).
        std::ifstream in(std::filesystem::u8path(src_paths[0]), std::ios::binary);
        if (!in.is_open()) return false;
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (is_res_line(line)) continue;
            emit_line(rewrite_attached_line(std::move(line), tex_subdir, stage_dref, native_drefs));
        }
    } else {
        // Multi-stage OBJ8 sequence (glass / cockpit from write_stages): merge shared geometry
        // once, then wrap each stage k=1..N in its own ANIM_hide range on stage_dref.
        const int N = static_cast<int>(src_paths.size());
        bool header_written = false;
        for (int k = 1; k <= N; ++k) {
            std::ifstream in(std::filesystem::u8path(src_paths[static_cast<size_t>(k - 1)]), std::ios::binary);
            if (!in.is_open()) return false;
            std::string line;
            bool in_draw = false;
            std::vector<std::string> stage_lines;
            while (std::getline(in, line)) {
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (!in_draw) {
                    if (line.rfind("ATTR_no_shadow", 0) == 0) {
                        if (!header_written) {
                            emit_line(line);
                            header_written = true;
                        }
                        in_draw = true;
                    } else if (!header_written) {
                        emit_line(rewrite_attached_line(std::move(line), tex_subdir, stage_dref, native_drefs));
                    }
                    continue;
                }
                if (is_res_line(line)) continue;
                stage_lines.push_back(rewrite_attached_line(std::move(line), tex_subdir, stage_dref, native_drefs));
            }
            if (!header_written || stage_lines.empty()) return false;

            const float lo = (static_cast<float>(k) - 0.5f) / static_cast<float>(N);
            const float hi = (k == N) ? 1000.0f : (static_cast<float>(k) + 0.5f) / static_cast<float>(N);
            std::ostringstream h1, h2;
            h1.imbue(std::locale::classic());
            h2.imbue(std::locale::classic());
            h1 << "ANIM_hide -1000 " << std::fixed << std::setprecision(4) << lo << ' ' << stage_dref;
            h2 << "ANIM_hide " << std::fixed << std::setprecision(4) << hi << " 1000 " << stage_dref;

            emit_line("ANIM_begin");
            emit_line(h1.str());
            emit_line(h2.str());
            for (const std::string& sl : stage_lines) emit_line(sl);
            emit_line("ANIM_end");
        }
    }

    if (anim_depth != 0) return false;
    std::string err;
    return write_file_atomic(dst_obj, out_buf, err);
}

const std::vector<std::string>& attached_texture_files() {
    static const std::vector<std::string> kFiles = {
        "rime.png", "rime_NML.png",
        "rime_le.png", "rime_le.dds", "rime_le_NML.png",
        "rime_cap.png", "rime_cap.dds",
        "frost.png", "frost.dds", "frost_NML.png", "frost_edge.png",
        "glass.png", "glass_NML.png",
    };
    return kFiles;
}

} // namespace ice
