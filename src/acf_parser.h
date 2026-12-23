#pragma once
#include <string>
#include <vector>

namespace ice {

struct AttachedObj {
    std::string rel_path;     // path relative to aircraft objects/ or root
    std::string abs_path;     // resolved filesystem path
    float tx = 0.0f;          // translation X in meters
    float ty = 0.0f;          // translation Y in meters
    float tz = 0.0f;          // translation Z in meters
    float phi_deg = 0.0f;     // roll (deg)
    float psi_deg = 0.0f;     // heading (deg)
    float the_deg = 0.0f;     // pitch (deg)
    int   obj_flags = 0;      // raw XP _obj_flags (bit 0 = internal/cockpit/cabin)
    std::string hide_dataref; // optional _obj_hide_dataref (used by ToLiss CEO/NEO/window variants)
    bool  is_glass = false;   // classified as exterior/windshield glass
    bool  is_interior_only = false;
};

struct AcfScanResult {
    std::string acf_path;
    std::string acf_dir;
    std::string aircraft_id;  // sanitized filename stem for cache naming
    float cg_x_m = 0.0f;      // acf/_cgX (feet -> meters)
    float cg_y_m = 0.0f;      // acf/_cgY (feet -> meters)
    float cg_z_m = 0.0f;      // acf/_cgZ (feet -> meters)
    std::vector<AttachedObj> exterior_objs;
    std::vector<AttachedObj> glass_objs;
    std::vector<std::string> skipped_objs;
};

// Reads an X-Plane 11 .acf file, extracts CG offset + attached .obj entries (P _obja/...),
// converts feet offsets to meters, and separates exterior vs glass vs interior using _obj_flags.
AcfScanResult scan_acf(const std::string& acf_path);

} // namespace ice
