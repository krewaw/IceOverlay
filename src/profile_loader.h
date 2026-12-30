#pragma once
#include <string>
#include <vector>

namespace ice {

struct EngineNacelle {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float radius = 1.0f;
};

struct AircraftProfile {
    bool loaded_any = false;
    std::vector<std::string> applied_files;

    // Numeric overrides (only applied when corresponding has_* flag is true)
    bool  has_offset_mm        = false; float offset_mm        = 15.0f;
    bool  has_tile_scale       = false; float tile_scale       = 1.5f;
    bool  has_ground_tile      = false; float ground_tile      = 4.2f;
    bool  has_windward_min     = false; float windward_min     = 0.42f;
    bool  has_ground_up_min    = false; float ground_up_min    = 0.62f;
    bool  has_curvature_boost  = false; float curvature_boost  = 0.30f;
    bool  has_ice_scale        = false; float ice_scale        = 1.00f;
    bool  has_enable_glass     = false; bool  enable_glass     = true;
    bool  has_glass_double     = false; bool  glass_double     = false;
    bool  has_nudge_default    = false; float nudge_y_m        = 0.0f; float nudge_z_m = 0.0f;

    // Optional Ice Detection Probe position (x, y, z metres in aircraft frame relative to CG)
    std::vector<EngineNacelle> engines;  // optional: engine = x y z radius (CG-relative m)

    bool  has_probe_pos        = false;
    float probe_x_m            = 0.0f;
    float probe_y_m            = 0.0f;
    float probe_z_m            = 0.0f;

    // Optional add-on specific anti-ice datarefs (non-zero = heating on), in addition to the sim ones
    std::string wing_heat_dataref;
    std::string inlet_heat_dataref;
    std::string window_heat_dataref;

    // Glob filters matched case-insensitively against OBJ basename
    std::vector<std::string> include_obj;
    std::vector<std::string> exclude_obj;

    // Returns true if basename passes exclude/include rules
    bool allows_obj(const std::string& basename) const;
};

AircraftProfile load_aircraft_profile(const std::string& profiles_dir,
                                      const std::string& aircraft_id,
                                      const std::string& acf_path = "");

bool glob_match_ci(const std::string& pattern, const std::string& text);

} // namespace ice
