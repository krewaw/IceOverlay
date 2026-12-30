#pragma once

namespace ice {

enum class Mode {
    AutoWeather = 0,  // physical accretion model fed by X-Plane weather + icing datarefs
    ManualTest  = 1   // driven directly by the test sliders
};

struct SimInputs {
    float frm_ice_left     = 0.0f;   // sim/flightmodel/failures/frm_ice
    float frm_ice_right    = 0.0f;   // .../frm_ice2
    float inlet_ice_max    = 0.0f;   // .../inlet_ice_per_engine (max)
    float window_ice       = 0.0f;   // .../window_ice
    float oat_deg_c        = 15.0f;  // static air temperature at the aircraft
    float le_temp_deg_c    = 0.0f;   // leading-edge temperature, only if has_le_temp
    bool  has_le_temp      = false;  // false: computed from OAT and airspeed
    float airspeed_ms      = 0.0f;   // true airspeed
    float precip_ratio     = 0.0f;   // 0..1
    float cloud_factor     = 0.0f;   // 0..1, see cloud_factor_at()
    float visibility_m     = 40000.0f;
    float ground_speed_ms  = 0.0f;
    bool  on_ground        = true;
    bool  window_heat_on   = false;  // heats cockpit windows only
    bool  wing_deice_on    = false;
    bool  inlet_heat_on    = false;
    bool  has_per_engine_heat = false;
    bool  inlet_heat_l     = false;
    bool  inlet_heat_r     = false;
    bool  has_per_engine_ice  = false;
    float inlet_ice_l      = 0.0f;
    float inlet_ice_r      = 0.0f;
};

struct IceOutputs {
    float wings_level         = 0.0f;  // heated wing leading edges (cleared by wing_deice_on)
    float engines_level       = 0.0f;  // max(engine_l, engine_r) for UI & backward compat
    float engine_l_level      = 0.0f;  // left engine inlet lip (x < 0)
    float engine_r_level      = 0.0f;  // right engine inlet lip (x >= 0)
    float unheated_level      = 0.0f;  // tail, nose, unheated edges
    float exterior_level      = 0.0f;  // max(wings, engines, unheated) for UI & backward compat
    float ground_frost_level  = 0.0f;  // top surfaces
    float glass_level         = 0.0f;  // cabin windows
    float cockpit_glass_level = 0.0f;  // cockpit windows (cleared by window heat)
};

struct CloudLayer {
    float base_m = 0.0f;
    float tops_m = 0.0f;
    float coverage = 0.0f;             // X-Plane 11 scale 0..6
};

// Visible-moisture factor 0..1 at altitude `alt_msl_m`.
float cloud_factor_at(const CloudLayer* layers, int count, float alt_msl_m);

// Total air temperature from static temperature and true airspeed (ram rise).
float total_air_temp_c(float oat_c, float tas_ms);

class IceController {
public:
    Mode  mode              = Mode::AutoWeather;
    bool  enabled           = true;
    float test_ext_level    = 0.0f; // [0..1]
    float test_ground_level = 0.0f; // [0..1]
    float test_glass_level  = 0.0f; // [0..1]
    bool  exterior_opt      = true;
    bool  ground_frost_opt  = true;
    bool  glass_ice_opt     = true;

    void set_all_test(float v) {
        mode = Mode::ManualTest;
        test_ext_level = v;
        test_ground_level = v;
        test_glass_level = v;
    }

    void reset();
    IceOutputs update(float dt_sec, const SimInputs& in);
    const IceOutputs& current() const { return out_; }

    // Diagnostics of the last Auto update
    float icing_drive() const { return drive_; }   // 0..1 accretion intensity from weather
    float tat_c() const { return tat_c_; }

private:
    IceOutputs out_;
    // accumulated ice in Auto mode
    float rime_ = 0.0f;
    float wings_ = 0.0f;
    float engines_ = 0.0f;
    float engine_l_ = 0.0f;
    float engine_r_ = 0.0f;
    float unheated_ = 0.0f;
    float frost_ = 0.0f;
    float cabin_ = 0.0f;
    float cockpit_ = 0.0f;
    float drive_ = 0.0f;
    float tat_c_ = 15.0f;
    bool  first_auto_update_ = true;
};

} // namespace ice
