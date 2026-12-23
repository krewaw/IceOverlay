#pragma once
// IceOverlay v2.0 - UI contract between main.cpp (simulation side) and the ImGui front-end.
//
// The UI never touches the simulation directly: main.cpp copies its state into a Model before
// each UI frame (fill_model), the UI edits the few editable fields and raises one-shot Commands,
// and main.cpp applies them (apply). This keeps the UI replaceable and unit-testable without XPLM.

#include <cstddef>
#include <string>

namespace iceui {

constexpr int kZones = 3;
enum Zone { kZoneLeadingEdges = 0, kZoneGroundFrost = 1, kZoneGlass = 2 };

// Read-only weather / icing diagnostics (filled every frame by main.cpp).
struct WeatherView {
    bool  valid = false;
    float oat_c = 15.0f;            // static air temperature
    float tat_c = 15.0f;            // total (ram-corrected) temperature used by the icing model
    float airspeed_ms = 0.0f;
    float precip = 0.0f;            // 0..1
    float cloud = 0.0f;             // 0..1 visible moisture factor (0 = clear air, 1 = deep cloud)
    float icing_drive = 0.0f;       // 0..1 current accretion drive computed by the plugin
    float sim_airframe_ice = 0.0f;  // X-Plane sim/flightmodel/failures/frm_ice (max of both sides)
    bool  on_ground = true;
    bool  wing_anti_ice = false;
    bool  inlet_anti_ice = false;
    bool  window_heat = false;
    float wings_level = 0.0f;
    float engines_level = 0.0f;
    float unheated_level = 0.0f;
    std::string condition;          // short human readable summary, e.g. "Icing: in cloud, TAT -4 C"
};

struct Model {
    // ---- editable by the UI -------------------------------------------------------------
    bool  manual = false;                         // false = Auto Weather, true = Manual Test
    float target[kZones] = {0.f, 0.f, 0.f};       // manual targets (0..1)
    bool  zone_enabled[kZones] = {true, true, true};
    int   nudge_step_idx = 1;                     // index into nudge_steps_m
    float ui_scale = 1.0f;                        // 0.75 .. 2.0
    int   glass_style = 0;                        // 0 = Standard 1024px (16 stages), 1 = Classic 4-stage 512px
    bool  glass_double_sided = true;              // show window frost from inside cockpit

    // ---- read-only for the UI -----------------------------------------------------------
    float live[kZones] = {0.f, 0.f, 0.f};         // current animated level (0..1)
    WeatherView wx;
    std::string version = "2.3";
    std::string aircraft_id;
    std::string profile_text;                     // e.g. "b738.ini" or "auto defaults"
    float cg_y_m = 0.f, cg_z_m = 0.f;
    float nudge_y_m = 0.f, nudge_z_m = 0.f;
    size_t tris[kZones] = {0, 0, 0};
    size_t wings_tris = 0, engines_tris = 0, unheated_tris = 0;
    size_t anim_dref_count = 0;
    int   hidden_objs = 0;
    int   excluded_objs = 0;
    int   stage_count = 16;
    bool  build_busy = false;                     // rebuild pending/running
    float build_countdown_s = 0.f;                // > 0: automatic rebuild scheduled in N seconds
    bool  suggest_autofit = false;                // first load of this model: show the Auto-Fit banner
    std::string status_line;                      // last status message (one line)
    float nudge_steps_m[4] = {0.25f, 0.05f, 0.01f, 0.002f};
};

// One-shot requests raised by the UI. main.cpp consumes and clears them.
struct Commands {
    bool rebuild = false;
    bool autofit = false;
    bool dismiss_autofit = false;
    bool all_off = false;
    bool all_full = false;
    bool nudge_reset = false;
    int  nudge_dy_steps = 0;                      // +1 = up one step, -1 = down one step
    int  nudge_dz_steps = 0;                      // +1 = aft one step, -1 = forward one step
    bool settings_changed = false;                // ui_scale / mode / toggles changed -> persist
};

// Callbacks supplied by main.cpp.
struct Host {
    void (*fill_model)(Model& m, void* user) = nullptr;      // called once per UI frame, before drawing
    void (*apply)(Model& m, Commands& c, void* user) = nullptr; // called after the UI frame (always)
    void* user = nullptr;
};

// ---- window host (implemented in ice_ui.cpp; needs XPLM + OpenGL, no glGet*) ----------------
void window_init(const Host& host, const std::string& plugin_dir);  // XPluginStart / Enable
void window_toggle();                                               // menu item
bool window_visible();
void window_destroy();                                              // XPluginStop / Disable

} // namespace iceui
