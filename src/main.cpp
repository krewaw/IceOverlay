// IceOverlay v2.2.1 - lightweight X-Plane 11 (Vulkan & OpenGL) visual icing plugin.
// Plugin glue: datarefs, deferred/automatic cache rebuild, OBJ instances, menu and the UI bridge.
// Icing physics lives in ice_logic.cpp, geometry in obj8_builder.cpp, the window in ui/.

#include "acf_parser.h"
#include "ice_logic.h"
#include "ice_math.h"
#include "obj8_builder.h"
#include "profile_loader.h"
#include "ui/ice_ui.h"

#include "XPLMDataAccess.h"
#include "XPLMDisplay.h"
#include "XPLMInstance.h"
#include "XPLMMenus.h"
#include "XPLMPlanes.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMScenery.h"
#include "XPLMUtilities.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#define MKDIR(p) _mkdir(p)
#else
#include <sys/stat.h>
#define MKDIR(p) mkdir(p, 0755)
#endif

namespace {

std::string g_plugin_dir;
std::string g_cache_dir;

ice::IceController   g_controller;
ice::BuildConfig     g_build_cfg;
ice::BuildStats      g_last_stats;
ice::AcfScanResult   g_last_scan;
ice::AircraftProfile g_last_profile;
ice::SimInputs       g_last_inputs;

// Per-aircraft manual registration correction, metres in the AIRCRAFT frame (Y up, Z aft).
float g_nudge_y = 0.0f;
float g_nudge_z = 0.0f;
int   g_nudge_step_idx = 1;
float g_ui_scale = 1.0f;
int   g_glass_style = 0;
bool  g_glass_double_sided = true;

// ---- deferred / automatic rebuild ------------------------------------------------------------
// Add-on aircraft (ToLiss, Zibo ...) create and fill their datarefs some seconds after
// XPLM_MSG_PLANE_LOADED. The cache is therefore built with a delay and the visibility decisions
// taken during the build are re-checked for a while; if one changes, the cache is rebuilt.
constexpr float kLoadDelay    = 4.0f;    // s of flight-loop time after a load
constexpr float kWatchWindow  = 90.0f;   // s: frequent re-checks
constexpr int   kMaxAutoBuild = 4;       // automatic rebuilds per aircraft load

float g_rebuild_in   = -1.0f;            // >= 0: rebuild when it reaches zero
float g_since_load   = 0.0f;
float g_next_check   = 0.0f;
int   g_auto_builds  = 0;
bool  g_suggest_autofit = false;
std::string g_status;

struct StageSet {
    std::vector<XPLMObjectRef>   objs;
    std::vector<XPLMInstanceRef> insts;
    int active_idx = -1;                 // -1 = hidden

    void destroy() {
        for (auto& inst : insts) if (inst) XPLMDestroyInstance(inst);
        for (auto& obj  : objs)  if (obj)  XPLMUnloadObject(obj);
        insts.clear();
        objs.clear();
        active_idx = -1;
    }

    void load(const std::vector<std::string>& paths) {
        static const char* drefs[] = {"iceoverlay/stage_level", nullptr};
        destroy();
        for (const auto& p : paths) {
            XPLMObjectRef o = XPLMLoadObject(p.c_str());
            XPLMInstanceRef i = o ? XPLMCreateInstance(o, drefs) : nullptr;
            objs.push_back(o);
            insts.push_back(i);
            // park every stage out of sight until it is wanted
            park(static_cast<int>(insts.size()) - 1);
        }
    }

    void park(int idx) {
        if (idx < 0 || idx >= static_cast<int>(insts.size()) || !insts[idx]) return;
        XPLMDrawInfo_t h{};
        h.structSize = sizeof(h);
        h.y = -50000.0f;
        float z[1] = {0.0f};
        XPLMInstanceSetPosition(insts[idx], &h, z);
    }

    void hide_all() {
        park(active_idx);
        active_idx = -1;
    }

    void update(float level, const XPLMDrawInfo_t& di) {
        const int n = static_cast<int>(insts.size());
        if (n == 0 || level <= 0.015f) {
            hide_all();
            return;
        }
        const int idx = std::clamp(static_cast<int>(std::ceil(level * static_cast<float>(n))) - 1, 0, n - 1);
        if (active_idx != idx) {
            hide_all();
            active_idx = idx;
        }
        if (insts[idx]) {
            float v[1] = {level};
            XPLMInstanceSetPosition(insts[idx], &di, v);
        }
    }
};

StageSet g_wings, g_engines, g_unheated, g_frost, g_frost_edge, g_cabin, g_cockpit, g_probe;
StageSet* const g_sets[] = {&g_wings, &g_engines, &g_unheated, &g_frost, &g_frost_edge, &g_cabin, &g_cockpit, &g_probe};

XPLMFlightLoopID g_fl_id = nullptr;

// Published datarefs
XPLMDataRef g_dref_ice_level    = nullptr;
XPLMDataRef g_dref_ground_frost = nullptr;
XPLMDataRef g_dref_glass_ice    = nullptr;
XPLMDataRef g_dref_stage        = nullptr;

// Sim datarefs (any of them may be missing; missing = neutral value)
struct SimRefs {
    XPLMDataRef frm_ice, frm_ice2, inlet_ice, window_ice;
    XPLMDataRef oat, le_temp, tas, rain, visibility, elevation, groundspeed, onground;
    XPLMDataRef window_heat, wing_heat[3], inlet_heat[2];
    XPLMDataRef cloud_base[3], cloud_tops[3], cloud_cov[3], cloud_type[3];
    XPLMDataRef paused, sim_speed;
    XPLMDataRef x, y, z, phi, psi, the;
} g_ref{};

XPLMMenuID g_menu_id   = nullptr;
int        g_menu_item = -1;

static float get_ice_level_cb(void*)    { return g_controller.current().exterior_level; }
static float get_wings_level_cb(void*)  { return g_controller.current().wings_level; }
static float get_engines_level_cb(void*){ return g_controller.current().engines_level; }
static float get_unheated_level_cb(void*){ return g_controller.current().unheated_level; }
static float get_ground_frost_cb(void*) { return g_controller.current().ground_frost_level; }
static float get_glass_ice_cb(void*)    { return g_controller.current().glass_level; }
static float get_zero_cb(void*)         { return 0.0f; }

void log_msg(const std::string& msg) {
    std::string line = "[IceOverlay] " + msg + "\n";
    XPLMDebugString(line.c_str());
}

void set_status(const std::string& msg) {
    g_status = msg;
    log_msg(msg);
}

// Evaluates an X-Plane dataref name safely (supports int, float, double, and array index [i]).
bool eval_dref_in_xp(const std::string& raw_name, float& out_val) {
    if (raw_name.empty()) return false;
    std::string name = raw_name;
    int arr_idx = -1;
    size_t lb = name.find('[');
    if (lb != std::string::npos) {
        size_t rb = name.find(']', lb + 1);
        if (rb != std::string::npos) {
            try { arr_idx = std::stoi(name.substr(lb + 1, rb - lb - 1)); } catch (...) { return false; }
            name = name.substr(0, lb);
        }
    }
    XPLMDataRef ref = XPLMFindDataRef(name.c_str());
    if (!ref) return false;
    XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (arr_idx >= 0) {
        if (types & xplmType_FloatArray) {
            float v = 0.0f;
            if (XPLMGetDatavf(ref, &v, arr_idx, 1) == 1) { out_val = v; return true; }
        } else if (types & xplmType_IntArray) {
            int v = 0;
            if (XPLMGetDatavi(ref, &v, arr_idx, 1) == 1) { out_val = static_cast<float>(v); return true; }
        }
        return false;
    }
    if (types & xplmType_Float)       { out_val = XPLMGetDataf(ref); return true; }
    if (types & xplmType_Double)      { out_val = static_cast<float>(XPLMGetDatad(ref)); return true; }
    if (types & xplmType_Int)         { out_val = static_cast<float>(XPLMGetDatai(ref)); return true; }
    return false;
}

void hide_all_instances() {
    for (StageSet* s : g_sets) s->hide_all();
}

void destroy_instances() {
    for (StageSet* s : g_sets) s->destroy();
}

std::string get_plugin_root_dir() {
    char buf[512] = {};
    XPLMGetPluginInfo(XPLMGetMyID(), nullptr, buf, nullptr, nullptr);
    std::string p(buf);
    size_t pos = p.find_last_of("/\\");
    if (pos != std::string::npos) p = p.substr(0, pos);
    pos = p.find_last_of("/\\");
    if (pos != std::string::npos && (p.substr(pos + 1) == "64" || p.substr(pos + 1) == "32")) {
        p = p.substr(0, pos);
    }
    return p;
}

std::string get_user_acf_path() {
    char filename[256] = {};
    char fullpath[512] = {};
    XPLMGetNthAircraftModel(XPLM_USER_AIRCRAFT, filename, fullpath);
    return std::string(fullpath);
}

std::string nudge_path() { return g_cache_dir + "/" + g_last_scan.aircraft_id + ".nudge"; }
std::string nofit_path() { return g_cache_dir + "/" + g_last_scan.aircraft_id + ".nofit"; }
std::string settings_path() { return g_cache_dir + "/settings.txt"; }

bool file_exists(const std::string& p) {
    if (FILE* f = std::fopen(p.c_str(), "r")) { std::fclose(f); return true; }
    return false;
}

void save_nudge() {
    if (g_last_scan.aircraft_id.empty()) return;
    if (FILE* f = std::fopen(nudge_path().c_str(), "w")) {
        std::fprintf(f, "%d %d\n",
                     static_cast<int>(std::lround(g_nudge_y * 1000.0f)),
                     static_cast<int>(std::lround(g_nudge_z * 1000.0f)));
        std::fclose(f);
    }
}

bool load_nudge() {
    g_nudge_y = g_nudge_z = 0.0f;
    if (FILE* f = std::fopen(nudge_path().c_str(), "r")) {
        int y_mm = 0, z_mm = 0;
        const bool ok = (std::fscanf(f, "%d %d", &y_mm, &z_mm) == 2);
        std::fclose(f);
        if (ok) {
            g_nudge_y = static_cast<float>(y_mm) / 1000.0f;
            g_nudge_z = static_cast<float>(z_mm) / 1000.0f;
            return true;
        }
    }
    return false;
}

// Settings are stored as integers so that the system locale cannot break them.
void save_settings() {
    if (FILE* f = std::fopen(settings_path().c_str(), "w")) {
        std::fprintf(f, "%d %d %d %d %d %d %d %d\n",
                     static_cast<int>(std::lround(g_ui_scale * 100.0f)),
                     g_controller.mode == ice::Mode::ManualTest ? 1 : 0,
                     g_controller.exterior_opt ? 1 : 0,
                     g_controller.ground_frost_opt ? 1 : 0,
                     g_controller.glass_ice_opt ? 1 : 0,
                     g_nudge_step_idx,
                     g_glass_style,
                     g_glass_double_sided ? 1 : 0);
        std::fclose(f);
    }
}

void load_settings() {
    if (FILE* f = std::fopen(settings_path().c_str(), "r")) {
        int scale = 100, manual = 0, e = 1, gr = 1, gl = 1, step = 1, gstyle = 0, gdouble = 1;
        const int n = std::fscanf(f, "%d %d %d %d %d %d %d %d",
                                  &scale, &manual, &e, &gr, &gl, &step, &gstyle, &gdouble);
        if (n >= 6) {
            g_ui_scale = std::clamp(static_cast<float>(scale) / 100.0f, 0.75f, 2.0f);
            // the mode is deliberately not restored: every session starts in Auto Weather
            g_controller.exterior_opt = e != 0;
            g_controller.ground_frost_opt = gr != 0;
            g_controller.glass_ice_opt = gl != 0;
            g_nudge_step_idx = std::clamp(step, 0, 3);
            if (n >= 7) g_glass_style = std::clamp(gstyle, 0, 1);
            if (n >= 8) g_glass_double_sided = gdouble != 0;
        }
        std::fclose(f);
    }
}

ice::BuildConfig config_from_profile(const ice::AircraftProfile& p) {
    ice::BuildConfig cfg;
    if (p.has_offset_mm)       cfg.base_offset_m       = std::clamp(p.offset_mm, 2.0f, 40.0f) / 1000.0f;
    if (p.has_tile_scale)      cfg.tile_scale_m        = p.tile_scale;
    if (p.has_ground_tile)     cfg.ground_tile_scale_m = p.ground_tile;
    if (p.has_windward_min)    cfg.windward_keep_min   = p.windward_min;
    if (p.has_ground_up_min)   cfg.ground_up_min       = p.ground_up_min;
    if (p.has_curvature_boost) cfg.curvature_boost     = p.curvature_boost;
    if (p.has_enable_glass)    cfg.enable_glass_ice    = p.enable_glass;
    if (p.has_glass_double)    cfg.glass_double_sided  = p.glass_double;
    if (p.has_probe_pos) {
        cfg.enable_probe = true;
        cfg.probe_pos_m  = {p.probe_x_m, p.probe_y_m, p.probe_z_m};
    }
    return cfg;
}

void rebuild_for_current_aircraft() {
    destroy_instances();
    const std::string acf = get_user_acf_path();
    if (acf.empty()) { set_status("No user aircraft yet"); return; }

    log_msg("Scanning aircraft: " + acf);
    g_last_scan = ice::scan_acf(acf);
    g_last_profile = ice::load_aircraft_profile(g_plugin_dir + "/profiles", g_last_scan.aircraft_id, acf);
    g_build_cfg = config_from_profile(g_last_profile);
    g_build_cfg.glass_style = g_glass_style;
    g_build_cfg.glass_double_sided = g_glass_double_sided;

    if (!load_nudge() && g_last_profile.has_nudge_default) {
        g_nudge_y = g_last_profile.nudge_y_m;
        g_nudge_z = g_last_profile.nudge_z_m;
    }
    g_suggest_autofit =
        !file_exists(g_plugin_dir + "/profiles/" + g_last_scan.aircraft_id + ".ini") && !file_exists(nofit_path());

    g_last_stats = ice::build_ice_cache(g_last_scan, g_cache_dir, g_build_cfg, "../textures",
                                        eval_dref_in_xp, &g_last_profile);
    if (!g_last_stats.ok) {
        set_status("Build failed: " + g_last_stats.error);
        return;
    }

    g_wings.load(g_last_stats.wings_stage_paths);
    g_engines.load(g_last_stats.engines_stage_paths);
    g_unheated.load(g_last_stats.unheated_stage_paths);
    g_frost.load(g_last_stats.ground_stage_paths);
    g_frost_edge.load(g_last_stats.ground_edge_stage_paths);
    g_cabin.load(g_last_stats.glass_stage_paths);
    g_cockpit.load(g_last_stats.cockpit_stage_paths);
    g_probe.load(g_last_stats.probe_stage_paths);

    char summary[256];
    std::snprintf(summary, sizeof(summary), "Ready: %s  (rime %zu, frost %zu, glass %zu tris, %d hidden)",
                  g_last_scan.aircraft_id.c_str(), g_last_stats.exterior_tris,
                  g_last_stats.ground_frost_tris, g_last_stats.glass_tris, g_last_stats.hidden_src_objs);
    set_status(summary);
}

void schedule_rebuild(float delay_s) { g_rebuild_in = (std::max)(delay_s, 0.0f); }

void on_aircraft_loaded() {
    destroy_instances();
    g_controller.reset();
    g_last_stats = {};
    g_since_load = 0.0f;
    g_next_check = 0.0f;
    g_auto_builds = 0;
    g_suggest_autofit = false;
    set_status("Waiting for the aircraft to initialise...");
    schedule_rebuild(kLoadDelay);
}

void rebuild_tick(float dt) {
    g_since_load += dt;
    if (g_rebuild_in >= 0.0f) {
        g_rebuild_in -= dt;
        if (g_rebuild_in <= 0.0f) {
            g_rebuild_in = -1.0f;
            rebuild_for_current_aircraft();
            g_next_check = g_since_load + 2.0f;
        }
        return;
    }
    if (g_since_load < g_next_check || g_auto_builds >= kMaxAutoBuild) return;
    const bool early = g_since_load < kWatchWindow;
    g_next_check = g_since_load + (early ? 2.0f : 10.0f);

    std::vector<ice::DrefCheck> watch;
    for (const auto& c : g_last_stats.dref_checks)
        // after start-up only whole-object switches (engine variant, livery parts) matter
        if (early || c.kind == ice::DrefCheck::ObjHide) watch.push_back(c);

    const bool nothing_built = !g_last_stats.ok && early && g_since_load > 12.0f && g_auto_builds == 0;
    if (nothing_built || ice::dref_checks_changed(watch, eval_dref_in_xp)) {
        ++g_auto_builds;
        set_status("Aircraft configuration changed - rebuilding");
        schedule_rebuild(1.5f);
    }
}

void auto_fit_current_aircraft() {
    if (g_last_scan.aircraft_id.empty() || g_last_stats.span_m <= 0.0f) {
        set_status("Auto-Fit: wait until the aircraft has been built");
        return;
    }
    g_nudge_y = g_nudge_z = 0.0f;
    save_nudge();

    const std::string prof_dir = g_plugin_dir + "/profiles";
    MKDIR(prof_dir.c_str());
    const std::string prof_file = prof_dir + "/" + g_last_scan.aircraft_id + ".ini";
    FILE* f = std::fopen(prof_file.c_str(), "w");
    if (!f) { set_status("Auto-Fit: cannot write " + prof_file); return; }

    // Scale with the wingspan measured from the parsed meshes (737 / A320 = ~35 m).
    const float span = g_last_stats.span_m;
    const float rel = std::clamp(span / 35.0f, 0.3f, 1.9f);
    // integers only: the printf decimal separator depends on the system locale
    const int off_tenths = static_cast<int>(std::lround(std::clamp(6.0f + span * 0.06f, 6.0f, 10.0f) * 10.0f));
    const int tile_c = static_cast<int>(std::lround(std::clamp(rel, 0.6f, 1.5f) * 100.0f));
    const int gnd_c  = static_cast<int>(std::lround(std::clamp(3.2f * rel, 1.8f, 4.5f) * 100.0f));
    std::fprintf(f, "# Auto-fitted by IceOverlay 2.1 for %s (span %d m, length %d m)\n",
                 g_last_scan.aircraft_id.c_str(), static_cast<int>(std::lround(span)),
                 static_cast<int>(std::lround(g_last_stats.length_m)));
    std::fprintf(f, "offset_mm          = %d.%d\n", off_tenths / 10, off_tenths % 10);
    std::fprintf(f, "tile_scale         = %d.%02d\n", tile_c / 100, tile_c % 100);
    std::fprintf(f, "ground_tile_scale  = %d.%02d\n", gnd_c / 100, gnd_c % 100);
    std::fprintf(f, "windward_min       = 0.22\n");
    std::fprintf(f, "ground_up_min      = 0.28\n");
    std::fprintf(f, "curvature_boost    = 0.35\n");
    std::fclose(f);
    set_status("Auto-Fit saved profile: " + g_last_scan.aircraft_id + ".ini");
    schedule_rebuild(0.0f);
}

// ---------------------------------------------------------------------------------------------
// Sim data
// ---------------------------------------------------------------------------------------------
float read_num(XPLMDataRef ref, float fallback) {
    if (!ref) return fallback;
    const XPLMDataTypeID t = XPLMGetDataRefTypes(ref);
    if (t & xplmType_Float)  return XPLMGetDataf(ref);
    if (t & xplmType_Double) return static_cast<float>(XPLMGetDatad(ref));
    if (t & xplmType_Int)    return static_cast<float>(XPLMGetDatai(ref));
    if (t & xplmType_FloatArray) {
        float v = 0.0f;
        return XPLMGetDatavf(ref, &v, 0, 1) == 1 ? v : fallback;
    }
    if (t & xplmType_IntArray) {
        int v = 0;
        return XPLMGetDatavi(ref, &v, 0, 1) == 1 ? static_cast<float>(v) : fallback;
    }
    return fallback;
}

// Largest element of an array dataref (or the scalar value).
float read_max(XPLMDataRef ref) {
    if (!ref) return 0.0f;
    const XPLMDataTypeID t = XPLMGetDataRefTypes(ref);
    if (t & xplmType_FloatArray) {
        float arr[8] = {};
        const int n = XPLMGetDatavf(ref, arr, 0, 8);
        float m = 0.0f;
        for (int i = 0; i < n; ++i) m = (std::max)(m, arr[i]);
        return m;
    }
    if (t & xplmType_IntArray) {
        int arr[8] = {};
        const int n = XPLMGetDatavi(ref, arr, 0, 8);
        int m = 0;
        for (int i = 0; i < n; ++i) m = (std::max)(m, arr[i]);
        return static_cast<float>(m);
    }
    return read_num(ref, 0.0f);
}

bool profile_dref_on(const std::string& name) {
    float v = 0.0f;
    return !name.empty() && eval_dref_in_xp(name, v) && v > 0.5f;
}

ice::SimInputs read_sim() {
    ice::SimInputs in;
    in.frm_ice_left    = read_num(g_ref.frm_ice, 0.0f);
    in.frm_ice_right   = read_num(g_ref.frm_ice2, 0.0f);
    in.inlet_ice_max   = read_max(g_ref.inlet_ice);
    in.window_ice      = read_num(g_ref.window_ice, 0.0f);
    in.oat_deg_c       = read_num(g_ref.oat, 15.0f);
    in.has_le_temp     = g_ref.le_temp != nullptr;
    in.le_temp_deg_c   = read_num(g_ref.le_temp, 15.0f);
    in.airspeed_ms     = read_num(g_ref.tas, 0.0f);
    in.precip_ratio    = read_num(g_ref.rain, 0.0f);
    in.visibility_m    = read_num(g_ref.visibility, 40000.0f);
    in.ground_speed_ms = read_num(g_ref.groundspeed, 0.0f);
    in.on_ground       = read_num(g_ref.onground, 1.0f) > 0.5f;

    ice::CloudLayer layers[3];
    for (int i = 0; i < 3; ++i) {
        layers[i].base_m = read_num(g_ref.cloud_base[i], 0.0f);
        layers[i].tops_m = read_num(g_ref.cloud_tops[i], 0.0f);
        if (g_ref.cloud_cov[i]) {
            layers[i].coverage = read_num(g_ref.cloud_cov[i], 0.0f);
        } else {
            // cloud_type: 0 clear, 1 cirrus, 2 scattered, 3 broken, 4 overcast, 5 stratus
            const int type = static_cast<int>(read_num(g_ref.cloud_type[i], 0.0f));
            layers[i].coverage = type >= 4 ? 6.0f : (type == 3 ? 4.0f : (type == 2 ? 2.0f : 0.0f));
        }
    }
    in.cloud_factor = ice::cloud_factor_at(layers, 3, read_num(g_ref.elevation, 0.0f));

    in.window_heat_on = read_max(g_ref.window_heat) > 0.5f || profile_dref_on(g_last_profile.window_heat_dataref);
    in.wing_deice_on = profile_dref_on(g_last_profile.wing_heat_dataref);
    for (XPLMDataRef r : g_ref.wing_heat)  in.wing_deice_on = in.wing_deice_on || read_max(r) > 0.5f;
    in.inlet_heat_on = profile_dref_on(g_last_profile.inlet_heat_dataref);
    for (XPLMDataRef r : g_ref.inlet_heat) in.inlet_heat_on = in.inlet_heat_on || read_max(r) > 0.5f;
    return in;
}

XPLMDataRef find_layer_ref(const char* base, int i) {
    char name[128];
    std::snprintf(name, sizeof(name), "%s[%d]", base, i);
    return XPLMFindDataRef(name);
}

void find_sim_refs() {
    g_ref.frm_ice    = XPLMFindDataRef("sim/flightmodel/failures/frm_ice");
    g_ref.frm_ice2   = XPLMFindDataRef("sim/flightmodel/failures/frm_ice2");
    g_ref.inlet_ice  = XPLMFindDataRef("sim/flightmodel/failures/inlet_ice_per_engine");
    g_ref.window_ice = XPLMFindDataRef("sim/flightmodel/failures/window_ice");
    g_ref.oat        = XPLMFindDataRef("sim/weather/temperature_ambient_c");
    g_ref.le_temp    = XPLMFindDataRef("sim/weather/temperature_le_c");
    g_ref.tas        = XPLMFindDataRef("sim/flightmodel/position/true_airspeed");
    g_ref.rain       = XPLMFindDataRef("sim/weather/rain_percent");
    g_ref.visibility = XPLMFindDataRef("sim/weather/visibility_reported_m");
    g_ref.elevation  = XPLMFindDataRef("sim/flightmodel/position/elevation");
    g_ref.groundspeed = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
    g_ref.onground   = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    g_ref.window_heat   = XPLMFindDataRef("sim/cockpit2/ice/ice_window_heat_on");
    g_ref.wing_heat[0]  = XPLMFindDataRef("sim/cockpit/switches/anti_ice_surf_heat");
    g_ref.wing_heat[1]  = XPLMFindDataRef("sim/cockpit2/ice/ice_surfce_heat_on");   // sic: sim spelling
    g_ref.wing_heat[2]  = XPLMFindDataRef("sim/cockpit2/ice/ice_surface_hot_bleed_air_on");
    g_ref.inlet_heat[0] = XPLMFindDataRef("sim/cockpit2/ice/ice_inlet_heat_on");
    g_ref.inlet_heat[1] = XPLMFindDataRef("sim/cockpit2/ice/ice_inlet_heat_on_per_engine");
    for (int i = 0; i < 3; ++i) {
        g_ref.cloud_base[i] = find_layer_ref("sim/weather/cloud_base_msl_m", i);
        g_ref.cloud_tops[i] = find_layer_ref("sim/weather/cloud_tops_msl_m", i);
        g_ref.cloud_cov[i]  = find_layer_ref("sim/weather/cloud_coverage", i);
        g_ref.cloud_type[i] = find_layer_ref("sim/weather/cloud_type", i);
    }
    g_ref.paused    = XPLMFindDataRef("sim/time/paused");
    g_ref.sim_speed = XPLMFindDataRef("sim/time/sim_speed");
    g_ref.x   = XPLMFindDataRef("sim/flightmodel/position/local_x");
    g_ref.y   = XPLMFindDataRef("sim/flightmodel/position/local_y");
    g_ref.z   = XPLMFindDataRef("sim/flightmodel/position/local_z");
    g_ref.phi = XPLMFindDataRef("sim/flightmodel/position/phi");
    g_ref.psi = XPLMFindDataRef("sim/flightmodel/position/psi");
    g_ref.the = XPLMFindDataRef("sim/flightmodel/position/theta");
}

float flight_loop_cb(float elapsed, float, int, void*) {
    const float dt = std::clamp(elapsed, 0.0f, 0.5f);
    rebuild_tick(dt);

    if (!g_controller.enabled) {
        hide_all_instances();
        return -1.0f;
    }

    g_last_inputs = read_sim();
    // weather accumulates in sim time (pause, time acceleration); manual sliders stay responsive
    float sim_dt = dt;
    if (g_controller.mode == ice::Mode::AutoWeather) {
        if (read_num(g_ref.paused, 0.0f) > 0.5f) sim_dt = 0.0f;
        else sim_dt = dt * (std::max)(read_num(g_ref.sim_speed, 1.0f), 0.0f);
    }
    const ice::IceOutputs out = g_controller.update(sim_dt, g_last_inputs);

    if (!g_ref.x || !g_ref.y || !g_ref.z || !g_ref.phi || !g_ref.psi || !g_ref.the) return -1.0f;

    XPLMDrawInfo_t di{};
    di.structSize = sizeof(di);
    di.pitch   = XPLMGetDataf(g_ref.the);
    di.heading = XPLMGetDataf(g_ref.psi);
    di.roll    = XPLMGetDataf(g_ref.phi);
    // add the manual correction in double precision, round to the SDK's floats only once
    const ice::Vec3 n = ice::body_to_local({0.0f, g_nudge_y, g_nudge_z}, di.roll, di.pitch, di.heading);
    di.x = static_cast<float>(XPLMGetDatad(g_ref.x) + n.x);
    di.y = static_cast<float>(XPLMGetDatad(g_ref.y) + n.y);
    di.z = static_cast<float>(XPLMGetDatad(g_ref.z) + n.z);

    g_wings.update(out.wings_level, di);
    g_engines.update(out.engines_level, di);
    g_unheated.update(out.unheated_level, di);
    g_frost.update(out.ground_frost_level, di);
    g_frost_edge.update(out.ground_frost_level, di);
    g_cabin.update(out.glass_level, di);
    g_cockpit.update(out.cockpit_glass_level, di);
    // the thin detector probe collects ice about 2.8x faster than an unheated leading edge
    g_probe.update(std::clamp(out.unheated_level * 2.8f, 0.0f, 1.0f), di);
    return -1.0f;
}

// ---------------------------------------------------------------------------------------------
// UI bridge (see ui/ice_ui.h)
// ---------------------------------------------------------------------------------------------
std::string describe_weather(const ice::SimInputs& in, float drive, float tat) {
    const char* what = "No icing conditions";
    if (in.wing_deice_on && drive > 0.05f) what = "Icing, wing anti-ice on";
    else if (drive > 0.5f) what = "Icing: heavy";
    else if (drive > 0.05f) what = "Icing: light";
    else if (in.on_ground && in.oat_deg_c <= 1.0f) what = "Frost conditions";
    else if (tat > 2.0f && in.oat_deg_c <= 0.0f) what = "Ram heating keeps surfaces above freezing";
    return what;
}

void ui_fill_model(iceui::Model& m, void*) {
    const ice::IceOutputs& o = g_controller.current();
    m.manual = g_controller.mode == ice::Mode::ManualTest;
    m.target[0] = m.manual ? g_controller.test_ext_level : o.exterior_level;
    m.target[1] = m.manual ? g_controller.test_ground_level : o.ground_frost_level;
    m.target[2] = m.manual ? g_controller.test_glass_level : o.glass_level;
    m.zone_enabled[0] = g_controller.exterior_opt;
    m.zone_enabled[1] = g_controller.ground_frost_opt;
    m.zone_enabled[2] = g_controller.glass_ice_opt;
    m.nudge_step_idx = g_nudge_step_idx;
    m.ui_scale = g_ui_scale;
    m.glass_style = g_glass_style;
    m.glass_double_sided = g_glass_double_sided;
    m.live[0] = o.exterior_level;
    m.live[1] = o.ground_frost_level;
    m.live[2] = (std::max)(o.glass_level, o.cockpit_glass_level);

    const ice::SimInputs& in = g_last_inputs;
    iceui::WeatherView& w = m.wx;
    w.valid = g_controller.enabled;
    w.oat_c = in.oat_deg_c;
    w.tat_c = g_controller.tat_c();
    w.airspeed_ms = in.airspeed_ms;
    w.precip = in.precip_ratio;
    w.cloud = in.cloud_factor;
    w.icing_drive = g_controller.icing_drive();
    w.sim_airframe_ice = (std::max)(in.frm_ice_left, in.frm_ice_right);
    w.on_ground = in.on_ground;
    w.wing_anti_ice = in.wing_deice_on;
    w.inlet_anti_ice = in.inlet_heat_on;
    w.window_heat = in.window_heat_on;
    w.wings_level = o.wings_level;
    w.engines_level = o.engines_level;
    w.unheated_level = o.unheated_level;
    w.condition = describe_weather(in, w.icing_drive, w.tat_c);

    m.aircraft_id = g_last_scan.aircraft_id;
    m.profile_text.clear();
    for (const auto& f : g_last_profile.applied_files) m.profile_text += (m.profile_text.empty() ? "" : " + ") + f;
    if (m.profile_text.empty()) m.profile_text = "auto defaults";
    m.cg_y_m = g_last_scan.cg_y_m;
    m.cg_z_m = g_last_scan.cg_z_m;
    m.nudge_y_m = g_nudge_y;
    m.nudge_z_m = g_nudge_z;
    m.tris[0] = g_last_stats.exterior_tris;
    m.tris[1] = g_last_stats.ground_frost_tris;
    m.tris[2] = g_last_stats.glass_tris;
    m.hidden_objs = g_last_stats.hidden_src_objs;
    m.excluded_objs = g_last_stats.excluded_src_objs;
    m.stage_count = g_build_cfg.stage_count;
    m.build_busy = g_rebuild_in >= 0.0f;
    m.build_countdown_s = (std::max)(g_rebuild_in, 0.0f);
    m.suggest_autofit = g_suggest_autofit && g_last_stats.ok;
    m.status_line = g_status;
}

void set_manual(bool manual) {
    if (manual == (g_controller.mode == ice::Mode::ManualTest)) return;
    if (manual) {   // start the sliders from what is on screen
        const ice::IceOutputs& o = g_controller.current();
        g_controller.test_ext_level = o.exterior_level;
        g_controller.test_ground_level = o.ground_frost_level;
        g_controller.test_glass_level = o.glass_level;
    }
    g_controller.mode = manual ? ice::Mode::ManualTest : ice::Mode::AutoWeather;
}

void ui_apply(iceui::Model& m, iceui::Commands& c, void*) {
    set_manual(m.manual);
    if (g_controller.mode == ice::Mode::ManualTest) {
        g_controller.test_ext_level = m.target[0];
        g_controller.test_ground_level = m.target[1];
        g_controller.test_glass_level = m.target[2];
    }
    g_controller.exterior_opt = m.zone_enabled[0];
    g_controller.ground_frost_opt = m.zone_enabled[1];
    g_controller.glass_ice_opt = m.zone_enabled[2];
    g_nudge_step_idx = std::clamp(m.nudge_step_idx, 0, 3);
    g_ui_scale = std::clamp(m.ui_scale, 0.75f, 2.0f);
    g_glass_style = std::clamp(m.glass_style, 0, 1);
    g_glass_double_sided = m.glass_double_sided;

    if (c.all_off)  g_controller.set_all_test(0.0f);
    if (c.all_full) g_controller.set_all_test(1.0f);
    if (c.nudge_dy_steps != 0 || c.nudge_dz_steps != 0 || c.nudge_reset) {
        const float step = m.nudge_steps_m[g_nudge_step_idx];
        g_nudge_y += step * static_cast<float>(c.nudge_dy_steps);
        g_nudge_z += step * static_cast<float>(c.nudge_dz_steps);
        if (c.nudge_reset) g_nudge_y = g_nudge_z = 0.0f;
        save_nudge();
    }
    if (c.dismiss_autofit) {
        g_suggest_autofit = false;
        if (FILE* f = std::fopen(nofit_path().c_str(), "w")) std::fclose(f);
    }
    if (c.autofit) { g_suggest_autofit = false; auto_fit_current_aircraft(); }
    if (c.rebuild) { g_auto_builds = 0; schedule_rebuild(0.0f); }
    if (c.settings_changed) save_settings();
    c = iceui::Commands{};
}

void menu_cb(void*, void* item_ref) {
    switch (static_cast<int>(reinterpret_cast<intptr_t>(item_ref))) {
        case 1: iceui::window_toggle(); break;
        case 2: set_manual(false); break;
        case 3: g_controller.set_all_test(0.0f); break;
        case 4: g_controller.set_all_test(0.25f); break;
        case 5: g_controller.set_all_test(0.50f); break;
        case 6: g_controller.set_all_test(0.75f); break;
        case 7: g_controller.set_all_test(1.00f); break;
        case 8: g_controller.glass_ice_opt = !g_controller.glass_ice_opt; save_settings(); break;
        case 9: g_controller.ground_frost_opt = !g_controller.ground_frost_opt; save_settings(); break;
        case 10: g_auto_builds = 0; schedule_rebuild(0.0f); break;
        case 11: auto_fit_current_aircraft(); break;
        default: break;
    }
}

XPLMDataRef register_float(const char* name, XPLMGetDataf_f getter) {
    return XPLMRegisterDataAccessor(name, xplmType_Float, 0, nullptr, nullptr, getter, nullptr, nullptr, nullptr,
                                    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
}

} // namespace

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc) {
    XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
    std::strcpy(outName, "IceOverlay");
    std::strcpy(outSig,  "local.iceoverlay.xp11");
    std::strcpy(outDesc, "Visual aircraft and windshield icing for X-Plane 11");

    g_plugin_dir = get_plugin_root_dir();
    g_cache_dir  = g_plugin_dir + "/cache";
    MKDIR(g_cache_dir.c_str());
    load_settings();

    // Registered before any OBJ is loaded, so the sim can resolve the instance dataref.
    g_dref_ice_level    = register_float("iceoverlay/ice_level", get_ice_level_cb);
    register_float("iceoverlay/wings_level", get_wings_level_cb);
    register_float("iceoverlay/engines_level", get_engines_level_cb);
    register_float("iceoverlay/unheated_level", get_unheated_level_cb);
    g_dref_ground_frost = register_float("iceoverlay/ground_frost_level", get_ground_frost_cb);
    g_dref_glass_ice    = register_float("iceoverlay/glass_ice_level", get_glass_ice_cb);
    g_dref_stage        = register_float("iceoverlay/stage_level", get_zero_cb);
    find_sim_refs();

    g_menu_item = XPLMAppendMenuItem(XPLMFindPluginsMenu(), "IceOverlay", nullptr, 1);
    g_menu_id   = XPLMCreateMenu("IceOverlay", XPLMFindPluginsMenu(), g_menu_item, menu_cb, nullptr);
    auto item = [](const char* label, int id) {
        XPLMAppendMenuItem(g_menu_id, label, reinterpret_cast<void*>(static_cast<intptr_t>(id)), 1);
    };
    item("Open IceOverlay...", 1);
    XPLMAppendMenuSeparator(g_menu_id);
    item("Mode: Auto Weather", 2);
    item("Test Ice: 0% (Off)", 3);
    item("Test Ice: 25%", 4);
    item("Test Ice: 50%", 5);
    item("Test Ice: 75%", 6);
    item("Test Ice: 100%", 7);
    XPLMAppendMenuSeparator(g_menu_id);
    item("Toggle Window Frost", 8);
    item("Toggle Ground Frost", 9);
    item("Auto-Fit Current Aircraft", 11);
    item("Rebuild Aircraft Cache", 10);

    iceui::Host host;
    host.fill_model = ui_fill_model;
    host.apply = ui_apply;
    iceui::window_init(host, g_plugin_dir);

    XPLMCreateFlightLoop_t fl{};
    fl.structSize = sizeof(fl);
    fl.phase = xplm_FlightLoop_Phase_AfterFlightModel;
    fl.callbackFunc = flight_loop_cb;
    g_fl_id = XPLMCreateFlightLoop(&fl);
    XPLMScheduleFlightLoop(g_fl_id, -1.0f, 1);

    log_msg("v2.1 started. Dir: " + g_plugin_dir);
    return 1;
}

PLUGIN_API void XPluginStop(void) {
    if (g_fl_id) { XPLMDestroyFlightLoop(g_fl_id); g_fl_id = nullptr; }
    iceui::window_destroy();
    destroy_instances();
    if (g_menu_id) { XPLMDestroyMenu(g_menu_id); g_menu_id = nullptr; }
    if (g_menu_item >= 0) { XPLMRemoveMenuItem(XPLMFindPluginsMenu(), g_menu_item); g_menu_item = -1; }
    for (XPLMDataRef* r : {&g_dref_ice_level, &g_dref_ground_frost, &g_dref_glass_ice, &g_dref_stage}) {
        if (*r) XPLMUnregisterDataAccessor(*r);
        *r = nullptr;
    }
}

PLUGIN_API int XPluginEnable(void) {
    g_controller.enabled = true;
    on_aircraft_loaded();
    return 1;
}

PLUGIN_API void XPluginDisable(void) {
    g_controller.enabled = false;
    hide_all_instances();
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, int msg, void* param) {
    if (reinterpret_cast<intptr_t>(param) != 0) return;   // user aircraft only
    if (msg == XPLM_MSG_PLANE_LOADED) {
        on_aircraft_loaded();
    } else if (msg == XPLM_MSG_PLANE_UNLOADED) {
        g_rebuild_in = -1.0f;
        g_last_stats = {};
        destroy_instances();
    } else if (msg == XPLM_MSG_LIVERY_LOADED) {
        g_auto_builds = 0;   // a livery may switch parts on or off: watch again
        g_next_check = 0.0f;
    }
}
