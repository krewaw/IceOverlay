// IceOverlay v2.6.12 - lightweight X-Plane 11 (Vulkan & OpenGL) visual icing plugin.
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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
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
bool  g_glass_double_sided = true;
float g_ui_scale = 1.0f;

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

// ---- moving parts ----------------------------------------------------------------------------
// The ice OBJs are animated by our own proxy datarefs; each frame the aircraft's values are read
// and handed to every instance. Value i belongs to ice::anim_proxy_name(i).
struct AnimSource {
    std::string name;                 // dataref without the [index]
    int index = -1;
    XPLMDataRef ref = nullptr;
};
std::vector<AnimSource> g_anim_sources;
std::vector<std::string> g_instance_names;         // proxies in use + stage_level
float g_anim_values[ice::kMaxAnimDrefs + 4] = {};
size_t g_res_idx = 1;  // index of res_x in g_instance_names / g_anim_values (stage_level is g_res_idx - 1)
float g_res_val[3] = {};
float g_res_log_timer = 0.0f;
XPLMDataRef g_dref_anim[ice::kMaxAnimDrefs] = {};
XPLMDataRef g_dref_res[3] = {};
float g_anim_retry = 0.0f;

static float get_res_cb(void* refcon) {
    return g_res_val[reinterpret_cast<intptr_t>(refcon)];
}

static float get_anim_cb(void* refcon) {
    return g_anim_values[reinterpret_cast<intptr_t>(refcon)];
}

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
        std::vector<const char*> drefs;
        for (const auto& n : g_instance_names) drefs.push_back(n.c_str());
        drefs.push_back(nullptr);
        destroy();
        for (const auto& p : paths) {
            XPLMObjectRef o = XPLMLoadObject(p.c_str());
            XPLMInstanceRef i = o ? XPLMCreateInstance(o, drefs.data()) : nullptr;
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
        XPLMInstanceSetPosition(insts[idx], &h, g_anim_values);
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
        if (g_res_idx > 0) g_anim_values[g_res_idx - 1] = level;  // per-zone iceoverlay/stage_level
        if (insts[idx]) XPLMInstanceSetPosition(insts[idx], &di, g_anim_values);
    }
};

StageSet g_wings, g_engine_l, g_engine_r, g_nose, g_unheated, g_frost, g_frost_edge, g_cabin, g_cockpit, g_probe;
StageSet* const g_sets[] = {&g_wings, &g_engine_l, &g_engine_r, &g_nose, &g_unheated, &g_frost, &g_frost_edge, &g_cabin, &g_cockpit, &g_probe};

XPLMFlightLoopID g_fl_id = nullptr;

// Published datarefs
XPLMDataRef g_dref_ice_level      = nullptr;
XPLMDataRef g_dref_wings_level    = nullptr;
XPLMDataRef g_dref_engines_level  = nullptr;
XPLMDataRef g_dref_engine_l_level = nullptr;
XPLMDataRef g_dref_engine_r_level = nullptr;
XPLMDataRef g_dref_unheated_level = nullptr;
XPLMDataRef g_dref_ground_frost   = nullptr;
XPLMDataRef g_dref_glass_ice      = nullptr;
XPLMDataRef g_dref_cockpit_glass  = nullptr;
bool        g_attached_mode       = false;
XPLMDataRef g_dref_stage          = nullptr;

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

static float get_ice_level_cb(void*)      { return g_controller.current().exterior_level; }
static float get_wings_level_cb(void*)    { return g_controller.current().wings_level; }
static float get_engines_level_cb(void*)  { return g_controller.current().engines_level; }
static float get_engine_l_level_cb(void*) { return g_controller.current().engine_l_level; }
static float get_engine_r_level_cb(void*) { return g_controller.current().engine_r_level; }
static float get_unheated_level_cb(void*) { return g_controller.current().unheated_level; }
static float get_ground_frost_cb(void*) { return g_controller.current().ground_frost_level; }
static float get_glass_ice_cb(void*)    { return g_controller.current().glass_level; }
static float get_cockpit_glass_cb(void*) { return g_controller.current().cockpit_glass_level; }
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
                     0, // reserved (was classic 512px glass style)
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
            if (n >= 8) g_glass_double_sided = gdouble != 0;
            g_ui_scale = std::clamp(static_cast<float>(scale) / 100.0f, 0.75f, 2.0f);
            // the mode is deliberately not restored: every session starts in Auto Weather
            g_controller.exterior_opt = e != 0;
            g_controller.ground_frost_opt = gr != 0;
            g_controller.glass_ice_opt = gl != 0;
            g_nudge_step_idx = std::clamp(step, 0, 3);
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
    if (p.has_ice_scale)       cfg.ice_scale           = p.ice_scale;
    if (p.has_enable_glass)    cfg.enable_glass_ice    = p.enable_glass;
    if (p.has_glass_double)    cfg.glass_double_sided  = p.glass_double;
    cfg.engines = p.engines;
    if (p.has_probe_pos) {
        cfg.enable_probe = true;
        cfg.probe_pos_m  = {p.probe_x_m, p.probe_y_m, p.probe_z_m};
    }
    return cfg;
}

void set_anim_sources(const std::vector<std::string>& names) {
    g_anim_sources.clear();
    g_instance_names.clear();
    std::memset(g_anim_values, 0, sizeof(g_anim_values));
    for (size_t i = 0; i < names.size() && i < static_cast<size_t>(ice::kMaxAnimDrefs); ++i) {
        AnimSource a;
        a.name = names[i];
        const size_t lb = a.name.find('[');
        if (lb != std::string::npos) {
            a.index = std::atoi(a.name.c_str() + lb + 1);
            a.name.resize(lb);
        }
        g_anim_sources.push_back(a);
        g_instance_names.push_back(ice::anim_proxy_name(static_cast<int>(i)));
    }
    g_instance_names.push_back("iceoverlay/stage_level");
    g_res_idx = g_instance_names.size();
    g_instance_names.push_back("iceoverlay/res_x");
    g_instance_names.push_back("iceoverlay/res_y");
    g_instance_names.push_back("iceoverlay/res_z");
    g_anim_retry = 0.0f;
}

void read_anim_values(float dt) {
    g_anim_retry -= dt;
    const bool retry = g_anim_retry <= 0.0f;
    if (retry) g_anim_retry = 2.0f;     // add-ons may register their datarefs late
    for (size_t i = 0; i < g_anim_sources.size(); ++i) {
        AnimSource& a = g_anim_sources[i];
        if (!a.ref && retry) a.ref = XPLMFindDataRef(a.name.c_str());
        if (!a.ref) continue;
        const XPLMDataTypeID t = XPLMGetDataRefTypes(a.ref);
        float v = g_anim_values[i];
        if (a.index >= 0) {
            int iv = 0;
            if (t & xplmType_FloatArray) XPLMGetDatavf(a.ref, &v, a.index, 1);
            else if ((t & xplmType_IntArray) && XPLMGetDatavi(a.ref, &iv, a.index, 1) == 1) v = static_cast<float>(iv);
        } else if (t & xplmType_Float)  v = XPLMGetDataf(a.ref);
        else if (t & xplmType_Double)   v = static_cast<float>(XPLMGetDatad(a.ref));
        else if (t & xplmType_Int)      v = static_cast<float>(XPLMGetDatai(a.ref));
        g_anim_values[i] = v;
    }
}

constexpr const char* kPluginVersion = "2.6.12";

std::string read_attached_version(const std::string& acf_path) {
    namespace fs = std::filesystem;
    if (acf_path.empty()) return "";
    const fs::path vp = fs::u8path(acf_path).parent_path() / "objects" / "iceoverlay_tex" / "version.txt";
    std::ifstream in(vp);
    if (!in.is_open()) return "";
    std::string v;
    std::getline(in, v);
    while (!v.empty() && (v.back() == '\r' || v.back() == '\n' || v.back() == ' ' || v.back() == '\t')) v.pop_back();
    return v;
}

std::vector<std::string> sync_attached_files(int& out_missing_tex, int& out_copied_tex) {
    namespace fs = std::filesystem;
    out_missing_tex = 0;
    out_copied_tex = 0;
    const fs::path obj_dir = fs::u8path(g_last_scan.acf_dir) / "objects";
    const fs::path dst_tex = obj_dir / "iceoverlay_tex";
    std::error_code ec;
    fs::create_directories(dst_tex, ec);

    // Copy only missing or changed textures (skips unnecessary ~18 MB rewrites on every rebuild).
    const fs::path src_tex = fs::u8path(g_plugin_dir) / "textures";
    for (const std::string& tf : ice::attached_texture_files()) {
        const fs::path sp = src_tex / tf;
        const fs::path dp = dst_tex / tf;
        if (!fs::exists(sp, ec)) {
            ++out_missing_tex;
            log_msg("Warning: missing texture in plugin folder: " + tf);
            ec.clear();
            continue;
        }
        bool need_copy = !fs::exists(dp, ec);
        ec.clear();
        if (!need_copy) {
            const auto ssz = fs::file_size(sp, ec);
            const auto dsz = fs::file_size(dp, ec);
            if (ec || ssz != dsz) need_copy = true;
            ec.clear();
        }
        if (!need_copy) {
            const auto smt = fs::last_write_time(sp, ec);
            const auto dmt = fs::last_write_time(dp, ec);
            if (ec || smt != dmt) need_copy = true;
            ec.clear();
        }
        if (need_copy) {
            fs::copy_file(sp, dp, fs::copy_options::overwrite_existing, ec);
            if (ec) {
                ++out_missing_tex;
                log_msg("Warning: failed to copy texture " + tf + ": " + ec.message());
                ec.clear();
            } else {
                ++out_copied_tex;
            }
        }
    }

    struct ZoneExport { const char* name; const char* dref; const std::vector<std::string>* paths; };
    const ZoneExport zones[] = {
        {"iceoverlay_wings.obj",    "iceoverlay/wings_level",         &g_last_stats.wings_stage_paths},
        {"iceoverlay_engine_l.obj", "iceoverlay/engine_l_level",      &g_last_stats.engine_l_stage_paths},
        {"iceoverlay_engine_r.obj", "iceoverlay/engine_r_level",      &g_last_stats.engine_r_stage_paths},
        {"iceoverlay_nose.obj",     "iceoverlay/unheated_level",      &g_last_stats.nose_stage_paths},
        {"iceoverlay_unheated.obj", "iceoverlay/unheated_level",      &g_last_stats.unheated_stage_paths},
        {"iceoverlay_ground.obj",   "iceoverlay/ground_frost_level",  &g_last_stats.ground_stage_paths},
        {"iceoverlay_glass.obj",    "iceoverlay/glass_ice_level",     &g_last_stats.glass_stage_paths},
        {"iceoverlay_cockpit.obj",  "iceoverlay/cockpit_glass_level", &g_last_stats.cockpit_stage_paths},
    };
    std::vector<std::string> exported;
    for (const auto& z : zones) {
        if (!z.paths || z.paths->empty()) continue;
        const std::string dst = (obj_dir / z.name).u8string();
        if (ice::export_attached_zone_obj(*z.paths, dst, "iceoverlay_tex", z.dref, g_last_stats.anim_drefs)) {
            exported.emplace_back(z.name);
        }
    }
    if (!exported.empty()) {
        std::ofstream vf(dst_tex / "version.txt", std::ios::trunc);
        if (vf.is_open()) vf << kPluginVersion << "\n";
    }
    return exported;
}

void rebuild_for_current_aircraft() {
    const auto build_start = std::chrono::steady_clock::now();
    destroy_instances();
    const std::string acf = get_user_acf_path();
    if (acf.empty()) { set_status("No user aircraft yet"); return; }

    log_msg("Scanning aircraft: " + acf);
    g_last_scan = ice::scan_acf(acf);
    g_attached_mode = ice::acf_has_iceoverlay_objs(acf);
    g_last_profile = ice::load_aircraft_profile(g_plugin_dir + "/profiles", g_last_scan.aircraft_id, acf);
    g_build_cfg = config_from_profile(g_last_profile);
    // User checkbox controls double-sided cockpit glass frost across all aircraft
    g_build_cfg.glass_double_sided = g_glass_double_sided;

    if (!load_nudge() && g_last_profile.has_nudge_default) {
        g_nudge_y = g_last_profile.nudge_y_m;
        g_nudge_z = g_last_profile.nudge_z_m;
    }
    // v2.6.12: do not prompt for Auto-Fit when a profile (e.g. toliss_airbus.ini) already matched.
    g_suggest_autofit =
        !g_last_profile.loaded_any &&
        !file_exists(g_plugin_dir + "/profiles/" + g_last_scan.aircraft_id + ".ini") &&
        !file_exists(nofit_path());

    g_last_stats = ice::build_ice_cache(g_last_scan, g_cache_dir, g_build_cfg, "../textures",
                                        eval_dref_in_xp, &g_last_profile);
    if (!g_last_stats.ok) {
        set_status("Build failed: " + g_last_stats.error);
        return;
    }

    set_anim_sources(g_last_stats.anim_drefs);
    read_anim_values(0.0f);
    g_wings.load(g_last_stats.wings_stage_paths);
    g_engine_l.load(g_last_stats.engine_l_stage_paths);
    g_engine_r.load(g_last_stats.engine_r_stage_paths);
    g_nose.load(g_last_stats.nose_stage_paths);
    g_unheated.load(g_last_stats.unheated_stage_paths);
    g_frost.load(g_last_stats.ground_stage_paths);
    g_frost_edge.load(g_last_stats.ground_edge_stage_paths);
    g_cabin.load(g_last_stats.glass_stage_paths);
    g_cockpit.load(g_last_stats.cockpit_stage_paths);
    g_probe.load(g_last_stats.probe_stage_paths);

    char summary[256];
    std::snprintf(summary, sizeof(summary), "Ready: %s  (W %zu / E %zu / U %zu, frost %zu, glass %zu, %zu anim)",
                  g_last_scan.aircraft_id.c_str(), g_last_stats.wings_tris, g_last_stats.engines_tris,
                  g_last_stats.unheated_tris, g_last_stats.ground_frost_tris, g_last_stats.glass_tris,
                  g_last_stats.anim_drefs.size());
    const long build_s = static_cast<long>(std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - build_start).count());
    std::snprintf(summary + std::strlen(summary), sizeof(summary) - std::strlen(summary),
                  " | built in %ld s", build_s);
    log_msg("Ice cache built in " + std::to_string(build_s) + " s");
    if (g_attached_mode) {
        int missing_tex = 0, copied_tex = 0;
        const auto synced = sync_attached_files(missing_tex, copied_tex);
        std::string tail = " | Updated " + std::to_string(synced.size()) + " OBJ8s";
        if (copied_tex > 0) tail += " (" + std::to_string(copied_tex) + " tex copied)";
        if (missing_tex > 0) tail += " (" + std::to_string(missing_tex) + " missing tex!)";
        tail += " - now click Developer -> Reload the Current Aircraft and Art to see changes.";
        set_status(std::string(summary) + tail);
        log_msg("Synced attached objects/ (" + std::to_string(synced.size()) + " OBJ8s, copied_tex=" +
                std::to_string(copied_tex) + ", missing_tex=" + std::to_string(missing_tex) + ")");
    } else {
        set_status(summary);
    }
}


void attach_current_aircraft_acf() {
    if (!g_last_stats.ok || g_last_scan.acf_path.empty()) {
        set_status("Attach .acf: build ice cache first");
        return;
    }
    int missing_tex = 0, copied_tex = 0;
    const auto attached_rels = sync_attached_files(missing_tex, copied_tex);
    if (attached_rels.empty()) {
        set_status("Attach .acf: no OBJ8 files exported");
        return;
    }
    std::string err;
    if (!ice::patch_acf_attach_objs(g_last_scan.acf_path, attached_rels,
                                    g_last_scan.cg_x_m,
                                    g_last_scan.cg_y_m + g_nudge_y,
                                    g_last_scan.cg_z_m + g_nudge_z, err)) {
        set_status("Attach .acf failed: " + err);
        return;
    }
    g_attached_mode = true;
    hide_all_instances();
    set_status("Attached " + std::to_string(attached_rels.size()) +
               " OBJ8(s) (0 jitter). Now click Developer -> Reload the Current Aircraft and Art to activate.");
}

void rollback_current_aircraft_acf() {
    namespace fs = std::filesystem;
    const std::string acf = get_user_acf_path();
    if (acf.empty()) { set_status("Rollback .acf: no user aircraft"); return; }
    std::string err;
    if (!ice::rollback_acf_backup(acf, err)) {
        set_status("Rollback .acf failed: " + err);
        return;
    }
    const fs::path obj_dir = fs::u8path(acf).parent_path() / "objects";
    for (const char* name : {"iceoverlay_wings.obj", "iceoverlay_engines.obj", "iceoverlay_nose.obj", "iceoverlay_unheated.obj",
                             "iceoverlay_ground.obj", "iceoverlay_glass.obj", "iceoverlay_cockpit.obj"}) {
        std::error_code ec;
        fs::remove(obj_dir / name, ec);
    }
    {
        std::error_code ec;
        fs::remove_all(obj_dir / "iceoverlay_tex", ec);
    }
    g_attached_mode = false;
    set_status("Removed IceOverlay OBJ8(s) from .acf. Reload aircraft.");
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
    const std::string acf = get_user_acf_path();
    g_attached_mode = ice::acf_has_iceoverlay_objs(acf);
    if (g_attached_mode) {
        const std::string attached_ver = read_attached_version(acf);
        if (attached_ver != kPluginVersion) {
            const std::string label = attached_ver.empty() ? "older/unknown" : ("v" + attached_ver);
            set_status("Outdated attached files (" + label + " -> v" + std::string(kPluginVersion) +
                       "). 1) Rebuild ice cache  2) Developer -> Reload the Current Aircraft and Art");
        } else {
            set_status("Attached mode (0 jitter). To update: 1) Rebuild ice cache  2) Developer -> Reload the Current Aircraft and Art");
        }
    } else {
        set_status("Click 'Rebuild ice cache' in Aircraft tab to build.");
    }
}

void rebuild_tick(float dt) {
    g_since_load += dt;
    if (g_rebuild_in >= 0.0f) {
        g_rebuild_in -= dt;
        if (g_rebuild_in <= 0.0f) {
            g_rebuild_in = -1.0f;
            rebuild_for_current_aircraft();
        }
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
    std::fprintf(f, "# Auto-fitted by IceOverlay 2.6.12 for %s (span %d m, length %d m)\n",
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
    in.inlet_heat_on = profile_dref_on(g_last_profile.inlet_heat_dataref) || read_max(g_ref.inlet_heat[0]) > 0.5f;
    if (g_ref.inlet_heat[1]) {
        const XPLMDataTypeID t = XPLMGetDataRefTypes(g_ref.inlet_heat[1]);
        if (t & xplmType_IntArray) {
            int arr[4] = {};
            const int n = XPLMGetDatavi(g_ref.inlet_heat[1], arr, 0, 4);
            if (n >= 2) {
                in.has_per_engine_heat = true;
                in.inlet_heat_l = arr[0] != 0;
                in.inlet_heat_r = arr[1] != 0;
            }
        } else if (t & xplmType_FloatArray) {
            float arr[4] = {};
            const int n = XPLMGetDatavf(g_ref.inlet_heat[1], arr, 0, 4);
            if (n >= 2) {
                in.has_per_engine_heat = true;
                in.inlet_heat_l = arr[0] > 0.5f;
                in.inlet_heat_r = arr[1] > 0.5f;
            }
        }
        if (!in.has_per_engine_heat) in.inlet_heat_on = in.inlet_heat_on || read_max(g_ref.inlet_heat[1]) > 0.5f;
    }
    if (g_ref.inlet_ice) {
        const XPLMDataTypeID t = XPLMGetDataRefTypes(g_ref.inlet_ice);
        if (t & xplmType_FloatArray) {
            float arr[4] = {};
            const int n = XPLMGetDatavf(g_ref.inlet_ice, arr, 0, 4);
            if (n >= 2) {
                in.has_per_engine_ice = true;
                in.inlet_ice_l = arr[0];
                in.inlet_ice_r = arr[1];
            }
        }
    }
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
    // Add manual correction in double precision, round to float once, and compensate the
    // sub-float residual inside the OBJ via ANIM_trans in aircraft body frame.
    const ice::Vec3 n = ice::body_to_local({0.0f, g_nudge_y, g_nudge_z}, di.roll, di.pitch, di.heading);
    const double wx = XPLMGetDatad(g_ref.x);
    const double wy = XPLMGetDatad(g_ref.y);
    const double wz = XPLMGetDatad(g_ref.z);
    const double tx = wx + n.x;
    const double ty = wy + n.y;
    const double tz = wz + n.z;
    di.x = static_cast<float>(tx);
    di.y = static_cast<float>(ty);
    di.z = static_cast<float>(tz);

    const ice::Vec3 res_local = {
        static_cast<float>(tx - static_cast<double>(di.x)),
        static_cast<float>(ty - static_cast<double>(di.y)),
        static_cast<float>(tz - static_cast<double>(di.z))
    };
    const ice::Vec3 res_body = ice::local_to_body(res_local, di.roll, di.pitch, di.heading);
    g_res_val[0] = res_body.x;
    g_res_val[1] = res_body.y;
    g_res_val[2] = res_body.z;
    if (g_res_idx + 2 < sizeof(g_anim_values) / sizeof(g_anim_values[0])) {
        g_anim_values[g_res_idx + 0] = res_body.x;
        g_anim_values[g_res_idx + 1] = res_body.y;
        g_anim_values[g_res_idx + 2] = res_body.z;
    }

    // Sub-float residual compensation stays active; 1 Hz Log.txt spam disabled in v2.6.
    (void)g_res_log_timer;

    read_anim_values(dt);
    if (g_attached_mode) { hide_all_instances(); return -1.0f; }
    g_wings.update(out.wings_level, di);
    g_engine_l.update(out.engine_l_level, di);
    g_engine_r.update(out.engine_r_level, di);
    g_nose.update(out.unheated_level, di);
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
    // The slider stands for every leading edge: with wing anti-ice on, the tail and nose still ice up
    // and the menu must not read 0 %.
    const float le_level = (std::max)({o.wings_level, o.engines_level, o.unheated_level});
    m.target[0] = m.manual ? g_controller.test_ext_level : le_level;
    m.target[1] = m.manual ? g_controller.test_ground_level : o.ground_frost_level;
    m.target[2] = m.manual ? g_controller.test_glass_level : o.glass_level;
    m.zone_enabled[0] = g_controller.exterior_opt;
    m.zone_enabled[1] = g_controller.ground_frost_opt;
    m.zone_enabled[2] = g_controller.glass_ice_opt;
    m.nudge_step_idx = g_nudge_step_idx;
    m.ui_scale = g_ui_scale;
    m.glass_double_sided = g_glass_double_sided;
    m.live[0] = le_level;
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
    w.inlet_anti_ice = in.inlet_heat_on || (in.has_per_engine_heat && (in.inlet_heat_l || in.inlet_heat_r));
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
    m.wings_tris = g_last_stats.wings_tris;
    m.engines_tris = g_last_stats.engines_tris;
    m.unheated_tris = g_last_stats.unheated_tris + g_last_stats.nose_tris;
    m.anim_dref_count = g_last_stats.anim_drefs.size();
    m.hidden_objs = g_last_stats.hidden_src_objs;
    m.excluded_objs = g_last_stats.excluded_src_objs;
    m.stage_count = g_build_cfg.stage_count;
    m.build_busy = g_rebuild_in >= 0.0f;
    m.build_countdown_s = (std::max)(g_rebuild_in, 0.0f);
    m.suggest_autofit = g_suggest_autofit && g_last_stats.ok;
    m.has_cache = g_last_stats.ok || g_attached_mode;
    m.status_line = g_status;
}

void set_manual(bool manual) {
    if (manual == (g_controller.mode == ice::Mode::ManualTest)) return;
    if (manual) {   // start the sliders from what is on screen
        const ice::IceOutputs& o = g_controller.current();
        g_controller.test_ext_level = (std::max)({o.wings_level, o.engines_level, o.unheated_level});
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
        case 12: attach_current_aircraft_acf(); break;
        case 13: rollback_current_aircraft_acf(); break;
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
    g_dref_ice_level      = register_float("iceoverlay/ice_level", get_ice_level_cb);
    g_dref_wings_level    = register_float("iceoverlay/wings_level", get_wings_level_cb);
    g_dref_engines_level  = register_float("iceoverlay/engines_level", get_engines_level_cb);
    g_dref_engine_l_level = register_float("iceoverlay/engine_l_level", get_engine_l_level_cb);
    g_dref_engine_r_level = register_float("iceoverlay/engine_r_level", get_engine_r_level_cb);
    g_dref_unheated_level = register_float("iceoverlay/unheated_level", get_unheated_level_cb);
    g_dref_ground_frost   = register_float("iceoverlay/ground_frost_level", get_ground_frost_cb);
    g_dref_glass_ice      = register_float("iceoverlay/glass_ice_level", get_glass_ice_cb);
    g_dref_cockpit_glass  = register_float("iceoverlay/cockpit_glass_level", get_cockpit_glass_cb);
    g_dref_stage          = register_float("iceoverlay/stage_level", get_zero_cb);
    static const char* kResNames[3] = {"iceoverlay/res_x", "iceoverlay/res_y", "iceoverlay/res_z"};
    for (int i = 0; i < 3; ++i) {
        void* refcon = reinterpret_cast<void*>(static_cast<intptr_t>(i));
        g_dref_res[i] = XPLMRegisterDataAccessor(kResNames[i], xplmType_Float, 0,
                                                 nullptr, nullptr, get_res_cb, nullptr, nullptr, nullptr,
                                                 nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                                 refcon, nullptr);
    }
    for (int i = 0; i < ice::kMaxAnimDrefs; ++i) {
        void* refcon = reinterpret_cast<void*>(static_cast<intptr_t>(i));
        g_dref_anim[i] = XPLMRegisterDataAccessor(ice::anim_proxy_name(i).c_str(), xplmType_Float, 0,
                                                  nullptr, nullptr, get_anim_cb, nullptr, nullptr, nullptr,
                                                  nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                                                  refcon, nullptr);
    }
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
    XPLMAppendMenuSeparator(g_menu_id);
    item("Attach to .acf (Zero Jitter)", 12);
    item("Rollback .acf (Remove Attached)", 13);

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

    log_msg("v2.6.12 started. Dir: " + g_plugin_dir);
    return 1;
}

PLUGIN_API void XPluginStop(void) {
    for (XPLMDataRef& r : g_dref_anim) { if (r) XPLMUnregisterDataAccessor(r); r = nullptr; }
    if (g_fl_id) { XPLMDestroyFlightLoop(g_fl_id); g_fl_id = nullptr; }
    iceui::window_destroy();
    destroy_instances();
    if (g_menu_id) { XPLMDestroyMenu(g_menu_id); g_menu_id = nullptr; }
    if (g_menu_item >= 0) { XPLMRemoveMenuItem(XPLMFindPluginsMenu(), g_menu_item); g_menu_item = -1; }
    for (XPLMDataRef& r : g_dref_res) { if (r) XPLMUnregisterDataAccessor(r); r = nullptr; }
    for (XPLMDataRef* r : {&g_dref_ice_level, &g_dref_wings_level, &g_dref_engines_level,
                           &g_dref_engine_l_level, &g_dref_engine_r_level,
                           &g_dref_unheated_level, &g_dref_ground_frost, &g_dref_glass_ice, &g_dref_cockpit_glass, &g_dref_stage}) {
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
