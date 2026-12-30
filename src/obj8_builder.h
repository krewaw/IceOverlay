#pragma once
#include "acf_parser.h"
#include "ice_math.h"
#include "profile_loader.h"
#include <functional>
#include <string>
#include <vector>

namespace ice {

// Growth stages per zone. All stages of a zone share ONE texture; only the alpha-test cutoff
// (ATTR_no_blend <cutoff>) differs, and exactly one stage per zone is drawn at a time.
constexpr int kIceStages = 16;

// Optional callback queried during cache build to skip hidden aircraft variants
// (_obj_hide_dataref and OBJ8 ANIM_hide / ANIM_show blocks, e.g. ToLiss CEO/NEO/windows).
using DrefEvalFn = std::function<bool(const std::string& dref_name, float& out_val)>;

// One visibility decision taken while building. Re-evaluating it later tells whether the
// aircraft finished initialising its datarefs (or changed variant) and the cache is stale.
struct DrefCheck {
    enum Kind { ObjHide, AnimHide, AnimShow };
    std::string name;
    float v1 = 0.0f, v2 = 0.0f;
    Kind  kind = ObjHide;
    bool  hidden = false;   // decision that was used for the build

    bool evaluate(const DrefEvalFn& eval) const;   // true = geometry is hidden right now
};

// True if at least one decision would be different now.
bool dref_checks_changed(const std::vector<DrefCheck>& checks, const DrefEvalFn& eval);

struct BuildConfig {
    float base_offset_m       = 0.0080f; // shell offset along the normal
    float tile_scale_m        = 1.00f;   // rime texture repeat along the leading edge (m)
    float ground_tile_scale_m = 3.20f;   // ground frost texture repeat (m)
    float windward_keep_min   = 0.22f;   // higher = narrower leading-edge band
    float ground_up_min       = 0.28f;   // higher = frost only on flatter top surfaces
    float curvature_boost     = 0.35f;   // higher = more surfaces count as "sharp edge"
    float min_island_area_m2  = 0.18f;   // prune tiny disconnected floating patches
    int   smooth_iters        = 3;       // normal-field smoothing (curvature uses at most 1)
    float edge_target_m       = 0.12f;   // subdivision size for the leading-edge / frost-edge bands
    float glass_rim_max_m     = 0.075f;  // widest frost rim from the window frame (~50% max feel)
    bool  animate_moving_parts = true;   // flaps, slats, doors ... carry their ice along
    bool  skip_animated_sub   = true;    // only if animate_moving_parts is off: drop moving geometry
    bool  enable_glass_ice    = true;
    bool  glass_double_sided  = true;    // show window frost from inside the cockpit too
    int   stage_count         = kIceStages;
    float ice_scale           = 0.0f;    // LE ice size factor; 0 = from the wing chord
    std::vector<EngineNacelle> engines;  // explicit inlet lips; empty -> all wing/tail go to Wings
    bool  enable_probe        = false;
    Vec3  probe_pos_m         = {0.0f, 0.0f, 0.0f};
};

struct BuildStats {
    bool ok = false;
    float size_scale = 1.0f;                 // applied ice size factor
    float fuselage_half_width_m = 0.0f;
    std::vector<std::string> exterior_stage_paths;     // aggregate / fallback (rime.png)
    std::vector<std::string> wings_stage_paths;        // wings + horizontal tail (rime.png)
    std::vector<std::string> engines_stage_paths;      // engine inlet lips aggregate/fallback
    std::vector<std::string> engine_l_stage_paths;     // left engine inlet lip (x < 0)
    std::vector<std::string> engine_r_stage_paths;     // right engine inlet lip (x >= 0)
    std::vector<std::string> unheated_stage_paths;     // vertical tail + other unheated (rime.png)
    std::vector<std::string> nose_stage_paths;         // separate nose cap (triplanar rime.png)
    std::vector<std::string> ground_stage_paths;       // flat top surfaces (frost.png)
    std::vector<std::string> ground_edge_stage_paths;  // feathered border of the frost (frost_edge.png)
    std::vector<std::string> glass_stage_paths;        // cabin window rims (glass.png)
    std::vector<std::string> cockpit_stage_paths;      // cockpit window rims (window heat clears them)
    std::vector<std::string> probe_stage_paths;
    std::string report_path;
    int    exterior_src_objs = 0;
    int    glass_src_objs    = 0;
    int    hidden_src_objs   = 0;
    int    excluded_src_objs = 0;
    size_t exterior_tris     = 0;
    size_t wings_tris        = 0;
    size_t engines_tris      = 0;
    size_t unheated_tris     = 0;
    size_t nose_tris         = 0;
    size_t horn_tris         = 0;
    size_t fan_disk_excluded = 0;
    size_t ground_frost_tris = 0;   // core + edge
    size_t glass_tris        = 0;
    size_t probe_tris        = 0;
    size_t pruned_ext_tris   = 0;
    size_t pruned_gnd_tris   = 0;
    float  span_m            = 0.0f;  // bounding box of the parsed exterior (0 if none)
    float  length_m          = 0.0f;
    std::vector<DrefCheck> dref_checks;
    // Aircraft datarefs that move iced parts. Entry i is referenced in the OBJ files as
    // anim_proxy_name(i); the plugin has to feed the live value through the instance.
    std::vector<std::string> anim_drefs;
    std::string error;
};

constexpr int kMaxAnimDrefs = 200;
std::string anim_proxy_name(int index);   // "iceoverlay/anim/000" ...

// Alpha-test cutoff used by stage k (1..count) of a zone.
enum class ZoneTex { Rime, Frost, Glass, Cap };   // Cap = rime on the radome
float stage_cutoff(ZoneTex zone, int k, int count);

BuildStats build_ice_cache(
    const AcfScanResult& scan,
    const std::string& cache_dir,
    const BuildConfig& cfg,
    const std::string& textures_rel_prefix = "../textures",
    const DrefEvalFn& dref_eval = nullptr,
    const AircraftProfile* profile = nullptr);


// Leading-edge UV (s, t) diagnostic result used by unit tests (0/25/60 deg sweep & ring cowl).
struct LeUvMetrics {
    float max_uv_stretch = 1.0f;
    float max_s_jump_non_integer = 0.0f;
    int   le_vertices_covered = 0;
};
LeUvMetrics eval_leading_edge_uv_for_tests(float sweep_deg, float chord_m, float span_m, float tile_scale_m);
LeUvMetrics eval_ring_cowl_uv_for_tests(float radius_m, float depth_m, float tile_scale_m);

} // namespace ice
