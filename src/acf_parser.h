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


// Safely attaches OBJ8 files to an X-Plane 11 .acf (refreshes <acf>.bak whenever the .acf has
// no IceOverlay entries, preserves CRLF/LF, avoids partial/occupied slots, never shrinks
// _obja/count, removes prior iceoverlay* slots on re-run, and writes via filesystem::rename).
bool patch_acf_attach_objs(const std::string& acf_path,
                           const std::vector<std::string>& rel_obj_paths,
                           float cg_x_m, float cg_y_m, float cg_z_m,
                           std::string& out_error);

// Removes only iceoverlay* _obja entries from <acf> while preserving all other aircraft edits
// and updates (falls back to nothing if no IceOverlay entries are present).
bool rollback_acf_backup(const std::string& acf_path, std::string& out_error);

// Returns true if <acf_path> currently has one or more iceoverlay* _obja entries attached.
bool acf_has_iceoverlay_objs(const std::string& acf_path);


// Exports either a single ring-clipped OBJ8 (1 path) or a multi-stage OBJ8 sequence (N paths,
// e.g. glass/cockpit) into one aircraft-attached OBJ8 with:
//   - per-zone ANIM_hide dataref (stage_dref)
//   - native aircraft datarefs replacing iceoverlay/anim/<idx>
//   - iceoverlay/res_x/y/z stripped
//   - TEXTURE / TEXTURE_NORMAL rewritten to <tex_subdir>/<filename>
//   - verified ANIM_begin / ANIM_end balance (anim_depth == 0)
bool export_attached_zone_obj(const std::vector<std::string>& src_paths,
                              const std::string& dst_obj,
                              const std::string& tex_subdir,
                              const std::string& stage_dref,
                              const std::vector<std::string>& native_drefs);

// Single authoritative list of texture filenames copied into <acf_dir>/objects/iceoverlay_tex/.
const std::vector<std::string>& attached_texture_files();

// Test-only seam: forces std::filesystem::rename failure inside write_file_atomic().
void set_acf_rename_fail_for_tests(bool fail);

} // namespace ice
