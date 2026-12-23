# Changelog

## v2.3 (pre-release)
- **Moving Parts Animation Replay:**
  - Ice meshes (including 3-zone exterior, ground frost, and both Standard & Classic 4-stage glass) now follow animated aircraft control surfaces, slats, flaps, and doors via `ANIM_trans`/`ANIM_rotate` chains and per-frame proxy datarefs (`iceoverlay/anim/000...`).
  - Props, fans, and wheels remain excluded.
- **Jitter Compensation:**
  - Added sub-float world-to-float residual compensation in the aircraft body frame (`iceoverlay/res_x`, `iceoverlay/res_y`, `iceoverlay/res_z` via `ANIM_trans`) using exact inverse rotation `local_to_body`.
  - Logs aircraft local position and body-frame residual once per second for live diagnostics.
- **Manual-Only Cache Build:**
  - Removed automatic cache rebuilds on aircraft load and `dref_checks_changed` so X-Plane does not freeze unexpectedly. Click **Rebuild ice cache** in the Aircraft tab when ready.
- **Window Frost & Classic 4-Stage Glass Fixes:**
  - Fixed `Classic 4-stage 512px` (`ice_glass_25/50/75/100.png` + `ice_glass_NML.png`) to use planar `[0..1] x [0..1]` UVs matching its radial window mask layout.
  - Reduced glass frost rim width for a cleaner look (~50% max feel: `glass_rim_max_m = 0.075 m`, cabin `frac = 0.15` / cap `0.045 m`, cockpit `frac = 0.22`).
  - Fixed a bug in `main.cpp` where global `g_glass_double_sided` overwrote `glass_double_sided` set in per-aircraft `.ini` profiles.
- **UI Diagnostics & Safety:**
  - Added `Zone: Wings / Engines / Nose / Tail` rows in Weather, `W / E / N+T` triangle breakdown and `Moving-part datarefs` count in Aircraft, and a note in Effects when Window heat is ON in Auto mode.
  - Fixed signed `int` overflow check when parsing `TRIS offset count` in `obj8_builder.cpp`.
- **Releases & License:**
  - GitHub Release workflow now pulls matching release notes directly from `CHANGELOG.md` (`--notes-file release_notes.md`).
  - Licensed under **GNU GPL v3.0** (`LICENSE`); Dear ImGui remains MIT and Roboto remains Apache 2.0.

## v2.2.1 (pre-release)
- **CI/CD & Repo Hygiene:**
  - Updated `.github/workflows/build.yml`: releases are created only on `v*` tag pushes (no `v2.1-dev` creation on manual runs), scoped `contents: write` only to release jobs, deleted temp `.xpl` assets after packing the zip, and published tagged builds directly as pre-releases (`--draft=false --prerelease`).
  - Expanded `.gitignore` with `build_tests/`, `sdk_dl/`, `downloaded_bins/`, `pkg/`, and `*.xpl`.
  - Removed stray `docs/AI_DEBUG_REPORT_RELEASE_FAILURE.md`.
  - Added `CHANGELOG.md` and bumped version to `2.2.1`.
  - Switched plugin `LICENSE` to GNU GPL v3.0 (Dear ImGui remains MIT, Roboto remains Apache 2.0).
  - Added GitHub Issue templates (`.github/ISSUE_TEMPLATE/bug_report.yml`, `feedback.yml`, `config.yml`).

## v2.2 (pre-release)
- **Geometry & Zones:**
  - Split exterior rime mesh into three independent contours: `_wings`, `_engines`, and `_unheated` (`g_probe` tied to `unheated_level`). Engine anti-ice now clears inlet lips independently of wing anti-ice.
  - Expanded aerodynamic nose cone icing (`nose_env` and broader `u_blunt`) so rime extends farther aft toward the windshields.
  - Added vertical tail side-wrap (`z_rel > 0.58`, `|n.x| > 0.30`) so fin flanks collect rime instead of only the exact front edge.
  - Switched rime UV mapping (`rime_vertex`) to continuous world-space blended projection to remove nose mirror seams and barcode stretching.
  - Clamped and neighbor-smoothed curvature `kappa` to reduce false white lines along panel seams and windshield ridges.
  - Reduced frost rim width on small passenger cabin windows (`minor < 0.45 m`) to avoid thick uniform donuts.
  - Raised `min_island_area_m2` from `0.08` to `0.18 m²` to prune detached floating patches.
- **Glass & Settings:**
  - Enabled `glass_double_sided` by default (`true`) with tighter inner offset (`1.4 * offset`) so window frost is visible from inside the cockpit, plus a checkbox in Settings to toggle it.
  - Added test glass texture set switcher in Settings: **Standard 1024px** (16 stages) vs **Classic 4-stage 512px** (`ice_glass_25/50/75/100.png` + `ice_glass_NML.png`), persisted in `settings.txt` with automatic cache rebuild.
- **Weather Physics & Diagnostics:**
  - Adjusted `freezing_factor` so very cold clouds remain active instead of throttling down to 20% / 0%, increased moisture responsiveness, and shortened `grow_tau` (`48–55 s`).
  - Added live per-zone readouts (`Zone: Wings`, `Zone: Engines`, `Zone: Nose / Tail`) in the Weather tab.
- **CI/CD & Repo Hygiene:**
  - Updated `.github/workflows/build.yml`: releases are created only on `v*` tag pushes (no `v2.1-dev` creation on manual runs), scoped `contents: write` only to release jobs, deleted temp `.xpl` assets after packing the zip, and published tagged builds directly as pre-releases (`--draft=false --prerelease`).
  - Expanded `.gitignore` with `build_tests/`, `sdk_dl/`, `downloaded_bins/`, `pkg/`, and `*.xpl`.
  - Removed stray `docs/AI_DEBUG_REPORT_RELEASE_FAILURE.md`.

## v2.1
- Merged Dear ImGui + Roboto UI (`src/ui/`), single-texture PBR NML per zone, `cloud_factor_at` + `total_air_temp_c` + `sim_ice_gain` weather model, and `dref_checks_changed` auto-rebuild.
- Added `is_wing_flex` filter, separate `wings_level` / `engines_level` / `unheated_level` contours in `ice_logic`, `XPLM_MSG_LIVERY_LOADED` handler, and Linux `libgl1-mesa-dev` CI fix.

## v2.0
- Separated exterior, ground frost, cabin glass, and cockpit glass zones, added 16-stage OBJ8 generation, aircraft `.ini` profiles, and `ANIM_hide` / `ANIM_show` filtering.
