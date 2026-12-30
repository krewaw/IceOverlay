# Changelog

## 2.6.12

- **No in-flight leading-edge icing while parked:** `IceController::update()` now sets leading-edge accretion speed to `0` when `on_ground && ground_speed_ms < 25 m/s`, so parked aircraft only accumulate `ground_frost` (and window frost) unless X-Plane explicitly reports airframe/inlet ice.
- **Independent left/right engine anti-ice:** splits engine inlet lip overlays into `iceoverlay_engine_l.obj` (`iceoverlay/engine_l_level`, `x < 0`) and `iceoverlay_engine_r.obj` (`iceoverlay/engine_r_level`, `x >= 0`), reading `sim/cockpit2/ice/ice_inlet_heat_on_per_engine[0..1]` and `sim/flightmodel/failures/inlet_ice_per_engine[0..1]` separately. `iceoverlay/engines_level` remains `max(engine_l, engine_r)` for backward compatibility and UI.
- **Auto-Fit banner fix:** suppresses the Auto-Fit prompt once any profile file (`g_last_profile.loaded_any`, e.g. `toliss_airbus.ini`) has already matched, and clarifies the wording when no profile exists.
- **Tests:** added unit tests verifying zero leading-edge growth while parked and independent L/R engine anti-ice response.

## 2.6.11

По фото из X-Plane (B738):

- Корень крыла: граница «крыло / необогреваемое» берётся по замеренной ширине фюзеляжа, а не 9% размаха. Убран прямой обрубок льда при включённом обогреве крыла.
- Оперение целиком в необогреваемой зоне.
- Низ фюзеляжа без кромочного льда (белые пятна на воздухозаборниках у шасси).
- Нарастание: сначала крупинки по площади, потом сплошной слой. Гребень кромки плотнее краёв.
- Нос: отдельная текстура `rime_cap` без «лучей» из центра, рваный крапчатый край.
- Меню: ползунок кромок показывает наибольший из уровней крыла, двигателей и носа/хвоста.
- Размер льда по хорде крыла; `ice_scale` в профиле.
- Нужно заново нажать Rebuild ice cache. Заменить папку `textures`.
- Проверено на синтетических моделях, не в X-Plane.

## 2.6.10

По фото из других симуляторов: больше покрытие, тоньше слой, мельче рисунок.

- Стояночный иней: рваные пятна по верху, носу, лобовым поверхностям, бортам и килю; низ чистый. Тонкие места просвечивают краской.
- Узор инея (`frost.dds`) примерно в 1.7 раза мельче.
- Лёд на кромках: наплыв 28→12 мм (крыло) и 16→7 мм (губа), полоса шире (0.30→0.38 м, губа 0.20→0.24 м), мелкое зерно и капли за краем.
- Носовой колпак больше, узор на нём в 3 раза чаще.
- Иней строится из 8 колец вместо 16, чтобы кэш не разрастался.
- Нужно заново нажать Rebuild ice cache.

## v2.6.9
- Parked frost only on sky-facing surfaces (wing and tailplane tops, fuselage crown, nacelle tops). Flanks, fin and undersides stay clean; frost starts as patches and keeps a fine grain.
- Engine inlet lip is now located in the mesh, so the profile's `engine =` coordinates only need to be roughly right. Fixes torn lip ice, ice on the fan/spinner and holes in the wing above the engine when they are wrong.
- Spanwise texture coordinate no longer resets on wings with sections more than 0.55 m apart (it stayed 0 along the span: straight edge, smeared texture).
- Leading-edge ice now ends in a feathered, irregular edge with uneven thickness.
- Nose: smaller irregular patch, no repeating "flower" pattern.
- Report file lists where each inlet lip was found.
- Checked on a synthetic test aircraft only; not yet tested in live X-Plane.

## v2.6.7
- Window frost: skips "glass" surfaces that are too large or too broken to be a window (likely cause of speckle over the nose and very slow rebuilds); only nearby frame segments are tested per triangle.
- Engine inlet lips: one solid ring with a clean aft edge and a lower (15 mm) profile.
- Parked frost: much thinner on the flanks.
- Aircraft tab: rebuild warning and numbered update steps; status shows the build time.
- Not yet tested in live X-Plane.

## v2.6.6
- Attached-mode guard: writes `objects/iceoverlay_tex/version.txt`, warns when attached files are outdated/unknown, skips unchanged textures (size + mtime), and shows clear 2-step `Rebuild -> Developer -> Reload the Current Aircraft and Art` prompts.
- Cleanup: removed unused variable `dom` warning in `src/obj8_builder.cpp`.
- Fixed torn strips on wings, winglets and tail: triangles without a leading-edge coordinate no longer fall back to world-space UVs on the non-tileable `rime_le.png`; long triangles are clipped 30 cm aft of the stagnation line.
- Removed leading-edge seeds on aft-facing components (ice on trailing edges).
- Nose: replaced the v2.6.4 cheek/brow wrap-around with a compact radome cap (solid material, no speckled `rime.png`).
- Thickness profile along the normal (about 3 cm, up to 4 cm on large radii) replaces the duplicated horn strip.
- Parked frost: coherent snow-like cover instead of per-pixel grain; 3 cut-off bands; skipped inside engine inlets when `engine =` is set in the profile.
- A320: inlet/fan exclusion still needs `engine =` lines in `toliss_airbus.ini` (not included).
- Not yet tested in live X-Plane.

## v2.6.5
- Fixed missing `rime_le.png` and `rime_le_NML.png` during `Attach to .acf`: unified all 10 texture filenames into `ice::attached_texture_files()` and logged missing/failed copies.
- Auto-sync on `Rebuild ice cache`: when attached (zero-jitter) mode is active, rebuilding now overwrites `objects/*.obj` and `objects/iceoverlay_tex/*` automatically (just click `Developer -> Reload the Current Aircraft and Art` afterward).
- Rollback now also deletes `objects/iceoverlay_tex/`.
- Clarified aircraft-load status text for attached mode.
- Added unit test verifying `attached_texture_files()` against `textures/` on disk.
- Not yet tested in live X-Plane (prior v2.6.3 tested on Windows 10 64-bit, X-Plane 11.55r2, Vulkan).

## v2.6.4
- Matte milky-white leading-edge ice: replaced the glossy dark blue-gray crest in `rime_le.png` / `rime_le_NML.png` with matte white rime ice (`GLOBAL_specular 0.18`) and soft aft airflow streaks.
- Removed floating wing slab: restricted horn-strip displacement (`+dh`) to tight-curvature leading edges (`kappa > 1.8`) and engine inlet lips.
- Placement fixes for solid white ice: nose wrap-around along cheeks/chin/brow, winglet/sharklet leading edges, vertical stabilizer root & leading edge, and horizontal stabilizer leading edge. Engine inlet geometry unchanged (verified clean fan disk).
- Fixed post-reload UI prompt: `m.has_cache = g_last_stats.ok || g_attached_mode;` in `src/main.cpp`.
- UI version label: displays `IceOverlay v2.6.4` in the plugin window header (Plugins menu stays clean `IceOverlay`).
- Not yet tested in live X-Plane (prior v2.6.3 tested on Windows 10 64-bit, X-Plane 11.55r2, Vulkan).

## v2.6.3
- Patcher safety: enabled verified in-place fallback for `rollback_acf_backup()`, preserved temp file on failed/unverified in-place overwrite, and saved/verified a fresh `.iceoverlay.prev` copy before in-place overwrite when already patched.
- Stage 1 (LE UV & engine inlets): added exact CG-relative B738 engine coordinates in `profiles/b738.ini`, excluded fan disks (`r < 0.85R`, `z > z_lip + 0.15 m`), implemented PCA stagnation-line `s/t` UV with unsigned geodesic `t` (up to `0.60 m`) and ring-cowl seam unwrapping, and added 0/25/60 deg sweep + ring + fan-disk tests.
- Stage 2 (LE visuals & nose): added `textures/rime_le.png` and `textures/rime_le_NML.png` (periodic `s`, non-repeating `t`, per-row mip equalization), narrow horn strip (`t <= 0.12 m * scale`, seamless boundary offset), and separate `iceoverlay_nose.obj` (triplanar `rime.png`, included in Attach and Rollback).
- Report diagnostics: added `glass_obj`, `nose_tris`, `horn_tris`, and `fan_disk_excluded`.
- Not yet tested in live X-Plane.

## v2.6.2
- Fix Windows `Access is denied` during `Attach to .acf`: retry rename (3x), log `ec.value()`, verify `.acf.bak` readback, and allow safe in-place fallback.
- Performance: reduced `frost_cutoff()` to 4 bands (cuts up to 14 `TRIS` draw calls per animation group down to at most 4).
- Diagnostics: per-object `glass` source triangle counts written to the build report.
- Ground frost visual: softened `frost_NML.png` bump strength (0.25x), lowered max coverage from 93% to 70%, set `GLOBAL_specular 1.0` with matte normal-map alpha.
- Clean plugin menu label: restored `IceOverlay` (version kept in the extensionless `v2.6.2` file and UI window).
- Plain-text English `README.md` and automated release notes from the tag file in `build.yml`.
- Not yet tested in live X-Plane.

## v2.6
- **Nose radome fix**: removed the inverted `nose_env` envelope (`smoothstep` with reversed bounds acted as a step) that caused a blank blue ring and spotted patch around the windshield.
- **All-sides ground frost**: `ground_field` now wraps smoothly onto fuselage flanks (`wall + top`) while keeping the belly clean; reduced breakup noise to eliminate high-contrast camouflage tiling.
- **Per-ring frost density & mipmapped `frost.dds`**: per-ring `frost_cutoff` tied to uniform alpha histogram + added `frost.dds` (1.4 MB) to preserve coverage at 20–50 m distances.
- **ACF attach/rollback foundation (zero-jitter prep)**: added `patch_acf_attach_objs()` / `rollback_acf_backup()` in `acf_parser` (one-time `.acf.bak`, CRLF/LF preservation, idempotent slot reuse, atomic temp-file rename) and skipped `iceoverlay*` objects during `scan_acf()`.
- **Version sync**: added extensionless `v2.6` marker file in the plugin root and updated UI/report/Auto-Fit strings from `2.5.1`/`2.3` to `2.6`.
- **Testing status**: v2.6 has NOT been tested in live X-Plane yet (unit tests pass; prior v2.5.1 was tested on Windows 10 64-bit, X-Plane 11.55r2, Vulkan). OpenGL, Linux, and macOS remain untested.
- After updating, click **Rebuild ice cache**.

## v2.5.1
- **Fix freeze/crash on Build ice cache**: switched ring-clipped zones (`_wings`, `_engines`, `_unheated`, `_ground`) from 16 duplicated OBJ8 files per zone to **1 single OBJ8 file per zone** with `ANIM_hide` driven by `iceoverlay/stage_level`. Uses buffered `fwrite` + fast-path unclipped triangles + flat ground frost fast path (~15× less disk/RAM/build time).

## v2.5
- **Geometry-based ice growth (ring clipping)**: replaced whole-triangle culling with exact isoline slicing into 16 non-overlapping rings and 3 disjoint `ATTR_no_blend` bands (core / mid / fringe). Restores smooth expanding ice growth across all 16 stages with zero stair-stepping and zero UV barcode streaks.
- **Anti-repetition ground frost**: added 2-scale position-only noise (~1.7 m and ~0.35 m) to ground frost and merged `_ground` + `_gedge` into one single ring-clipped zone (saves 16 loaded objects, frost cutoff floor >= 0.52).
- **Explicit engine nacelles**: replaced the hardcoded 9–28% span engine box in `classify_rime_zone()` with optional `engine = x y z radius` entries in aircraft `.ini` profiles so low-wing roots stay in `_wings`.
- **Expanded verification**: added ring-growth monotonicity, distinct `ATTR_no_blend` band check, and empty-engines-without-profile checks to `test_core.cpp`.

## v2.4
- **Triplanar UVs & isotropic textures**: eliminated diagonal barcode streaks on nose, inlet lips, and curved leading edges; regenerated `rime.png` and `frost_edge.png` tileable in both axes (1024px, 16 smooth growth stages).
- **Organic wrap-around icing & radome fix**: added 3D fBm breakup on frost/rime boundaries and widened ground frost flank wrap; increased `kappa` smoothing (4 passes, capped at 4.5) and suppressed radome panel-seam spikes on the nose.
- **Cockpit glass frost across all aircraft**: removed `glass_double_sided = false` from `b738.ini` and `toliss_airbus.ini` so the UI toggle controls double-sided glass frost on all aircraft.
- **Removed Classic 4-stage 512px mode**: deleted legacy `ice_glass_*.png` 512px textures and the UI toggle.
- **Full-window cache prompt**: shows a full-window warning with a `Build ice cache` button whenever an aircraft has no built cache yet.
- **Cleaner logging**: kept sub-float `res_body` jitter compensation active and disabled the 1 Hz `Log.txt` position spam.

## v2.3
- Анимация подвижных частей: предкрылки, закрылки, рули и двери.
- Компенсация суб-флоат дрожания (`res_x`/`res_y`/`res_z`) и лог остатка раз в секунду.
- Сборка кэша только вручную (кнопка **Rebuild ice cache** во вкладке Aircraft).
- 3 независимые зоны льда (`Wings`, `Engines`, `Nose / Tail`) и счётчики в UI.
- Фикс `Classic 4-stage 512px` (планарные UV), более узкая кайма на стёклах и учёт `glass_double_sided` из `.ini`-профилей.
- Фикс переполнения `TRIS` в `obj8_builder.cpp`.
- Лицензия **GNU GPL v3.0** (`LICENSE`), шаблоны Issues, публикация релизов как **Latest**.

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
