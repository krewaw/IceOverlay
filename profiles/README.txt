IceOverlay Per-Aircraft Profiles (v2.0)
========================================

Profiles are lightweight INI diffs layered ON TOP of automatic scanning:
  1. defaults.ini       (optional global overrides)
  2. family profile     (e.g. toliss_airbus.ini, b738.ini)
  3. <aircraft_id>.ini  (exact match to the .acf filename without extension)

Supported keys:
  offset_mm         = 8.0         ; shell offset along the normal, mm
  tile_scale        = 1.0         ; rime texture repeat along the leading edge, m
  ground_tile_scale = 3.2         ; ground frost texture repeat, m
  windward_min      = 0.22        ; higher = narrower leading-edge band
  ground_up_min     = 0.28        ; higher = frost only on flatter top surfaces
  curvature_boost   = 0.35        ; higher = more surfaces count as sharp edges
  enable_glass_ice  = true        ; true / false
  nudge_default     = 0.0, 0.0    ; Y_cm, Z_cm default offset if no .nudge file exists
  wing_heat_dataref   =           ; add-on datarefs, non-zero = heating on
  inlet_heat_dataref  =
  window_heat_dataref =
  include_obj       = pattern*    ; optional allowlist glob (repeatable)
  exclude_obj       = pattern*    ; optional denylist glob (repeatable)

Tip: check cache/<aircraft_id>.report.txt after loading an aircraft to see every
attached OBJ, triangle count, verdict, and ANIM_* dataref name discovered!
