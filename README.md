IceOverlay v2.6.12 - Visual Icing Plugin for X-Plane 11

Visual aircraft icing, ground frost, and windshield frost overlay plugin for X-Plane 11.55 (no system shader edits).

Status
- Tested baseline (v2.6.3): Windows 10 (64-bit), X-Plane 11.55r2, Vulkan. Zero-jitter .acf attachment, clean engine inlets, and real-time sliders verified.
- Untested: OpenGL, Linux, macOS (feedback welcome).
- v2.6.12 is not yet tested in live X-Plane (unit tests pass).
- Provided as-is under GPL-3.0. Built with AI assistance; in-sim testing done in X-Plane 11.55.

Features
- Matte milky-white leading-edge rime ice (wings, winglets, tail fin and root, horizontal stabilizer, engine inlets) with airflow-aligned streaks in rime_le.png.
- Young ice shows as grains that fill in as it builds up (rime_le.dds, rime_cap.dds keep this at a distance).
- Ice size follows the wing chord: light aircraft and gliders get a thinner, smaller layer, wide-bodies a wider one. B737 / A320 are unchanged. A profile can set `ice_scale = 0.3 .. 2.5`.
- Whole tail counts as unheated; no leading-edge ice under the fuselage.
- Curvature-gated horn strips (kappa > 1.8 or engine inlet lips) to prevent floating slabs on wing-body fairings and wide slats.
- Compact radome cap (iceoverlay_nose.obj) with a ragged, speckled rim.
- Exact B738 engine inlet coordinates and interior fan-disk exclusion.
- Ground frost on sky-facing upper surfaces (flanks and undersides stay clean).
- Double-sided cockpit and cabin window frost.
- Zero-jitter mode: attach OBJ8 overlays directly to the aircraft .acf (with verified .acf.bak / .iceoverlay.prev backup and safe rollback). Rebuild ice cache automatically updates attached objects/ and textures.
- Built-in Dear ImGui window showing the plugin version in the header, Auto Weather and Manual Test modes.

Installation
1. Download IceOverlay-v*.zip from GitHub Releases.
2. Extract the IceOverlay folder into:
   X-Plane 11/Resources/plugins/IceOverlay/
3. Make sure 64/, textures/, profiles/, cache/, and the version file (v2.6.12) are inside.

Usage
1. Open Plugins -> IceOverlay -> Open IceOverlay...
2. Click Rebuild ice cache for the current aircraft.
3. For zero jitter in flight: Plugins -> IceOverlay -> Attach to .acf (Zero Jitter), then reload the aircraft.
4. After updating the plugin while attached mode is active: click Rebuild ice cache, then Developer -> Reload the Current Aircraft and Art.
5. To remove attached files: Plugins -> IceOverlay -> Rollback .acf (Remove Attached), then reload the aircraft.
