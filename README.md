IceOverlay v2.6.3 - Visual Icing Plugin for X-Plane 11

Visual aircraft icing, ground frost, and windshield frost overlay plugin for X-Plane 11.55 (no system shader edits).

Status
- Tested baseline (v2.6.1): Windows 10 (64-bit), X-Plane 11.55r2, Vulkan.
- Untested: OpenGL, Linux, macOS (feedback welcome).
- v2.6.3 is not yet tested in live X-Plane (unit tests pass).
- Provided as-is under GPL-3.0. Built with AI assistance; in-sim testing done in X-Plane 11.55.

Features
- Airflow-aligned leading-edge mixed/rime ice (wings, tail, engine inlets) with narrow horn strips and rime_le.png.
- Separate nose cap overlay (iceoverlay_nose.obj) with triplanar UV mapping.
- Exact B738 engine inlet coordinates and interior fan-disk exclusion.
- Ground frost wrapping over upper surfaces and fuselage flanks.
- Double-sided cockpit and cabin window frost.
- Zero-jitter mode: attach OBJ8 overlays directly to the aircraft .acf (with verified .acf.bak / .iceoverlay.prev backup and safe rollback).
- Built-in Dear ImGui window with Auto Weather and Manual Test modes.

Installation
1. Download IceOverlay-v*.zip from GitHub Releases.
2. Extract the IceOverlay folder into:
   X-Plane 11/Resources/plugins/IceOverlay/
3. Make sure 64/, textures/, profiles/, cache/, and the version file (v2.6.3) are inside.

Usage
1. Open Plugins -> IceOverlay -> Open IceOverlay...
2. Click Rebuild ice cache for the current aircraft.
3. For zero jitter in flight: Plugins -> IceOverlay -> Attach to .acf (Zero Jitter), then reload the aircraft.
4. To remove attached files: Plugins -> IceOverlay -> Rollback .acf (Remove Attached), then reload the aircraft.
