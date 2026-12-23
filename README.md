# IceOverlay

[![Build](https://github.com/krewaw/IceOverlay/actions/workflows/build.yml/badge.svg)](https://github.com/krewaw/IceOverlay/actions/workflows/build.yml)
![X-Plane](https://img.shields.io/badge/X--Plane-11.50%2B-0b66c3)
![License](https://img.shields.io/badge/License-GPL--3.0-blue)

Experimental visual icing overlay plugin for **X-Plane 11.50+**. Provided **as is**, without warranty or guarantee of working correctly on any specific aircraft, add-on, OS, or graphics backend.

## Status & Disclaimer
- This project is in active experimental development and is **not guaranteed to work** in live X-Plane sessions.
- Unit tests cover core geometry, logic, and UI layout; visual appearance, frame stability, animation alignment, and add-on compatibility require manual testing in the simulator.
- No X-Plane system shaders are modified.

## Overview
- **Geometry-based OBJ8 overlays:** generates cached 16-stage `ATTR_no_blend` cutout meshes per zone (leading edges, top-surface frost, window rims) using a single texture + normal map per zone.
- **Anti-ice logic:** tracks separate wing, engine inlet, and unheated contours in code (`src/ice_logic.cpp`) with weather inputs (clouds, precipitation, TAT, sim icing datarefs).
- **Aircraft filtering:** respects `_obj_hide_dataref` and `ANIM_hide`/`ANIM_show`, keeps `wing_flex` animations, and schedules rebuilds after aircraft/livery load.
- **UI:** Dear ImGui overlay window with Roboto font and configurable scaling (75–200 %).

## Installation
1. Download `IceOverlay-v*.zip` from **[Releases](https://github.com/krewaw/IceOverlay/releases)** (if available for a release tag).
2. Extract the `IceOverlay` folder to:
   ```text
   X-Plane 11/Resources/plugins/IceOverlay/
   ```
3. Ensure `64/`, `textures/`, `profiles/`, and `cache/` exist inside that folder.

## Usage
`Plugins → IceOverlay → Open IceOverlay...`
- **Effects** — zone intensity sliders and presets (dragging switches to manual mode).
- **Weather** — live weather and icing datarefs read by the plugin.
- **Aircraft** — detected profile, triangle counts, Auto-Fit, and manual Rebuild.
- **Calibration** — manual Y/Z shell offset saved per aircraft in `cache/<aircraft>.nudge`.
- **Settings** — UI scale.

Custom anti-ice datarefs can be specified per aircraft in `profiles/<id>.ini`:
`wing_heat_dataref`, `inlet_heat_dataref`, `window_heat_dataref`.

## Building from Source
Requires CMake 3.16+, a C++17 compiler, and the X-Plane Plugin SDK (`XPSDK303` or `XPSDK401`). On Linux, OpenGL headers (`libgl1-mesa-dev`) are required.

```bash
# Unit tests only (no X-Plane SDK required)
cmake -S . -B build_tests -DICE_TESTS_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build_tests --config Release
ctest --test-dir build_tests --output-on-failure

# Plugin build
cmake -S . -B build -DXPSDK_DIR=/path/to/XPSDK -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

## License & Third-Party Notices
- Plugin source code: [GNU GPL v3.0](LICENSE).
- Dear ImGui: MIT (`third_party/imgui/LICENSE.txt`).
- Roboto font: Apache 2.0 (`third_party/fonts/LICENSE-Roboto.txt`).
