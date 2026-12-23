#pragma once
// Pure Dear ImGui layout of the IceOverlay window: no XPLM, no OpenGL, so it runs in unit tests.
#include "ice_ui.h"

namespace iceui {

struct PanelState {
    int   force_tab = -1;        // tests: select this tab on the next frame
    float scale_edit = 0.0f;     // UI scale while the slider is being dragged (0 = not editing)
};

constexpr int   kTabCount    = 5;
constexpr float kBaseWidth   = 640.0f;
constexpr float kBaseHeight  = 470.0f;
constexpr float kBaseFontPx  = 16.0f;

// Colours, rounding and spacing for the given UI scale (resets the current ImGui style).
void apply_style(float scale);

// Draws one frame of the window content, filling width x height at the origin.
void draw_panels(Model& m, Commands& c, PanelState& st, float width, float height);

} // namespace iceui
