// Headless smoke test of the ImGui panels: every tab, several scales, and real mouse clicks.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "ui/panels.h"
#include "imgui.h"

#include <cassert>
#include <iostream>

static iceui::Model g_model;

static iceui::Commands frame(iceui::PanelState& st, float w, float h) {
    ImGui::GetIO().DisplaySize = ImVec2(w, h);
    ImGui::GetIO().DeltaTime = 1.0f / 60.0f;
    iceui::Commands c;
    ImGui::NewFrame();
    iceui::draw_panels(g_model, c, st, w, h);
    ImGui::Render();
    st.force_tab = -1;
    return c;
}

int main() {
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    unsigned char* pixels;
    int tw, th;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &tw, &th);

    g_model.aircraft_id = "b738";
    g_model.status_line = "Ready";
    g_model.wx.condition = "Icing: heavy";
    g_model.suggest_autofit = true;

    // Verify full-window no-cache warning overlay renders cleanly
    g_model.has_cache = false;
    {
        iceui::apply_style(1.0f);
        iceui::PanelState st0;
        frame(st0, iceui::kBaseWidth, iceui::kBaseHeight);
        assert(ImGui::GetDrawData()->TotalVtxCount > 100);
    }
    g_model.has_cache = true;

    for (float scale : {0.75f, 1.0f, 2.0f}) {
        iceui::apply_style(scale);
        g_model.ui_scale = scale;
        iceui::PanelState st;
        for (int tab = 0; tab < iceui::kTabCount; ++tab) {
            st.force_tab = tab;
            for (int i = 0; i < 4; ++i) frame(st, iceui::kBaseWidth * scale, iceui::kBaseHeight * scale);
            assert(ImGui::GetDrawData()->TotalVtxCount > 100);
        }
    }

    // Sweep the mouse over the Effects tab: clicking the sliders must switch to manual mode
    // and the preset buttons must raise commands.
    iceui::apply_style(1.0f);
    g_model.suggest_autofit = false;
    g_model.manual = false;
    iceui::PanelState st;
    st.force_tab = 0;
    for (int i = 0; i < 3; ++i) frame(st, iceui::kBaseWidth, iceui::kBaseHeight);   // the switch takes a frame
    bool slider_used = false, all_full = false;
    for (float y = 80; y < iceui::kBaseHeight - 30; y += 8) {     // below the tab row
        for (float x : {200.0f, iceui::kBaseWidth - 50.0f}) {
            io.AddMousePosEvent(x, y);
            frame(st, iceui::kBaseWidth, iceui::kBaseHeight);
            io.AddMouseButtonEvent(0, true);
            auto a = frame(st, iceui::kBaseWidth, iceui::kBaseHeight);
            io.AddMouseButtonEvent(0, false);
            auto b = frame(st, iceui::kBaseWidth, iceui::kBaseHeight);
            all_full = all_full || a.all_full || b.all_full;
            slider_used = slider_used || (g_model.manual && g_model.target[0] > 0.2f);
        }
    }
    assert(slider_used && all_full);

    ImGui::DestroyContext();
    std::cout << "UI smoke test passed\n";
    return 0;
}
