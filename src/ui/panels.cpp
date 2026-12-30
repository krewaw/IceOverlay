#include "panels.h"
#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace iceui {
namespace {

const ImVec4 kIce   {0.36f, 0.76f, 0.96f, 1.0f};
const ImVec4 kText  {0.91f, 0.94f, 0.97f, 1.0f};
const ImVec4 kMuted {0.58f, 0.65f, 0.73f, 1.0f};
const ImVec4 kGood  {0.45f, 0.87f, 0.66f, 1.0f};
const ImVec4 kWarn  {0.98f, 0.73f, 0.36f, 1.0f};
const ImVec4 kCard  {0.105f, 0.130f, 0.170f, 1.0f};

float g_scale = 1.0f;
float px(float v) { return v * g_scale; }

bool begin_card(const char* id, float height = 0.0f) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kCard);
    ImGuiChildFlags flags = ImGuiChildFlags_AlwaysUseWindowPadding;
    if (height <= 0.0f) flags |= ImGuiChildFlags_AutoResizeY;
    const bool open = ImGui::BeginChild(id, ImVec2(0.0f, height), flags, ImGuiWindowFlags_NoScrollbar);
    return open;
}

void end_card() {
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

// Button that looks "pressed" when selected.
bool toggle_button(const char* label, bool selected, const ImVec2& size) {
    if (selected) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.17f, 0.45f, 0.66f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.20f, 0.52f, 0.76f, 1.0f));
    }
    const bool clicked = ImGui::Button(label, size);
    if (selected) ImGui::PopStyleColor(2);
    return clicked;
}

// Slider with two readings: the bar shows the ice on screen, the handle the requested amount.
bool level_slider(const char* id, float* target, float live, bool enabled) {
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const ImVec2 size(ImGui::GetContentRegionAvail().x - px(54), px(16));
    ImGui::InvisibleButton(id, ImVec2(size.x, size.y));
    bool changed = false;
    if (enabled && ImGui::IsItemActive() && size.x > 1.0f) {
        const float v = std::clamp((ImGui::GetIO().MousePos.x - pos.x) / size.x, 0.0f, 1.0f);
        if (std::fabs(v - *target) > 1e-4f) { *target = v; changed = true; }
    }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float cy = pos.y + size.y * 0.5f, half = px(3), r = px(3);
    dl->AddRectFilled({pos.x, cy - half}, {pos.x + size.x, cy + half}, IM_COL32(52, 63, 82, 255), r);
    const float fill = size.x * std::clamp(live, 0.0f, 1.0f);
    if (fill > 0.5f)
        dl->AddRectFilled({pos.x, cy - half}, {pos.x + fill, cy + half},
                          enabled ? IM_COL32(92, 194, 245, 255) : IM_COL32(90, 100, 118, 255), r);
    const float kx = pos.x + size.x * std::clamp(*target, 0.0f, 1.0f);
    const bool hot = ImGui::IsItemHovered() || ImGui::IsItemActive();
    dl->AddCircleFilled({kx, cy}, px(hot ? 8 : 7), enabled ? IM_COL32(232, 242, 250, 255) : IM_COL32(120, 130, 145, 255));
    ImGui::SameLine();
    ImGui::TextColored(enabled ? kText : kMuted, "%3.0f%%", live * 100.0f);
    return changed;
}

void tab_effects(Model& m, Commands& c) {
    static const char* names[kZones] = {"Leading edges", "Ground frost", "Window frost"};
    static const char* hints[kZones] = {
        "Wing, tail and intake lips, nose tip",
        "Upper surfaces while parked",
        "Rim around cockpit and cabin windows"};

    for (int z = 0; z < kZones; ++z) {
        ImGui::PushID(z);
        begin_card("zone");
        if (ImGui::Checkbox(names[z], &m.zone_enabled[z])) c.settings_changed = true;
        ImGui::SameLine();
        const float w = ImGui::CalcTextSize(hints[z]).x;
        ImGui::SetCursorPosX((std::max)(ImGui::GetCursorPosX(), ImGui::GetContentRegionMax().x - w));
        ImGui::TextColored(kMuted, "%s", hints[z]);
        float target = m.manual ? m.target[z] : m.live[z];
        if (level_slider("level", &target, m.live[z], m.zone_enabled[z])) {
            if (!m.manual) {   // dragging takes over: keep the other zones as they are
                for (int k = 0; k < kZones; ++k) m.target[k] = m.live[k];
                m.manual = true;
                c.settings_changed = true;
            }
            m.target[z] = target;
        }
        end_card();
        ImGui::PopID();
    }

    ImGui::TextColored(kMuted, "All zones");
    ImGui::SameLine(px(90));
    const ImVec2 size((ImGui::GetContentRegionAvail().x - 4 * ImGui::GetStyle().ItemSpacing.x) / 5.0f, 0.0f);
    if (ImGui::Button("Off", size)) c.all_off = true;
    ImGui::SameLine();
    const float presets[3] = {0.25f, 0.50f, 0.75f};
    const char* labels[3] = {"25%", "50%", "75%"};
    for (int i = 0; i < 3; ++i) {
        if (ImGui::Button(labels[i], size)) {
            m.manual = true;
            for (float& t : m.target) t = presets[i];
            c.settings_changed = true;
        }
        ImGui::SameLine();
    }
    if (ImGui::Button("100%", size)) c.all_full = true;
    if (!m.manual && m.wx.window_heat) {
        ImGui::Spacing();
        ImGui::TextColored(kMuted, "Window heat is ON: cockpit windshields are cleared in Auto mode.");
    }
}

void row(const char* label, const char* value, const ImVec4& col = kText) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextColored(kMuted, "%s", label);
    ImGui::TableNextColumn();
    ImGui::TextColored(col, "%s", value);
}

void tab_weather(Model& m) {
    const WeatherView& w = m.wx;
    begin_card("condition");
    ImGui::TextColored(w.icing_drive > 0.05f ? kWarn : kGood, "%s", w.condition.empty() ? "-" : w.condition.c_str());
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, kIce);
    ImGui::SameLine();
    ImGui::TextColored(kMuted, "- icing intensity %.0f%%", w.icing_drive * 100.0f);
    ImGui::ProgressBar(std::clamp(w.icing_drive, 0.0f, 1.0f), ImVec2(-1.0f, px(10)), "");
    ImGui::PopStyleColor();
    end_card();

    begin_card("values");
    if (ImGui::BeginTable("wx", 2)) {
        ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed, px(230));
        ImGui::TableSetupColumn("v");
        char b[64];
        std::snprintf(b, sizeof(b), "%.1f C", w.oat_c);                     row("Outside air temperature", b);
        std::snprintf(b, sizeof(b), "%.1f C", w.tat_c);                     row("Leading edge temperature", b, w.tat_c <= 0 ? kIce : kText);
        std::snprintf(b, sizeof(b), "%.0f kt", w.airspeed_ms * 1.94384f);    row("True airspeed", b);
        std::snprintf(b, sizeof(b), "%.0f%%", w.cloud * 100.0f);             row("Visible moisture (cloud)", b);
        std::snprintf(b, sizeof(b), "%.0f%%", w.precip * 100.0f);            row("Precipitation", b);
        std::snprintf(b, sizeof(b), "%.1f%%", w.sim_airframe_ice * 100.0f);  row("X-Plane airframe ice", b);
        row("Wing anti-ice", w.wing_anti_ice ? "ON" : "off", w.wing_anti_ice ? kGood : kText);
        row("Engine anti-ice", w.inlet_anti_ice ? "ON" : "off", w.inlet_anti_ice ? kGood : kText);
        row("Window heat", w.window_heat ? "ON" : "off", w.window_heat ? kGood : kText);
        std::snprintf(b, sizeof(b), "%.0f%%", w.wings_level * 100.0f);     row("Zone: Wings", b);
        std::snprintf(b, sizeof(b), "%.0f%%", w.engines_level * 100.0f);   row("Zone: Engines", b);
        std::snprintf(b, sizeof(b), "%.0f%%", w.unheated_level * 100.0f);  row("Zone: Nose / Tail", b);
        ImGui::EndTable();
    }
    end_card();
    if (m.manual) ImGui::TextColored(kWarn, "Manual test is active: weather does not drive the ice.");
}

void tab_aircraft(Model& m, Commands& c) {
    begin_card("info");
    if (ImGui::BeginTable("acf", 2)) {
        ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed, px(160));
        ImGui::TableSetupColumn("v");
        char b[96];
        row("Aircraft", m.aircraft_id.empty() ? "not loaded" : m.aircraft_id.c_str());
        row("Profile", m.profile_text.c_str());
        std::snprintf(b, sizeof(b), "Y %.2f m,  Z %.2f m", m.cg_y_m, m.cg_z_m); row("Centre of gravity", b);
        std::snprintf(b, sizeof(b), "%zu  (W %zu / E %zu / N+T %zu)",
                      m.tris[0], m.wings_tris, m.engines_tris, m.unheated_tris);
        row("Leading edge triangles", b);
        std::snprintf(b, sizeof(b), "%zu", m.tris[1]);  row("Ground frost triangles", b);
        std::snprintf(b, sizeof(b), "%zu", m.tris[2]);  row("Window frost triangles", b);
        std::snprintf(b, sizeof(b), "%zu", m.anim_dref_count);
        row("Moving-part datarefs", b);
        std::snprintf(b, sizeof(b), "%d hidden by the aircraft, %d excluded by profile", m.hidden_objs, m.excluded_objs);
        row("Skipped objects", b);
        ImGui::EndTable();
    }
    end_card();
    const ImVec2 size((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f, px(34));
    if (ImGui::Button("Auto-Fit profile", size)) c.autofit = true;
    ImGui::SameLine();
    if (ImGui::Button("Rebuild ice cache", size)) c.rebuild = true;
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(kWarn, "Warning: rebuild freezes the simulator while it works. On a large aircraft "
                              "this can take minutes - do not close X-Plane.");
    ImGui::TextUnformatted("How to update the ice:");
    ImGui::TextUnformatted("1. Press Rebuild ice cache and wait.");
    ImGui::TextUnformatted("2. Top menu: Developer -> Reload the Current Aircraft and Art.");
    ImGui::TextUnformatted("First time only: after step 1 use Plugins -> IceOverlay -> Attach to .acf, then step 2.");
    ImGui::PopTextWrapPos();
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(kMuted, "Auto-Fit writes profiles/<aircraft>.ini from the measured size of the model. "
                               "Rebuild reads the aircraft files again.");
    ImGui::PopTextWrapPos();
}

void tab_calibration(Model& m, Commands& c) {
    begin_card("cal");
    ImGui::TextColored(kMuted, "Move the ice shell if it does not sit on the paint.");
    ImGui::TextColored(kMuted, "Step");
    ImGui::SameLine(px(90));
    for (int i = 0; i < 4; ++i) {
        char label[24];
        std::snprintf(label, sizeof(label), "%g cm", m.nudge_steps_m[i] * 100.0f);
        ImGui::PushID(i);
        if (toggle_button(label, m.nudge_step_idx == i, ImVec2(px(80), 0.0f))) {
            m.nudge_step_idx = i;
            c.settings_changed = true;
        }
        ImGui::PopID();
        if (i < 3) ImGui::SameLine();
    }
    ImGui::Spacing();
    const ImVec2 size(px(130), px(34));
    ImGui::TextColored(kMuted, "Length");
    ImGui::SameLine(px(90));
    if (ImGui::Button("Forward", size)) --c.nudge_dz_steps;
    ImGui::SameLine();
    if (ImGui::Button("Aft", size)) ++c.nudge_dz_steps;
    ImGui::SameLine();
    ImGui::Text("%+.1f cm", m.nudge_z_m * 100.0f);
    ImGui::TextColored(kMuted, "Height");
    ImGui::SameLine(px(90));
    if (ImGui::Button("Down", size)) --c.nudge_dy_steps;
    ImGui::SameLine();
    if (ImGui::Button("Up", size)) ++c.nudge_dy_steps;
    ImGui::SameLine();
    ImGui::Text("%+.1f cm", m.nudge_y_m * 100.0f);
    ImGui::Spacing();
    if (ImGui::Button("Reset offset", ImVec2(px(130), 0.0f))) c.nudge_reset = true;
    end_card();
}

void tab_settings(Model& m, Commands& c, PanelState& st) {
    begin_card("set");
    float v = st.scale_edit > 0.0f ? st.scale_edit : m.ui_scale;
    ImGui::SetNextItemWidth(px(260));
    ImGui::SliderFloat("Interface scale", &v, 0.75f, 2.0f, "%.2f");
    // applied on release: rescaling while dragging would move the slider under the mouse
    if (ImGui::IsItemActive()) st.scale_edit = v;
    if (ImGui::IsItemDeactivatedAfterEdit()) {
        m.ui_scale = v;
        c.settings_changed = true;
    }
    if (!ImGui::IsItemActive()) st.scale_edit = 0.0f;
    ImGui::Spacing();
    ImGui::TextColored(kMuted, "Window frost (1024px, 16 growth stages)");
    if (ImGui::Checkbox("Show window frost inside cockpit", &m.glass_double_sided)) {
        c.settings_changed = true;
        c.rebuild = true;
    }
    ImGui::Spacing();
    ImGui::Text("IceOverlay v%s", m.version.c_str());
    ImGui::TextColored(kMuted, "%d growth stages per zone, one visible at a time.", m.stage_count);
    ImGui::TextColored(kMuted, "No shader changes: standard OBJ8 instancing only.");
    ImGui::TextColored(kMuted, "Dear ImGui (MIT), Roboto font (Apache 2.0).");
    end_card();
}

} // namespace

void apply_style(float scale) {
    g_scale = std::clamp(scale, 0.75f, 2.0f);
    ImGuiStyle s;
    s.WindowPadding = {14, 12};
    s.FramePadding = {10, 5};
    s.ItemSpacing = {8, 7};
    s.WindowRounding = 0;
    s.ChildRounding = 8;
    s.FrameRounding = 6;
    s.GrabRounding = 6;
    s.TabRounding = 6;
    s.WindowBorderSize = 0;
    s.ChildBorderSize = 0;
    s.ScaleAllSizes(g_scale);
    ImVec4* col = s.Colors;
    col[ImGuiCol_Text]             = kText;
    col[ImGuiCol_TextDisabled]     = kMuted;
    col[ImGuiCol_WindowBg]         = {0.065f, 0.080f, 0.110f, 0.97f};
    col[ImGuiCol_Button]           = {0.19f, 0.235f, 0.31f, 1.0f};
    col[ImGuiCol_ButtonHovered]    = {0.25f, 0.31f, 0.40f, 1.0f};
    col[ImGuiCol_ButtonActive]     = {0.17f, 0.45f, 0.66f, 1.0f};
    col[ImGuiCol_FrameBg]          = {0.17f, 0.21f, 0.28f, 1.0f};
    col[ImGuiCol_FrameBgHovered]   = {0.22f, 0.27f, 0.36f, 1.0f};
    col[ImGuiCol_FrameBgActive]    = {0.24f, 0.31f, 0.41f, 1.0f};
    col[ImGuiCol_CheckMark]        = kIce;
    col[ImGuiCol_SliderGrab]       = kIce;
    col[ImGuiCol_SliderGrabActive] = kText;
    col[ImGuiCol_Tab]              = {0.11f, 0.14f, 0.19f, 1.0f};
    col[ImGuiCol_TabHovered]       = {0.22f, 0.52f, 0.76f, 1.0f};
    col[ImGuiCol_TabSelected]      = {0.17f, 0.45f, 0.66f, 1.0f};
    col[ImGuiCol_TabSelectedOverline] = kIce;
    col[ImGuiCol_Separator]        = {0.20f, 0.25f, 0.33f, 1.0f};
    ImGui::GetStyle() = s;
}

void draw_panels(Model& m, Commands& c, PanelState& st, float width, float height) {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, height));
    ImGui::Begin("IceOverlay", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);

    // header: title, aircraft, mode switch
    ImGui::TextColored(kIce, "IceOverlay v%s", m.version.c_str());
    ImGui::SameLine();
    ImGui::TextColored(kMuted, "%s", m.aircraft_id.empty() ? "no aircraft" : m.aircraft_id.c_str());
    const ImVec2 mode_size(px(112), 0.0f);
    ImGui::SameLine((std::max)(px(200), ImGui::GetContentRegionMax().x - 2 * mode_size.x - ImGui::GetStyle().ItemSpacing.x));
    if (toggle_button("Auto weather", !m.manual, mode_size) && m.manual) { m.manual = false; c.settings_changed = true; }
    ImGui::SameLine();
    if (toggle_button("Manual test", m.manual, mode_size) && !m.manual) {
        for (int k = 0; k < kZones; ++k) m.target[k] = m.live[k];
        m.manual = true;
        c.settings_changed = true;
    }

    if (m.suggest_autofit) {
        ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.12f, 0.24f, 0.34f, 1.0f));
        ImGui::BeginChild("banner", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_AutoResizeY);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("No dedicated profile. Fit the ice to its size?");
        ImGui::SameLine((std::max)(px(300), ImGui::GetContentRegionMax().x - px(170)));
        if (ImGui::Button("Auto-Fit")) c.autofit = true;
        ImGui::SameLine();
        if (ImGui::Button("Not now")) c.dismiss_autofit = true;
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }

    const float footer = ImGui::GetTextLineHeightWithSpacing() + px(4);
    if (!m.has_cache) {
        ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.08f, 0.14f, 0.21f, 0.98f));
        ImGui::BeginChild("no_cache_overlay", ImVec2(0, -footer), ImGuiChildFlags_AlwaysUseWindowPadding);
        const float avail_w = ImGui::GetContentRegionAvail().x;
        const float avail_h = ImGui::GetContentRegionAvail().y;
        ImGui::SetCursorPosY((std::max)(px(24), avail_h * 0.28f));

        const char* title = "New aircraft detected — ice cache required";
        const float tw = ImGui::CalcTextSize(title).x;
        ImGui::SetCursorPosX((std::max)(0.0f, (avail_w - tw) * 0.5f));
        ImGui::TextColored(kWarn, "%s", title);

        ImGui::Spacing();
        const char* desc = "Build the ice overlay cache for this aircraft before icing will appear.";
        const float dw = ImGui::CalcTextSize(desc).x;
        ImGui::SetCursorPosX((std::max)(0.0f, (avail_w - dw) * 0.5f));
        ImGui::TextColored(kText, "%s", desc);

        if (!m.aircraft_id.empty()) {
            ImGui::Spacing();
            const std::string aid = "Aircraft: " + m.aircraft_id;
            const float aw = ImGui::CalcTextSize(aid.c_str()).x;
            ImGui::SetCursorPosX((std::max)(0.0f, (avail_w - aw) * 0.5f));
            ImGui::TextColored(kMuted, "%s", aid.c_str());
        }

        ImGui::Spacing();
        ImGui::Spacing();
        const ImVec2 btn(px(230), px(40));
        ImGui::SetCursorPosX((std::max)(0.0f, (avail_w - btn.x) * 0.5f));
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.17f, 0.45f, 0.66f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.56f, 0.80f, 1.0f));
        if (m.build_busy) {
            ImGui::BeginDisabled();
            ImGui::Button("Building cache...", btn);
            ImGui::EndDisabled();
        } else if (ImGui::Button("Build ice cache", btn)) {
            c.rebuild = true;
        }
        ImGui::PopStyleColor(2);
        ImGui::EndChild();
        ImGui::PopStyleColor();
        ImGui::Separator();
        if (m.build_busy) ImGui::TextColored(kWarn, "Rebuild in %.0f s...", std::ceil(m.build_countdown_s));
        else ImGui::TextColored(kMuted, "%s", m.status_line.c_str());
        ImGui::End();
        return;
    }

    ImGui::BeginChild("body", ImVec2(0, -footer));
    if (ImGui::BeginTabBar("tabs")) {
        static const char* names[kTabCount] = {"Effects", "Weather", "Aircraft", "Calibration", "Settings"};
        for (int i = 0; i < kTabCount; ++i) {
            const ImGuiTabItemFlags flags = (st.force_tab == i) ? ImGuiTabItemFlags_SetSelected : 0;
            if (ImGui::BeginTabItem(names[i], nullptr, flags)) {
                switch (i) {
                    case 0: tab_effects(m, c); break;
                    case 1: tab_weather(m); break;
                    case 2: tab_aircraft(m, c); break;
                    case 3: tab_calibration(m, c); break;
                    default: tab_settings(m, c, st); break;
                }
                ImGui::EndTabItem();
            }
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();

    ImGui::Separator();
    if (m.build_busy) ImGui::TextColored(kWarn, "Rebuild in %.0f s...", std::ceil(m.build_countdown_s));
    else ImGui::TextColored(kMuted, "%s", m.status_line.c_str());
    ImGui::End();
}

} // namespace iceui
