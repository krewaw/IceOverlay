// X-Plane window + OpenGL renderer for Dear ImGui.
//
// Rules from the SDK for Vulkan / Metal safety: no glGet*, textures only through
// XPLMGenerateTextureNumbers / XPLMBindTexture2d, state through XPLMSetGraphicsState.
// Only OpenGL 1.1 fixed function calls are used, so no extension loader is needed.

#include "ice_ui.h"
#include "panels.h"

#include "imgui.h"
#include "../../third_party/fonts/roboto_medium.h"

#include "XPLMDataAccess.h"
#include "XPLMDisplay.h"
#include "XPLMGraphics.h"
#include "XPLMProcessing.h"

#if defined(IBM) && IBM
#include <windows.h>
#include <GL/gl.h>
#elif defined(APL) && APL
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstddef>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace iceui {
namespace {

Host          g_host;
XPLMWindowID  g_window = nullptr;
ImGuiContext* g_imgui  = nullptr;
int           g_font_tex = 0;
float         g_font_scale = 0.0f;       // scale the atlas was built for
float         g_last_time = 0.0f;
PanelState    g_panel;
XPLMDataRef   g_modelview = nullptr, g_projection = nullptr, g_viewport = nullptr;

void build_font(float scale) {
    ImGuiIO& io = ImGui::GetIO();
    io.Fonts->Clear();
    static const ImWchar ranges[] = {0x0020, 0x00FF, 0x0400, 0x04FF, 0};
    ImFontConfig cfg;
    cfg.OversampleH = 2;
    cfg.OversampleV = 2;
    io.Fonts->AddFontFromMemoryCompressedTTF(roboto_medium_compressed_data,
                                             static_cast<int>(roboto_medium_compressed_size),
                                             std::floor(kBaseFontPx * scale), &cfg, ranges);
    unsigned char* pixels = nullptr;
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    if (!g_font_tex) XPLMGenerateTextureNumbers(&g_font_tex, 1);
    XPLMBindTexture2d(g_font_tex, 0);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    io.Fonts->SetTexID(static_cast<ImTextureID>(g_font_tex));
    g_font_scale = scale;
}

// Boxel (window) coordinates -> device pixels, using the matrices X-Plane publishes for this
// drawing callback. glScissor works in pixels, and asking OpenGL for them is not allowed.
struct ToPixels {
    float mv[16] = {}, pr[16] = {};
    int vp[4] = {0, 0, 0, 0};
    bool ok = false;

    void read() {
        if (!g_modelview || !g_projection || !g_viewport) return;
        ok = XPLMGetDatavf(g_modelview, mv, 0, 16) == 16 && XPLMGetDatavf(g_projection, pr, 0, 16) == 16 &&
             XPLMGetDatavi(g_viewport, vp, 0, 4) == 4;
    }
    void map(float x, float y, float& out_x, float& out_y) const {
        float eye[4], clip[4];
        for (int i = 0; i < 4; ++i) eye[i] = mv[i] * x + mv[4 + i] * y + mv[12 + i];
        for (int i = 0; i < 4; ++i)
            clip[i] = pr[i] * eye[0] + pr[4 + i] * eye[1] + pr[8 + i] * eye[2] + pr[12 + i] * eye[3];
        const float iw = clip[3] != 0.0f ? 1.0f / clip[3] : 1.0f;
        out_x = vp[0] + (clip[0] * iw * 0.5f + 0.5f) * static_cast<float>(vp[2] - vp[0]);
        out_y = vp[1] + (clip[1] * iw * 0.5f + 0.5f) * static_cast<float>(vp[3] - vp[1]);
    }
};

void render(const ImDrawData* dd, int left, int top) {
    ToPixels tp;
    tp.read();

    XPLMSetGraphicsState(0, 1, 0, 0, 1, 0, 0);   // one texture, alpha blending, no depth
    glPushAttrib(GL_ENABLE_BIT | GL_SCISSOR_BIT | GL_TEXTURE_BIT);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    glDisable(GL_CULL_FACE);
    if (tp.ok) glEnable(GL_SCISSOR_TEST);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);

    // ImGui: origin top-left, y down. X-Plane: window corner at (left, top), y up.
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glTranslatef(static_cast<float>(left), static_cast<float>(top), 0.0f);
    glScalef(1.0f, -1.0f, 1.0f);

    for (int n = 0; n < dd->CmdListsCount; ++n) {
        const ImDrawList* list = dd->CmdLists[n];
        for (const ImDrawCmd& cmd : list->CmdBuffer) {
            if (cmd.UserCallback) continue;
            const ImDrawVert* vtx = list->VtxBuffer.Data + cmd.VtxOffset;
            const char* base = reinterpret_cast<const char*>(vtx);
            glVertexPointer(2, GL_FLOAT, sizeof(ImDrawVert), base + offsetof(ImDrawVert, pos));
            glTexCoordPointer(2, GL_FLOAT, sizeof(ImDrawVert), base + offsetof(ImDrawVert, uv));
            glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(ImDrawVert), base + offsetof(ImDrawVert, col));
            XPLMBindTexture2d(static_cast<int>(cmd.GetTexID()), 0);
            if (tp.ok) {
                float x0, y0, x1, y1;
                tp.map(left + cmd.ClipRect.x, top - cmd.ClipRect.w, x0, y0);
                tp.map(left + cmd.ClipRect.z, top - cmd.ClipRect.y, x1, y1);
                if (x1 <= x0 || y1 <= y0) continue;
                glScissor(static_cast<GLint>(x0), static_cast<GLint>(y0),
                          static_cast<GLsizei>(std::ceil(x1 - x0)), static_cast<GLsizei>(std::ceil(y1 - y0)));
            }
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(cmd.ElemCount),
                           sizeof(ImDrawIdx) == 2 ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT,
                           list->IdxBuffer.Data + cmd.IdxOffset);
        }
    }

    glPopMatrix();
    glPopClientAttrib();
    glPopAttrib();
}

void local_mouse(XPLMWindowID win, int x, int y) {
    int l, t, r, b;
    XPLMGetWindowGeometry(win, &l, &t, &r, &b);
    ImGui::GetIO().AddMousePosEvent(static_cast<float>(x - l), static_cast<float>(t - y));
}

void draw_cb(XPLMWindowID win, void*) {
    if (!g_imgui) return;
    ImGui::SetCurrentContext(g_imgui);
    ImGuiIO& io = ImGui::GetIO();

    Model model;
    Commands commands;
    if (g_host.fill_model) g_host.fill_model(model, g_host.user);

    const float scale = std::clamp(model.ui_scale, 0.75f, 2.0f);
    if (std::fabs(scale - g_font_scale) > 0.001f) {
        const bool first = g_font_scale <= 0.0f;
        build_font(scale);
        apply_style(scale);
        int l, t, r, b;
        XPLMGetWindowGeometry(win, &l, &t, &r, &b);
        const int w = static_cast<int>(kBaseWidth * scale), h = static_cast<int>(kBaseHeight * scale);
        if (!first || r - l != w) XPLMSetWindowGeometry(win, l, t, l + w, t - h);
    }

    int l, t, r, b;
    XPLMGetWindowGeometry(win, &l, &t, &r, &b);
    const float w = static_cast<float>(r - l), h = static_cast<float>(t - b);
    if (w < 1.0f || h < 1.0f) return;
    io.DisplaySize = ImVec2(w, h);
    const float now = XPLMGetElapsedTime();
    io.DeltaTime = std::clamp(now - g_last_time, 0.001f, 0.25f);
    g_last_time = now;

    int mx = 0, my = 0;
    XPLMGetMouseLocationGlobal(&mx, &my);
    if (mx >= l && mx <= r && my >= b && my <= t) local_mouse(win, mx, my);
    else if (!ImGui::IsMouseDown(0)) io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);

    ImGui::NewFrame();
    draw_panels(model, commands, g_panel, w, h);
    ImGui::Render();
    render(ImGui::GetDrawData(), l, t);

    if (g_host.apply) g_host.apply(model, commands, g_host.user);
}

int click_cb(XPLMWindowID win, int x, int y, XPLMMouseStatus status, void*) {
    if (!g_imgui) return 1;
    ImGui::SetCurrentContext(g_imgui);
    local_mouse(win, x, y);
    if (status == xplm_MouseDown) {
        XPLMBringWindowToFront(win);
        ImGui::GetIO().AddMouseButtonEvent(0, true);
    } else if (status == xplm_MouseUp) {
        ImGui::GetIO().AddMouseButtonEvent(0, false);
    }
    return 1;
}

int wheel_cb(XPLMWindowID, int, int, int wheel, int clicks, void*) {
    if (!g_imgui) return 1;
    ImGui::SetCurrentContext(g_imgui);
    const float d = static_cast<float>(clicks);
    ImGui::GetIO().AddMouseWheelEvent(wheel == 1 ? d : 0.0f, wheel == 0 ? d : 0.0f);
    return 1;
}

void key_cb(XPLMWindowID, char, XPLMKeyFlags, char, void*, int) {}
XPLMCursorStatus cursor_cb(XPLMWindowID, int, int, void*) { return xplm_CursorDefault; }
int right_click_cb(XPLMWindowID, int, int, XPLMMouseStatus, void*) { return 1; }

void create_window() {
    int sl = 0, st = 0, sr = 0, sb = 0;
    XPLMGetScreenBoundsGlobal(&sl, &st, &sr, &sb);
    XPLMCreateWindow_t p{};
    p.structSize = sizeof(p);
    p.left = sl + 80;
    p.top = st - 90;
    p.right = p.left + static_cast<int>(kBaseWidth);
    p.bottom = p.top - static_cast<int>(kBaseHeight);
    p.visible = 0;
    p.drawWindowFunc = draw_cb;
    p.handleMouseClickFunc = click_cb;
    p.handleRightClickFunc = right_click_cb;
    p.handleKeyFunc = key_cb;
    p.handleCursorFunc = cursor_cb;
    p.handleMouseWheelFunc = wheel_cb;
    p.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;
    p.layer = xplm_WindowLayerFloatingWindows;
    g_window = XPLMCreateWindowEx(&p);
    XPLMSetWindowTitle(g_window, "IceOverlay");
}

} // namespace

void window_init(const Host& host, const std::string& /*plugin_dir*/) {
    g_host = host;
    if (!g_imgui) {
        IMGUI_CHECKVERSION();
        g_imgui = ImGui::CreateContext();
        ImGui::SetCurrentContext(g_imgui);
        ImGuiIO& io = ImGui::GetIO();
        io.IniFilename = nullptr;
        io.LogFilename = nullptr;
        io.BackendRendererName = "iceoverlay_xplm_gl11";
        io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    }
    g_modelview  = XPLMFindDataRef("sim/graphics/view/modelview_matrix");
    g_projection = XPLMFindDataRef("sim/graphics/view/projection_matrix");
    g_viewport   = XPLMFindDataRef("sim/graphics/view/viewport");
}

void window_toggle() {
    if (!g_window) create_window();
    if (g_window) {
        const int show = !XPLMGetWindowIsVisible(g_window);
        XPLMSetWindowIsVisible(g_window, show);
        if (show) XPLMBringWindowToFront(g_window);
    }
}

bool window_visible() { return g_window && XPLMGetWindowIsVisible(g_window); }

void window_destroy() {
    if (g_window) { XPLMDestroyWindow(g_window); g_window = nullptr; }
    if (g_imgui) {
        ImGui::SetCurrentContext(g_imgui);
        ImGui::DestroyContext(g_imgui);
        g_imgui = nullptr;
    }
    if (g_font_tex) {
        const GLuint t = static_cast<GLuint>(g_font_tex);
        glDeleteTextures(1, &t);
        g_font_tex = 0;
    }
    g_font_scale = 0.0f;
}

} // namespace iceui
