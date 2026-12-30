#include "ice_logic.h"
#include <algorithm>
#include <cmath>

namespace ice {
namespace {

float clamp01(float v) { return std::clamp(v, 0.0f, 1.0f); }

float approach(float cur, float target, float max_delta) {
    if (cur < target) return (std::min)(cur + max_delta, target);
    if (cur > target) return (std::max)(cur - max_delta, target);
    return cur;
}

// 0 at a, 1 at b (a may be larger than b for a falling ramp)
float ramp(float a, float b, float x) { return clamp01((x - a) / (b - a)); }

// X-Plane's own icing ratios stay tiny (a few percent) even when the crew is told to use
// anti-ice, so they are expanded: 0.02 -> 0.21, 0.07 -> 0.57, 0.20 -> 0.91.
float sim_ice_gain(float ice) { return 1.0f - std::exp(-18.0f * (std::max)(ice, 0.0f)); }

// How readily supercooled water freezes on a surface at temperature `le_c` in air at `oat_c`.
float freezing_factor(float le_c, float oat_c) {
    if (oat_c > 2.0f) return 0.0f;
    const float warm = ramp(2.0f, -2.0f, le_c);                    // ram heating wins above ~0 C
    const float dry  = 0.65f + 0.35f * ramp(-42.0f, -15.0f, oat_c); // keep cold clouds active
    const float none = ramp(-60.0f, -45.0f, oat_c);
    return warm * dry * none;
}

} // namespace

float cloud_factor_at(const CloudLayer* layers, int count, float alt_msl_m) {
    float best = 0.0f;
    for (int i = 0; i < count; ++i) {
        const CloudLayer& l = layers[i];
        if (l.coverage <= 0.0f || l.tops_m <= l.base_m) continue;
        const float inside = (std::min)(ramp(l.base_m - 60.0f, l.base_m + 60.0f, alt_msl_m),
                                        ramp(l.tops_m + 60.0f, l.tops_m - 60.0f, alt_msl_m));
        // few clouds -> intermittent, broken / overcast -> continuous moisture
        const float amount = ramp(0.5f, 4.5f, l.coverage);
        best = (std::max)(best, inside * amount);
    }
    return best;
}

float total_air_temp_c(float oat_c, float tas_ms) {
    const float t_k = oat_c + 273.15f;
    if (t_k <= 1.0f) return oat_c;
    const float a = 20.047f * std::sqrt(t_k);                   // speed of sound, m/s
    const float m = tas_ms / a;
    return t_k * (1.0f + 0.2f * m * m) - 273.15f;
}

void IceController::reset() {
    out_ = {};
    rime_ = wings_ = engines_ = engine_l_ = engine_r_ = unheated_ = frost_ = cabin_ = cockpit_ = 0.0f;
    drive_ = 0.0f;
    first_auto_update_ = true;
}

IceOutputs IceController::update(float dt_sec, const SimInputs& in) {
    if (!enabled) {
        out_ = {};
        return out_;
    }
    const float dt = std::clamp(dt_sec, 0.0f, 0.5f);

    const float le = in.has_le_temp ? in.le_temp_deg_c : total_air_temp_c(in.oat_deg_c, in.airspeed_ms);
    tat_c_ = le;
    const float moisture = (std::max)(clamp01(in.cloud_factor * 1.15f), clamp01(in.precip_ratio * 2.2f));
    drive_ = moisture * freezing_factor(le, in.oat_deg_c);

    if (mode == Mode::ManualTest) {
        constexpr float kSpeed = 3.0f;   // ~0.33 s sweep: the slider must feel immediate
        const float e  = exterior_opt     ? clamp01(test_ext_level)    : 0.0f;
        const float g  = ground_frost_opt ? clamp01(test_ground_level) : 0.0f;
        const float gl = glass_ice_opt    ? clamp01(test_glass_level)  : 0.0f;
        out_.exterior_level      = approach(out_.exterior_level,      e,  dt * kSpeed);
        out_.wings_level         = out_.exterior_level;
        out_.engine_l_level      = out_.exterior_level;
        out_.engine_r_level      = out_.exterior_level;
        out_.engines_level       = out_.exterior_level;
        out_.unheated_level      = out_.exterior_level;
        out_.ground_frost_level  = approach(out_.ground_frost_level,  g,  dt * kSpeed);
        out_.glass_level         = approach(out_.glass_level,         gl, dt * kSpeed);
        out_.cockpit_glass_level = approach(out_.cockpit_glass_level, gl, dt * kSpeed);
        rime_ = wings_ = engines_ = engine_l_ = engine_r_ = unheated_ = out_.exterior_level;
        frost_ = out_.ground_frost_level;
        cabin_ = out_.glass_level;
        cockpit_ = out_.cockpit_glass_level;
        first_auto_update_ = false;
        return out_;
    }

    const bool slow = in.on_ground && in.ground_speed_ms < 25.0f;

    // An aircraft loaded on a freezing apron has been standing there: start with light frost.
    if (first_auto_update_) {
        first_auto_update_ = false;
        if (slow && in.oat_deg_c <= -3.0f) frost_ = 0.45f;
    }

    // ---- leading edges (v2.1: separate wings / engines L+R / unheated contours) ------------
    {
        // v2.6.12: do not grow in-flight leading-edge ice while parked on the ground.
        const float speed = slow ? 0.0f : (0.25f + 0.95f * ramp(15.0f, 130.0f, in.airspeed_ms));
        const float frm_max  = (std::max)(in.frm_ice_left, in.frm_ice_right);
        const float sim_wing = sim_ice_gain(frm_max);
        const float raw_l    = in.has_per_engine_ice ? in.inlet_ice_l : in.inlet_ice_max;
        const float raw_r    = in.has_per_engine_ice ? in.inlet_ice_r : in.inlet_ice_max;
        const float sim_eng_l = sim_ice_gain((std::max)(raw_l, frm_max * 0.85f));
        const float sim_eng_r = sim_ice_gain((std::max)(raw_r, frm_max * 0.85f));
        const float sim_unh  = sim_ice_gain((std::max)({frm_max, raw_l, raw_r}));
        const bool heat_l = in.inlet_heat_on || (in.has_per_engine_heat && in.inlet_heat_l);
        const bool heat_r = in.inlet_heat_on || (in.has_per_engine_heat && in.inlet_heat_r);

        auto step_contour = [&](float& state, float sim_target, bool anti_ice_on, float grow_tau) {
            if (anti_ice_on) {
                state = approach(state, (std::min)(sim_target, 0.06f), dt / 25.0f);
            } else {
                state += drive_ * speed * dt / grow_tau;
                if (sim_target > state) state = approach(state, sim_target, dt / 30.0f);
                if (le > 1.5f) state -= (le - 1.5f) * dt / 400.0f;
                else if ((slow || drive_ < 0.02f) && sim_target < state) state -= dt / 900.0f;
            }
            state = clamp01(state);
        };

        step_contour(wings_,    sim_wing,  in.wing_deice_on, 55.0f);
        step_contour(engine_l_, sim_eng_l, heat_l,           50.0f);
        step_contour(engine_r_, sim_eng_r, heat_r,           50.0f);
        engines_ = (std::max)(engine_l_, engine_r_);
        step_contour(unheated_, sim_unh,   false,            48.0f);
        rime_ = wings_;
    }

    // ---- parked frost ------------------------------------------------------------------------
    {
        float rate = 0.0f;
        if (slow && in.oat_deg_c <= 1.0f) {
            if (in.precip_ratio > 0.02f)    rate = (0.5f + 0.5f * clamp01(in.precip_ratio)) / 100.0f;
            else if (in.visibility_m < 5000.0f || in.cloud_factor > 0.1f) rate = 1.0f / 240.0f;
            else if (in.oat_deg_c <= -3.0f) rate = 1.0f / 600.0f;
        }
        frost_ += rate * dt;
        if (in.oat_deg_c > 2.0f)                       frost_ -= (in.oat_deg_c - 1.0f) * dt / 300.0f;
        if (!in.on_ground || in.ground_speed_ms > 45.0f) frost_ -= dt / (in.wing_deice_on ? 20.0f : 120.0f);
        frost_ = clamp01(frost_);
    }

    // ---- windows -----------------------------------------------------------------------------
    {
        const float sim = sim_ice_gain(in.window_ice);
        const float from_frost = 0.8f * frost_;
        auto grow = [&](float& state) {
            state += drive_ * ramp(20.0f, 120.0f, in.airspeed_ms) * dt / 90.0f;
            const float floor_value = (std::max)({sim, from_frost, rime_ * 0.7f});
            if (floor_value > state) state = approach(state, floor_value, dt / 30.0f);
            if (le > 1.0f) state -= (0.5f + le) * dt / 250.0f;
            else if (drive_ < 0.02f && floor_value < state) state -= dt / 300.0f;
            state = clamp01(state);
        };
        grow(cabin_);
        if (in.window_heat_on) cockpit_ = clamp01(cockpit_ - dt / 25.0f);
        else grow(cockpit_);
    }

    out_.wings_level         = exterior_opt     ? wings_    : 0.0f;
    out_.engine_l_level      = exterior_opt     ? engine_l_ : 0.0f;
    out_.engine_r_level      = exterior_opt     ? engine_r_ : 0.0f;
    out_.engines_level       = exterior_opt     ? engines_  : 0.0f;
    out_.unheated_level      = exterior_opt     ? unheated_ : 0.0f;
    out_.exterior_level      = exterior_opt     ? rime_     : 0.0f;
    out_.ground_frost_level  = ground_frost_opt ? frost_   : 0.0f;
    out_.glass_level         = glass_ice_opt    ? cabin_   : 0.0f;
    out_.cockpit_glass_level = glass_ice_opt    ? cockpit_ : 0.0f;
    return out_;
}

} // namespace ice
