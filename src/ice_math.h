#pragma once
#include <cmath>

namespace ice {

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
};

// Frames
//   body (acf / OBJ8): +X right wing, +Y up, +Z AFT (the nose points to -Z)
//   X-Plane local    : +X east,       +Y up, +Z south (north = -Z)
// Angles use the X-Plane flight-model convention (same as sim/flightmodel/position/phi,theta,psi
// and XPLMDrawInfo_t):
//   phi   roll    : positive = right wing DOWN
//   theta pitch   : positive = nose UP
//   psi   heading : degrees clockwise from north (seen from above)
// Order: roll about the body Z axis, then pitch about the body X axis, then heading about vertical Y.
inline Vec3 body_to_local(const Vec3& v, float phi_deg, float the_deg, float psi_deg) {
    constexpr float k = 3.14159265358979323846f / 180.0f;
    const float cp = std::cos(phi_deg * k), sp = std::sin(phi_deg * k);
    const float ct = std::cos(the_deg * k), st = std::sin(the_deg * k);
    const float ch = std::cos(psi_deg * k), sh = std::sin(psi_deg * k);

    // roll: +phi tilts the right wing down  -> rotation about +Z by -phi
    const Vec3 r{v.x * cp + v.y * sp, -v.x * sp + v.y * cp, v.z};
    // pitch: +theta raises the nose (-Z)    -> rotation about +X by +theta
    const Vec3 q{r.x, r.y * ct - r.z * st, r.y * st + r.z * ct};
    // heading: +psi turns clockwise (from above) -> rotation about +Y by -psi
    return {q.x * ch - q.z * sh, q.y, q.x * sh + q.z * ch};
}

// Exact inverse of body_to_local (local world -> aircraft body frame).
inline Vec3 local_to_body(const Vec3& v, float phi_deg, float the_deg, float psi_deg) {
    constexpr float k = 3.14159265358979323846f / 180.0f;
    const float cp = std::cos(phi_deg * k), sp = std::sin(phi_deg * k);
    const float ct = std::cos(the_deg * k), st = std::sin(the_deg * k);
    const float ch = std::cos(psi_deg * k), sh = std::sin(psi_deg * k);

    // undo heading: rotation about +Y by +psi
    const Vec3 q{v.x * ch + v.z * sh, v.y, -v.x * sh + v.z * ch};
    // undo pitch: rotation about +X by -theta
    const Vec3 r{q.x, q.y * ct + q.z * st, -q.y * st + q.z * ct};
    // undo roll: rotation about +Z by +phi
    return {r.x * cp - r.y * sp, r.x * sp + r.y * cp, r.z};
}

} // namespace ice
