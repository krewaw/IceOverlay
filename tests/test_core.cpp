// Tests must really run in Release too (CMake defines NDEBUG there, which would turn assert() into a no-op).
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "acf_parser.h"
#include "ice_logic.h"
#include "ice_math.h"
#include "obj8_builder.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static std::string read_file(const std::string& path) {
    std::ifstream f(path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static bool near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) < eps; }

struct Vt { ice::Vec3 p, n; float s, t; };

static std::vector<Vt> read_vt(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    std::vector<Vt> out;
    while (std::getline(f, line)) {
        if (line.rfind("VT ", 0) != 0) continue;
        std::istringstream is(line.substr(3));
        Vt v{};
        is >> v.p.x >> v.p.y >> v.p.z >> v.n.x >> v.n.y >> v.n.z >> v.s >> v.t;
        out.push_back(v);
    }
    return out;
}

static std::vector<int> read_idx(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    std::vector<int> out;
    while (std::getline(f, line)) {
        std::istringstream is(line);
        std::string cmd;
        is >> cmd;
        if (cmd != "IDX" && cmd != "IDX10") continue;
        int i;
        while (is >> i) out.push_back(i);
    }
    return out;
}

static void test_euler_convention() {
    using ice::Vec3;
    const Vec3 nose{0, 0, -1}, aft{0, 0, 1}, right{1, 0, 0}, up{0, 1, 0};
    // heading 90 = east: nose -> +X(east), aft -> -X
    Vec3 a = ice::body_to_local(nose, 0, 0, 90);
    assert(near(a.x, 1.0f) && near(a.z, 0.0f));
    Vec3 b = ice::body_to_local(aft, 0, 0, 90);
    assert(near(b.x, -1.0f));
    // heading 180 = south: nose -> +Z
    Vec3 c = ice::body_to_local(nose, 0, 0, 180);
    assert(near(c.z, 1.0f));
    // pitch +10: nose goes UP
    assert(ice::body_to_local(nose, 0, 10, 0).y > 0.1f);
    // roll +30: right wing goes DOWN, up-vector tilts to the right
    assert(ice::body_to_local(right, 30, 0, 0).y < -0.4f);
    assert(ice::body_to_local(up, 30, 0, 0).x > 0.4f);
    // heading applied last: pitched-up nose at heading 90 still points east and up
    Vec3 d = ice::body_to_local(nose, 0, 10, 90);
    assert(d.x > 0.9f && d.y > 0.1f);
}

static std::string make_acf_dir(const std::string& name) {
    fs::path d = fs::temp_directory_path() / name;
    fs::remove_all(d);
    fs::create_directories(d / "objects");
    fs::create_directories(d / "cache");
    return d.string();
}

static void test_name_matching_and_lod() {
    std::string dir = make_acf_dir("ice_test_names_v14");
    fs::create_directories(dir + "/objects/cabin");
    {
        std::ofstream f(dir + "/Jet.acf");
        f << "I\n1100 Version\nACF\nP acf/_cgY 0\nP acf/_cgZ 0\n";
        f << "P _obja/0/_v10_att_file_stl cabin/737_glass_exterior.obj\nP _obja/0/_obj_flags 2\n";
        f << "P _obja/1/_v10_att_file_stl wings_glass.obj\nP _obja/1/_obj_flags 2\n";
        f << "P _obja/2/_v10_att_file_stl hull.obj\nP _obja/2/_obj_flags 24\n";
    }
    auto quad_obj = [](const std::string& p, bool with_lod) {
        std::ofstream f(p);
        f << "I\n800\nOBJ\n";
        for (int i = 0; i < 6; ++i) f << "VT " << i << " 0 -1 0 0 -1 0 0\n";
        for (int i = 0; i < 6; ++i) f << "IDX " << i << "\n";
        if (with_lod) {
            f << "ATTR_LOD 0 1000\nTRIS 0 3\nATTR_LOD 1000 4000\nTRIS 3 3\n";   // 2nd block = low detail copy
        } else {
            f << "TRIS 0 3\n";
        }
    };
    quad_obj(dir + "/objects/cabin/737_glass_exterior.obj", false);
    quad_obj(dir + "/objects/wings_glass.obj", false);
    quad_obj(dir + "/objects/hull.obj", true);

    auto scan = ice::scan_acf(dir + "/Jet.acf");
    // directory name "cabin/" must not disqualify the exterior glass
    assert(scan.glass_objs.size() == 1);
    assert(scan.glass_objs[0].rel_path == "cabin/737_glass_exterior.obj");
    // wings_glass is neither window glass nor an opaque exterior shell
    assert(scan.exterior_objs.size() == 1 && scan.exterior_objs[0].rel_path == "hull.obj");

    ice::BuildConfig cfg;
    cfg.min_island_area_m2 = 0.0f; // synthetic collinear test triangle has 0 area
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);
    // only the first (selective) LOD is used: the low-detail copy would double the triangles
    assert(st.exterior_tris >= 1);
    for (const auto& v : read_vt(st.exterior_stage_paths.front())) assert(v.p.x < 2.5f);
}

// Window frost: outward only (whatever the source normals say), wound like the rest of the
// aircraft, a rim that starts at the frame and leaves the middle of the pane clear.
static void test_glass_rim() {
    std::string dir = make_acf_dir("ice_test_glass_v20");
    {
        std::ofstream f(dir + "/UV.acf");
        f << "I\n1100 Version\nACF\nP acf/_cgY 0\nP acf/_cgZ 0\n";
        f << "P _obja/0/_v10_att_file_stl glass.obj\nP _obja/0/_obj_flags 2\n";
    }
    {
        std::ofstream f(dir + "/objects/glass.obj");
        f << "I\n800\nOBJ\n";
        struct Q { float v[4][3]; float n[3]; };
        const Q panes[2] = {
            // windshield 1.2 x 0.6 with INWARD normals
            {{{-0.6f, 1, -14}, {0.6f, 1, -14}, {0.6f, 1.6f, -14}, {-0.6f, 1.6f, -14}}, {0, 0, 1}},
            // passenger window on the left side, 0.23 x 0.33, outward normals
            {{{-1.9f, 1, 2}, {-1.9f, 1, 2.23f}, {-1.9f, 1.33f, 2.23f}, {-1.9f, 1.33f, 2}}, {-1, 0, 0}},
        };
        std::vector<int> idx;
        int base = 0;
        for (const auto& q : panes) {
            for (const auto& p : q.v)
                f << "VT " << p[0] << ' ' << p[1] << ' ' << p[2] << ' ' << q.n[0] << ' ' << q.n[1] << ' ' << q.n[2] << " 0 0\n";
            idx.insert(idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
            base += 4;
        }
        for (int i : idx) f << "IDX " << i << "\n";
        f << "TRIS 0 " << idx.size() << "\n";
    }
    auto scan = ice::scan_acf(dir + "/UV.acf");
    assert(scan.glass_objs.size() == 1);
    ice::BuildConfig cfg;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok && st.glass_tris > 20);

    // the windshield belongs to the cockpit group (window heat), the passenger window does not
    auto vt = read_vt(st.cockpit_stage_paths.front());
    auto idx = read_idx(st.cockpit_stage_paths.front());
    for (const auto& v : vt) assert(v.p.z < -10);
    const int base = static_cast<int>(vt.size());
    for (const auto& v : read_vt(st.glass_stage_paths.front())) { assert(v.p.z > 0); vt.push_back(v); }
    for (int i : read_idx(st.glass_stage_paths.front())) idx.push_back(i + base);
    assert(idx.size() == st.glass_tris * 3);
    int shield = 0, side = 0;
    for (const auto& v : vt) {
        if (v.p.z < -10) { ++shield; assert(std::abs(v.p.z - (-14.0f)) < 0.05f && std::abs(v.n.z) > 0.9f); } // double-sided
        else { ++side; assert(std::abs(v.p.x - (-1.9f)) < 0.05f && std::abs(v.n.x) > 0.9f); }
        assert(v.t >= 0.0f && v.t <= 1.0f);
    }
    assert(shield > 0 && side > 0);
    // the middle of the windshield stays clear: no frost vertex with any opacity there
    for (const auto& v : vt)
        if (v.p.z < -10 && std::fabs(v.p.x) < 0.3f && std::fabs(v.p.y - 1.3f) < 0.1f) assert(v.t < 0.2f);
    // the frame itself is fully covered
    float tmax = 0;
    for (const auto& v : vt) tmax = std::max(tmax, v.t);
    assert(tmax > 0.95f);
    // triangles are wound against the outward normal (X-Plane convention, no exterior to learn from)
    for (size_t i = 0; i + 2 < idx.size(); i += 3) {
        const auto &a = vt[idx[i]], &b = vt[idx[i + 1]], &c = vt[idx[i + 2]];
        const float ux = b.p.x - a.p.x, uy = b.p.y - a.p.y, uz = b.p.z - a.p.z;
        const float wx = c.p.x - a.p.x, wy = c.p.y - a.p.y, wz = c.p.z - a.p.z;
        const float d = (uy * wz - uz * wy) * a.n.x + (uz * wx - ux * wz) * a.n.y + (ux * wy - uy * wx) * a.n.z;
        assert(d <= 1e-9f);
    }
}


static void test_hide_dataref_and_anim_hide() {
    std::string dir = make_acf_dir("ice_test_variants_v15");
    {
        std::ofstream f(dir + "/A320Mock.acf");
        f << "I\n1100 Version\nACF\nP acf/_cgY 0\nP acf/_cgZ 0\n";
        f << "P _obja/0/_v10_att_file_stl engines_ceo.obj\nP _obja/0/_obj_flags 24\n";
        f << "P _obja/0/_obj_hide_dataref AirbusFBW/HideCEO\n";
        f << "P _obja/1/_v10_att_file_stl engines_neo.obj\nP _obja/1/_obj_flags 24\n";
        f << "P _obja/1/_obj_hide_dataref AirbusFBW/HideNEO\n";
    }
    auto make_eng = [](const std::string& p) {
        std::ofstream f(p);
        f << "I\n800\nOBJ\n";
        f << "VT 0 0 -1  0 0 -1  0 0\nVT 1 0 -1  0 0 -1  1 0\nVT 0 1 -1  0 0 -1  0 1\n";
        f << "VT 2 0 -1  0 0 -1  0 0\nVT 3 0 -1  0 0 -1  1 0\nVT 2 1 -1  0 0 -1  0 1\n";
        f << "IDX 0\nIDX 1\nIDX 2\nIDX 3\nIDX 4\nIDX 5\n";
        f << "TRIS 0 3\n";
        f << "ANIM_begin\nANIM_hide 0.5 1.5 AirbusFBW/HideExtra\nTRIS 3 3\nANIM_end\n";
    };
    make_eng(dir + "/objects/engines_ceo.obj");
    make_eng(dir + "/objects/engines_neo.obj");

    auto scan = ice::scan_acf(dir + "/A320Mock.acf");
    assert(scan.exterior_objs.size() == 2);
    assert(scan.exterior_objs[0].hide_dataref == "AirbusFBW/HideCEO");

    ice::DrefEvalFn eval = [](const std::string& name, float& out_val) {
        if (name == "AirbusFBW/HideCEO")   { out_val = 1.0f; return true; } // CEO hidden
        if (name == "AirbusFBW/HideNEO")   { out_val = 0.0f; return true; } // NEO active
        if (name == "AirbusFBW/HideExtra") { out_val = 1.0f; return true; } // Extra hidden
        return false;
    };
    ice::BuildConfig cfg;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures", eval);
    assert(st.ok);
    assert(st.hidden_src_objs == 1);
    for (const auto& v : read_vt(st.exterior_stage_paths.front()))
        assert(v.p.x > -0.1f && v.p.x < 1.2f); // ONLY the active NEO non-hidden triangle

    // the decisions are remembered, so a late / changed dataref is detected
    assert(st.dref_checks.size() == 3);
    assert(!ice::dref_checks_changed(st.dref_checks, eval));
    ice::DrefEvalFn neo_to_ceo = [](const std::string& name, float& v) {
        v = (name == "AirbusFBW/HideNEO") ? 1.0f : 0.0f;
        return true;
    };
    assert(ice::dref_checks_changed(st.dref_checks, neo_to_ceo));
}

static float max_y_abs_x_below(const std::vector<Vt>& vt, float x) {
    float m = -1e9f;
    for (const auto& v : vt) if (std::fabs(v.p.x) < x) m = std::max(m, v.p.y);
    return m;
}

// A synthetic airliner: fuselage tube with a hemispherical nose plus a swept wing with a rounded
// leading edge. Rime must hug the nose tip and the leading edge; parked frost must stay on top.
static void test_zone_proportions() {
    std::string dir = make_acf_dir("ice_test_shape_v20");
    {
        std::ofstream f(dir + "/Shape.acf");
        f << "I\n1100 Version\nACF\nP acf/_cgY 0\nP acf/_cgZ 0\n";
        f << "P _obja/0/_v10_att_file_stl hull.obj\nP _obja/0/_obj_flags 24\n";
    }
    std::vector<std::string> vts;
    std::vector<int> idx;
    auto push = [&](float x, float y, float z, float nx, float ny, float nz) {
        std::ostringstream os;
        os << "VT " << x << ' ' << y << ' ' << z << ' ' << nx << ' ' << ny << ' ' << nz << " 0 0";
        vts.push_back(os.str());
        return static_cast<int>(vts.size()) - 1;
    };
    // grid -> triangles, wound against the outward normal (X-Plane: clockwise front faces)
    auto grid = [&](int rows, int cols, const std::vector<int>& ids) {
        for (int r = 0; r + 1 < rows; ++r)
            for (int c = 0; c + 1 < cols; ++c) {
                const int a = ids[r * cols + c], b = ids[r * cols + c + 1];
                const int d = ids[(r + 1) * cols + c], e = ids[(r + 1) * cols + c + 1];
                idx.insert(idx.end(), {a, d, b, b, d, e});
            }
    };
    constexpr float pi = 3.14159265f, R = 2.0f;
    {   // nose hemisphere (z = -14 .. -12) and tube (z = -12 .. 10)
        std::vector<int> ids;
        const int cols = 33;
        int rows = 0;
        for (int i = 0; i <= 12; ++i, ++rows) {
            const float th = 0.5f * pi * i / 12.0f;                 // 0 = tip
            for (int c = 0; c < cols; ++c) {
                const float ph = 2.0f * pi * c / (cols - 1);
                const float nx = std::sin(th) * std::cos(ph), ny = std::sin(th) * std::sin(ph), nz = -std::cos(th);
                ids.push_back(push(R * nx, R * ny, -12.0f + R * nz, nx, ny, nz));
            }
        }
        for (float z : {-6.0f, 0.0f, 10.0f}) {
            for (int c = 0; c < cols; ++c) {
                const float ph = 2.0f * pi * c / (cols - 1);
                ids.push_back(push(R * std::cos(ph), R * std::sin(ph), z, std::cos(ph), std::sin(ph), 0));
            }
            ++rows;
        }
        grid(rows, cols, ids);
    }
    {   // right wing: 25 degree sweep, 10 cm nose radius, 2 m flat chord, span x = 2 .. 16
        const float sw = 25.0f * pi / 180.0f, r = 0.10f;
        std::vector<int> ids;
        const int cols = 15;
        std::vector<std::pair<float, float>> prof;   // (angle from forward, extra chord)
        for (int i = -4; i <= 4; ++i) prof.push_back({i * pi / 8.0f, 0.0f});
        prof.insert(prof.begin(), {-pi / 2, 2.0f});
        prof.push_back({pi / 2, 2.0f});
        for (const auto& pr : prof)
            for (int c = 0; c < cols; ++c) {
                const float x = 2.0f + c;
                const float z0 = -1.0f + (x - 2.0f) * std::tan(sw);
                const float a = pr.first;
                const float nx = std::sin(sw) * std::cos(a), ny = std::sin(a), nz = -std::cos(sw) * std::cos(a);
                const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                ids.push_back(push(x, r * std::sin(a), z0 - r * std::cos(a) + pr.second, nx / len, ny / len, nz / len));
            }
        grid(static_cast<int>(prof.size()), cols, ids);
    }
    {
        std::ofstream f(dir + "/objects/hull.obj");
        f << "I\n800\nOBJ\n";
        for (const auto& v : vts) f << v << "\n";
        for (int i : idx) f << "IDX " << i << "\n";
        f << "TRIS 0 " << idx.size() << "\n";
    }
    auto scan = ice::scan_acf(dir + "/Shape.acf");
    ice::BuildConfig cfg;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);
    assert(st.span_m > 17.0f && st.length_m > 23.0f);
    // v2.6.11: fuselage width measured from the mesh (R = 2 m), ice size from the 2 m chord.
    assert(st.fuselage_half_width_m > 1.7f && st.fuselage_half_width_m < 2.3f);
    assert(st.size_scale > 0.55f && st.size_scale < 0.80f);
    for (const auto& v : read_vt(st.wings_stage_paths.back())) assert(std::fabs(v.p.x) > 1.9f);
    {   // the profile can override the size factor
        fs::create_directories(dir + "/profiles");
        std::ofstream(dir + "/profiles/defaults.ini") << "ice_scale = 0.8\n";
        const auto prof = ice::load_aircraft_profile(dir + "/profiles", "shape");
        assert(prof.has_ice_scale && std::fabs(prof.ice_scale - 0.8f) < 1e-4f);
        ice::BuildConfig c2 = cfg;
        c2.ice_scale = prof.ice_scale;
        fs::create_directories(dir + "/cache2");
        const auto st2 = ice::build_ice_cache(scan, dir + "/cache2", c2, "../textures");
        assert(st2.ok && std::fabs(st2.size_scale - 0.8f) < 1e-4f);
    }

    std::vector<Vt> rime;
    if (!st.wings_stage_paths.empty())    for (const auto& v : read_vt(st.wings_stage_paths.back()))    rime.push_back(v);
    if (!st.engines_stage_paths.empty())  for (const auto& v : read_vt(st.engines_stage_paths.back()))  rime.push_back(v);
    if (!st.nose_stage_paths.empty())     for (const auto& v : read_vt(st.nose_stage_paths.back()))     rime.push_back(v);
    if (!st.unheated_stage_paths.empty()) for (const auto& v : read_vt(st.unheated_stage_paths.back())) rime.push_back(v);
    bool nose = false, wing = false;
    for (const auto& v : rime) {
        const bool on_wing = std::fabs(v.p.x) > 1.9f && v.p.z > -5.0f;
        if (on_wing) {
            wing = true;
            const float z0 = -1.0f + (v.p.x - 2.0f) * std::tan(25.0f * 3.14159265f / 180.0f);
            assert(v.p.z - z0 < 0.12f);                     // nothing further than ~20 cm from the edge
        } else {
            nose = true;
            assert(v.p.z < -12.0f);                          // small cap on the very tip, never the sides
        }
    }
    assert(nose && wing);
    float tmin_wing = 10.0f;
    for (const auto& v : rime) if (v.p.x > 5.0f) tmin_wing = std::min(tmin_wing, v.t);
    assert(tmin_wing < 0.25f);                                // swept leading edge crest maps near t=0

    // frost: only upward surfaces
    for (const auto* list : {&st.ground_stage_paths}) {
        assert(!list->empty());
        for (const auto& v : read_vt(list->back()))
            assert(v.n.y > -0.5f);   // flanks are frosted, the belly is not  // v2.4 wraps gracefully around upper fuselage flanks with triplanar UV   // transparent fringe
    }
    assert(max_y_abs_x_below(read_vt(st.ground_stage_paths.back()), 1.0f) > 1.9f);
}

// Runs the Auto model for `seconds` of sim time.
static ice::IceOutputs run(ice::IceController& c, const ice::SimInputs& in, float seconds) {
    ice::IceOutputs o;
    for (float t = 0; t < seconds; t += 0.1f) o = c.update(0.1f, in);
    return o;
}

static void test_auto_weather() {
    ice::SimInputs cloud;                 // climbing through a solid cloud
    cloud.on_ground = false;
    cloud.ground_speed_ms = cloud.airspeed_ms = 130.0f;
    cloud.oat_deg_c = -10.0f;
    cloud.cloud_factor = 1.0f;
    ice::IceController c;
    auto o = run(c, cloud, 30.0f);
    assert(o.exterior_level > 0.15f && o.exterior_level < 0.75f);  // visible after half a minute (v2.2+ faster build)
    o = run(c, cloud, 120.0f);
    assert(o.exterior_level > 0.85f && o.glass_level > 0.85f);
    assert(o.ground_frost_level < 0.01f);                          // no parked frost in flight

    auto heated = cloud;
    heated.wing_deice_on = heated.window_heat_on = true;
    o = run(c, heated, 40.0f);
    assert(o.exterior_level < 0.1f);                               // anti-ice clears the wing
    assert(o.cockpit_glass_level < 0.01f && o.glass_level > 0.8f); // window heat: cockpit only

    // X-Plane reports only 7 % airframe ice: that must still be clearly visible
    ice::IceController s;
    ice::SimInputs sim;
    sim.on_ground = false;
    sim.airspeed_ms = sim.ground_speed_ms = 120.0f;
    sim.oat_deg_c = -5.0f;
    sim.frm_ice_left = 0.07f;
    o = run(s, sim, 30.0f);
    assert(o.exterior_level > 0.5f && o.cockpit_glass_level > 0.3f);

    // clear cold air builds nothing, warm air melts
    ice::IceController d;
    ice::SimInputs dry = cloud;
    dry.cloud_factor = 0.0f;
    assert(run(d, dry, 120.0f).exterior_level < 0.01f);
    run(d, cloud, 150.0f);
    ice::SimInputs warm = dry;
    warm.oat_deg_c = 15.0f;
    o = run(d, warm, 200.0f);
    assert(o.exterior_level < 0.01f && o.glass_level < 0.01f);

    // ram heating: at high speed a mildly freezing cloud does not ice the leading edge
    assert(ice::total_air_temp_c(-5.0f, 230.0f) > 15.0f);

    // parked on a freezing apron: light frost right away, grows under freezing drizzle
    ice::IceController g;
    ice::SimInputs park;
    park.oat_deg_c = -8.0f;
    o = g.update(0.1f, park);
    assert(o.ground_frost_level > 0.4f && o.ground_frost_level < 0.5f && o.exterior_level < 0.01f);
    park.precip_ratio = 0.5f;
    assert(run(g, park, 100.0f).ground_frost_level > 0.95f);

    const ice::CloudLayer layer{1000.0f, 2000.0f, 6.0f};
    assert(ice::cloud_factor_at(&layer, 1, 1500.0f) > 0.99f);
    assert(ice::cloud_factor_at(&layer, 1, 2500.0f) == 0.0f);
}

// A slat on an object attached with a 90 degree heading: the ice has to follow it exactly.
static void test_moving_parts() {
    std::string dir = make_acf_dir("ice_test_anim_v20");
    {
        std::ofstream f(dir + "/Anim.acf");
        f << "I\n1100 Version\nACF\nP acf/_cgY 0\nP acf/_cgZ 0\n";
        f << "P _obja/0/_v10_att_file_stl wing.obj\nP _obja/0/_obj_flags 24\n";
        f << "P _obja/0/_v10_att_psi_ref 90\nP _obja/0/_v10_att_x_acf_prt_ref 10\n";
    }
    {
        std::ofstream f(dir + "/objects/wing.obj");
        // one forward-facing (in aircraft frame) triangle in the slat's own coordinates
        f << "I\n800\nOBJ\n";
        f << "VT 0 0 0 -1 0 0 0 0\nVT 0 0 0.5 -1 0 0 0 0\nVT 0 0.5 0 -1 0 0 0 0\n";
        f << "IDX 0\nIDX 1\nIDX 2\n";
        f << "ANIM_begin\nANIM_trans 1 0 0 1 0 0 0 0 none\n";
        f << "ANIM_trans_begin test/slat\nANIM_trans_key 0 0 0 0\nANIM_trans_key 1 -0.5 -0.2 0\nANIM_trans_end\n";
        f << "ANIM_rotate 0 0 1 0 20 0 1 test/slat_angle\nTRIS 0 3\nANIM_end\n";
        f << "ANIM_begin\nANIM_rotate 1 0 0 0 360 0 1 sim/flightmodel2/engines/prop_rotation_angle_deg[0]\n";
        f << "TRIS 0 3\nANIM_end\n";   // spinner: must be ignored
    }
    auto scan = ice::scan_acf(dir + "/Anim.acf");
    assert(scan.exterior_objs.size() == 1);
    const auto& att = scan.exterior_objs.front();
    ice::BuildConfig cfg;
    cfg.min_island_area_m2 = 0.0f;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);
    assert(st.anim_drefs.size() == 2 && st.anim_drefs[0] == "test/slat");

    // play the generated animation at full deflection the way the sim would
    const std::string obj = st.exterior_stage_paths.back();
    struct Op { bool rot; ice::Vec3 v; float a; };
    std::vector<Op> ops;
    {
        std::ifstream f(obj);
        std::string line;
        ice::Vec3 axis{};
        while (std::getline(f, line)) {
            std::istringstream is(line);
            std::string c;
            is >> c;
            ice::Vec3 a, b;
            float r1, r2, key;
            if (line.find("iceoverlay/res_") != std::string::npos) continue;
            if (c == "ANIM_trans") { is >> a.x >> a.y >> a.z; ops.push_back({false, a, 0}); }
            else if (c == "ANIM_rotate_begin") is >> axis.x >> axis.y >> axis.z;
            else if (c == "ANIM_rotate") { is >> a.x >> a.y >> a.z >> r1 >> r2; ops.push_back({true, a, r2}); }
            else if (c == "ANIM_trans_key") { is >> key >> b.x >> b.y >> b.z; if (key == 1) ops.push_back({false, b, 0}); }
            else if (c == "ANIM_rotate_key") { is >> key >> r1; if (key == 1) ops.push_back({true, axis, r1}); }
        }
    }
    assert(!ops.empty());
    auto play = [&](ice::Vec3 p) {
        for (size_t i = ops.size(); i-- > 0;) {
            const Op& o = ops[i];
            if (!o.rot) { p = {p.x + o.v.x, p.y + o.v.y, p.z + o.v.z}; continue; }
            const float r = o.a * 3.14159265f / 180.0f, c = std::cos(r), s = std::sin(r);
            const ice::Vec3 k = o.v;
            const float d = k.x * p.x + k.y * p.y + k.z * p.z;
            p = {p.x * c + (k.y * p.z - k.z * p.y) * s + k.x * d * (1 - c),
                 p.y * c + (k.z * p.x - k.x * p.z) * s + k.y * d * (1 - c),
                 p.z * c + (k.x * p.y - k.y * p.x) * s + k.z * d * (1 - c)};
        }
        return p;
    };
    // expected: the same animation applied in object space, then the attach transform
    auto expected = [&](ice::Vec3 v) {
        const float r = 20.0f * 3.14159265f / 180.0f;
        v = {v.x * std::cos(r) - v.y * std::sin(r), v.x * std::sin(r) + v.y * std::cos(r), v.z};
        v = {v.x + 1.0f - 0.5f, v.y - 0.2f, v.z};
        ice::Vec3 w = ice::body_to_local(v, att.phi_deg, att.the_deg, att.psi_deg);
        return ice::Vec3{w.x + att.tx, w.y + att.ty, w.z + att.tz};
    };
    const ice::Vec3 corners[3] = {{0, 0, 0}, {0, 0, 0.5f}, {0, 0.5f, 0}};
    const auto vt = read_vt(obj);
    for (const auto& c : corners) {
        const ice::Vec3 e = expected(c);
        float best = 1e9f;
        for (const auto& v : vt) {
            const ice::Vec3 q = play(v.p);
            best = std::min(best, std::hypot(q.x - e.x, std::hypot(q.y - e.y, q.z - e.z)));
        }
        assert(best < 0.012f);   // 8 mm shell offset
    }
}


static void test_v25_rings_and_engines() {
    namespace fs = std::filesystem;
    const std::string dir = "/tmp/io_test_v25_rings";
    fs::remove_all(dir);
    fs::create_directories(dir + "/objects");
    fs::create_directories(dir + "/cache");

    // Half-cylinder leading edge (R = 0.3 m, span = 6 m along X, facing -Z)
    {
        std::ofstream o(dir + "/objects/wing.obj");
        o << "I\n800\nOBJ\n\n";
        constexpr float R = 0.3f, SPAN = 6.0f, PI = 3.14159265f;
        constexpr int NA = 16, NS = 24;
        const int nv = (NA + 1) * (NS + 1);
        const int ni = NA * NS * 6;
        o << "POINT_COUNTS " << (nv + 3) << " 0 0 " << (ni + 3) << "\n";
        for (int i = 0; i <= NA; ++i) {
            const float th = -PI * 0.5f + PI * static_cast<float>(i) / NA;
            for (int j = 0; j <= NS; ++j) {
                const float x = 4.0f + SPAN * static_cast<float>(j) / NS;  // x in [4..10] m
                o << "VT " << x << ' ' << (R * std::sin(th)) << ' ' << (-R * std::cos(th)) << ' '
                  << 0.0f << ' ' << std::sin(th) << ' ' << (-std::cos(th)) << " 0 0\n";
            }
        }
        for (int i = 0; i < NA; ++i) {
            for (int j = 0; j < NS; ++j) {
                const int a = i * (NS + 1) + j;
                const int b = (i + 1) * (NS + 1) + j;
                const int c = (i + 1) * (NS + 1) + j + 1;
                const int d = i * (NS + 1) + j + 1;
                o << "IDX " << a << "\nIDX " << b << "\nIDX " << c << "\n"
                  << "IDX " << a << "\nIDX " << c << "\nIDX " << d << "\n";
            }
        }
        // Dummy fuselage marker triangle (z = -6..+14 m) so wing at z=0 has z_rel > 0.18
        o << "VT 0 0 -6 0 1 0 0 0\nVT 0 0 14 0 1 0 0 0\nVT 0.1 0 14 0 1 0 0 0\n";
        o << "IDX " << nv << "\nIDX " << (nv + 1) << "\nIDX " << (nv + 2) << "\n";
        o << "TRIS 0 " << (ni + 3) << "\n";
    }

    ice::AcfScanResult scan;
    scan.aircraft_id = "ringtest";
    ice::AttachedObj ao;
    ao.abs_path = dir + "/objects/wing.obj";
    scan.exterior_objs.push_back(ao);

    ice::BuildConfig cfg;
    cfg.enable_glass_ice = false;
    cfg.min_island_area_m2 = 0.0f;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);
    // Defect 2: without engine = ... in profile, NO wing geometry enters _engines
    assert(st.engines_tris == 0);
    assert(st.wings_stage_paths.size() == 1);  // v2.5.1: single OBJ8 per zone with ANIM_hide stages
    assert(st.ground_edge_stage_paths.empty());

    // Parse single OBJ8 as X-Plane evaluates ANIM_hide against iceoverlay/stage_level
    auto eval_level = [&](float level, std::set<std::string>& out_cuts) -> size_t {
        out_cuts.clear();
        std::ifstream f(st.wings_stage_paths[0]);
        std::string tok;
        int depth = 0;
        std::vector<bool> hidden(16, false);
        std::string last_cut;
        size_t tris = 0;
        while (f >> tok) {
            if (tok == "ANIM_begin") { ++depth; if (depth >= (int)hidden.size()) hidden.resize(depth + 1, false); hidden[depth] = hidden[depth - 1]; }
            else if (tok == "ANIM_end") { if (depth > 0) --depth; }
            else if (tok == "ANIM_hide") {
                float a = 0, b = 0; std::string dr;
                f >> a >> b >> dr;
                if (dr == "iceoverlay/stage_level" && level >= a && level <= b) hidden[depth] = true;
            } else if (tok == "ATTR_no_blend") {
                f >> last_cut;
            } else if (tok == "TRIS") {
                size_t first = 0, cnt = 0; f >> first >> cnt;
                if (!hidden[depth]) { tris += cnt / 3; out_cuts.insert(last_cut); }
            }
        }
        return tris;
    };
    size_t prev_tris = 0, first_tris = 0, last_tris = 0;
    std::set<std::string> last_cuts;
    for (int k = 1; k <= cfg.stage_count; ++k) {
        std::set<std::string> cuts;
        const size_t nt = eval_level(static_cast<float>(k) / static_cast<float>(cfg.stage_count), cuts);
        assert(nt >= prev_tris);
        prev_tris = nt;
        if (k == 1) first_tris = nt;
        if (k == cfg.stage_count) { last_tris = nt; last_cuts = cuts; }
    }
    assert(last_tris > first_tris);       // ice actually expands from stage 1 to stage 16!
    assert(!last_cuts.empty());           // ice aft of 30 cm is clipped, so outer bands may be empty
    // v2.6.6: rime_le.png V is not tileable, so every wing vertex must stay inside the strip.
    for (const Vt& v : read_vt(st.wings_stage_paths[0])) assert(v.t >= 0.0039f && v.t <= 0.9961f);
    std::set<std::string> zero_cuts;
    assert(eval_level(0.0f, zero_cuts) == 0);  // level=0 hides all stages!

    fs::remove_all(dir);
    std::cout << "v2.5 ring-growth + empty-engines test passed (stage1="
              << first_tris << " tris, stage16=" << last_tris
              << " tris, bands=" << last_cuts.size() << ")\n";
}

// v2.6: a B737-sized round fuselage with an elliptic nose.
static void test_v26_nose_and_flanks() {
    std::string dir = make_acf_dir("ice_test_fuselage_v26");
    const int rings = 120, seg = 48;
    const float L = 39.5f, R = 1.88f, Ln = 5.5f, pi = 3.14159265f;
    {
        std::ofstream o(dir + "/objects/body.obj");
        o << "I\n800\nOBJ\n";
        for (int i = 0; i <= rings; ++i) {
            const float t = static_cast<float>(i) / rings;
            const float z = L * t * t;                       // dense at the nose
            const float q = z < Ln ? 1.0f - z / Ln : 0.0f;
            const float r = R * std::sqrt(std::max(0.0f, 1.0f - q * q));
            for (int j = 0; j < seg; ++j) {
                const float a = 2.0f * pi * j / seg;
                float nr = r / (R * R), nz = -q / Ln;
                const float len = std::sqrt(nr * nr + nz * nz);
                nr /= len; nz /= len;
                o << "VT " << r * std::cos(a) << ' ' << r * std::sin(a) << ' ' << z - L / 2 << ' '
                  << nr * std::cos(a) << ' ' << nr * std::sin(a) << ' ' << nz << " 0 0\n";
            }
        }
        int count = 0;
        for (int i = 0; i < rings; ++i)
            for (int j = 0; j < seg; ++j) {
                const int a = i * seg + j, b = i * seg + (j + 1) % seg;
                for (int v : {a, a + seg, b, b, a + seg, b + seg}) { o << "IDX " << v << "\n"; ++count; }
            }
        o << "TRIS 0 " << count << "\n";
    }
    ice::AcfScanResult scan;
    scan.aircraft_id = "body";
    ice::AttachedObj ao;
    ao.abs_path = dir + "/objects/body.obj";
    scan.exterior_objs.push_back(ao);
    ice::BuildConfig cfg;
    cfg.enable_glass_ice = false;
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);

    // v2.6.6: nose ice is a compact radome cap (no cheeks / windshield / doors).
    float max_nose_aft = 0.0f;
    for (const auto* paths : {&st.nose_stage_paths, &st.unheated_stage_paths, &st.wings_stage_paths})
        for (const std::string& p : *paths)
            for (const Vt& v : read_vt(p)) {
                const float aft = v.p.z + L / 2;
                assert(aft < 1.90f);
                max_nose_aft = (std::max)(max_nose_aft, aft);
            }
    assert(max_nose_aft > 0.3f);
    assert(st.nose_stage_paths.size() == 1 || st.unheated_stage_paths.size() == 1);

    // v2.6.10: frost covers the crown and reaches the flanks in patches; the belly stays clean.
    assert(st.ground_stage_paths.size() == 1);
    bool crown = false;
    for (const Vt& v : read_vt(st.ground_stage_paths[0])) {
        assert(v.n.y > -0.45f);
        if (v.n.y > 0.95f && v.p.z > 0.0f) crown = true;
    }
    assert(crown);
    std::ifstream f(st.ground_stage_paths[0]);
    std::string tok;
    float lowest = 1.0f;
    while (f >> tok)
        if (tok == "ATTR_no_blend") {
            float c = 0.0f;
            f >> c;
            assert(c >= 0.049f && c <= 0.951f);
            lowest = std::min(lowest, c);
        }
    assert(lowest <= 0.301f);   // v2.6.2: ~70% max coverage so livery shows through
    fs::remove_all(dir);
    std::cout << "v2.6 nose + flank test passed\n";
}


void test_v26_acf_patcher_and_skip() {
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "iceoverlay_v26_acf_test";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp / "objects");
    std::ofstream(tmp / "objects" / "fuselage.obj") << "I\n800\nOBJ\n";
    std::ofstream(tmp / "objects" / "iceoverlay_wings.obj") << "I\n800\nOBJ\n";

    const std::string acf = (tmp / "test.acf").string();
    // Includes a partial slot (_obja/1 with only _obj_flags) and higher _obja/count 5
    const std::string original =
        "P acf/_cgX 0.0\r\n"
        "P acf/_cgY -2.0\r\n"
        "P acf/_cgZ 60.0\r\n"
        "P _obja/0/_obj_flags 0\r\n"
        "P _obja/0/_v10_att_file_stl fuselage.obj\r\n"
        "P _obja/1/_obj_flags 1\r\n"
        "P _obja/count 5\r\n";
    {
        std::ofstream o(acf, std::ios::binary);
        o.write(original.data(), static_cast<std::streamsize>(original.size()));
    }

    std::string err;
    assert(ice::patch_acf_attach_objs(acf, {"iceoverlay_wings.obj", "iceoverlay_ground.obj"},
                                      0.0f, -0.6096f, 18.288f, err));
    assert(err.empty());
    // Re-running must be idempotent and never collide with partial slot _obja/1
    assert(ice::patch_acf_attach_objs(acf, {"iceoverlay_wings.obj", "iceoverlay_ground.obj"},
                                      0.0f, -0.6096f, 18.288f, err));
    assert(err.empty());

    const auto scan = ice::scan_acf(acf);
    assert(scan.exterior_objs.size() == 1); // fuselage.obj only; iceoverlay_wings.obj skipped

    {
        std::ifstream f(acf, std::ios::binary);
        std::string patched((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        // Partial slot _obja/1 must stay untouched; our objects go to slots 2 and 3; count stays >= 5
        assert(patched.find("P _obja/1/_obj_flags 1\r\n") != std::string::npos);
        assert(patched.find("P _obja/1/_v10_att_file_stl") == std::string::npos);
        assert(patched.find("P _obja/2/_v10_att_file_stl iceoverlay_wings.obj\r\n") != std::string::npos);
        assert(patched.find("P _obja/3/_v10_att_file_stl iceoverlay_ground.obj\r\n") != std::string::npos);
        assert(patched.find("P _obja/count 5\r\n") != std::string::npos);
    }

    // Simulate aircraft update (adds a new line) -> patch again -> rollback must KEEP the update!
    {
        std::ifstream f(acf, std::ios::binary);
        std::string cur((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        cur += "P acf/_updated_marker 1\r\n";
        std::ofstream o(acf, std::ios::binary | std::ios::trunc);
        o.write(cur.data(), static_cast<std::streamsize>(cur.size()));
    }
    assert(ice::acf_has_iceoverlay_objs(acf));
    assert(ice::rollback_acf_backup(acf, err));
    assert(!ice::acf_has_iceoverlay_objs(acf));
    assert(err.empty());
    {
        std::ifstream f(acf, std::ios::binary);
        std::string rolled((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        assert(rolled.find("iceoverlay_") == std::string::npos);
        assert(rolled.find("P acf/_updated_marker 1\r\n") != std::string::npos);
        assert(rolled.find("P _obja/0/_v10_att_file_stl fuselage.obj\r\n") != std::string::npos);
    }
    fs::remove_all(tmp, ec);
    std::cout << "v2.6 acf patcher + skip + rollback test passed\n";
}


void test_v261_attached_glass_export() {
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "iceoverlay_v261_glass_test";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp);

    std::vector<std::string> stage_files;
    constexpr int N = 16;
    for (int k = 1; k <= N; ++k) {
        const std::string sp = (tmp / ("glass_" + std::to_string(k) + ".obj")).string();
        std::ofstream o(sp, std::ios::binary);
        const float cut = 0.90f - 0.04f * static_cast<float>(k - 1);
        o << "I\n800\nOBJ\n\n"
          << "TEXTURE ../textures/glass.png\n"
          << "TEXTURE_NORMAL ../textures/glass_NML.png\n"
          << "POINT_COUNTS 3 0 0 3\n"
          << "VT 0 0 0 0 1 0 0 0\nVT 1 0 0 0 1 0 1 0\nVT 0 1 0 0 1 0 0 1\n"
          << "IDX10 0 1 2\n"
          << "ATTR_no_shadow\n"
          << "ATTR_no_blend " << cut << "\n"
          << "ANIM_begin\n"
          << "ANIM_trans -1 0 0 1 0 0 -1 1 iceoverlay/res_x\n"
          << "ANIM_trans 0 -1 0 0 1 0 -1 1 iceoverlay/res_y\n"
          << "ANIM_trans 0 0 -1 0 0 1 -1 1 iceoverlay/res_z\n"
          << "ANIM_begin\n"
          << "ANIM_rotate_begin 1 0 0 " << ice::anim_proxy_name(0) << "\n"
          << "ANIM_rotate_key 0 0\nANIM_rotate_key 1 30\nANIM_rotate_end\n"
          << "TRIS 0 3\n"
          << "ANIM_end\n"
          << "ANIM_end\n";
        stage_files.push_back(sp);
    }

    const std::string dst = (tmp / "iceoverlay_glass.obj").string();
    assert(ice::export_attached_zone_obj(stage_files, dst, "iceoverlay_tex",
                                         "iceoverlay/glass_ice_level", {"sim/flightmodel2/wing/flap1_deg"}));

    // Evaluate ANIM_hide visibility at level = 0.0 (must draw 0 TRIS) and level = 1.0 (must draw exactly 1 TRIS = stage 16)
    auto count_visible_tris = [&](float level) {
        std::ifstream f(dst);
        std::string ln;
        struct Scope { bool hidden; };
        std::vector<Scope> stack;
        int depth = 0, tris = 0, last_cut_idx = 0;
        std::string last_cut;
        while (std::getline(f, ln)) {
            assert(ln.find("iceoverlay/res_") == std::string::npos);
            assert(ln.find("iceoverlay/anim/") == std::string::npos);
            if (ln == "ANIM_begin") { ++depth; stack.push_back({stack.empty() ? false : stack.back().hidden}); }
            else if (ln == "ANIM_end") { --depth; assert(!stack.empty()); stack.pop_back(); }
            else if (ln.rfind("ANIM_hide ", 0) == 0) {
                std::istringstream iss(ln);
                std::string tok, dref; float v1, v2;
                assert(iss >> tok >> v1 >> v2 >> dref);
                assert(dref == "iceoverlay/glass_ice_level");
                if (level >= v1 && level <= v2 && !stack.empty()) stack.back().hidden = true;
            } else if (ln.rfind("ATTR_no_blend ", 0) == 0) {
                last_cut = ln;
                ++last_cut_idx;
            } else if (ln.rfind("TRIS ", 0) == 0) {
                if (stack.empty() || !stack.back().hidden) ++tris;
            }
        }
        assert(depth == 0);
        assert(last_cut_idx == N);
        (void)last_cut;
        return tris;
    };

    const int vis0 = count_visible_tris(0.0f);
    const int vis1 = count_visible_tris(1.0f);
    assert(vis0 == 0);
    assert(vis1 == 1);

    // Check texture path rewritten to iceoverlay_tex/glass.png
    {
        std::ifstream f(dst);
        std::string all((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        assert(all.find("TEXTURE iceoverlay_tex/glass.png\n") != std::string::npos);
        assert(all.find("sim/flightmodel2/wing/flap1_deg") != std::string::npos);
    }

    fs::remove_all(tmp, ec);
    std::cout << "v2.6.1 attached glass export test passed (level=0 -> 0 TRIS, level=1 -> 1 TRIS)\n";
}


void test_v263_patcher_rename_failure() {
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "iceoverlay_v263_rename_fail_test";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp / "objects");

    const std::string acf = (tmp / "rename_fail.acf").string();
    const std::string original =
        "P acf/_cgX 0.0\r\n"
        "P acf/_cgY -2.0\r\n"
        "P acf/_cgZ 60.0\r\n"
        "P _obja/0/_obj_flags 0\r\n"
        "P _obja/0/_v10_att_file_stl fuselage.obj\r\n"
        "P _obja/count 1\r\n";
    {
        std::ofstream o(acf, std::ios::binary);
        o.write(original.data(), static_cast<std::streamsize>(original.size()));
    }

    ice::set_acf_rename_fail_for_tests(true);
    std::string err;
    assert(ice::patch_acf_attach_objs(acf, {"iceoverlay_wings.obj", "iceoverlay_nose.obj"},
                                      0.0f, -0.6096f, 18.288f, err));
    assert(fs::exists(acf + ".bak"));
    assert(ice::acf_has_iceoverlay_objs(acf));

    // Re-attach when already patched must create verified .iceoverlay.prev copy and succeed
    assert(ice::patch_acf_attach_objs(acf, {"iceoverlay_wings.obj", "iceoverlay_nose.obj"},
                                      0.0f, -0.6096f, 18.288f, err));
    assert(fs::exists(acf + ".iceoverlay.prev"));

    // Rollback must also succeed via verified in-place fallback
    assert(ice::rollback_acf_backup(acf, err));
    assert(!ice::acf_has_iceoverlay_objs(acf));
    ice::set_acf_rename_fail_for_tests(false);

    fs::remove_all(tmp, ec);
    std::cout << "v2.6.3 patcher rename-failure fallback test passed\n";
}

void test_v263_le_uv_and_fan_disk() {
    // 1) Sweep wings 0 / 25 / 60 deg: UV stretch <= 1.3 and 60 deg wing gets LE coverage
    for (float sweep : {0.0f, 25.0f, 60.0f}) {
        const auto m = ice::eval_leading_edge_uv_for_tests(sweep, 1.5f, 4.0f, 1.0f);
        std::cout << "  sweep=" << sweep << " deg: covered=" << m.le_vertices_covered
                  << " max_stretch=" << m.max_uv_stretch << std::endl;
        assert(m.le_vertices_covered > 0);
        assert(m.max_uv_stretch <= 1.301f);
    }

    // 2) Ring cowl seam unwrap: no non-integer s jump across -pi/+pi
    const auto rm = ice::eval_ring_cowl_uv_for_tests(1.311f, 0.05f, 1.0f);
    assert(rm.le_vertices_covered > 0);
    assert(rm.max_s_jump_non_integer < 0.35f);
    std::cout << "  ring cowl: covered=" << rm.le_vertices_covered
              << " max_s_step=" << rm.max_s_jump_non_integer << "\n";

    // 3) Synthetic engine lip + fan disk behind lip -> fan disk excluded, lip + horns intact
    const std::string dir = make_acf_dir("ice_test_v263_engine");
    {
        std::ofstream f(dir + "/EngTest.acf");
        f << "I\n1100 Version\nACF\n";
        f << "P acf/_cgY 0.0\nP acf/_cgZ 0.0\n";
        f << "P _obja/0/_v10_att_file_stl body.obj\nP _obja/0/_obj_flags 0\n";
    }
    {
        std::ofstream f(dir + "/objects/body.obj");
        f << "I\n800\nOBJ\n\n";
        std::vector<std::array<float, 6>> verts;
        std::vector<int> idx;
        auto add_tri = [&](float x0, float y0, float z0, float nx0, float ny0, float nz0,
                           float x1, float y1, float z1, float nx1, float ny1, float nz1,
                           float x2, float y2, float z2, float nx2, float ny2, float nz2) {
            const int base = static_cast<int>(verts.size());
            verts.push_back({x0, y0, z0, nx0, ny0, nz0});
            verts.push_back({x1, y1, z1, nx1, ny1, nz1});
            verts.push_back({x2, y2, z2, nx2, ny2, nz2});
            idx.push_back(base); idx.push_back(base + 1); idx.push_back(base + 2);
        };
        // Inlet lip ring around (-4.956, -1.140, -1.448), r = 1.311 m
        const float ex = -4.956f, ey = -1.140f, ez = -1.448f, er = 1.311f;
        for (int i = 0; i < 16; ++i) {
            const float a0 = 6.2831853f * static_cast<float>(i) / 16.0f;
            const float a1 = 6.2831853f * static_cast<float>(i + 1) / 16.0f;
            const float c0 = std::cos(a0), s0 = std::sin(a0);
            const float c1 = std::cos(a1), s1 = std::sin(a1);
            add_tri(ex + c0 * er, ey + s0 * er, ez, c0 * 0.3f, s0 * 0.3f, -0.95f,
                    ex + c1 * er, ey + s1 * er, ez, c1 * 0.3f, s1 * 0.3f, -0.95f,
                    ex + c1 * (er + 0.15f), ey + s1 * (er + 0.15f), ez + 0.18f, c1 * 0.6f, s1 * 0.6f, -0.8f);
            // Fan disk deeper than 15 cm behind lip (z = ez + 0.50 m, r = 0.0..0.90 m)
            add_tri(ex, ey, ez + 0.50f, 0.0f, 0.0f, -1.0f,
                    ex + c0 * 0.90f, ey + s0 * 0.90f, ez + 0.50f, 0.0f, 0.0f, -1.0f,
                    ex + c1 * 0.90f, ey + s1 * 0.90f, ez + 0.50f, 0.0f, 0.0f, -1.0f);
        }
        // Nose cap triangle (z = -10.0) so nose OBJ is emitted separately
        add_tri(-0.5f, 0.0f, -10.0f, 0.0f, 0.0f, -1.0f,
                 0.5f, 0.0f, -10.0f, 0.0f, 0.0f, -1.0f,
                 0.0f, 0.8f, -10.0f, 0.0f, 0.0f, -1.0f);
        // Rear tail triangle so length_m is realistic (~20 m)
        add_tri(-0.5f, 0.0f, 10.0f, 0.0f, 0.0f, -1.0f,
                 0.5f, 0.0f, 10.0f, 0.0f, 0.0f, -1.0f,
                 0.0f, 0.8f, 10.0f, 0.0f, 0.0f, -1.0f);
        for (const auto& v : verts) {
            f << "VT " << v[0] << " " << v[1] << " " << v[2] << " " << v[3] << " " << v[4] << " " << v[5] << " 0 0\n";
        }
        for (int k : idx) f << "IDX " << k << "\n";
        f << "TRIS 0 " << idx.size() << "\n";
    }
    auto scan = ice::scan_acf(dir + "/EngTest.acf");
    ice::BuildConfig cfg;
    cfg.min_island_area_m2 = 0.0f;
    cfg.engines.push_back({-4.956f, -1.140f, -1.448f, 1.311f});
    auto stats = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(stats.ok);
    assert(stats.fan_disk_excluded > 0);
    assert(stats.engines_tris > 0);
    assert(stats.horn_tris > 0);
    assert(stats.nose_tris > 0);
    assert(!stats.nose_stage_paths.empty());
    std::string eng_obj = read_file(stats.engines_stage_paths.front());
    std::string nose_obj = read_file(stats.nose_stage_paths.front());
    assert(eng_obj.find("TEXTURE ../textures/rime_le.png") != std::string::npos);
    assert(nose_obj.find("TEXTURE ../textures/rime_cap.png") != std::string::npos);
    std::cout << "v2.6.3 LE UV + fan disk + horns + nose test passed "
              << "(engines=" << stats.engines_tris
              << " horns=" << stats.horn_tris
              << " fan_excl=" << stats.fan_disk_excluded
              << " nose=" << stats.nose_tris << ")\n";
}

// v2.6.7: a "glass" reflection shell over the nose must not be frosted; a real window must be.
static void test_v267_glass_shell_rejected() {
    const std::string dir = make_acf_dir("ice_test_v267_glass");
    {
        std::ofstream f(dir + "/G.acf");
        f << "I\n1100 Version\nACF\n";
        f << "P _obja/0/_v10_att_file_stl body.obj\nP _obja/1/_v10_att_file_stl nose_glass.obj\n";
    }
    {
        std::ofstream f(dir + "/objects/body.obj");
        f << "I\n800\nOBJ\n\nVT -1 0 -5 0 0 -1 0 0\nVT 1 0 -5 0 0 -1 1 0\nVT 0 1 -5 0 0 -1 0 1\n"
             "VT 0 0 15 0 1 0 0 0\nVT 1 0 15 0 1 0 0 0\nVT 0 0 14 0 1 0 0 0\n"
             "IDX 0\nIDX 1\nIDX 2\nIDX 3\nIDX 4\nIDX 5\nTRIS 0 6\n";
    }
    auto write_glass = [&](bool with_shell) {
        std::ofstream f(dir + "/objects/nose_glass.obj");
        f << "I\n800\nOBJ\n\n";
        int n = 0;
        std::string idx;
        auto quad = [&](const ice::Vec3 (&q)[4]) {
            for (const ice::Vec3& p : q) f << "VT " << p.x << ' ' << p.y << ' ' << p.z << " 0 0 -1 0 0\n";
            for (int k : {0, 1, 2, 0, 2, 3}) idx += "IDX " + std::to_string(n + k) + "\n";
            n += 4;
        };
        const ice::Vec3 window[4] = {{-0.4f, 1, -3}, {0.4f, 1, -3}, {0.4f, 1.5f, -3}, {-0.4f, 1.5f, -3}};
        quad(window);
        if (with_shell) {               // 4 x 4 m curved sheet in front of the nose
            auto at = [](int i, int j) {
                const float x = -2.0f + 0.2f * i, y = -2.0f + 0.2f * j;
                return ice::Vec3{x, y, -6.0f + 0.15f * (x * x + y * y)};
            };
            for (int i = 0; i < 20; ++i)
                for (int j = 0; j < 20; ++j) {
                    const ice::Vec3 q[4] = {at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)};
                    quad(q);
                }
        }
        f << idx << "TRIS 0 " << n / 4 * 6 << "\n";
    };
    auto glass_tris = [&]() {
        auto scan = ice::scan_acf(dir + "/G.acf");
        ice::BuildConfig cfg;
        cfg.min_island_area_m2 = 0.0f;
        const auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
        assert(st.ok);
        return st.glass_tris;
    };
    write_glass(false);
    const size_t window_only = glass_tris();
    write_glass(true);
    const size_t with_shell = glass_tris();
    assert(window_only > 0);
    assert(with_shell == window_only);
    std::cout << "v2.6.7 glass shell test passed (window=" << window_only << " tris)\n";
}

// v2.6.9: the profile's engine position may be metres off; the lip must be found in the mesh.
static void test_v269_lip_located_from_mesh() {
    const std::string dir = make_acf_dir("ice_test_v269_lip");
    const float real_x = 4.956f, real_y = -1.55f, real_z = -5.2f;
    {
        std::ofstream o(dir + "/objects/nac.obj");
        o << "I\n800\nOBJ\n";
        const float zr[4][2] = {{0.0f, 0.93f}, {0.05f, 1.02f}, {0.2f, 1.09f}, {1.0f, 1.16f}};
        constexpr int seg = 36;
        for (const auto& s : zr)
            for (int j = 0; j < seg; ++j) {
                const float a = 6.2831853f * j / seg, c = std::cos(a), sn = std::sin(a);
                const float nz = s[0] < 0.01f ? -1.0f : (s[0] < 0.1f ? -0.7f : -0.2f);
                const float nr = std::sqrt(1.0f - nz * nz);
                o << "VT " << real_x + s[1] * c << ' ' << real_y + s[1] * sn << ' ' << real_z + s[0] << ' '
                  << nr * c << ' ' << nr * sn << ' ' << nz << " 0 0\n";
            }
        int count = 0;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < seg; ++j) {
                const int a = i * seg + j, b = i * seg + (j + 1) % seg;
                for (int v : {a, b, a + seg, b, b + seg, a + seg}) { o << "IDX " << v << "\n"; ++count; }
            }
        o << "TRIS 0 " << count << "\n";
    }
    ice::AcfScanResult scan;
    scan.aircraft_id = "lip";
    ice::AttachedObj ao;
    ao.abs_path = dir + "/objects/nac.obj";
    scan.exterior_objs.push_back(ao);
    ice::BuildConfig cfg;
    cfg.enable_glass_ice = false;
    cfg.min_island_area_m2 = 0.0f;
    cfg.engines.push_back({4.956f, -1.140f, -1.448f, 1.311f});   // profiles/b738.ini
    auto st = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(st.ok);
    assert(st.engines_tris > 100);
    assert(st.wings_tris == 0);          // nothing of the lip goes down the wing path
    for (const Vt& v : read_vt(st.engines_stage_paths.front())) {
        assert(v.p.z < real_z + 0.45f);  // a narrow ring, not the cowl barrel
        assert(v.t >= 0.0039f && v.t <= 0.9961f);
    }
    std::ifstream rep(dir + "/cache/lip.report.txt");
    const std::string text((std::istreambuf_iterator<char>(rep)), std::istreambuf_iterator<char>());
    assert(text.find("located in mesh") != std::string::npos);
    fs::remove_all(dir);
    std::cout << "v2.6.9 inlet lip located from mesh test passed (engines=" << st.engines_tris << ")\n";
}

int main() {
    test_moving_parts();
    test_auto_weather();
    test_euler_convention();
    test_name_matching_and_lod();
    test_glass_rim();
    test_hide_dataref_and_anim_hide();
    test_zone_proportions();

    std::string dir = make_acf_dir("ice_test_acf_v13");

    // Mock .acf with CG + _v10_att_y/z_acf_prt_ref (ToLiss A320 style)
    {
        std::ofstream f(dir + "/TestJet.acf");
        f << "I\n1100 Version\nACF\n";
        f << "P acf/_cgY -4.0\n";
        f << "P acf/_cgZ 54.0\n";
        f << "P _obja/0/_v10_att_file_stl fuselage.obj\n";
        f << "P _obja/0/_obj_flags 24\n";
        f << "P _obja/0/_v10_att_y_acf_prt_ref 0.4\n";
        f << "P _obja/0/_v10_att_z_acf_prt_ref 20.75\n";
        f << "P _obja/1/_v10_att_file_stl windshield.obj\n";
        f << "P _obja/1/_obj_flags 24\n";
        f << "P _obja/2/_v10_att_file_stl cockpit_inn.obj\n";
        f << "P _obja/2/_obj_flags 1\n";
    }

    // Mock fuselage OBJ8: front nose face, top wing face, rear tail face
    {
        std::ofstream f(dir + "/objects/fuselage.obj");
        f << "I\n800\nOBJ\n\n";
        // Front face (normal -Z = windward 1.0)
        f << "VT -1 0 -5  0 0 -1  0 0\n";
        f << "VT  1 0 -5  0 0 -1  1 0\n";
        f << "VT  0 1 -5  0 0 -1  0.5 1\n";
        // Top face (normal +Y = upward 1.0, windward = 0.0 -> excluded from exterior)
        f << "VT -2 1  0  0 1 0  0 0\n";
        f << "VT  2 1  0  0 1 0  1 0\n";
        f << "VT  0 1 -2  0 1 0  0.5 1\n";
        // Rear face (normal +Z = windward 0.0 -> excluded)
        f << "VT -1 0  5  0 0 1  0 0\n";
        f << "VT  1 0  5  0 0 1  1 0\n";
        f << "VT  0 1  5  0 0 1  0.5 1\n";
        f << "IDX 0\nIDX 1\nIDX 2\n";
        f << "IDX 3\nIDX 4\nIDX 5\n";
        f << "IDX 6\nIDX 7\nIDX 8\n";
        f << "TRIS 0 9\n";
    }

    // Mock glass OBJ8
    {
        std::ofstream f(dir + "/objects/windshield.obj");
        f << "I\n800\nOBJ\nBLEND_GLASS\n\n";
        f << "VT -0.8 1.2 -4.0  0 0.5 -0.866  0 0\n";
        f << "VT  0.8 1.2 -4.0  0 0.5 -0.866  1 0\n";
        f << "VT  0.0 1.8 -3.5  0 0.5 -0.866  0.5 1\n";
        f << "IDX 0\nIDX 1\nIDX 2\n";
        f << "TRIS 0 3\n";
    }

    // Mock interior OBJ8 (must be skipped!)
    {
        std::ofstream f(dir + "/objects/cockpit_inn.obj");
        f << "I\n800\nOBJ\n";
    }

    auto scan = ice::scan_acf(dir + "/TestJet.acf");
    assert(scan.exterior_objs.size() == 1);
    assert(scan.glass_objs.size() == 1);
    assert(scan.skipped_objs.size() == 1);

    // Check net CG + _v10_att_*_acf_prt_ref offsets (in meters)
    constexpr float kFtToM = 0.3048f;
    assert(std::fabs((scan.exterior_objs[0].ty - scan.cg_y_m) - (0.4f - (-4.0f)) * kFtToM) < 1e-3f);
    assert(std::fabs((scan.exterior_objs[0].tz - scan.cg_z_m) - (20.75f - 54.0f) * kFtToM) < 1e-3f);

    ice::BuildConfig cfg;
    assert(std::fabs(cfg.base_offset_m - 0.0080f) < 1e-5f);
    cfg.min_island_area_m2 = 0.0f; // allow single synthetic test triangle
    auto stats = ice::build_ice_cache(scan, dir + "/cache", cfg, "../textures");
    assert(stats.ok);
    assert(stats.exterior_tris >= 1);
    assert(stats.ground_frost_tris >= 1);

    // 16 stages per zone, one shared texture, only the cutoff differs
    assert(stats.exterior_stage_paths.size() == 1);
    assert(stats.ground_stage_paths.size() == 1);
    assert(!stats.report_path.empty());
    std::string first = read_file(stats.exterior_stage_paths.front());
    std::string last  = read_file(stats.exterior_stage_paths.back());
    std::string gnd   = read_file(stats.ground_stage_paths.back());
    assert(first.find("TEXTURE ../textures/rime") != std::string::npos);
    assert(last.find("TEXTURE ../textures/rime") != std::string::npos);
    assert(first.find("ATTR_no_blend ") != std::string::npos);  // v2.5 ring bands (core/mid/fringe)
    assert(last.find("ATTR_no_blend 0.250") != std::string::npos);
    assert(gnd.find("TEXTURE ../textures/frost.png") != std::string::npos);
    for (int k = 2; k <= 16; ++k)
        assert(ice::stage_cutoff(ice::ZoneTex::Rime, k, 16) < ice::stage_cutoff(ice::ZoneTex::Rime, k - 1, 16));

    // Test smooth animated icing logic (ManualTest sweeps at 0.45/s)
    ice::IceController ctrl;
    ice::SimInputs in;
    in.frm_ice_left = 0.8f;
    in.oat_deg_c = -10.0f;
    in.precip_ratio = 0.8f;
    in.on_ground = true;
    in.ground_speed_ms = 0.0f;
    auto out1 = ctrl.update(0.5f, in);
    assert(out1.exterior_level > 0.0f);
    assert(out1.ground_frost_level > 0.0f);

    ctrl.reset();
    ctrl.set_all_test(1.0f);
    auto step1 = ctrl.update(0.1f, in); // ~0.30 after 0.1 s (responsive ~0.33 s sweep!)
    assert(step1.exterior_level > 0.25f && step1.exterior_level < 0.35f);
    assert(step1.glass_level > 0.25f && step1.glass_level < 0.35f);
    // Advance until settled (~4.0 s total)
    for (int k = 0; k < 8; ++k) ctrl.update(0.5f, in);
    assert(std::fabs(ctrl.current().exterior_level - 1.0f) < 1e-4f);
    assert(std::fabs(ctrl.current().glass_level - 1.0f) < 1e-4f);

    test_v25_rings_and_engines();
    test_v269_lip_located_from_mesh();
    test_v26_nose_and_flanks();
    test_v26_acf_patcher_and_skip();
    test_v261_attached_glass_export();
    test_v263_patcher_rename_failure();
    test_v263_le_uv_and_fan_disk();
    test_v267_glass_shell_rejected();
    // v2.6.5: Verify every texture emitted by obj8_builder exists in attached_texture_files()
    // and in textures/ on disk so Attach to .acf can never drop a texture again.
    {
        const auto& manifest = ice::attached_texture_files();
        auto in_manifest = [&](const std::string& name) {
            return std::find(manifest.begin(), manifest.end(), name) != manifest.end();
        };
        assert(in_manifest("rime_le.png"));
        assert(in_manifest("rime_le.dds"));
        assert(in_manifest("rime_cap.png"));
        assert(in_manifest("rime_cap.dds"));
        assert(in_manifest("rime_le_NML.png"));
        assert(in_manifest("rime.png"));
        assert(in_manifest("rime_NML.png"));
        assert(in_manifest("frost.png"));
        assert(in_manifest("frost.dds"));
        assert(in_manifest("frost_NML.png"));
        assert(in_manifest("glass.png"));
        assert(in_manifest("glass_NML.png"));
        for (const std::string& name : manifest) {
            const fs::path p = fs::path("textures") / name;
            if (fs::exists("textures")) assert(fs::exists(p));
        }
        std::cout << "v2.6.5 attached texture manifest test passed (" << manifest.size() << " files)\n";
    }
    // v2.6.12: Parked aircraft must not grow in-flight leading-edge ice, and L/R engine heat is independent.
    {
        ice::IceController ctrl;
        ice::SimInputs parked;
        parked.on_ground = true;
        parked.ground_speed_ms = 0.0f;
        parked.airspeed_ms = 0.0f;
        parked.oat_deg_c = -8.0f;
        parked.precip_ratio = 0.8f;
        parked.cloud_factor = 1.0f;
        ice::IceOutputs out;
        for (int i = 0; i < 60; ++i) out = ctrl.update(0.5f, parked);
        assert(out.wings_level < 0.001f);
        assert(out.engine_l_level < 0.001f);
        assert(out.engine_r_level < 0.001f);
        assert(out.unheated_level < 0.001f);
        assert(out.ground_frost_level > 0.45f);

        ice::IceController ctrl2;
        ice::SimInputs flight;
        flight.on_ground = false;
        flight.ground_speed_ms = 120.0f;
        flight.airspeed_ms = 120.0f;
        flight.oat_deg_c = -10.0f;
        flight.cloud_factor = 1.0f;
        flight.has_per_engine_heat = true;
        flight.inlet_heat_l = true;
        flight.inlet_heat_r = false;
        for (int i = 0; i < 120; ++i) out = ctrl2.update(0.5f, flight);
        assert(out.engine_l_level < 0.05f);
        assert(out.engine_r_level > 0.25f);
        assert(out.engines_level >= out.engine_r_level - 1e-4f);
        std::cout << "v2.6.12 parked-LE and per-engine L/R anti-ice tests passed\n";
    }
    std::cout << "ALL v2.6.5 TESTS PASSED!\n"
              << "  ext_tris=" << stats.exterior_tris
              << " ground_tris=" << stats.ground_frost_tris
              << " glass_tris=" << stats.glass_tris
              << " net_dy=" << (scan.exterior_objs[0].ty - scan.cg_y_m)
              << " net_dz=" << (scan.exterior_objs[0].tz - scan.cg_z_m) << "\n";
    return 0;
}
