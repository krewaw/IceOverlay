#include "obj8_builder.h"
#include "ice_math.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <locale>
#include <map>
#include <cctype>
#include <numeric>
#include <cstdio>
#include <queue>
#include <set>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace ice {
namespace {

struct Vertex {
    Vec3 p;
    Vec3 n;
    float s = 0.0f;
    float t = 0.0f;
    float u = 1.0f;   // growth field value (0..1), NOT written to VT; used for isoline ring clipping
};

struct Tri {
    Vertex v[3];          // rest pose (all animation datarefs = 0), aircraft frame
    float area = 0.0f;
    int anim = 0;         // index into AnimTable::chains, 0 = does not move
};

Vec3 add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 mul(const Vec3& a, float s)       { return {a.x * s, a.y * s, a.z * s}; }

Vec3 normalize(const Vec3& v) {
    float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len < 1e-6f) return {0.0f, 1.0f, 0.0f};
    return {v.x / len, v.y / len, v.z / len};
}

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

float tri_area(const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 cr = cross(sub(b, a), sub(c, a));
    return 0.5f * std::sqrt(dot(cr, cr));
}

// X-Plane flight-model convention (roll + = right wing down, heading + = clockwise). See ice_math.h.
Vec3 rotate_xyz_deg(const Vec3& v, float phi_deg, float the_deg, float psi_deg) {
    return body_to_local(v, phi_deg, the_deg, psi_deg);
}

void add_check(std::vector<DrefCheck>* list, const DrefCheck& c) {
    if (!list) return;
    for (const auto& e : *list)
        if (e.kind == c.kind && e.v1 == c.v1 && e.v2 == c.v2 && e.name == c.name) return;
    list->push_back(c);
}

// ---------------------------------------------------------------------------------------------
// Animations. A chain is the list of ANIM_trans / ANIM_rotate operations around a piece of
// geometry, outermost first, already converted from the object's frame to the aircraft frame.
// ---------------------------------------------------------------------------------------------
struct AnimKey { float v = 0.0f; Vec3 t{}; float a = 0.0f; };
struct AnimOp {
    bool rotate = false;
    Vec3 axis{0.0f, 1.0f, 0.0f};
    std::vector<AnimKey> keys;
    int   dref = -1;            // -1: constant
    float loop = 0.0f;
};

struct Xform {                  // rigid transform
    Vec3 cx{1, 0, 0}, cy{0, 1, 0}, cz{0, 0, 1}, t{};
    Vec3 dir(const Vec3& v) const { return add(add(mul(cx, v.x), mul(cy, v.y)), mul(cz, v.z)); }
    Vec3 point(const Vec3& v) const { return add(dir(v), t); }
    Vec3 undo_dir(const Vec3& v) const { return {dot(v, cx), dot(v, cy), dot(v, cz)}; }
    Vec3 undo_point(const Vec3& v) const { return undo_dir(sub(v, t)); }
};

struct AnimChain {
    std::vector<AnimOp> ops;
    Xform rest;                 // unposed -> rest pose
};

struct AnimTable {
    std::vector<AnimChain> chains{AnimChain{}};
    std::vector<std::string> drefs;
    std::unordered_map<std::string, int> lookup;

    int dref_index(const std::string& name) {
        for (size_t i = 0; i < drefs.size(); ++i)
            if (drefs[i] == name) return static_cast<int>(i);
        if (drefs.size() >= static_cast<size_t>(kMaxAnimDrefs)) return -1;
        drefs.push_back(name);
        return static_cast<int>(drefs.size()) - 1;
    }
};

Vec3 rotate_axis(const Vec3& v, const Vec3& axis, float deg) {
    const float r = deg * 3.14159265358979f / 180.0f;
    const float c = std::cos(r), sn = std::sin(r);
    return add(add(mul(v, c), mul(cross(axis, v), sn)), mul(axis, dot(axis, v) * (1.0f - c)));
}

// Linear interpolation (and extrapolation) between keyframes.
AnimKey sample(const std::vector<AnimKey>& k, float v) {
    if (k.empty()) return {};
    if (k.size() == 1) return k.front();
    size_t i = 0;
    while (i + 2 < k.size() && v > k[i + 1].v) ++i;
    const float d = k[i + 1].v - k[i].v;
    if (std::fabs(d) < 1e-9f) return k[i];
    const float f = (v - k[i].v) / d;
    AnimKey o;
    o.v = v;
    o.t = add(k[i].t, mul(sub(k[i + 1].t, k[i].t), f));
    o.a = k[i].a + (k[i + 1].a - k[i].a) * f;
    return o;
}

Xform rest_transform(const std::vector<AnimOp>& ops) {
    auto apply = [&](Vec3 p, bool is_point) {
        for (size_t i = ops.size(); i-- > 0;) {
            const AnimOp& op = ops[i];
            const AnimKey k = sample(op.keys, 0.0f);
            if (op.rotate) p = rotate_axis(p, op.axis, k.a);
            else if (is_point) p = add(p, k.t);
        }
        return p;
    };
    Xform x;
    x.t = apply({0, 0, 0}, true);
    x.cx = apply({1, 0, 0}, false);
    x.cy = apply({0, 1, 0}, false);
    x.cz = apply({0, 0, 1}, false);
    return x;
}

// Spinning or cockpit-like things never carry visible ice.
bool is_spinner(const AnimOp& op, const std::string& dref) {
    if (op.dref < 0) return false;
    static const char* words[] = {"fan", "prop", "tire", "wheel", "gear", "wiper", "yoke", "rotation_angle"};
    std::string low = dref;
    for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    for (const char* w : words)
        if (low.find(w) != std::string::npos) return true;
    if (op.rotate && !op.keys.empty()) {
        float lo = op.keys.front().a, hi = lo;
        for (const auto& k : op.keys) { lo = (std::min)(lo, k.a); hi = (std::max)(hi, k.a); }
        if (hi - lo >= 300.0f) return true;
    }
    return false;
}

bool parse_obj8_file(const AttachedObj& att,
                     const Vec3& cg_offset_m,
                     bool skip_animated_sub,
                     const DrefEvalFn& dref_eval,
                     std::vector<Tri>& out_tris,
                     std::set<std::string>* out_anim_drefs = nullptr,
                     size_t* out_added_tris = nullptr,
                     std::vector<DrefCheck>* out_checks = nullptr,
                     AnimTable* anims = nullptr) {
    std::ifstream in(att.abs_path);
    if (!in.is_open()) return false;
    in.imbue(std::locale::classic());

    std::vector<Vertex> verts;
    std::vector<int> indices;
    verts.reserve(4096);
    indices.reserve(12288);

    struct AnimFrame { bool has_motion = false; bool is_hidden = false; size_t ops = 0; bool spins = false; };
    std::vector<AnimFrame> anim_stack;
    std::vector<AnimOp> ops;          // operations in effect, aircraft frame
    AnimOp pending;                   // ANIM_*_begin ... ANIM_*_end
    std::string pending_dref;
    int spin_depth = 0;
    int cur_anim = 0;
    bool anim_dirty = false;
    const Vec3 pivot = sub({att.tx, att.ty, att.tz}, cg_offset_m);
    auto turn = [&](const Vec3& v) { return rotate_xyz_deg(v, att.phi_deg, att.the_deg, att.psi_deg); };
    auto constant_shift = [](const Vec3& t) {
        AnimOp o;
        o.keys.push_back({0.0f, t, 0.0f});
        return o;
    };
    auto push_op = [&](AnimOp op, const std::string& dref) {
        bool varies = false;
        for (const auto& k : op.keys) {
            const Vec3 d = sub(k.t, op.keys.front().t);
            if (std::fabs(k.a - op.keys.front().a) > 1e-4f || dot(d, d) > 1e-10f) varies = true;
        }
        if (varies && !dref.empty() && dref != "none" && anims) {
            op.dref = 0;                                  // provisional: "it moves"
            const bool spins = is_spinner(op, dref);      // spinners get no dataref slot
            op.dref = spins ? -1 : anims->dref_index(dref);
            if (op.dref < 0 && !anim_stack.empty() && !anim_stack.back().spins) {
                anim_stack.back().spins = true;
                ++spin_depth;
            }
        } else if (op.keys.size() > 1) {
            op.keys = {sample(op.keys, 0.0f)};
        }
        if (op.rotate) {   // rotate about the object's own origin, seen from the aircraft frame
            ops.push_back(constant_shift(pivot));
            ops.push_back(op);
            ops.push_back(constant_shift(mul(pivot, -1.0f)));
        } else {
            ops.push_back(op);
        }
        anim_dirty = true;
    };
    auto current_chain = [&]() -> int {
        if (!anim_dirty) return cur_anim;
        anim_dirty = false;
        cur_anim = 0;
        bool moving = false;
        for (const auto& o : ops) moving = moving || o.dref >= 0;
        if (!moving || !anims) return cur_anim;
        std::ostringstream key;
        key.imbue(std::locale::classic());
        for (const auto& o : ops) {
            key << o.rotate << ' ' << o.dref << ' ' << o.loop << ' ' << o.axis.x << ' ' << o.axis.y << ' ' << o.axis.z;
            for (const auto& k : o.keys) key << ' ' << k.v << ' ' << k.t.x << ' ' << k.t.y << ' ' << k.t.z << ' ' << k.a;
            key << ';';
        }
        auto ins = anims->lookup.emplace(key.str(), static_cast<int>(anims->chains.size()));
        if (ins.second) anims->chains.push_back({ops, rest_transform(ops)});
        cur_anim = ins.first->second;
        return cur_anim;
    };
    int motion_depth = 0;
    int hidden_depth = 0;
    // ATTR_LOD near far: keep only lod_near == 0 to avoid duplicate / coplanar shells.
    bool in_secondary_lod = false;

    std::string line;
    bool is_obj8 = false;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        size_t first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) continue;
        if (line[first] == '#') continue;

        std::istringstream iss(line.substr(first));
        iss.imbue(std::locale::classic());
        std::string cmd;
        if (!(iss >> cmd)) continue;

        if (cmd == "800") {
            is_obj8 = true;
            continue;
        }
        if (cmd == "ATTR_LOD") {
            float lod_near = 0.0f;
            if (iss >> lod_near) in_secondary_lod = (lod_near > 0.0f);
            continue;
        }
        if (cmd == "VT") {
            Vertex v;
            if (iss >> v.p.x >> v.p.y >> v.p.z >> v.n.x >> v.n.y >> v.n.z >> v.s >> v.t) {
                Vec3 world_obj = add(rotate_xyz_deg(v.p, att.phi_deg, att.the_deg, att.psi_deg),
                                     {att.tx, att.ty, att.tz});
                v.p = sub(world_obj, cg_offset_m);
                v.n = normalize(rotate_xyz_deg(v.n, att.phi_deg, att.the_deg, att.psi_deg));
                verts.push_back(v);
            }
        } else if (cmd == "IDX") {
            int idx;
            if (iss >> idx) indices.push_back(idx);
        } else if (cmd == "IDX10") {
            for (int i = 0; i < 10; ++i) {
                int idx;
                if (iss >> idx) indices.push_back(idx);
                else break;
            }
        } else if (cmd == "ANIM_begin") {
            anim_stack.push_back({false, false, ops.size(), false});
        } else if (cmd == "ANIM_end") {
            if (!anim_stack.empty()) {
                if (anim_stack.back().has_motion) --motion_depth;
                if (anim_stack.back().is_hidden)  --hidden_depth;
                if (anim_stack.back().spins)      --spin_depth;
                if (ops.size() > anim_stack.back().ops) {
                    ops.resize(anim_stack.back().ops);
                    anim_dirty = true;
                }
                anim_stack.pop_back();
            }
        } else if (cmd == "ANIM_hide" || cmd == "ANIM_show") {
            float v1 = 0.0f, v2 = 0.0f;
            std::string dname;
            if ((iss >> v1 >> v2 >> dname)) {
                if (out_anim_drefs && !dname.empty()) out_anim_drefs->insert(dname);
                if (dref_eval && !anim_stack.empty() && !anim_stack.back().is_hidden) {
                    DrefCheck chk;
                    chk.name = dname;
                    chk.v1 = v1;
                    chk.v2 = v2;
                    chk.kind = (cmd == "ANIM_hide") ? DrefCheck::AnimHide : DrefCheck::AnimShow;
                    chk.hidden = chk.evaluate(dref_eval);
                    add_check(out_checks, chk);
                    if (chk.hidden) {
                        anim_stack.back().is_hidden = true;
                        ++hidden_depth;
                    }
                }
            }
        } else if (cmd == "ANIM_rotate" || cmd == "ANIM_rotate_begin" ||
                   cmd == "ANIM_trans"  || cmd == "ANIM_trans_begin") {
            std::string dname;
            if (cmd == "ANIM_trans") {
                Vec3 t1, t2;
                float v1 = 0.0f, v2 = 0.0f;
                if (iss >> t1.x >> t1.y >> t1.z >> t2.x >> t2.y >> t2.z) {
                    iss >> v1 >> v2 >> dname;
                    AnimOp o;
                    o.keys = {{v1, turn(t1), 0.0f}, {v2, turn(t2), 0.0f}};
                    push_op(o, dname);
                }
            } else if (cmd == "ANIM_rotate") {
                Vec3 axis;
                float r1 = 0.0f, r2 = 0.0f, v1 = 0.0f, v2 = 0.0f;
                if (iss >> axis.x >> axis.y >> axis.z >> r1 >> r2) {
                    iss >> v1 >> v2 >> dname;
                    AnimOp o;
                    o.rotate = true;
                    o.axis = turn(normalize(axis));
                    o.keys = {{v1, {}, r1}, {v2, {}, r2}};
                    push_op(o, dname);
                }
            } else {
                pending = AnimOp{};
                pending.rotate = (cmd == "ANIM_rotate_begin");
                if (pending.rotate) {
                    Vec3 axis;
                    iss >> axis.x >> axis.y >> axis.z;
                    pending.axis = turn(normalize(axis));
                }
                pending_dref.clear();
                iss >> pending_dref;
                dname = pending_dref;
            }
            if (out_anim_drefs && dname.find('/') != std::string::npos) out_anim_drefs->insert(dname);
            if (!anim_stack.empty() && !anim_stack.back().has_motion) {
                anim_stack.back().has_motion = true;
                ++motion_depth;
            }
        } else if (cmd == "ANIM_trans_key") {
            AnimKey k;
            Vec3 t;
            if (iss >> k.v >> t.x >> t.y >> t.z) { k.t = turn(t); pending.keys.push_back(k); }
        } else if (cmd == "ANIM_rotate_key") {
            AnimKey k;
            if (iss >> k.v >> k.a) pending.keys.push_back(k);
        } else if (cmd == "ANIM_keyframe_loop") {
            iss >> pending.loop;
        } else if (cmd == "ANIM_trans_end" || cmd == "ANIM_rotate_end") {
            if (!pending.keys.empty()) push_op(pending, pending_dref);
            pending = AnimOp{};
        } else if (cmd == "TRIS") {
            if (in_secondary_lod || hidden_depth > 0) continue;
            if (!anims && skip_animated_sub && motion_depth > 0) continue;
            if (spin_depth > 0) continue;
            // constant offsets are applied always; real motion becomes an animation chain
            const int chain = anims ? current_chain() : 0;
            Xform shift;
            if (anims && chain == 0) shift = rest_transform(ops);
            else if (chain > 0) shift = anims->chains[static_cast<size_t>(chain)].rest;
            int offset = 0, count = 0;
            if (!(iss >> offset >> count)) continue;
            if (offset < 0 || count < 3) continue;
            const size_t total_idx = indices.size();
            const size_t off_s = static_cast<size_t>(offset);
            if (off_s >= total_idx) continue;
            const size_t end_s = (std::min)(off_s + static_cast<size_t>(count), total_idx);
            int end = static_cast<int>(end_s);
            for (int i = offset; i + 2 < end; i += 3) {
                int i0 = indices[i];
                int i1 = indices[i + 1];
                int i2 = indices[i + 2];
                if (i0 < 0 || i1 < 0 || i2 < 0 ||
                    i0 >= static_cast<int>(verts.size()) ||
                    i1 >= static_cast<int>(verts.size()) ||
                    i2 >= static_cast<int>(verts.size())) {
                    continue;
                }
                Tri t;
                t.v[0] = verts[i0];
                t.v[1] = verts[i1];
                t.v[2] = verts[i2];
                if (anims) {
                    for (Vertex& v : t.v) { v.p = shift.point(v.p); v.n = shift.dir(v.n); }
                    t.anim = chain;
                }
                t.area = tri_area(t.v[0].p, t.v[1].p, t.v[2].p);
                out_tris.push_back(t);
                if (out_added_tris) ++(*out_added_tris);
            }
        }
    }
    return is_obj8 || !verts.empty();
}

// ---------------------------------------------------------------------------------------------
// Disjoint-set union & 3D position welding (0.5 mm grid)
// ---------------------------------------------------------------------------------------------
struct Dsu {
    std::vector<int> p;
    explicit Dsu(int n) : p(static_cast<size_t>(n)) { std::iota(p.begin(), p.end(), 0); }
    int find(int x) {
        while (p[static_cast<size_t>(x)] != x) {
            p[static_cast<size_t>(x)] = p[static_cast<size_t>(p[static_cast<size_t>(x)])];
            x = p[static_cast<size_t>(x)];
        }
        return x;
    }
    void unite(int a, int b) {
        a = find(a); b = find(b);
        if (a != b) p[static_cast<size_t>(b)] = a;
    }
};

std::uint64_t weld_key(const Vec3& p) {
    auto q = [](float v) {
        return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::llround(v * 2000.0f)) & 0x1FFFFF);
    };
    return (q(p.x) << 42) | (q(p.y) << 21) | q(p.z);
}

float smoothstep(float a, float b, float x) {
    if (a == b) return x >= b ? 1.0f : 0.0f;   // a > b is a valid falling transition
    float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

Vec3 lerp3(const Vec3& a, const Vec3& b, const Vec3& c, float wa, float wb, float wc) {
    return {a.x * wa + b.x * wb + c.x * wc, a.y * wa + b.y * wb + c.y * wc, a.z * wa + b.z * wb + c.z * wc};
}

// ---------------------------------------------------------------------------------------------
// Welded mesh: smooth normals, curvature (1/m) and vertex adjacency.
// ---------------------------------------------------------------------------------------------
struct MeshField {
    std::vector<int>              tri_wid;   // [tri*3 + k] -> welded vertex id
    std::vector<Vec3>             avg_n;     // averaged normal per welded vertex
    std::vector<float>            kappa;     // curvature estimate, radians per metre
    std::vector<std::vector<int>> adj;
    size_t                        num_weld = 0;
};

MeshField build_mesh_field(const std::vector<Tri>& tris, int smooth_iters) {
    MeshField mf;
    mf.tri_wid.resize(tris.size() * 3, 0);
    std::unordered_map<std::uint64_t, int> key_to_id;
    key_to_id.reserve(tris.size() * 2);
    std::vector<Vec3> nsum, pos;

    for (size_t ti = 0; ti < tris.size(); ++ti) {
        for (int k = 0; k < 3; ++k) {
            const Vertex& v = tris[ti].v[k];
            auto ins = key_to_id.emplace(weld_key(v.p), static_cast<int>(nsum.size()));
            if (ins.second) { nsum.push_back({0.0f, 0.0f, 0.0f}); pos.push_back(v.p); }
            const int wid = ins.first->second;
            mf.tri_wid[ti * 3 + static_cast<size_t>(k)] = wid;
            nsum[static_cast<size_t>(wid)] = add(nsum[static_cast<size_t>(wid)], v.n);
        }
    }
    mf.num_weld = nsum.size();
    mf.avg_n.resize(mf.num_weld);
    for (size_t i = 0; i < mf.num_weld; ++i) mf.avg_n[i] = normalize(nsum[i]);

    mf.adj.resize(mf.num_weld);
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        for (int k = 0; k < 3; ++k) {
            int u = mf.tri_wid[ti * 3 + static_cast<size_t>(k)];
            int v = mf.tri_wid[ti * 3 + static_cast<size_t>((k + 1) % 3)];
            if (u == v) continue;
            mf.adj[static_cast<size_t>(u)].push_back(v);
            mf.adj[static_cast<size_t>(v)].push_back(u);
        }
    }
    for (auto& lst : mf.adj) {
        std::sort(lst.begin(), lst.end());
        lst.erase(std::unique(lst.begin(), lst.end()), lst.end());
    }

    // Curvature: mean of the two strongest normal changes per metre around the vertex.
    mf.kappa.assign(mf.num_weld, 0.0f);
    for (size_t i = 0; i < mf.num_weld; ++i) {
        float best = 0.0f, second = 0.0f;
        for (int j : mf.adj[i]) {
            const Vec3 d = sub(pos[static_cast<size_t>(j)], pos[i]);
            const float len = (std::max)(std::sqrt(dot(d, d)), 0.03f);
            const float ang = std::acos(std::clamp(dot(mf.avg_n[i], mf.avg_n[static_cast<size_t>(j)]), -1.0f, 1.0f));
            const float k = ang / len;
            if (k > best) { second = best; best = k; }
            else if (k > second) second = k;
        }
        // Clamp single-vertex crease spikes caused by panel seams / radome lines.
        mf.kappa[i] = std::clamp(0.5f * (best + second), 0.0f, 4.5f);
    }
    if (smooth_iters > 0) {
        std::vector<float> tmp = mf.kappa;
        const int kPasses = (std::max)(smooth_iters, 4);
        for (int pass = 0; pass < kPasses; ++pass) {
            for (size_t i = 0; i < mf.num_weld; ++i) {
                if (mf.adj[i].empty()) continue;
                float sum = mf.kappa[i] * 2.0f;
                float w = 2.0f;
                for (int j : mf.adj[i]) {
                    sum += mf.kappa[static_cast<size_t>(j)];
                    w += 1.0f;
                }
                tmp[i] = sum / w;
            }
            mf.kappa.swap(tmp);
        }
    }
    return mf;
}

// Where does in-flight rime collect? Sharp lifting edges (wing, tail, inlet lip) accept a swept
// leading edge; blunt bodies (nose) only the small cap that faces almost straight ahead.
struct AircraftBounds {
    float xmin = 0.0f, xmax = 0.0f;
    float ymin = 0.0f, ymax = 0.0f;
    float zmin = 0.0f, zmax = 0.0f;
    float span_m = 1.0f;
    float length_m = 1.0f;
    float y_mid = 0.0f;
    float fus_hw = 0.0f;       // fuselage half-width (measured ahead of the wing)
    float fus_axis_y = 0.0f;   // fuselage centre line height there
    float size_scale = 1.0f;   // ice dimensions relative to a B737 / A320
};

// Deterministic 3D value noise + fBm for organic wrap-around ice/frost edges.
float hash3(int x, int y, int z) {
    std::uint32_t h = static_cast<std::uint32_t>(x) * 374761393u +
                      static_cast<std::uint32_t>(y) * 668265263u +
                      static_cast<std::uint32_t>(z) * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return static_cast<float>((h ^ (h >> 16)) & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

float noise3(const Vec3& p) {
    const int ix = static_cast<int>(std::floor(p.x));
    const int iy = static_cast<int>(std::floor(p.y));
    const int iz = static_cast<int>(std::floor(p.z));
    const float fx = p.x - static_cast<float>(ix);
    const float fy = p.y - static_cast<float>(iy);
    const float fz = p.z - static_cast<float>(iz);
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    const float uz = fz * fz * (3.0f - 2.0f * fz);
    auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
    const float c000 = hash3(ix, iy, iz),         c100 = hash3(ix + 1, iy, iz);
    const float c010 = hash3(ix, iy + 1, iz),     c110 = hash3(ix + 1, iy + 1, iz);
    const float c001 = hash3(ix, iy, iz + 1),     c101 = hash3(ix + 1, iy, iz + 1);
    const float c011 = hash3(ix, iy + 1, iz + 1), c111 = hash3(ix + 1, iy + 1, iz + 1);
    const float x00 = lerp(c000, c100, ux), x10 = lerp(c010, c110, ux);
    const float x01 = lerp(c001, c101, ux), x11 = lerp(c011, c111, ux);
    return lerp(lerp(x00, x10, uy), lerp(x01, x11, uy), uz) * 2.0f - 1.0f; // -1..+1
}

float fbm3(const Vec3& p) {
    return 0.55f * noise3(p) +
           0.30f * noise3(mul(p, 2.07f)) +
           0.15f * noise3(mul(p, 4.13f));
}

float nose_cap_length(const AircraftBounds& b) {
    const float lo = 0.40f * (std::min)(b.size_scale, 1.0f);
    const float hi = 0.95f * (std::max)(b.size_scale, 1.0f);
    return std::clamp(b.length_m * 0.024f, lo, hi);
}

// Fuselage cross-section from slices ahead of the wing: walk outwards from the centre line while the
// section stays tall. A wing, strut or canard is thin, the fuselage is not. A fraction of the span
// is no substitute: it put the wing root of a 737 (and a third of a glider's wing) into "fuselage".
void estimate_fuselage(const std::vector<Tri>& tris, AircraftBounds& b) {
    const float limit = (std::max)(0.15f * b.span_m, 0.5f);
    const float bin = std::clamp(b.span_m * 0.002f, 0.02f, 0.20f);
    const int nbins = static_cast<int>(limit / bin) + 1;
    std::vector<float> widths, axes;
    for (const float zr : {0.10f, 0.13f, 0.16f, 0.19f, 0.22f}) {
        const float z0 = b.zmin + zr * b.length_m;
        std::vector<float> lo(static_cast<size_t>(nbins), 1e30f), hi(static_cast<size_t>(nbins), -1e30f);
        for (const Tri& t : tris) {
            Vec3 c[3];
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                const Vec3 a = t.v[k].p, d = t.v[(k + 1) % 3].p;
                if ((a.z < z0) == (d.z < z0)) continue;
                const float f = (z0 - a.z) / (d.z - a.z);
                c[n++] = add(a, mul(sub(d, a), f));
            }
            if (n < 2) continue;
            const Vec3 e = sub(c[1], c[0]);
            const int steps = std::clamp(static_cast<int>(std::sqrt(dot(e, e)) / (0.5f * bin)) + 1, 1, 2000);
            for (int i = 0; i <= steps; ++i) {
                const Vec3 q = add(c[0], mul(e, static_cast<float>(i) / static_cast<float>(steps)));
                const float ax = std::fabs(q.x);
                if (ax >= limit) continue;
                const size_t j = static_cast<size_t>(ax / bin);
                lo[j] = (std::min)(lo[j], q.y);
                hi[j] = (std::max)(hi[j], q.y);
            }
        }
        const int near_bins = (std::max)(3, static_cast<int>((std::max)(0.15f, 0.005f * b.span_m) / bin));
        float ref = 0.0f, top = -1e30f, bottom = 1e30f;
        for (int j = 0; j < (std::min)(near_bins, nbins); ++j) {
            const size_t u = static_cast<size_t>(j);
            if (hi[u] - lo[u] > ref) { ref = hi[u] - lo[u]; top = hi[u]; bottom = lo[u]; }
        }
        if (ref < 0.15f) continue;
        int last = 0, gap = 0;
        for (int j = 0; j < nbins && gap <= 2; ++j) {
            const size_t u = static_cast<size_t>(j);
            if (hi[u] < lo[u]) { ++gap; continue; }          // no sample in this bin
            if (hi[u] - lo[u] < 0.40f * ref) break;
            last = j;
            gap = 0;
        }
        widths.push_back((static_cast<float>(last) + 0.5f) * bin / 0.94f);
        axes.push_back(0.5f * (top + bottom));
    }
    const float cap = (std::min)((std::max)(0.13f * b.span_m, 0.25f), 4.5f);
    if (widths.empty()) {
        b.fus_hw = (std::min)(0.06f * b.span_m, cap);
        b.fus_axis_y = b.y_mid;
        return;
    }
    std::sort(widths.begin(), widths.end());
    std::sort(axes.begin(), axes.end());
    b.fus_hw = std::clamp(widths[widths.size() / 2], 0.2f, cap);
    b.fus_axis_y = axes[axes.size() / 2];
}

// Wing chord at a quarter of the span: the longest unbroken stretch of skin cut by that plane
// (outboard of the engines' usual place, past the tail plane).
float estimate_wing_chord(const std::vector<Tri>& tris, const AircraftBounds& b) {
    if (0.25f * b.span_m < 1.3f * b.fus_hw) return 0.0f;   // no wing out there (body only)
    float sum = 0.0f;
    int sides = 0;
    for (const float x0 : {-0.25f * b.span_m, 0.25f * b.span_m}) {
        std::vector<std::pair<float, float>> seg;
        for (const Tri& t : tris) {
            float z[3];
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                const Vec3 a = t.v[k].p, d = t.v[(k + 1) % 3].p;
                if ((a.x < x0) == (d.x < x0)) continue;
                z[n++] = a.z + (d.z - a.z) * (x0 - a.x) / (d.x - a.x);
            }
            if (n >= 2) seg.push_back({(std::min)(z[0], z[1]), (std::max)(z[0], z[1])});
        }
        if (seg.empty()) continue;
        std::sort(seg.begin(), seg.end());
        float best = 0.0f, from = seg[0].first, to = seg[0].second;
        for (const auto& g : seg) {
            if (g.first > to + 0.25f) { from = g.first; to = g.second; }
            else to = (std::max)(to, g.second);
            best = (std::max)(best, to - from);
        }
        if (best > 0.2f) { sum += best; ++sides; }
    }
    return sides ? sum / static_cast<float>(sides) : 0.0f;
}

// 1.0 for anything near a B737 / A320 (they look right as they are), smaller for light aircraft and
// gliders, bigger for wide-bodies.
float size_scale_from_chord(float chord_m) {
    if (chord_m <= 0.0f) return 1.0f;
    const float k = std::pow(chord_m / 3.9f, 0.6f);
    if (k > 0.85f && k < 1.15f) return 1.0f;
    return std::clamp(k, 0.40f, 1.80f);
}

// The underside of the fuselage takes no leading-edge ice: scoops and fairing steps there face the
// wind, but all they collected were isolated white blobs.
bool is_belly(const Vec3& p, const AircraftBounds& b) {
    return std::fabs(p.x) < 0.98f * b.fus_hw && p.y < b.fus_axis_y - 0.30f * b.fus_hw &&
           p.z - b.zmin > 2.0f * nose_cap_length(b);
}

float rime_field_at(const Vec3& p, const Vec3& n, float kappa, const AircraftBounds& b, const BuildConfig& cfg) {
    const float wz = std::clamp(-n.z, 0.0f, 1.0f);
    const float shift = cfg.windward_keep_min - 0.22f;
    const float z_rel = (p.z - b.zmin) / (std::max)(b.length_m, 1.0f);
    const float ax = std::fabs(p.x);
    const float half_span = (std::max)(b.span_m * 0.5f, 1.0f);

    // Suppress radome / nose panel seam curvature spikes (prevents hard ring on nose)
    const float nose_calm = smoothstep(0.06f, 0.16f, z_rel);
    const float k0 = 1.75f - std::clamp(cfg.curvature_boost, 0.0f, 1.0f);
    const float sharp = smoothstep(k0, k0 + 3.2f, kappa) * nose_calm;

    const float u_sharp = smoothstep(0.26f + 0.35f * shift, 0.76f + 0.25f * shift, wz);
    const float u_blunt = 0.94f * smoothstep(0.48f + 0.35f * shift, 0.92f, wz);
    float u = u_blunt + (u_sharp - u_blunt) * sharp;

    // v2.6.6: ice on the nose is a compact radome cap only (no cheeks / windshield / doors).
    if (p.z - b.zmin < nose_cap_length(b) && ax < 0.09f * b.span_m)
        u = (std::max)(u, 0.94f * smoothstep(0.20f, 0.65f, wz));

    // v2.6.4: Wingtip / winglet / sharklet leading edge wrap
    if (ax > 0.84f * half_span && z_rel > 0.22f && z_rel < 0.85f) {
        const float tip_le = smoothstep(0.12f, 0.62f, wz);
        const float tip_boost = smoothstep(0.84f * half_span, 0.96f * half_span, ax);
        u = (std::max)(u, (0.76f + 0.20f * sharp) * tip_le * (0.60f + 0.40f * tip_boost));
    }

    // v2.6.4: Vertical tail fin leading edge & root icing
    const bool in_tail_zone = (z_rel > 0.58f) &&
                              (ax < 0.10f * half_span) &&
                              (p.y > b.y_mid + 0.04f * b.span_m);
    if (in_tail_zone && std::fabs(n.x) > 0.22f) {
        const float flank = smoothstep(0.05f, 0.48f, wz) * (0.72f + 0.28f * sharp);
        const float root_lo = b.y_mid + 0.04f * b.span_m;
        const float elev = smoothstep(root_lo, root_lo + 0.06f * b.span_m, p.y);
        // Real B737s accumulate heavier rime near the unheated vertical stabilizer root
        const float root_boost = 1.0f - smoothstep(root_lo + 0.03f * b.span_m, root_lo + 0.18f * b.span_m, p.y);
        u = (std::max)(u, std::clamp(flank * elev * (0.84f + 0.18f * root_boost), 0.0f, 0.96f));
    }

    // v2.6.4: Horizontal stabilizer leading edge
    if (z_rel > 0.72f && ax > 0.04f * b.span_m && ax < 0.45f * b.span_m) {
        const float hstab_le = smoothstep(0.18f, 0.68f, wz);
        u = (std::max)(u, 0.88f * hstab_le);
    }

    if (is_belly(p, b)) return 0.0f;

    // Subtle organic 3D fBm breakup across transition edges
    const float edge_band = u * (1.0f - u) * 4.0f;
    u += fbm3(mul(p, 0.95f)) * 0.14f * edge_band;
    return std::clamp(u, 0.0f, 1.0f);
}

enum class ExtZone { Wings, Engines, Nose, Unheated };

// Inlet lip as it really is in the mesh. The profile only has to be roughly right: its
// coordinates can be metres off, which sent lip ice down the wing path (torn, doubled rings) and
// made the fan-disk exclusion cut holes into the wing.
struct InletLip {
    float x = 0.0f, y = 0.0f, z = 0.0f;   // axis and mean lip plane
    float radius = 1.0f;                  // mean lip radius
    float nacelle_r = 1.0f;               // radius from the profile
    float profile_z = 0.0f;
    bool  detected = false;
    std::vector<float> ang, lz, lr;       // lip points sorted by angle (empty -> circle)

    // Lip plane and radius at the angle of p; r = distance of p from the engine axis.
    void at(const Vec3& p, float& lip_z, float& lip_r, float& r) const {
        const float dx = p.x - x, dy = p.y - y;
        r = std::sqrt(dx * dx + dy * dy);
        lip_z = z;
        lip_r = radius;
        if (ang.size() < 3) return;
        constexpr float kTwoPi = 6.28318530718f;
        const float th = std::atan2(dy, dx);
        const size_t n = ang.size();
        const size_t j = static_cast<size_t>(std::upper_bound(ang.begin(), ang.end(), th) - ang.begin()) % n;
        const size_t i = (j + n - 1) % n;
        float span = ang[j] - ang[i];
        if (span <= 0.0f) span += kTwoPi;
        float off = th - ang[i];
        if (off < 0.0f) off += kTwoPi;
        const float f = span > 1e-6f ? std::clamp(off / span, 0.0f, 1.0f) : 0.0f;
        lip_z = lz[i] + (lz[j] - lz[i]) * f;
        lip_r = lr[i] + (lr[j] - lr[i]) * f;
    }
    // Distance from the lip measured in the meridian plane (covers inner and outer lip).
    float distance(const Vec3& p) const {
        float lip_z, lip_r, r;
        at(p, lip_z, lip_r, r);
        return std::sqrt((p.z - lip_z) * (p.z - lip_z) + (r - lip_r) * (r - lip_r));
    }
    // Front part of the nacelle: never treated as a wing leading edge.
    bool near_front(const Vec3& p) const {
        float lip_z, lip_r, r;
        at(p, lip_z, lip_r, r);
        const float dz = p.z - lip_z;
        return dz > -0.30f && dz < 1.0f && r > 0.6f * lip_r && r < 1.35f * lip_r + 0.10f;
    }
};

InletLip locate_inlet_lip(const EngineNacelle& e, const std::vector<Vec3>& pts) {
    InletLip lip;
    lip.x = e.x; lip.y = e.y; lip.z = e.z; lip.profile_z = e.z;
    lip.radius = lip.nacelle_r = (std::max)(e.radius, 0.1f);
    constexpr int kSec = 12, kNeed = 9;
    constexpr float kDepth = 0.35f;
    constexpr float kPi = 3.14159265359f;
    const float R = lip.radius;

    float cx = e.x, cy = e.y;
    for (int pass = 0; pass < 3; ++pass) {
        struct Cand { float z, r, a; int sec; };
        std::vector<Cand> c;
        std::vector<Vec3> cpos;
        for (const Vec3& p : pts) {
            if (p.z < e.z - 8.0f || p.z > e.z + 3.0f) continue;
            const float dx = p.x - cx, dy = p.y - cy;
            const float r = std::sqrt(dx * dx + dy * dy);
            if (r < 0.5f * R || r > 1.6f * R) continue;
            const float a = std::atan2(dy, dx);
            const int sec = std::clamp(static_cast<int>((a + kPi) / (2.0f * kPi) * kSec), 0, kSec - 1);
            c.push_back({p.z, r, a, sec});
            cpos.push_back(p);
        }
        if (c.size() < static_cast<size_t>(kNeed)) return lip;
        std::vector<size_t> order(c.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t i, size_t j) { return c[i].z < c[j].z; });

        // Most forward slab of 35 cm that surrounds the axis.
        int count[kSec] = {0};
        int covered = 0;
        size_t lo = 0;
        float z0 = 0.0f;
        bool found = false;
        for (size_t hi = 0; hi < order.size() && !found; ++hi) {
            if (count[c[order[hi]].sec]++ == 0) ++covered;
            while (c[order[hi]].z - c[order[lo]].z > kDepth)
                if (--count[c[order[lo++]].sec] == 0) --covered;
            if (covered >= kNeed) { z0 = c[order[lo]].z; found = true; }
        }
        if (!found) return lip;

        float zmin[kSec];
        std::fill(zmin, zmin + kSec, 1e30f);
        for (const Cand& k : c)
            if (k.z >= z0 && k.z <= z0 + kDepth) zmin[k.sec] = (std::min)(zmin[k.sec], k.z);

        // Re-centre on the front of the nacelle (the profile axis may be off as well).
        float x0 = 1e30f, x1 = -1e30f, y0 = 1e30f, y1 = -1e30f;
        for (size_t i = 0; i < c.size(); ++i) {
            if (c[i].z < z0 || c[i].z > z0 + kDepth) continue;
            x0 = (std::min)(x0, cpos[i].x); x1 = (std::max)(x1, cpos[i].x);
            y0 = (std::min)(y0, cpos[i].y); y1 = (std::max)(y1, cpos[i].y);
        }
        if (pass < 2) { cx = 0.5f * (x0 + x1); cy = 0.5f * (y0 + y1); continue; }

        std::vector<std::array<float, 3>> ring;   // angle, z, r
        for (const Cand& k : c)
            if (k.z >= z0 && zmin[k.sec] < 1e29f && k.z <= zmin[k.sec] + 0.02f) ring.push_back({k.a, k.z, k.r});
        if (ring.size() < static_cast<size_t>(kNeed)) return lip;
        std::sort(ring.begin(), ring.end());
        float sz = 0.0f, sr = 0.0f;
        for (const auto& q : ring) {
            sz += q[1]; sr += q[2];
            if (!lip.ang.empty() && q[0] - lip.ang.back() < 0.02f) continue;
            lip.ang.push_back(q[0]); lip.lz.push_back(q[1]); lip.lr.push_back(q[2]);
        }
        lip.x = cx; lip.y = cy;
        lip.z = sz / static_cast<float>(ring.size());
        lip.radius = sr / static_cast<float>(ring.size());
        lip.detected = true;
    }
    return lip;
}

bool in_fan_disk(const Vec3& p, const std::vector<InletLip>& engines) {
    for (const InletLip& e : engines) {
        float lip_z, lip_r, r;
        e.at(p, lip_z, lip_r, r);
        const float dz = p.z - lip_z;
        // Fan, spinner and duct deeper than the iced part of the lip
        const float inner = (e.detected ? 0.96f : 0.85f) * lip_r;
        if (r < inner && dz > 0.18f && dz < e.nacelle_r * 1.8f) return true;
    }
    return false;
}

// Inward-facing inlet duct wall: parked frost does not settle inside the intake.
bool in_inlet_duct(const Vec3& p, const Vec3& n, const std::vector<InletLip>& engines) {
    for (const InletLip& e : engines) {
        float lip_z, lip_r, r;
        e.at(p, lip_z, lip_r, r);
        const float dz = p.z - lip_z;
        if (r < 1e-3f || r > lip_r * 1.05f || dz < -0.05f || dz > e.nacelle_r * 1.8f) continue;
        if ((n.x * (p.x - e.x) + n.y * (p.y - e.y)) / r < -0.30f) return true;
    }
    return false;
}

// Triangle that reaches into the ~20 cm of nacelle around the lip, or -1.
int find_inlet_engine(const Vec3 (&tri)[3], const std::vector<InletLip>& engines) {
    const Vec3 cen = mul(add(add(tri[0], tri[1]), tri[2]), 1.0f / 3.0f);
    for (size_t i = 0; i < engines.size(); ++i) {
        const InletLip& e = engines[i];
        for (const Vec3* p : {&tri[0], &tri[1], &tri[2], &cen})
            if (e.near_front(*p) && e.distance(*p) < 0.20f) return static_cast<int>(i);
    }
    return -1;
}

bool near_inlet_front(const Vec3& p, const std::vector<InletLip>& engines) {
    for (const InletLip& e : engines)
        if (e.near_front(p)) return true;
    return false;
}

ExtZone classify_rime_zone(const Vec3& p, const Vec3& n, const AircraftBounds& b) {
    const float ax = std::fabs(p.x);
    const float z_rel = (p.z - b.zmin) / (std::max)(b.length_m, 1.0f);
    if (z_rel < 0.18f && ax < 0.09f * b.span_m) return ExtZone::Nose;
    if (z_rel > 0.58f && ax < 0.07f * b.span_m && p.y > b.y_mid + 0.05f * b.span_m && std::fabs(n.x) > 0.25f)
        return ExtZone::Unheated;
    // The whole tail is unheated; splitting the tail plane by span left a straight cut across it.
    if (z_rel > 0.72f && ax < 0.27f * b.span_m) return ExtZone::Unheated;
    if (ax >= 1.05f * b.fus_hw) return ExtZone::Wings;
    return ExtZone::Unheated;
}

// ---------------------------------------------------------------------------------------------
// Stage 1 (v2.6.3): Airflow-aligned leading-edge UV (s, t) via PCA stagnation line + geodesic t
// ---------------------------------------------------------------------------------------------
struct LeUvData {
    std::vector<float> s;      // arc length along stagnation polyline (meters / tile_scale)
    std::vector<float> t;      // unsigned geodesic distance aft from crest (meters, 0..0.60)
    std::vector<float> scale;  // local LE radius scale clamped to [0.4, 1.4]
    std::vector<char>  valid;  // 1 if vertex has a valid LE UV coordinate
};

// Principal eigenvector of a 3x3 symmetric covariance matrix via power iteration.
Vec3 principal_axis_pca(const std::vector<Vec3>& pts, const Vec3& mean) {
    double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
    for (const Vec3& p : pts) {
        const double x = p.x - mean.x, y = p.y - mean.y, z = p.z - mean.z;
        c00 += x * x; c01 += x * y; c02 += x * z;
        c11 += y * y; c12 += y * z; c22 += z * z;
    }
    Vec3 v{1.0f, 0.0f, 0.0f};
    if (c11 > c00 && c11 >= c22) v = {0.0f, 1.0f, 0.0f};
    else if (c22 > c00 && c22 > c11) v = {0.0f, 0.0f, 1.0f};
    for (int it = 0; it < 20; ++it) {
        Vec3 nv{
            static_cast<float>(c00 * v.x + c01 * v.y + c02 * v.z),
            static_cast<float>(c01 * v.x + c11 * v.y + c12 * v.z),
            static_cast<float>(c02 * v.x + c12 * v.y + c22 * v.z),
        };
        const float l = std::sqrt(dot(nv, nv));
        if (l < 1e-12f) break;
        v = mul(nv, 1.0f / l);
    }
    return normalize(v);
}

// Computes unsigned geodesic distance t (up to max_t_m) and carries s along the wavefront
// via Dijkstra / fast-marching approximation over welded mesh edges.
void propagate_geodesic_st(const std::vector<Vec3>& wpos,
                           const std::vector<std::vector<int>>& adj,
                           const std::vector<int>& seeds,
                           const std::vector<float>& seed_s,
                           const std::vector<float>& seed_scale,
                           float max_t_m,
                           LeUvData& out) {
    struct Node {
        float dist;
        int   wid;
        bool operator>(const Node& o) const { return dist > o.dist; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    for (size_t i = 0; i < seeds.size(); ++i) {
        const int w = seeds[i];
        if (w < 0 || static_cast<size_t>(w) >= wpos.size()) continue;
        const size_t wu = static_cast<size_t>(w);
        if (!out.valid[wu] || 0.0f < out.t[wu]) {
            out.valid[wu] = 1;
            out.t[wu] = 0.0f;
            out.s[wu] = seed_s[i];
            out.scale[wu] = seed_scale[i];
            pq.push({0.0f, w});
        }
    }
    while (!pq.empty()) {
        const Node cur = pq.top();
        pq.pop();
        const size_t u = static_cast<size_t>(cur.wid);
        if (cur.dist > out.t[u] + 1e-5f) continue;
        if (cur.dist >= max_t_m) continue;
        for (int nv : adj[u]) {
            const size_t v = static_cast<size_t>(nv);
            const Vec3 d = sub(wpos[v], wpos[u]);
            const float step = std::sqrt(dot(d, d));
            const float nd = cur.dist + step;
            if (nd <= max_t_m && (!out.valid[v] || nd < out.t[v])) {
                out.valid[v] = 1;
                out.t[v] = nd;
                out.s[v] = out.s[u];
                out.scale[v] = out.scale[u];
                pq.push({nd, nv});
            }
        }
    }
}

void process_pca_group(const std::vector<int>& comp,
                       const std::vector<Vec3>& wpos,
                       const std::vector<float>& kappa,
                       float tile_scale_m,
                       std::vector<int>& out_seeds,
                       std::vector<float>& out_seed_s,
                       std::vector<float>& out_seed_scale,
                       int depth = 0,
                       float* io_s_acc = nullptr,
                       Vec3* io_prev_pt = nullptr,
                       bool* io_has_prev = nullptr) {
    if (comp.size() < 2) return;
    Vec3 mean{0, 0, 0};
    std::vector<Vec3> pts;
    pts.reserve(comp.size());
    for (int w : comp) {
        const Vec3& p = wpos[static_cast<size_t>(w)];
        pts.push_back(p);
        mean = add(mean, p);
    }
    mean = mul(mean, 1.0f / static_cast<float>(comp.size()));
    Vec3 axis = principal_axis_pca(pts, mean);
    // Keep axis oriented consistently along +X/+Y/+Z so split segments never reverse direction.
    if (axis.x < -0.1f || (std::fabs(axis.x) <= 0.1f && axis.y < -0.1f) ||
        (std::fabs(axis.x) <= 0.1f && std::fabs(axis.y) <= 0.1f && axis.z < 0.0f)) {
        axis = mul(axis, -1.0f);
    }

    float pmin = 1e30f, pmax = -1e30f;
    for (const Vec3& p : pts) {
        const float proj = dot(sub(p, mean), axis);
        pmin = (std::min)(pmin, proj);
        pmax = (std::max)(pmax, proj);
    }
    // Slice along PCA axis FIRST to find the crest polyline, then check crest deviation for winglet bends.
    constexpr float kSliceStep = 0.14f; // 10-15 cm slices along PCA axis
    const int num_slices = (std::max)(1, static_cast<int>(std::ceil((pmax - pmin) / kSliceStep)));
    std::vector<int> slice_best(static_cast<size_t>(num_slices), -1);
    for (int w : comp) {
        const Vec3& p = wpos[static_cast<size_t>(w)];
        const float proj = dot(sub(p, mean), axis);
        const int si = std::clamp(static_cast<int>((proj - pmin) / kSliceStep), 0, num_slices - 1);
        int& cur = slice_best[static_cast<size_t>(si)];
        if (cur < 0 || p.z < wpos[static_cast<size_t>(cur)].z) cur = w;
    }
    // Measure max perpendicular deviation of the CREST polyline from its chord line (ignores wing chord width).
    int first_crest = -1, last_crest = -1;
    for (int si = 0; si < num_slices; ++si) {
        if (slice_best[static_cast<size_t>(si)] >= 0) {
            if (first_crest < 0) first_crest = slice_best[static_cast<size_t>(si)];
            last_crest = slice_best[static_cast<size_t>(si)];
        }
    }
    float crest_dev = 0.0f;
    if (first_crest >= 0 && last_crest >= 0 && first_crest != last_crest) {
        const Vec3 p0 = wpos[static_cast<size_t>(first_crest)];
        const Vec3 p1 = wpos[static_cast<size_t>(last_crest)];
        const Vec3 chord = sub(p1, p0);
        const float clen = std::sqrt(dot(chord, chord));
        if (clen > 0.30f) {
            const Vec3 cdir = mul(chord, 1.0f / clen);
            for (int w : slice_best) {
                if (w < 0) continue;
                const Vec3 d = sub(wpos[static_cast<size_t>(w)], p0);
                const Vec3 perp = sub(d, mul(cdir, dot(d, cdir)));
                crest_dev = (std::max)(crest_dev, std::sqrt(dot(perp, perp)));
            }
        }
    }
    // Split bent components (e.g. winglet bend > 5 cm deviation of the crest itself) up to bounded depth.
    if (depth < 4 && comp.size() >= 8 && crest_dev > 0.08f && (pmax - pmin) > 0.30f) {
        const float mid = 0.5f * (pmin + pmax);
        std::vector<int> left, right;
        left.reserve(comp.size());
        right.reserve(comp.size());
        for (int w : comp) {
            const float proj = dot(sub(wpos[static_cast<size_t>(w)], mean), axis);
            if (proj <= mid) left.push_back(w);
            else right.push_back(w);
        }
        if (!left.empty() && !right.empty()) {
            float local_s = 0.0f;
            Vec3 local_prev{0, 0, 0};
            bool local_has = false;
            float* ps = io_s_acc ? io_s_acc : &local_s;
            Vec3* pp = io_prev_pt ? io_prev_pt : &local_prev;
            bool* ph = io_has_prev ? io_has_prev : &local_has;
            process_pca_group(left, wpos, kappa, tile_scale_m, out_seeds, out_seed_s, out_seed_scale, depth + 1, ps, pp, ph);
            process_pca_group(right, wpos, kappa, tile_scale_m, out_seeds, out_seed_s, out_seed_scale, depth + 1, ps, pp, ph);
            return;
        }
    }

    const float inv_tile = 1.0f / (std::max)(tile_scale_m, 0.2f);
    float local_s = 0.0f;
    Vec3 local_prev{0, 0, 0};
    bool local_has = false;
    float& s_acc = io_s_acc ? *io_s_acc : local_s;
    Vec3& prev_pt = io_prev_pt ? *io_prev_pt : local_prev;
    bool& has_prev = io_has_prev ? *io_has_prev : local_has;
    int prev_slice = -1;
    for (int si = 0; si < num_slices; ++si) {
        const int w = slice_best[static_cast<size_t>(si)];
        if (w < 0) continue;
        const Vec3& p = wpos[static_cast<size_t>(w)];
        const float step_dist = has_prev ? std::sqrt(dot(sub(p, prev_pt), sub(p, prev_pt))) : 0.0f;
        if (!has_prev || (prev_slice >= 0 && (si - prev_slice) > 2 && step_dist > 3.0f)) {
            // Only a real hole (> 3 m) starts a new polyline segment. Wing sections are often more
            // than half a metre apart, and resetting there left s = 0 along the whole span.
            s_acc = 0.0f;
        } else {
            s_acc += step_dist;
        }
        const float r_le = 1.0f / (std::max)(kappa[static_cast<size_t>(w)], 0.5f);
        const float sc = std::clamp(r_le / 0.08f, 0.4f, 1.4f);
        out_seeds.push_back(w);
        out_seed_s.push_back(s_acc * inv_tile);
        out_seed_scale.push_back(sc);
        prev_slice = si;
        prev_pt = p;
        has_prev = true;
    }
}

LeUvData compute_le_uv_field(const std::vector<Tri>& tris,
                             const MeshField& mf,
                             const std::vector<Vec3>& wpos,
                             const std::vector<InletLip>& engines,
                             float tile_scale_m,
                             float max_t_m = 0.60f) {
    LeUvData out;
    out.s.assign(mf.num_weld, 0.0f);
    out.t.assign(mf.num_weld, max_t_m);
    out.scale.assign(mf.num_weld, 1.0f);
    out.valid.assign(mf.num_weld, 0);

    // Group candidate vertices by animation chain so moving parts are processed independently.
    std::map<int, std::vector<char>> anim_cand;
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        const int anim_id = tris[ti].anim;
        auto& mask = anim_cand[anim_id];
        if (mask.empty()) mask.assign(mf.num_weld, 0);
        for (int k = 0; k < 3; ++k) {
            const int wi = mf.tri_wid[ti * 3 + static_cast<size_t>(k)];
            const size_t wu = static_cast<size_t>(wi);
            // The inlet lip has its own ring mapping and must not steal the wing's crest seeds.
            if (in_fan_disk(wpos[wu], engines) || near_inlet_front(wpos[wu], engines)) continue;
            const float wz = -mf.avg_n[wu].z;
            if (wz > 0.25f || mf.kappa[wu] >= 0.90f) mask[wu] = 1;
        }
    }

    std::vector<int> seeds;
    std::vector<float> seed_s, seed_scale;
    std::vector<char> visited(mf.num_weld, 0);
    for (const auto& kv : anim_cand) {
        const auto& mask = kv.second;
        std::fill(visited.begin(), visited.end(), 0);
        for (size_t i = 0; i < mf.num_weld; ++i) {
            if (!mask[i] || visited[i]) continue;
            // BFS connected component of candidates within this animation chain
            std::vector<int> comp;
            std::vector<int> stack{static_cast<int>(i)};
            visited[i] = 1;
            while (!stack.empty()) {
                const int u = stack.back();
                stack.pop_back();
                comp.push_back(u);
                for (int v : mf.adj[static_cast<size_t>(u)]) {
                    if (mask[static_cast<size_t>(v)] && !visited[static_cast<size_t>(v)]) {
                        visited[static_cast<size_t>(v)] = 1;
                        stack.push_back(v);
                    }
                }
            }
            if (comp.size() >= 2) {
                float max_wz = 0.0f;
                for (int w : comp) {
                    max_wz = (std::max)(max_wz, -mf.avg_n[static_cast<size_t>(w)].z);
                }
                const float wz_thr = (std::max)(0.25f, max_wz * 0.72f);
                std::vector<int> sharp_comp;
                for (int w : comp) {
                    const size_t wu = static_cast<size_t>(w);
                    if (-mf.avg_n[wu].z >= wz_thr) sharp_comp.push_back(w);
                }
                if (sharp_comp.size() < 2) continue;
                process_pca_group(sharp_comp, wpos, mf.kappa, tile_scale_m, seeds, seed_s, seed_scale);
            }
        }
    }
    if (!seeds.empty()) {
        propagate_geodesic_st(wpos, mf.adj, seeds, seed_s, seed_scale, max_t_m, out);
    }
    return out;
}

// Compute ring-cowl (engine inlet) UV coordinates with seam unwrapping (> pi).
void fill_ring_cowl_uv(const InletLip& e, const Vec3& p, float tile_scale_m,
                       float& out_s, float& out_t_m, float& out_scale) {
    constexpr float kTwoPi = 6.28318530718f;
    const float circum = kTwoPi * (std::max)(e.radius, 0.1f);   // one tile count for the whole ring
    const int n_tiles = (std::max)(1, static_cast<int>(std::lround(circum / (std::max)(tile_scale_m, 0.2f))));
    const float theta = std::atan2(p.y - e.y, p.x - e.x); // -pi..pi
    out_s = (theta / kTwoPi) * static_cast<float>(n_tiles);
    out_t_m = e.distance(p);
    out_scale = std::clamp(e.nacelle_r / 1.311f, 0.4f, 1.4f);
}

// Where does parked frost settle? Densest on surfaces that radiate to the open sky (wing and
// tailplane tops, fuselage crown, nacelle tops). Blown snow also cakes on forward-facing skin, and
// flanks and the fin carry thin ragged patches. Undersides stay clean. A low value means a thin,
// see-through layer (see frost_cutoff), so the edges of every patch stay speckled.
float ground_field(const Vec3& p, const Vec3& n, const BuildConfig& cfg) {
    const float shift = cfg.ground_up_min - 0.28f;
    const float upper = smoothstep(-0.32f + shift, -0.02f + shift, n.y);   // nothing underneath
    if (upper <= 0.0f) return 0.0f;
    const float sky = smoothstep(0.30f + shift, 0.90f + shift, n.y);
    const float broad = fbm3(mul(p, 1.0f / 0.75f));
    const float fine = fbm3(mul(p, 1.0f / 0.45f));
    const float top = sky * std::clamp(0.68f + 0.60f * broad + 0.45f * fine, 0.0f, 1.0f);
    const float front = smoothstep(0.20f, 0.75f, -n.z) * std::clamp(0.55f + 0.9f * broad + 0.45f * fine, 0.0f, 1.0f);
    const float spots = std::clamp(0.12f + 0.80f * broad + 0.90f * fine, 0.0f, 0.62f);
    return std::clamp(upper * (std::max)({top, front, spots}), 0.0f, 1.0f);
}

// Filters candidate triangles by vertex field + prunes tiny disconnected islands.
std::vector<char> select_coherent_tris(const std::vector<Tri>& tris,
                                       const MeshField& mf,
                                       const std::vector<float>& field,
                                       float min_island_area_m2,
                                       size_t& out_pruned_tris) {
    const size_t n = tris.size();
    std::vector<char> keep(n, 0);
    std::vector<int> cand_ids;
    for (size_t ti = 0; ti < n; ++ti) {
        float f_max = (std::max)({field[static_cast<size_t>(mf.tri_wid[ti * 3 + 0])],
                                  field[static_cast<size_t>(mf.tri_wid[ti * 3 + 1])],
                                  field[static_cast<size_t>(mf.tri_wid[ti * 3 + 2])]});
        if (f_max >= 0.08f) {
            keep[ti] = 1;
            cand_ids.push_back(static_cast<int>(ti));
        }
    }

    out_pruned_tris = 0;
    if (min_island_area_m2 <= 0.0f || cand_ids.empty()) return keep;

    Dsu dsu(static_cast<int>(cand_ids.size()));
    std::unordered_map<int, int> wid_to_first_cand;
    wid_to_first_cand.reserve(cand_ids.size() * 2);
    for (int ci = 0; ci < static_cast<int>(cand_ids.size()); ++ci) {
        size_t ti = static_cast<size_t>(cand_ids[static_cast<size_t>(ci)]);
        for (int k = 0; k < 3; ++k) {
            auto ins = wid_to_first_cand.emplace(mf.tri_wid[ti * 3 + static_cast<size_t>(k)], ci);
            if (!ins.second) dsu.unite(ci, ins.first->second);
        }
    }
    std::vector<float> comp_area(cand_ids.size(), 0.0f);
    for (int ci = 0; ci < static_cast<int>(cand_ids.size()); ++ci) {
        size_t ti = static_cast<size_t>(cand_ids[static_cast<size_t>(ci)]);
        comp_area[static_cast<size_t>(dsu.find(ci))] += tris[ti].area;
    }
    for (int ci = 0; ci < static_cast<int>(cand_ids.size()); ++ci) {
        if (comp_area[static_cast<size_t>(dsu.find(ci))] < min_island_area_m2) {
            keep[static_cast<size_t>(cand_ids[static_cast<size_t>(ci)])] = 0;
            ++out_pruned_tris;
        }
    }
    return keep;
}

// ---------------------------------------------------------------------------------------------
// Output mesh with shared (indexed) vertices
// ---------------------------------------------------------------------------------------------
struct OutMesh {
    std::vector<Vertex> verts;
    std::map<int, std::vector<int>> groups;          // animation chain -> triangle indices
    const AnimTable* anims = nullptr;
    int cur_anim = 0;                                // chain of the triangles being added
    std::unordered_map<std::string, int> lookup;

    // Takes a rest-pose vertex and stores it in the unposed coordinates the OBJ animates.
    int add_vertex(Vertex v) {
        if (anims && cur_anim > 0) {
            const Xform& x = anims->chains[static_cast<size_t>(cur_anim)].rest;
            v.p = x.undo_point(v.p);
            v.n = x.undo_dir(v.n);
        }
        const int q[9] = {
            static_cast<int>(std::lround(v.p.x * 2000.0f)), static_cast<int>(std::lround(v.p.y * 2000.0f)),
            static_cast<int>(std::lround(v.p.z * 2000.0f)), static_cast<int>(std::lround(v.n.x * 100.0f)),
            static_cast<int>(std::lround(v.n.y * 100.0f)),  static_cast<int>(std::lround(v.n.z * 100.0f)),
            static_cast<int>(std::lround(v.s * 2048.0f)),   static_cast<int>(std::lround(v.t * 2048.0f)),
            cur_anim};
        std::string key(reinterpret_cast<const char*>(q), sizeof(q));
        auto ins = lookup.emplace(std::move(key), static_cast<int>(verts.size()));
        if (ins.second) verts.push_back(v);
        return ins.first->second;
    }
    void add_tri(const Vertex& a, const Vertex& b, const Vertex& c) {
        const int ia = add_vertex(a), ib = add_vertex(b), ic = add_vertex(c);
        auto& g = groups[cur_anim];
        g.push_back(ia); g.push_back(ib); g.push_back(ic);
    }
    size_t index_count() const {
        size_t n = 0;
        for (const auto& g : groups) n += g.second.size();
        return n;
    }
    size_t tris() const { return index_count() / 3; }
    bool empty() const { return index_count() == 0; }
};

// Calls fn(wa, wb, wc) for the three corners of every cell of a uniform barycentric grid.
// Winding of the parent triangle is preserved.
template <class Fn>
void subdivide(int n, Fn&& fn) {
    const float inv = 1.0f / static_cast<float>(n);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n - i; ++j) {
            auto corner = [&](int a, int b) {
                const float wb = static_cast<float>(a) * inv, wc = static_cast<float>(b) * inv;
                return Vec3{1.0f - wb - wc, wb, wc};
            };
            fn(corner(i, j), corner(i + 1, j), corner(i, j + 1));
            if (i + j + 1 < n) fn(corner(i + 1, j), corner(i + 1, j + 1), corner(i, j + 1));
        }
    }
}

// Parts of one original triangle, evaluated with interpolated smooth normals.
struct SrcTri {
    Vec3  p[3];
    Vec3  n[3];      // smooth normal used for offset & field
    float kappa[3];
};

SrcTri make_src(const Tri& t, const MeshField& mf, size_t ti) {
    SrcTri s;
    for (int k = 0; k < 3; ++k) {
        const size_t w = static_cast<size_t>(mf.tri_wid[ti * 3 + static_cast<size_t>(k)]);
        s.p[k] = t.v[k].p;
        // two-sided thin geometry can cancel the average: fall back to the file's own normal
        s.n[k] = (dot(t.v[k].n, mf.avg_n[w]) < 0.35f) ? normalize(t.v[k].n) : mf.avg_n[w];
        s.kappa[k] = mf.kappa[w];
    }
    return s;
}

// Subdivide only along edges where the surface actually turns.
int band_subdivisions(const SrcTri& s, float target) {
    float need = 0.0f;
    for (int k = 0; k < 3; ++k) {
        const int j = (k + 1) % 3;
        const Vec3 e = sub(s.p[j], s.p[k]);
        const Vec3 dn = sub(s.n[j], s.n[k]);
        need = (std::max)(need, std::sqrt(dot(e, e)) * (std::min)(1.0f, 2.0f * std::sqrt(dot(dn, dn))));
    }
    return std::clamp(static_cast<int>(std::ceil(need / (std::max)(target, 0.02f))), 1, 10);
}

float axis_of(const Vec3& p, int axis) { return axis == 0 ? p.x : (axis == 1 ? p.y : p.z); }

int dominant_axis(const Vec3& v) {
    const float ax = std::fabs(v.x), ay = std::fabs(v.y), az = std::fabs(v.z);
    if (ax >= ay && ax >= az) return 0;
    return (ay >= az) ? 1 : 2;
}

// Texture coordinate that runs ALONG the band (perpendicular to the growth direction).
constexpr float kBandT0 = 0.03f, kBandT1 = 0.97f;   // used by glass window rim gradient

// True triplanar world-space UV for isotropic rime/frost (completely eliminates barcode stretching).
Vertex triplanar_vertex(const SrcTri& s, const Vec3& w, float u, int dom, float inv_tile, float offset) {
    Vertex v;
    const Vec3 p = lerp3(s.p[0], s.p[1], s.p[2], w.x, w.y, w.z);
    v.n = normalize(lerp3(s.n[0], s.n[1], s.n[2], w.x, w.y, w.z));
    v.p = add(p, mul(v.n, offset));
    const int as = (dom == 0) ? 2 : 0;
    const int at = (dom == 1) ? 2 : 1;
    v.s = axis_of(p, as) * inv_tile;
    v.t = axis_of(p, at) * inv_tile;
    v.u = std::clamp(u, 0.0f, 1.0f);
    return v;
}

// ---------------------------------------------------------------------------------------------
// Glass: per-pane outward orientation and distance-to-frame UV
// ---------------------------------------------------------------------------------------------

// +1 / -1: how the aircraft's meshes relate triangle winding to their vertex normals.
// Learnt from the opaque exterior only: glass normals are exactly what cannot be trusted.
float winding_sign(const std::vector<Tri>& exterior) {
    long score = 0;
    for (const Tri& t : exterior) {
        const Vec3 c = cross(sub(t.v[1].p, t.v[0].p), sub(t.v[2].p, t.v[0].p));
        const Vec3 vn = add(add(t.v[0].n, t.v[1].n), t.v[2].n);
        const float d = dot(c, vn);
        if (d > 1e-9f) ++score;
        else if (d < -1e-9f) --score;
    }
    // X-Plane OBJ front faces are clockwise, i.e. opposite to the normal (used when there is no data)
    return score > 0 ? 1.0f : -1.0f;
}

std::vector<std::vector<int>> cluster_panes(const std::vector<Tri>& tris, const std::vector<Vec3>& fu,
                                            const std::vector<char>& ok, float max_angle_deg) {
    const int n = static_cast<int>(tris.size());
    const float cos_lim = std::cos(max_angle_deg * 3.14159265f / 180.0f);
    Dsu dsu(n);
    std::unordered_map<std::uint64_t, std::vector<int>> by_vertex;
    by_vertex.reserve(static_cast<size_t>(n) * 2);
    for (int i = 0; i < n; ++i) {
        if (!ok[static_cast<size_t>(i)]) continue;
        for (int k = 0; k < 3; ++k) {
            auto& lst = by_vertex[weld_key(tris[static_cast<size_t>(i)].v[k].p)];
            for (int j : lst) {
                // fabs: inner and outer skins of one window must not depend on their winding
                if (std::fabs(dot(fu[static_cast<size_t>(i)], fu[static_cast<size_t>(j)])) >= cos_lim) dsu.unite(i, j);
            }
            lst.push_back(i);
        }
    }
    std::unordered_map<int, size_t> slot;
    std::vector<std::vector<int>> panes;   // first-appearance order keeps the output deterministic
    for (int i = 0; i < n; ++i) {
        if (!ok[static_cast<size_t>(i)]) continue;
        auto ins = slot.emplace(dsu.find(i), panes.size());
        if (ins.second) panes.emplace_back();
        panes[ins.first->second].push_back(i);
    }
    return panes;
}

struct Seg { Vec3 a, b; };

float seg_distance(const Vec3& p, const Seg& s) {
    const Vec3 ab = sub(s.b, s.a);
    const float len2 = dot(ab, ab);
    const float t = len2 > 1e-12f ? std::clamp(dot(sub(p, s.a), ab) / len2, 0.0f, 1.0f) : 0.0f;
    const Vec3 d = sub(p, add(s.a, mul(ab, t)));
    return std::sqrt(dot(d, d));
}

// Outline of a pane: edges used by exactly one triangle. T-junctions inside the pane produce
// false one-sided edges; they are recognised by lying on top of another one-sided edge.
std::vector<Seg> pane_outline(const std::vector<Tri>& tris, const std::vector<int>& ids) {
    struct Edge { int uses = 0; Seg seg; };
    std::unordered_map<std::string, Edge> edges;
    std::vector<std::string> order;
    std::set<std::string> seen_tris;
    for (int i : ids) {
        const Tri& t = tris[static_cast<size_t>(i)];
        std::uint64_t k[3] = {weld_key(t.v[0].p), weld_key(t.v[1].p), weld_key(t.v[2].p)};
        std::uint64_t sorted[3] = {k[0], k[1], k[2]};
        std::sort(sorted, sorted + 3);
        if (!seen_tris.insert(std::string(reinterpret_cast<const char*>(sorted), sizeof(sorted))).second) continue;
        for (int e = 0; e < 3; ++e) {
            std::uint64_t pr[2] = {k[e], k[(e + 1) % 3]};
            if (pr[0] == pr[1]) continue;
            if (pr[0] > pr[1]) std::swap(pr[0], pr[1]);
            std::string key(reinterpret_cast<const char*>(pr), sizeof(pr));
            auto ins = edges.emplace(key, Edge{});
            if (ins.second) order.push_back(key);
            ++ins.first->second.uses;
            ins.first->second.seg = {t.v[e].p, t.v[(e + 1) % 3].p};
        }
    }
    std::vector<Seg> open;
    for (const auto& key : order)
        if (edges[key].uses == 1) open.push_back(edges[key].seg);

    if (open.size() > 600) return open;   // keep the quadratic pass bounded
    std::vector<Seg> out;
    for (size_t i = 0; i < open.size(); ++i) {
        const Vec3 mid = mul(add(open[i].a, open[i].b), 0.5f);
        const Vec3 di = normalize(sub(open[i].b, open[i].a));
        bool covered = false;
        for (size_t j = 0; j < open.size() && !covered; ++j) {
            if (i == j) continue;
            const Vec3 dj = normalize(sub(open[j].b, open[j].a));
            covered = std::fabs(dot(di, dj)) > 0.995f && seg_distance(mid, open[j]) < 0.002f;
        }
        if (!covered) out.push_back(open[i]);
    }
    return out;
}

// Panes in front of `cockpit_z` go to `cockpit`, the rest to `cabin`.
void build_glass_mesh(const std::vector<Tri>& tris, float winding, const BuildConfig& cfg, float cockpit_z,
                      OutMesh& cabin, OutMesh& cockpit, size_t& rejected) {
    const size_t n = tris.size();
    std::vector<Vec3> fu(n);
    std::vector<char> ok(n, 0);
    for (size_t i = 0; i < n; ++i) {
        const Tri& t = tris[i];
        const Vec3 c = cross(sub(t.v[1].p, t.v[0].p), sub(t.v[2].p, t.v[0].p));
        const float len = std::sqrt(dot(c, c));
        if (len > 1e-9f) { fu[i] = mul(c, 1.0f / len); ok[i] = 1; }
    }
    const float offset = cfg.base_offset_m * 0.5f;

    for (const auto& ids : cluster_panes(tris, fu, ok, 35.0f)) {
        // pane frame
        Vec3 centre{0, 0, 0}, ref = fu[static_cast<size_t>(ids.front())], nsum{0, 0, 0};
        float area = 0.0f;
        for (int i : ids) {
            const Tri& t = tris[static_cast<size_t>(i)];
            const Vec3 c = mul(add(add(t.v[0].p, t.v[1].p), t.v[2].p), 1.0f / 3.0f);
            centre = add(centre, mul(c, t.area));
            area += t.area;
            const Vec3& f = fu[static_cast<size_t>(i)];
            nsum = add(nsum, mul(f, dot(f, ref) < 0.0f ? -t.area : t.area));
        }
        if (area < 0.004f) continue;                       // smaller than ~6 x 6 cm: not a window
        centre = mul(centre, 1.0f / area);
        OutMesh& out = centre.z < cockpit_z ? cockpit : cabin;
        Vec3 pn = normalize(nsum);
        // Outward = away from a point inside the fuselage, below and behind the pane.
        if (dot(pn, Vec3{centre.x, 0.5f, -1.2f}) < 0.0f) pn = mul(pn, -1.0f);

        const std::vector<Seg> outline = pane_outline(tris, ids);
        if (outline.empty()) continue;
        // A window is compact and has a simple frame. "Glass" objects can also hold reflection
        // shells wrapped over the nose; frosting those paints speckle everywhere and takes minutes.
        {
            Vec3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
            for (int i : ids)
                for (int k = 0; k < 3; ++k) {
                    const Vec3& p = tris[static_cast<size_t>(i)].v[k].p;
                    lo = {(std::min)(lo.x, p.x), (std::min)(lo.y, p.y), (std::min)(lo.z, p.z)};
                    hi = {(std::max)(hi.x, p.x), (std::max)(hi.y, p.y), (std::max)(hi.z, p.z)};
                }
            const Vec3 ext = sub(hi, lo);
            const float diag = std::sqrt(dot(ext, ext));
            float frame = 0.0f;
            for (const Seg& s : outline) {
                const Vec3 e = sub(s.b, s.a);
                frame += std::sqrt(dot(e, e));
            }
            const bool too_big = area > 2.5f || (std::max)({ext.x, ext.y, ext.z}) > 1.8f;
            const bool broken  = frame > 6.0f * diag + 0.5f;     // far more border than a frame has
            if (too_big || broken) { ++rejected; continue; }
        }

        const Vec3 up = (std::fabs(pn.y) > 0.9f) ? Vec3{0.0f, 0.0f, -1.0f} : Vec3{0.0f, 1.0f, 0.0f};
        const Vec3 au = normalize(cross(up, pn));
        const Vec3 av = cross(pn, au);
        float umin = 1e30f, umax = -1e30f, vmin = 1e30f, vmax = -1e30f;
        for (int i : ids)
            for (int k = 0; k < 3; ++k) {
                const Vec3& p = tris[static_cast<size_t>(i)].v[k].p;
                umin = (std::min)(umin, dot(p, au)); umax = (std::max)(umax, dot(p, au));
                vmin = (std::min)(vmin, dot(p, av)); vmax = (std::max)(vmax, dot(p, av));
            }
        const float minor = (std::min)(umax - umin, vmax - vmin);
        const bool is_small_cabin = (minor < 0.45f) && (centre.z >= cockpit_z);
        const float frac = is_small_cabin ? 0.15f : 0.22f;
        const float cap  = is_small_cabin ? 0.045f : (std::max)(cfg.glass_rim_max_m, 0.025f);
        const float rim = std::clamp(frac * minor, 0.018f, cap);
        const float step = (std::max)(rim / 2.5f, 0.02f);

        std::set<std::string> seen_tris;
        for (int i : ids) {
            const Tri& t = tris[static_cast<size_t>(i)];
            std::uint64_t sorted[3] = {weld_key(t.v[0].p), weld_key(t.v[1].p), weld_key(t.v[2].p)};
            std::sort(sorted, sorted + 3);
            if (!seen_tris.insert(std::string(reinterpret_cast<const char*>(sorted), sizeof(sorted))).second) continue;
            out.cur_anim = t.anim;

            Vec3 p[3], vn[3];
            for (int k = 0; k < 3; ++k) {
                p[k] = t.v[k].p;
                Vec3 m = normalize(t.v[k].n);
                if (dot(m, pn) < 0.0f) m = mul(m, -1.0f);
                if (dot(m, pn) < 0.5f) m = pn;
                vn[k] = m;
            }
            // wind the triangle like the rest of the aircraft, seen from outside
            const Vec3 c = cross(sub(p[1], p[0]), sub(p[2], p[0]));
            if (dot(c, pn) * winding < 0.0f) { std::swap(p[1], p[2]); std::swap(vn[1], vn[2]); }

            float longest = 0.0f;
            for (int k = 0; k < 3; ++k) {
                const Vec3 e = sub(p[(k + 1) % 3], p[k]);
                longest = (std::max)(longest, std::sqrt(dot(e, e)));
            }
            const int nsub = std::clamp(static_cast<int>(std::ceil(longest / step)), 1, 40);

            // Only frame segments that can reach this triangle matter (same result, far faster).
            std::vector<Seg> near;
            const Vec3 tc = mul(add(add(p[0], p[1]), p[2]), 1.0f / 3.0f);
            for (const Seg& s : outline)
                if (seg_distance(tc, s) <= longest + rim) near.push_back(s);
            if (near.empty()) continue;                          // clear centre of a pane

            subdivide(nsub, [&](const Vec3& wa, const Vec3& wb, const Vec3& wc) {
                const Vec3 w[3] = {wa, wb, wc};
                Vec3 q[3];
                float u[3];
                Vec3 mid{0, 0, 0};
                for (int k = 0; k < 3; ++k) {
                    q[k] = lerp3(p[0], p[1], p[2], w[k].x, w[k].y, w[k].z);
                    float d = 1e30f;
                    for (const Seg& s : near) d = (std::min)(d, seg_distance(q[k], s));
                    u[k] = std::clamp(1.0f - d / rim, 0.0f, 1.0f);
                    mid = add(mid, mul(q[k], 1.0f / 3.0f));
                }
                if ((std::max)({u[0], u[1], u[2]}) <= 0.02f) return;   // clear centre

                const Seg* nearest = &near.front();
                float best = 1e30f;
                for (const Seg& s : near) {
                    const float d = seg_distance(mid, s);
                    if (d < best) { best = d; nearest = &s; }
                }
                const Vec3 along = normalize(sub(nearest->b, nearest->a));

                Vertex v[3];
                for (int k = 0; k < 3; ++k) {
                    v[k].n = normalize(lerp3(vn[0], vn[1], vn[2], w[k].x, w[k].y, w[k].z));
                    v[k].p = add(q[k], mul(v[k].n, offset));
                                            v[k].s = dot(q[k], along) / 0.5f;
                        v[k].t = kBandT0 + (kBandT1 - kBandT0) * u[k];
                }
                out.add_tri(v[0], v[1], v[2]);
                if (cfg.glass_double_sided) {
                    for (auto& x : v) { x.p = sub(x.p, mul(x.n, 1.4f * offset)); x.n = mul(x.n, -1.0f); }
                    out.add_tri(v[0], v[2], v[1]);
                }
            });
        }
    }
}

// Writes one OBJ8 file per growth stage. Geometry and texture are identical in all of them,
// only the alpha-test cutoff differs.
bool write_stages(const std::string& cache_dir,
                  const std::string& base_name,
                  const std::string& tex_rel_path,
                  const std::string& nml_rel_path,
                  const OutMesh& mesh,
                  ZoneTex zone,
                  int num_stages,
                  std::vector<std::string>& out_paths,
                  const std::vector<std::string>* stage_textures = nullptr) {
    out_paths.clear();
    if (mesh.empty()) return false;
    std::vector<int> indices;
    for (const auto& g : mesh.groups) indices.insert(indices.end(), g.second.begin(), g.second.end());

    // TRIS section: still geometry first, then one animation block per moving part
    std::string draw;
    {
        std::ostringstream ds;
        ds.imbue(std::locale::classic());
        ds << std::fixed << std::setprecision(5);
        auto vec = [&](const Vec3& v) { ds << v.x << ' ' << v.y << ' ' << v.z; };
        // Sub-float jitter residual compensation (aircraft body axes).
        ds << "ANIM_begin\n";
        ds << "ANIM_trans -1 0 0 1 0 0 -1 1 iceoverlay/res_x\n";
        ds << "ANIM_trans 0 -1 0 0 1 0 -1 1 iceoverlay/res_y\n";
        ds << "ANIM_trans 0 0 -1 0 0 1 -1 1 iceoverlay/res_z\n";
        size_t first = 0;
        for (const auto& g : mesh.groups) {
            const bool moving = g.first > 0 && mesh.anims;
            if (moving) {
                ds << "ANIM_begin\n";
                for (const AnimOp& op : mesh.anims->chains[static_cast<size_t>(g.first)].ops) {
                    if (op.dref < 0) {
                        const AnimKey k = op.keys.front();
                        if (op.rotate) { ds << "ANIM_rotate "; vec(op.axis); ds << ' ' << k.a << ' ' << k.a << " 0 0 none\n"; }
                        else { ds << "ANIM_trans "; vec(k.t); ds << ' '; vec(k.t); ds << " 0 0 none\n"; }
                        continue;
                    }
                    if (op.rotate) { ds << "ANIM_rotate_begin "; vec(op.axis); ds << ' ' << anim_proxy_name(op.dref) << '\n'; }
                    else ds << "ANIM_trans_begin " << anim_proxy_name(op.dref) << '\n';
                    for (const AnimKey& k : op.keys) {
                        if (op.rotate) ds << "ANIM_rotate_key " << k.v << ' ' << k.a << '\n';
                        else { ds << "ANIM_trans_key " << k.v << ' '; vec(k.t); ds << '\n'; }
                    }
                    if (op.loop != 0.0f) ds << "ANIM_keyframe_loop " << op.loop << '\n';
                    ds << (op.rotate ? "ANIM_rotate_end\n" : "ANIM_trans_end\n");
                }
            }
            ds << "TRIS " << first << ' ' << g.second.size() << '\n';
            if (moving) ds << "ANIM_end\n";
            first += g.second.size();
        }
        ds << "ANIM_end\n";
        draw = ds.str();
    }

    std::string geom;
    {
        std::ostringstream gs;
        gs.imbue(std::locale::classic());
        gs << std::fixed << std::setprecision(4);
        gs << "POINT_COUNTS " << mesh.verts.size() << " 0 0 " << indices.size() << "\n\n";
        for (const auto& v : mesh.verts) {
            gs << "VT " << v.p.x << ' ' << v.p.y << ' ' << v.p.z << ' '
               << v.n.x << ' ' << v.n.y << ' ' << v.n.z << ' '
               << v.s << ' ' << v.t << '\n';
        }
        gs << '\n';
        size_t i = 0;
        while (i + 10 <= indices.size()) {
            gs << "IDX10";
            for (int k = 0; k < 10; ++k) gs << ' ' << indices[i + k];
            gs << '\n';
            i += 10;
        }
        while (i < indices.size()) gs << "IDX " << indices[i++] << '\n';
        geom = gs.str();
    }
    const int N = stage_textures ? static_cast<int>(stage_textures->size()) : std::clamp(num_stages, 1, 32);
    for (int k = 1; k <= N; ++k) {
        char fname[1024];
        const char* suffix_fmt = stage_textures ? "%s/%s_c%d.obj" : "%s/%s_%02d.obj";
        std::snprintf(fname, sizeof(fname), suffix_fmt, cache_dir.c_str(), base_name.c_str(), k);
        std::ofstream out(fname);
        if (!out.is_open()) return false;
        out.imbue(std::locale::classic());
        out << "I\n800\nOBJ\n\n";
        out << "TEXTURE " << (stage_textures ? (*stage_textures)[static_cast<size_t>(k - 1)] : tex_rel_path) << "\n";
        out << "TEXTURE_NORMAL " << nml_rel_path << "\n";
        out << "NORMAL_METALNESS\n";
        out << "GLOBAL_specular 0.20\n";
        out << "GLOBAL_no_shadow\n";
        out << geom;
        const float cutoff = stage_textures ? 0.150f : stage_cutoff(zone, k, N);
        out << "\nATTR_no_shadow\nATTR_no_blend " << std::fixed << std::setprecision(3)
            << cutoff << "\n" << draw;
        if (!out.good()) return false;
        out_paths.emplace_back(fname);
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// Geometry-based growth via isoline ring clipping (16 non-overlapping rings, 3 ATTR_no_blend bands)
// ---------------------------------------------------------------------------------------------
constexpr float kRingMax = 0.95f;
constexpr float kRingMin = 0.15f;

float ring_thr(int k, int N) {
    if (N <= 1) return kRingMin;
    const float f = static_cast<float>(k - 1) / static_cast<float>(N - 1);
    return kRingMax + (kRingMin - kRingMax) * f;
}

// Frost: the cut-off depends on WHERE a ring is (its field value) and on its age. frost.png has a
// uniform alpha distribution, so coverage = 1 - cutoff: thick places turn almost solid, thin ones
// stay speckled with the paint showing through. Four values keep the TRIS draw calls low (CPU win).
float frost_cutoff(int r, int k, int N) {
    if (r >= k) return 0.60f;                        // growth front: ragged spots
    const float depth = static_cast<float>(r) / static_cast<float>((std::max)(N, 1));
    if (depth > 0.68f) return 0.50f;                 // thin fringe, stays see-through
    if (depth > 0.42f || r == k - 1) return 0.27f;
    return 0.11f;                                    // thick settled cover
}

Vertex lerp_vertex(const Vertex& a, const Vertex& b, float t) {
    Vertex v;
    v.p = add(a.p, mul(sub(b.p, a.p), t));
    v.n = normalize(add(a.n, mul(sub(b.n, a.n), t)));
    v.s = a.s + (b.s - a.s) * t;
    v.t = a.t + (b.t - a.t) * t;
    v.u = a.u + (b.u - a.u) * t;
    return v;
}

// Clips convex polygon against u >= iso (above=true) or u < iso (above=false).
// Always interpolates from smaller u to larger u so shared neighbor edges match bit-for-bit.
std::vector<Vertex> clip_poly_u(const std::vector<Vertex>& in, float iso, bool above) {
    std::vector<Vertex> out;
    out.reserve(in.size() + 2);
    const size_t n = in.size();
    for (size_t i = 0; i < n; ++i) {
        const Vertex& a = in[i];
        const Vertex& b = in[(i + 1) % n];
        const bool ia = (a.u >= iso) == above;
        const bool ib = (b.u >= iso) == above;
        if (ia) out.push_back(a);
        if (ia != ib) {
            const Vertex& lo = (a.u < b.u) ? a : b;
            const Vertex& hi = (a.u < b.u) ? b : a;
            const float denom = hi.u - lo.u;
            const float t = (denom > 1e-7f) ? std::clamp((iso - lo.u) / denom, 0.0f, 1.0f) : 0.0f;
            out.push_back(lerp_vertex(lo, hi, t));
        }
    }
    return out;
}

bool write_ring_stages(const std::string& cache_dir,
                       const std::string& base_name,
                       const std::string& tex_rel_path,
                       const std::string& nml_rel_path,
                       const OutMesh& mesh,
                       ZoneTex zone,
                       int num_stages,
                       std::vector<std::string>& out_paths) {
    out_paths.clear();
    if (mesh.empty()) return false;
    const int N = std::clamp(num_stages, 2, 32);

    // Slice every animation group ONCE into N non-overlapping rings (r = 1..N).
    // All vertices are stored once in a single OBJ8 file per zone; stage visibility
    // is switched by two ANIM_hide commands on iceoverlay/stage_level.
    struct RingGroup {
        int anim = 0;
        std::vector<int> first;   // size N+2; ring r = [first[r], first[r+1]) in global all_verts
    };
    std::vector<Vertex> all_verts;
    all_verts.reserve(mesh.index_count());
    std::vector<RingGroup> rgroups;
    rgroups.reserve(mesh.groups.size());

    // Temporary per-ring buffer so each group's rings stay contiguous
    std::vector<Vertex> g_verts;
    for (const auto& g : mesh.groups) {
        RingGroup rg;
        rg.anim = g.first;
        rg.first.assign(static_cast<size_t>(N + 2), 0);
        g_verts.clear();
        for (int r = 1; r <= N; ++r) {
            rg.first[static_cast<size_t>(r)] = static_cast<int>(all_verts.size() + g_verts.size());
            const float iso_lo = ring_thr(r, N);
            const float iso_hi = ring_thr(r - 1, N);
            for (size_t i = 0; i + 2 < g.second.size(); i += 3) {
                const Vertex& v0 = mesh.verts[static_cast<size_t>(g.second[i])];
                const Vertex& v1 = mesh.verts[static_cast<size_t>(g.second[i + 1])];
                const Vertex& v2 = mesh.verts[static_cast<size_t>(g.second[i + 2])];
                const float umax = (std::max)({v0.u, v1.u, v2.u});
                const float umin = (std::min)({v0.u, v1.u, v2.u});
                if (umax < iso_lo) continue;
                if (r > 1 && umin >= iso_hi) continue;
                // Fast path: triangle lies completely inside this ring (no clipping allocation)
                if (umin >= iso_lo && (r == 1 || umax < iso_hi)) {
                    g_verts.push_back(v0);
                    g_verts.push_back(v1);
                    g_verts.push_back(v2);
                    continue;
                }
                std::vector<Vertex> poly{v0, v1, v2};
                poly = clip_poly_u(poly, iso_lo, true);
                if (r > 1 && !poly.empty()) poly = clip_poly_u(poly, iso_hi, false);
                for (size_t j = 2; j < poly.size(); ++j) {
                    g_verts.push_back(poly[0]);
                    g_verts.push_back(poly[j - 1]);
                    g_verts.push_back(poly[j]);
                }
            }
        }
        rg.first[static_cast<size_t>(N + 1)] = static_cast<int>(all_verts.size() + g_verts.size());
        if (!g_verts.empty()) {
            all_verts.insert(all_verts.end(), g_verts.begin(), g_verts.end());
            rgroups.push_back(std::move(rg));
        }
    }

    if (rgroups.empty() || all_verts.empty()) return false;

    char fname[1024];
    std::snprintf(fname, sizeof(fname), "%s/%s_rings.obj", cache_dir.c_str(), base_name.c_str());

    // Buffered write via std::string + fwrite (10x faster than unbuffered std::ofstream on Windows)
    std::string buf;
    buf.reserve(all_verts.size() * 68 + 16384);
    char line[256];
    auto appendf = [&](const char* fmt, auto... args) {
        const int n = std::snprintf(line, sizeof(line), fmt, args...);
        if (n > 0) buf.append(line, static_cast<size_t>(n));
    };

    buf += "I\n800\nOBJ\n\n";
    appendf("TEXTURE %s\nTEXTURE_NORMAL %s\n", tex_rel_path.c_str(), nml_rel_path.c_str());
    const float gspec = (zone == ZoneTex::Frost) ? 1.00f : 0.18f;
    appendf("NORMAL_METALNESS\nGLOBAL_specular %.2f\nGLOBAL_no_shadow\n", gspec);
    appendf("POINT_COUNTS %zu 0 0 %zu\n\n", all_verts.size(), all_verts.size());

    for (const Vertex& v : all_verts) {
        appendf("VT %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n",
                v.p.x, v.p.y, v.p.z, v.n.x, v.n.y, v.n.z, v.s, v.t);
    }
    buf += "\n";

    size_t i = 0;
    const size_t nv = all_verts.size();
    while (i + 10 <= nv) {
        appendf("IDX10 %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu\n",
                i, i + 1, i + 2, i + 3, i + 4, i + 5, i + 6, i + 7, i + 8, i + 9);
        i += 10;
    }
    while (i < nv) {
        appendf("IDX %zu\n", i++);
    }

    buf += "\nATTR_no_shadow\n";
    buf += "ANIM_begin\n";
    buf += "ANIM_trans -1 0 0 1 0 0 -1 1 iceoverlay/res_x\n";
    buf += "ANIM_trans 0 -1 0 0 1 0 -1 1 iceoverlay/res_y\n";
    buf += "ANIM_trans 0 0 -1 0 0 1 -1 1 iceoverlay/res_z\n";

    for (const RingGroup& rg : rgroups) {
        const bool moving = rg.anim > 0 && mesh.anims;
        if (moving) {
            buf += "ANIM_begin\n";
            for (const AnimOp& op : mesh.anims->chains[static_cast<size_t>(rg.anim)].ops) {
                if (op.dref < 0) {
                    const AnimKey ak = op.keys.front();
                    if (op.rotate) {
                        appendf("ANIM_rotate %.5f %.5f %.5f %.5f %.5f 0 0 none\n",
                                op.axis.x, op.axis.y, op.axis.z, ak.a, ak.a);
                    } else {
                        appendf("ANIM_trans %.5f %.5f %.5f %.5f %.5f %.5f 0 0 none\n",
                                ak.t.x, ak.t.y, ak.t.z, ak.t.x, ak.t.y, ak.t.z);
                    }
                    continue;
                }
                const std::string pname = anim_proxy_name(op.dref);
                if (op.rotate) {
                    appendf("ANIM_rotate_begin %.5f %.5f %.5f %s\n",
                            op.axis.x, op.axis.y, op.axis.z, pname.c_str());
                } else {
                    appendf("ANIM_trans_begin %s\n", pname.c_str());
                }
                for (const AnimKey& ak : op.keys) {
                    if (op.rotate) {
                        appendf("ANIM_rotate_key %.5f %.5f\n", ak.v, ak.a);
                    } else {
                        appendf("ANIM_trans_key %.5f %.5f %.5f %.5f\n", ak.v, ak.t.x, ak.t.y, ak.t.z);
                    }
                }
                if (op.loop != 0.0f) appendf("ANIM_keyframe_loop %.5f\n", op.loop);
                buf += op.rotate ? "ANIM_rotate_end\n" : "ANIM_trans_end\n";
            }
        }

        // Emit N stage visibility blocks for this animation group.
        // Stage k draws rings 1..k grouped into 3 disjoint ATTR_no_blend bands (core / mid / fringe).
        for (int k = 1; k <= N; ++k) {
            const float lo = (static_cast<float>(k) - 0.5f) / static_cast<float>(N);
            const float hi = (k == N) ? 1000.0f : (static_cast<float>(k) + 0.5f) / static_cast<float>(N);
            const float f = static_cast<float>(k - 1) / static_cast<float>(N - 1);
            // Leading edges: a high cut-off first shows scattered grains over most of the final
            // footprint, later stages fill them in (rime_le.png has grainy alpha for this).
            const float core_cut = 0.85f + (0.25f - 0.85f) * f;
            // (first ring, last ring, cut-off) - rings are contiguous in the vertex buffer
            struct Band { int lo, hi; float cut; };
            std::vector<Band> bands;
            if (zone == ZoneTex::Frost) {
                for (int r = 1; r <= k; ++r) {
                    const float cut = frost_cutoff(r, k, N);
                    if (!bands.empty() && std::fabs(bands.back().cut - cut) < 0.001f) bands.back().hi = r;
                    else bands.push_back({r, r, cut});
                }
            } else if (zone == ZoneTex::Cap) {
                // Radome: the middle fills in, the outer rings stay speckled even when fully iced,
                // otherwise it reads as a snowball with a drawn outline.
                for (int r = 1; r <= (std::min)(N, k + 4); ++r) {
                    const float depth = static_cast<float>(r) / static_cast<float>(N);
                    const float floor_cut = depth > 0.75f ? 0.80f : depth > 0.55f ? 0.65f : depth > 0.35f ? 0.47f : 0.0f;
                    const float cut = (std::max)(core_cut, floor_cut);
                    if (!bands.empty() && std::fabs(bands.back().cut - cut) < 0.001f) bands.back().hi = r;
                    else bands.push_back({r, r, cut});
                }
            } else {
                const int reach = (std::min)(N, k + 4);
                // core (dense) -> middle -> the two outermost rings (sparsest)
                const int core = (std::min)(reach, (std::max)(2, reach - 4));
                const int mid = (std::max)(core, reach - 2);
                bands.push_back({1, core, core_cut});
                if (mid > core) bands.push_back({core + 1, mid, std::min(core_cut + 0.07f, 0.95f)});
                if (reach > mid) bands.push_back({mid + 1, reach, std::min(core_cut + 0.14f, 0.95f)});
            }

            auto range = [&](const Band& bd) {
                const int s0 = rg.first[static_cast<size_t>(bd.lo)];
                return std::make_pair(s0, rg.first[static_cast<size_t>(bd.hi + 1)] - s0);
            };
            bool any = false;
            for (const Band& bd : bands) any = any || range(bd).second > 0;
            if (!any) continue;

            buf += "ANIM_begin\n";
            appendf("ANIM_hide -1000 %.4f iceoverlay/stage_level\n", lo);
            appendf("ANIM_hide %.4f 1000 iceoverlay/stage_level\n", hi);
            for (const Band& bd : bands) {
                const auto r = range(bd);
                if (r.second > 0) appendf("ATTR_no_blend %.3f\nTRIS %d %d\n", bd.cut, r.first, r.second);
            }
            buf += "ANIM_end\n";
        }

        if (moving) buf += "ANIM_end\n";
    }
    buf += "ANIM_end\n";

    FILE* fp = std::fopen(fname, "wb");
    if (!fp) return false;
    const size_t wrote = std::fwrite(buf.data(), 1, buf.size(), fp);
    const int rc = std::fclose(fp);
    if (wrote != buf.size() || rc != 0) return false;

    out_paths.emplace_back(fname);
    return true;
}

// Compact cylindrical ice detector probe
void build_ice_probe_mesh(const Vec3& base, OutMesh& out) {
    constexpr int kSeg = 12;
    constexpr float kRad = 0.012f, kLen = 0.22f, pi2 = 6.2831853f;
    auto ring = [&](int i, bool top) {
        const float a = pi2 * static_cast<float>(i) / kSeg;
        const float ca = std::cos(a), sa = std::sin(a);
        const float r = top ? kRad * 0.78f : kRad;
        Vertex v;
        v.p = {base.x + ca * r, base.y + (top ? kLen : 0.0f), base.z + sa * r};
        v.n = {ca, 0.0f, sa};
        v.s = static_cast<float>(i) / kSeg;
        v.t = top ? 0.97f : 0.75f;
        return v;
    };
    for (int i = 0; i < kSeg; ++i) {
        out.add_tri(ring(i, false), ring(i + 1, false), ring(i + 1, true));
        out.add_tri(ring(i, false), ring(i + 1, true), ring(i, true));
    }
}

} // namespace

std::string anim_proxy_name(int index) {
    char b[48];
    std::snprintf(b, sizeof(b), "iceoverlay/anim/%03d", index);
    return b;
}

float stage_cutoff(ZoneTex zone, int k, int count) {
    const int N = (std::max)(count, 1);
    const float f = N > 1 ? static_cast<float>(std::clamp(k, 1, N) - 1) / static_cast<float>(N - 1) : 1.0f;
    float first = 0.90f, last = 0.25f;                 // rime: thin line -> full band
    if (zone == ZoneTex::Frost) { first = 0.90f; last = 0.52f; }   // never more than ~48 % coverage
    if (zone == ZoneTex::Glass) { first = 0.90f; last = 0.28f; }
    return first + (last - first) * f;
}

bool DrefCheck::evaluate(const DrefEvalFn& eval) const {
    if (!eval) return false;
    float val = 0.0f;
    if (!eval(name, val)) return false;                // unresolved dataref: keep the geometry
    if (kind == ObjHide) return val > 0.5f;
    const bool in_range = (val >= v1 && val <= v2);
    return (kind == AnimHide) ? in_range : !in_range;
}

bool dref_checks_changed(const std::vector<DrefCheck>& checks, const DrefEvalFn& eval) {
    for (const auto& c : checks)
        if (c.evaluate(eval) != c.hidden) return true;
    return false;
}

BuildStats build_ice_cache(const AcfScanResult& scan,
                           const std::string& cache_dir,
                           const BuildConfig& cfg,
                           const std::string& textures_rel_prefix,
                           const DrefEvalFn& dref_eval,
                           const AircraftProfile* profile) {
    BuildStats stats;
    const Vec3 cg{scan.cg_x_m, scan.cg_y_m, scan.cg_z_m};
    const int stages = std::clamp(cfg.stage_count, 1, 32);

    auto basename_of = [](const std::string& path) {
        size_t pos = path.find_last_of("/\\");
        return (pos == std::string::npos) ? path : path.substr(pos + 1);
    };
    auto is_attached_hidden = [&](const AttachedObj& att) -> bool {
        if (att.hide_dataref.empty()) return false;
        DrefCheck chk;
        chk.name = att.hide_dataref;
        chk.kind = DrefCheck::ObjHide;
        chk.hidden = chk.evaluate(dref_eval);
        add_check(&stats.dref_checks, chk);
        return chk.hidden;
    };

    const std::string report_path = cache_dir + "/" + scan.aircraft_id + ".report.txt";
    std::ofstream rep(report_path);
    if (rep.is_open()) {
        rep << "IceOverlay v2.6.12 Aircraft Report (" << stages << " cutoff stages, shared textures)\n";
        rep << "aircraft_id=" << scan.aircraft_id << "\n";
        rep << "cg_m=(" << scan.cg_x_m << ", " << scan.cg_y_m << ", " << scan.cg_z_m << ")\n";
        rep << "profiles=";
        if (profile && !profile->applied_files.empty()) {
            for (size_t i = 0; i < profile->applied_files.size(); ++i) rep << (i ? ", " : "") << profile->applied_files[i];
        } else {
            rep << "(auto defaults)";
        }
        rep << "\n\n";
        stats.report_path = report_path;
    }
    auto log_obj = [&](const char* kind, const AttachedObj& att, const char* verdict,
                       size_t tris, const std::set<std::string>& drefs) {
        if (!rep.is_open()) return;
        rep << "[" << kind << "] " << basename_of(att.abs_path) << " | " << verdict << " | tris=" << tris;
        if (!att.hide_dataref.empty()) rep << " | hide_dref=" << att.hide_dataref;
        rep << "\n";
        if (!drefs.empty()) {
            rep << "    anim_drefs:";
            int count = 0;
            for (const auto& d : drefs) {
                if (count++ >= 18) { rep << " ..."; break; }
                rep << " " << d;
            }
            rep << "\n";
        }
    };

    AnimTable anim_table;
    AnimTable* anims = cfg.animate_moving_parts ? &anim_table : nullptr;
    auto collect = [&](const std::vector<AttachedObj>& list, const char* kind, bool skip_anim,
                       std::vector<Tri>& tris, int& src_count) {
        for (const auto& att : list) {
            std::set<std::string> drefs;
            if (profile && !profile->allows_obj(att.abs_path)) {
                ++stats.excluded_src_objs;
                log_obj(kind, att, "EXCLUDED_PROFILE", 0, drefs);
                continue;
            }
            if (is_attached_hidden(att)) {
                ++stats.hidden_src_objs;
                log_obj(kind, att, "HIDDEN_DREF", 0, drefs);
                continue;
            }
            size_t added = 0;
            if (parse_obj8_file(att, cg, skip_anim, dref_eval, tris, &drefs, &added, &stats.dref_checks, anims)) {
                ++src_count;
                log_obj(kind, att, "INCLUDED", added, drefs);
                if (rep.is_open() && std::string(kind) == "GLASS") {
                    rep << "glass_obj=" << basename_of(att.abs_path) << " src_tris=" << added << "\n";
                }
            } else {
                log_obj(kind, att, "MISSING_OR_INVALID", 0, drefs);
            }
        }
    };

    std::vector<Tri> ext_tris, glass_tris;
    collect(scan.exterior_objs, "EXT", cfg.skip_animated_sub, ext_tris, stats.exterior_src_objs);
    if (cfg.enable_glass_ice)
        collect(scan.glass_objs, "GLASS", false, glass_tris, stats.glass_src_objs);

    const std::string tex = textures_rel_prefix + "/";
    const std::string id = scan.aircraft_id;
    auto emit = [&](const OutMesh& m, const char* suffix, const char* png, const char* nml,
                    ZoneTex zone, std::vector<std::string>& paths) {
        if (m.empty()) return;
        const bool ok = (zone == ZoneTex::Glass)
            ? write_stages(cache_dir, id + suffix, tex + png, tex + nml, m, zone, stages, paths)
            : write_ring_stages(cache_dir, id + suffix, tex + png, tex + nml, m, zone,
                                // frost covers most of the skin: fewer rings keep the OBJ small
                                zone == ZoneTex::Frost ? (std::min)(stages, 8) : stages, paths);
        if (ok) stats.ok = true;
    };

    if (!ext_tris.empty()) {
        float xmin = 1e30f, xmax = -1e30f, zmin = 1e30f, zmax = -1e30f;
        for (const Tri& t : ext_tris)
            for (const Vertex& v : t.v) {
                xmin = (std::min)(xmin, v.p.x); xmax = (std::max)(xmax, v.p.x);
                zmin = (std::min)(zmin, v.p.z); zmax = (std::max)(zmax, v.p.z);
            }
        stats.span_m = xmax - xmin;
        stats.length_m = zmax - zmin;

        const MeshField mf = build_mesh_field(ext_tris, cfg.smooth_iters);

        // 1) In-flight rime on leading edges, split into wings / engines / unheated (nose+tail)
        float ymin = 1e30f, ymax = -1e30f;
        for (const Tri& t : ext_tris)
            for (const Vertex& v : t.v) {
                ymin = (std::min)(ymin, v.p.y); ymax = (std::max)(ymax, v.p.y);
            }
        AircraftBounds bounds;
        bounds.xmin = xmin;
        bounds.xmax = xmax;
        bounds.span_m = stats.span_m;
        bounds.length_m = stats.length_m;
        bounds.y_mid = 0.5f * (ymin + ymax);
        bounds.zmin = zmin;
        bounds.zmax = zmax;
        bounds.ymin = ymin;
        bounds.ymax = ymax;
        estimate_fuselage(ext_tris, bounds);
        const float chord = estimate_wing_chord(ext_tris, bounds);
        const float k_size = cfg.ice_scale > 0.0f ? std::clamp(cfg.ice_scale, 0.3f, 2.5f)
                                                  : size_scale_from_chord(chord);
        bounds.size_scale = k_size;
        stats.size_scale = k_size;
        stats.fuselage_half_width_m = bounds.fus_hw;
        // Grain follows the size too. min/max, not a product: an auto-fitted profile already
        // carries a smaller tile_scale for small aircraft.
        const float le_tile = k_size < 1.0f ? (std::min)(cfg.tile_scale_m, k_size)
                            : k_size > 1.0f ? (std::max)(cfg.tile_scale_m, k_size)
                                            : cfg.tile_scale_m;
        if (rep.is_open())
            rep << "size: wing_chord=" << chord << " m, ice_scale=" << k_size
                << (cfg.ice_scale > 0.0f ? " (profile)" : " (auto)")
                << ", fuselage_half_width=" << bounds.fus_hw << " m, fuselage_axis_y=" << bounds.fus_axis_y << "\n";

        std::vector<Vec3> wpos(mf.num_weld, {0, 0, 0});
        std::vector<int> wcnt(mf.num_weld, 0);
        for (size_t ti = 0; ti < ext_tris.size(); ++ti) {
            for (int k = 0; k < 3; ++k) {
                const int wi = mf.tri_wid[ti * 3 + static_cast<size_t>(k)];
                wpos[static_cast<size_t>(wi)] = add(wpos[static_cast<size_t>(wi)], ext_tris[ti].v[k].p);
                wcnt[static_cast<size_t>(wi)]++;
            }
        }
        for (size_t i = 0; i < mf.num_weld; ++i)
            if (wcnt[i] > 0) wpos[i] = mul(wpos[i], 1.0f / static_cast<float>(wcnt[i]));

        std::vector<float> field(mf.num_weld, 0.0f);
        for (size_t i = 0; i < mf.num_weld; ++i)
            field[i] = rime_field_at(wpos[i], mf.avg_n[i], mf.kappa[i], bounds, cfg);
        const float small = (std::min)(k_size, 1.0f);
        std::vector<char> keep = select_coherent_tris(ext_tris, mf, field, cfg.min_island_area_m2 * small * small,
                                                      stats.pruned_ext_tris);
        std::vector<InletLip> lips;
        for (size_t i = 0; i < cfg.engines.size(); ++i) {
            lips.push_back(locate_inlet_lip(cfg.engines[i], wpos));
            const InletLip& l = lips.back();
            if (rep.is_open())
                rep << "engine_lip[" << i << "]: " << (l.detected ? "located in mesh" : "NOT FOUND, using profile values")
                    << " centre=(" << l.x << ", " << l.y << ") z=" << l.z << " radius=" << l.radius
                    << " (profile z=" << l.profile_z << ")\n";
        }
        const LeUvData le_uv = compute_le_uv_field(ext_tris, mf, wpos, lips, le_tile, 6.0f);

        OutMesh rime_wings, rime_engine_l, rime_engine_r, rime_nose, rime_unheated;
        rime_wings.anims = rime_engine_l.anims = rime_engine_r.anims = rime_nose.anims = rime_unheated.anims = anims;
        const float inv_tile = 1.0f / (std::max)(le_tile, 0.2f);
        size_t horn_tris = 0;
        size_t fan_excluded = 0;
        const float kLeLen = 0.38f * k_size;         // metres covered by rime_le.png (V = 0..1)
        const float kLipLen = 0.24f * k_size;        // narrower on the engine inlet lip
        constexpr float kVMin = 0.004f, kVMax = 0.996f; // keep bilinear filtering off the wrap seam
        const float cap_len = nose_cap_length(bounds);
        float tip_y = 0.0f;
        {
            float tip_z = 1e30f;
            for (const Vec3& p : wpos)
                if (std::fabs(p.x) < 0.6f && p.z < tip_z) { tip_z = p.z; tip_y = p.y; }
        }
        for (size_t ti = 0; ti < ext_tris.size(); ++ti) {
            if (!keep[ti]) continue;
            const SrcTri s = make_src(ext_tris[ti], mf, ti);
            const Vec3 cen = mul(add(add(s.p[0], s.p[1]), s.p[2]), 1.0f / 3.0f);
            if (in_fan_disk(cen, lips)) {
                ++fan_excluded;
                continue;
            }
            const Vec3 cn  = normalize(add(add(s.n[0], s.n[1]), s.n[2]));
            const int eng_idx = find_inlet_engine(s.p, lips);
            // The rest of the nacelle front gets no leading-edge ice.
            if (eng_idx < 0 && near_inlet_front(cen, lips)) continue;
            if (eng_idx < 0 && is_belly(cen, bounds)) continue;
            const ExtZone z = eng_idx >= 0 ? ExtZone::Engines : classify_rime_zone(cen, cn, bounds);
            OutMesh* dst = (z == ExtZone::Wings) ? &rime_wings :
                           (z == ExtZone::Engines) ? ((cen.x < 0.0f) ? &rime_engine_l : &rime_engine_r) :
                           (z == ExtZone::Nose) ? &rime_nose : &rime_unheated;
            dst->cur_anim = ext_tris[ti].anim;
            const int wid[3] = {
                mf.tri_wid[ti * 3 + 0],
                mf.tri_wid[ti * 3 + 1],
                mf.tri_wid[ti * 3 + 2]
            };
            const bool is_nose = (z == ExtZone::Nose);
            const bool tri_has_le = le_uv.valid[static_cast<size_t>(wid[0])] &&
                                    le_uv.valid[static_cast<size_t>(wid[1])] &&
                                    le_uv.valid[static_cast<size_t>(wid[2])];
            // No leading-edge coordinate means no ice: never fall back to world-space UVs on
            // rime_le.png (its V axis is not tileable and produced torn strips).
            if (!is_nose && eng_idx < 0 && !tri_has_le) continue;

            // The nose cap and the lip are distance fields, so flat triangles need splitting by size
            // there, otherwise a big one can miss the ice completely.
            int nsub = band_subdivisions(s, cfg.edge_target_m * k_size);
            bool by_size = eng_idx >= 0;
            if (is_nose) {
                const Vec3 tip{0.0f, tip_y, bounds.zmin};
                const Vec3 lo{(std::min)({s.p[0].x, s.p[1].x, s.p[2].x}), (std::min)({s.p[0].y, s.p[1].y, s.p[2].y}),
                              (std::min)({s.p[0].z, s.p[1].z, s.p[2].z})};
                const Vec3 hi{(std::max)({s.p[0].x, s.p[1].x, s.p[2].x}), (std::max)({s.p[0].y, s.p[1].y, s.p[2].y}),
                              (std::max)({s.p[0].z, s.p[1].z, s.p[2].z})};
                const Vec3 near_p{std::clamp(tip.x, lo.x, hi.x), std::clamp(tip.y, lo.y, hi.y),
                                  std::clamp(tip.z, lo.z, hi.z)};
                const Vec3 d = sub(near_p, tip);
                by_size = dot(d, d) < cap_len * cap_len;
            }
            float longest_src = 0.0f;
            for (int k = 0; k < 3; ++k) {
                const Vec3 e = sub(s.p[(k + 1) % 3], s.p[k]);
                longest_src = (std::max)(longest_src, std::sqrt(dot(e, e)));
            }
            if (by_size) {
                nsub = (std::max)(nsub, std::clamp(static_cast<int>(std::ceil(longest_src / (0.08f * k_size))), 1, 10));
            } else if (!is_nose && (std::min)({le_uv.t[static_cast<size_t>(wid[0])], le_uv.t[static_cast<size_t>(wid[1])],
                                              le_uv.t[static_cast<size_t>(wid[2])]}) < 0.25f * k_size) {
                nsub = (std::max)(nsub, std::clamp(static_cast<int>(std::ceil(longest_src / (0.16f * k_size))), 1, 7));
            }

            subdivide(nsub, [&](const Vec3& wa, const Vec3& wb, const Vec3& wc) {
                const Vec3 w[3] = {wa, wb, wc};
                float u[3];
                Vertex v[3];
                float kv[3] = {0.0f, 0.0f, 0.0f};
                for (int k = 0; k < 3; ++k) {
                    const Vec3 pk = lerp3(s.p[0], s.p[1], s.p[2], w[k].x, w[k].y, w[k].z);
                    const Vec3 nk = normalize(lerp3(s.n[0], s.n[1], s.n[2], w[k].x, w[k].y, w[k].z));
                    kv[k] = s.kappa[0] * w[k].x + s.kappa[1] * w[k].y + s.kappa[2] * w[k].z;
                    u[k] = rime_field_at(pk, nk, kv[k], bounds, cfg);
                    v[k].n = nk;
                    v[k].p = add(pk, mul(nk, cfg.base_offset_m + (is_nose ? 0.004f : 0.0f)));
                    v[k].u = std::clamp(u[k], 0.0f, 1.0f);
                    if (is_nose) {
                        // Front-on projection of a tiling grain; wrapping the strip around the tip drew spokes.
                        // The ragged outline comes from the field itself, broken up by 3D noise.
                        const float dy = pk.y - tip_y, dz = pk.z - bounds.zmin;
                        v[k].s = pk.x / (0.9f * k_size);
                        v[k].t = dy / (0.9f * k_size);
                        const float reach = std::sqrt(pk.x * pk.x + dy * dy + dz * dz) / cap_len *
                                            (1.0f + 0.40f * fbm3(mul(pk, 2.2f / k_size)) +
                                             0.30f * fbm3(mul(pk, 7.0f / k_size)));
                        u[k] *= 1.0f - smoothstep(0.55f, 1.10f, reach);
                        v[k].u = std::clamp(u[k], 0.0f, 1.0f);
                        continue;
                    }
                    float t_m = 0.0f, sc = 1.0f, round = 1.0f;
                    if (eng_idx >= 0) {
                        fill_ring_cowl_uv(lips[static_cast<size_t>(eng_idx)], pk, le_tile,
                                          v[k].s, t_m, sc);
                        // Grows evenly outwards from the lip, whatever the normals do.
                        u[k] = 1.0f - t_m / (0.20f * k_size);
                        v[k].u = std::clamp(u[k], 0.0f, 1.0f);
                    } else {
                        auto mix = [&](const std::vector<float>& a) {
                            return w[k].x * a[static_cast<size_t>(wid[0])] +
                                   w[k].y * a[static_cast<size_t>(wid[1])] +
                                   w[k].z * a[static_cast<size_t>(wid[2])];
                        };
                        v[k].s = mix(le_uv.s);
                        t_m = mix(le_uv.t);
                        sc = std::clamp(mix(le_uv.scale), 0.4f, 1.4f);
                        round = smoothstep(1.2f, 2.5f, kv[k]);
                        // The wz field alone stops a few cm behind the crest and cuts a smooth edge.
                        // Let the distance from the crest carry the ice on to the feathered edge.
                        const float aft = (1.0f - t_m / (0.37f * k_size)) * smoothstep(0.0f, 0.22f, -nk.z);
                        u[k] = (std::max)(u[k], aft);
                        v[k].u = std::clamp(u[k], 0.0f, 1.0f);
                    }
                    // Position noise makes the aft edge irregular without repeating every tile.
                    v[k].t = t_m / (eng_idx >= 0 ? kLipLen : kLeLen) * (1.0f + 0.22f * fbm3(mul(pk, 3.3f / k_size)) + 0.16f * fbm3(mul(pk, 11.0f / k_size)));
                    // Streamlined profile: thickest on the stagnation line, fading to the shell aft,
                    // with uneven growths along it.
                    const float a = 1.0f - std::clamp(t_m / (0.14f * k_size * sc), 0.0f, 1.0f);
                    const float lumps = 1.0f + 0.55f * noise3(mul(pk, 9.0f));
                    v[k].p = add(v[k].p, mul(nk, (eng_idx >= 0 ? 0.007f : 0.012f) * k_size * sc * round * lumps * a * a));
                }
                if ((std::max)({u[0], u[1], u[2]}) < kRingMin) return;

                // Seam handling for the periodic s coordinate.
                if (eng_idx >= 0) {
                    const float circum = 6.28318530718f * (std::max)(lips[static_cast<size_t>(eng_idx)].radius, 0.1f);
                    const float period = static_cast<float>((std::max)(1, static_cast<int>(std::lround(circum / (std::max)(le_tile, 0.2f)))));
                    const float smax = (std::max)({v[0].s, v[1].s, v[2].s});
                    for (int k = 0; k < 3; ++k)
                        if (smax - v[k].s > 0.5f * period) v[k].s += period;
                } else if (!is_nose) {
                    // Vertices fed by different crest segments carry unrelated s: avoid squashed stripes.
                    float longest = 0.0f;
                    for (int k = 0; k < 3; ++k) {
                        const Vec3 d = sub(v[(k + 1) % 3].p, v[k].p);
                        longest = (std::max)(longest, std::sqrt(dot(d, d)));
                    }
                    const float smin = (std::min)({v[0].s, v[1].s, v[2].s});
                    const float smax = (std::max)({v[0].s, v[1].s, v[2].s});
                    if (smax - smin > 1.5f * longest * inv_tile + 0.05f)
                        for (int k = 0; k < 3; ++k) v[k].s = v[k].p.x * inv_tile;
                }

                // rime_cap.png tiles both ways: no strip to clip against.
                if (is_nose) {
                    dst->add_tri(v[0], v[1], v[2]);
                    return;
                }

                // Clip at the aft end of the texture, so long triangles keep a band of correct width.
                Vertex poly[4];
                int np = 0;
                for (int k = 0; k < 3; ++k) {
                    const Vertex& a = v[k];
                    const Vertex& c = v[(k + 1) % 3];
                    const float vmax = kVMax;
                    const bool ain = a.t <= vmax, cin = c.t <= vmax;
                    if (ain) poly[np++] = a;
                    if (ain != cin) poly[np++] = lerp_vertex(a, c, (vmax - a.t) / (c.t - a.t));
                }
                for (int k = 0; k < np; ++k) poly[k].t = std::clamp(poly[k].t, kVMin, kVMax);
                for (int k = 1; k + 1 < np; ++k) {
                    dst->add_tri(poly[0], poly[k], poly[k + 1]);
                    if ((std::min)({poly[0].t, poly[k].t, poly[k + 1].t}) < 0.40f) ++horn_tris;
                }
            });
        }
        stats.wings_tris        = rime_wings.tris();
        stats.engines_tris      = rime_engine_l.tris() + rime_engine_r.tris();
        stats.nose_tris         = rime_nose.tris();
        stats.unheated_tris     = rime_unheated.tris();
        stats.horn_tris         = horn_tris;
        stats.fan_disk_excluded = fan_excluded;
        stats.exterior_tris     = stats.wings_tris + stats.engines_tris + stats.nose_tris + stats.unheated_tris;
        emit(rime_wings,    "_wings",    "rime_le.png", "rime_le_NML.png", ZoneTex::Rime, stats.wings_stage_paths);
        emit(rime_engine_l, "_engine_l", "rime_le.png", "rime_le_NML.png", ZoneTex::Rime, stats.engine_l_stage_paths);
        emit(rime_engine_r, "_engine_r", "rime_le.png", "rime_le_NML.png", ZoneTex::Rime, stats.engine_r_stage_paths);
        stats.engines_stage_paths = !stats.engine_l_stage_paths.empty()
            ? stats.engine_l_stage_paths : stats.engine_r_stage_paths;
        emit(rime_nose,     "_nose",     "rime_cap.png", "rime_le_NML.png",   ZoneTex::Cap, stats.nose_stage_paths);
        emit(rime_unheated, "_unheated", "rime_le.png", "rime_le_NML.png",    ZoneTex::Rime, stats.unheated_stage_paths);
        if (!stats.wings_stage_paths.empty()) stats.exterior_stage_paths = stats.wings_stage_paths;
        else if (!stats.nose_stage_paths.empty()) stats.exterior_stage_paths = stats.nose_stage_paths;
        else if (!stats.unheated_stage_paths.empty()) stats.exterior_stage_paths = stats.unheated_stage_paths;
        else stats.exterior_stage_paths = stats.engines_stage_paths;

        // 2) Parked frost wrapping gracefully over upper surfaces with organic 3D fBm edge breakup
        std::vector<float> gfield(mf.num_weld, 0.0f);
        for (size_t i = 0; i < mf.num_weld; ++i) gfield[i] = ground_field(wpos[i], mf.avg_n[i], cfg);
        std::vector<char> gkeep = select_coherent_tris(ext_tris, mf, gfield, cfg.min_island_area_m2,
                                                       stats.pruned_gnd_tris);
        OutMesh ground_mesh;
        ground_mesh.anims = anims;
        const float inv_gnd = 1.0f / (std::max)(cfg.ground_tile_scale_m, 1.0f);
        const float goff = cfg.base_offset_m * 0.85f;
        for (size_t ti = 0; ti < ext_tris.size(); ++ti) {
            if (!gkeep[ti]) continue;
            const SrcTri s = make_src(ext_tris[ti], mf, ti);
            const Vec3 gc = mul(add(add(s.p[0], s.p[1]), s.p[2]), 1.0f / 3.0f);
            const Vec3 gn = normalize(add(add(s.n[0], s.n[1]), s.n[2]));
            if (in_fan_disk(gc, lips) || in_inlet_duct(gc, gn, lips)) continue;
            ground_mesh.cur_anim = ext_tris[ti].anim;
            const Vec3 fn = cross(sub(s.p[1], s.p[0]), sub(s.p[2], s.p[0]));
            const int dom = dominant_axis(fn);
            const float u0a = ground_field(s.p[0], s.n[0], cfg);
            const float u0b = ground_field(s.p[1], s.n[1], cfg);
            const float u0c = ground_field(s.p[2], s.n[2], cfg);
            if ((std::max)({u0a, u0b, u0c}) <= 0.0f) continue;   // undersides
            // Split by size (not curvature): big flat wing panels would otherwise turn the frost
            // patches into triangles.
            float longest_g = 0.0f;
            for (int k = 0; k < 3; ++k) {
                const Vec3 e = sub(s.p[(k + 1) % 3], s.p[k]);
                longest_g = (std::max)(longest_g, std::sqrt(dot(e, e)));
            }
            const int nsub_g = std::clamp(static_cast<int>(std::ceil(longest_g / (cfg.edge_target_m * 3.0f))), 1, 5);
            subdivide(nsub_g, [&](const Vec3& wa, const Vec3& wb, const Vec3& wc) {
                const Vec3 w[3] = {wa, wb, wc};
                float u[3];
                for (int k = 0; k < 3; ++k) {
                    const Vec3 pk = lerp3(s.p[0], s.p[1], s.p[2], w[k].x, w[k].y, w[k].z);
                    const Vec3 nk = normalize(lerp3(s.n[0], s.n[1], s.n[2], w[k].x, w[k].y, w[k].z));
                    u[k] = ground_field(pk, nk, cfg);
                }
                if ((std::max)({u[0], u[1], u[2]}) < kRingMin) return;
                ground_mesh.add_tri(triplanar_vertex(s, w[0], u[0], dom, inv_gnd, goff),
                                    triplanar_vertex(s, w[1], u[1], dom, inv_gnd, goff),
                                    triplanar_vertex(s, w[2], u[2], dom, inv_gnd, goff));
            });
        }
        stats.ground_frost_tris = ground_mesh.tris();
        emit(ground_mesh, "_ground", "frost.png", "frost_NML.png", ZoneTex::Frost, stats.ground_stage_paths);
        stats.ground_edge_stage_paths.clear();
    }

    if (!glass_tris.empty()) {
        // The cockpit is the foremost few metres of the aircraft.
        float nose = 1e30f;
        for (const auto* list : {&ext_tris, &glass_tris})
            for (const Tri& t : *list)
                for (const Vertex& v : t.v) nose = (std::min)(nose, v.p.z);
        const float cockpit_z = nose + (std::max)(5.0f, 0.13f * stats.length_m);
        OutMesh cabin, cockpit;
        cabin.anims = cockpit.anims = anims;
        size_t glass_rejected = 0;
        build_glass_mesh(glass_tris, winding_sign(ext_tris), cfg, cockpit_z, cabin, cockpit, glass_rejected);
        if (rep.is_open()) rep << "glass_panes_rejected=" << glass_rejected << " (too large or broken to be a window)\n";
        stats.glass_tris = cabin.tris() + cockpit.tris();
        emit(cabin, "_glass", "glass.png", "glass_NML.png", ZoneTex::Glass, stats.glass_stage_paths);
        emit(cockpit, "_cockpit", "glass.png", "glass_NML.png", ZoneTex::Glass, stats.cockpit_stage_paths);
    }

    stats.anim_drefs = anim_table.drefs;
    if (rep.is_open() && !stats.anim_drefs.empty()) {
        rep << "\nMoving parts follow " << stats.anim_drefs.size() << " datarefs:";
        for (const auto& d : stats.anim_drefs) rep << ' ' << d;
        rep << '\n';
    }

    if (cfg.enable_probe) {
        OutMesh probe;
        build_ice_probe_mesh(cfg.probe_pos_m, probe);
        stats.probe_tris = probe.tris();
        emit(probe, "_probe", "rime.png", "rime_NML.png", ZoneTex::Rime, stats.probe_stage_paths);
    }

    if (rep.is_open()) {
        rep << "\nSummary: rime_tris=" << stats.exterior_tris << " [W=" << stats.wings_tris << " E=" << stats.engines_tris << " N=" << stats.nose_tris << " U=" << stats.unheated_tris << " horns=" << stats.horn_tris << " fan_excl=" << stats.fan_disk_excluded << "] (pruned=" << stats.pruned_ext_tris << ")"
            << " ground_tris=" << stats.ground_frost_tris << " (pruned=" << stats.pruned_gnd_tris << ")"
            << " glass_tris=" << stats.glass_tris << " probe_tris=" << stats.probe_tris
            << " hidden=" << stats.hidden_src_objs << " excluded_profile=" << stats.excluded_src_objs
            << " span_m=" << stats.span_m << " length_m=" << stats.length_m << "\n";
    }
    if (!stats.ok) stats.error = "No matching exterior or glass OBJ8 meshes found for aircraft.";
    return stats;
}


LeUvMetrics eval_leading_edge_uv_for_tests(float sweep_deg, float chord_m, float span_m, float tile_scale_m) {
    constexpr int n_span = 16;
    constexpr int n_chord = 8;
    const float sweep_rad = sweep_deg * 3.14159265f / 180.0f;
    const float tan_s = std::tan(sweep_rad);

    std::vector<Tri> tris;
    auto mk_vert = [&](int si, int ci) {
        const float y_span = (static_cast<float>(si) / static_cast<float>(n_span)) * span_m;
        const float t_chord = (static_cast<float>(ci) / static_cast<float>(n_chord)) * chord_m;
        const float z_le = y_span * tan_s;
        Vertex v;
        v.p = {2.0f + y_span, 0.0f, z_le + t_chord};
        // Normal on sharp leading edge tilted by sweep angle
        const float n_z = -std::cos(sweep_rad) * (ci == 0 ? 1.0f : 0.15f);
        const float n_x = std::sin(sweep_rad) * (ci == 0 ? 1.0f : 0.15f);
        const float n_y = (ci == 0) ? 0.0f : 0.988f;
        v.n = normalize({n_x, n_y, n_z});
        return v;
    };
    for (int si = 0; si < n_span; ++si) {
        for (int ci = 0; ci < n_chord; ++ci) {
            Vertex a = mk_vert(si, ci);
            Vertex b = mk_vert(si + 1, ci);
            Vertex c = mk_vert(si + 1, ci + 1);
            Vertex d = mk_vert(si, ci + 1);
            Tri t1; t1.v[0] = a; t1.v[1] = b; t1.v[2] = c; t1.area = tri_area(a.p, b.p, c.p);
            Tri t2; t2.v[0] = a; t2.v[1] = c; t2.v[2] = d; t2.area = tri_area(a.p, c.p, d.p);
            tris.push_back(t1);
            tris.push_back(t2);
        }
    }

    const MeshField mf = build_mesh_field(tris, 2);
    std::vector<Vec3> wpos(mf.num_weld, {0, 0, 0});
    std::vector<int> wcnt(mf.num_weld, 0);
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        for (int k = 0; k < 3; ++k) {
            const int wi = mf.tri_wid[ti * 3 + static_cast<size_t>(k)];
            wpos[static_cast<size_t>(wi)] = add(wpos[static_cast<size_t>(wi)], tris[ti].v[k].p);
            wcnt[static_cast<size_t>(wi)]++;
        }
    }
    for (size_t i = 0; i < mf.num_weld; ++i)
        if (wcnt[i] > 0) wpos[i] = mul(wpos[i], 1.0f / static_cast<float>(wcnt[i]));

    const LeUvData uv = compute_le_uv_field(tris, mf, wpos, {}, tile_scale_m, 0.60f);
    LeUvMetrics m;
    for (size_t i = 0; i < mf.num_weld; ++i) {
        if (uv.valid[i]) ++m.le_vertices_covered;
    }
    // Check stretch ratio along leading edge crest edges (distance in meters vs ds * tile_scale)
    float max_ratio = 1.0f;
    for (size_t i = 0; i < mf.num_weld; ++i) {
        if (!uv.valid[i] || uv.t[i] > 0.01f) continue;
        for (int nb : mf.adj[i]) {
            const size_t j = static_cast<size_t>(nb);
            if (!uv.valid[j] || uv.t[j] > 0.01f) continue;
            const Vec3 dp = sub(wpos[j], wpos[i]);
            const float geom_len = std::sqrt(dot(dp, dp));
            const float uv_len = std::fabs(uv.s[j] - uv.s[i]) * tile_scale_m;
            if (geom_len > 0.05f && uv_len > 0.02f) {
                const float ratio = (std::max)(geom_len / uv_len, uv_len / geom_len);
                max_ratio = (std::max)(max_ratio, ratio);
            }
        }
    }
    m.max_uv_stretch = max_ratio;
    return m;
}

LeUvMetrics eval_ring_cowl_uv_for_tests(float radius_m, float depth_m, float tile_scale_m) {
    EngineNacelle e{0.0f, 0.0f, 0.0f, radius_m};
    constexpr int n_seg = 36;
    constexpr float kTwoPi = 6.28318530718f;
    const float circum = kTwoPi * radius_m;
    const float n_tiles = static_cast<float>((std::max)(1, static_cast<int>(std::lround(circum / tile_scale_m))));
    LeUvMetrics m;
    float prev_s = 0.0f;
    for (int i = 0; i <= n_seg; ++i) {
        const float th = -3.14159265f + (kTwoPi * static_cast<float>(i)) / static_cast<float>(n_seg);
        const Vec3 p{radius_m * std::cos(th), radius_m * std::sin(th), depth_m};
        float s = 0.0f, tm = 0.0f, sc = 1.0f;
        InletLip lip;
        lip.x = e.x; lip.y = e.y; lip.z = e.z;
        lip.radius = lip.nacelle_r = e.radius;
        fill_ring_cowl_uv(lip, p, tile_scale_m, s, tm, sc);
        if (i > 0) {
            float ds = std::fabs(s - prev_s);
            if (ds > 0.5f * n_tiles) ds = std::fabs(ds - n_tiles); // unwrap integer tile seam
            m.max_s_jump_non_integer = (std::max)(m.max_s_jump_non_integer, ds);
        }
        prev_s = s;
        ++m.le_vertices_covered;
    }
    m.max_uv_stretch = 1.0f;
    return m;
}

} // namespace ice
