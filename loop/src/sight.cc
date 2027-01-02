// sight.cc: the chair sees the drawn world through its own chain: views as the network would give them (meteor::NetView, drawn: sim_truth), then the
// product's ground map and tracks. Their errors are drawn, too (errors.hh): no result with them is evidence of seeing.
#include "stages.hh"

#if __has_include("ground/ground_map.hh") && __has_include("meteor/net_out.hh") && !defined(NO_GROUND)
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <deque>

#include "ground/ground_map.hh"
#include "ground/pose_history.hh"
#include "errors.hh"
#include "meteor/net_out.hh"
#if __has_include("tracks/tracker.hh") && !defined(NO_TRACKS)
#include "tracks/tracker.hh"
#define WITH_TRACKS
#endif

namespace chairloop {

std::unique_ptr<Perception> make_truth(const Delays&, uint64_t seed);

namespace {

// GroundMap::vouch is not in every version
template <class T> auto vouch(T& g, const chair::PoseAt& p, uint64_t t, const chair::Tracks* people, int) -> decltype(int(g.vouch(p, t, people))) {
    typename T::Left left;
    const int n = g.vouch(p, t, people, &left);
    if (std::getenv("LOOP_VOUCH")) std::fprintf(stderr, "left closed: thing %d, drop %d, person %d, lens %d; renewed %d\n", left.thing, left.drop, left.person, left.lens, left.renewed);
    return n;
}
template <class T> auto vouch(T& g, const chair::PoseAt& p, uint64_t t, const chair::Tracks*, long) -> decltype(int(g.vouch(p, t))) { return g.vouch(p, t); }
template <class T> int vouch(T&, const chair::PoseAt&, uint64_t, const chair::Tracks*, ...) { return -2; }
// nor is passed: behind somebody who was seen to walk on, the ground is what it was before
template <class T> auto passed(T& g, const chair::Tracks& t, int) -> decltype(int(g.passed(t))) { return g.passed(t); }
template <class T> int passed(T&, const chair::Tracks&, long) { return 0; }

using chair::Cls;
using chair::Use;
constexpr int kW = meteor::kCellsW, kH = meteor::kCellsH, kNum = kW * kH, kViews = 4;
constexpr double kTall = 1.75, kHalfFov = 50 * chair::kPi / 180;      // m a person
// the lenses, config/geometry/cameras/rig_poses.json of the master
constexpr double kLens[kViews][5] = {{0.425, 0.29, 0.659, 25, -15}, {0.425, -0.29, 0.659, -25, -15}, {-0.005, 0.21, 0.859, 140, -15}, {-0.005, -0.21, 0.859, -140, -15}};

double tall(Cls c) { return c == Cls::wall || c == Cls::door || c == Cls::glass ? 2.5 : c >= Cls::furniture ? 1.0 : 0; }

struct View {
    meteor::NetView n;
    std::array<uint8_t, kNum> cls{}, cls_conf{}, use{}, use_conf{}, dist_conf{};
    std::array<float, kNum> dist{};
};
struct Look { uint64_t t_ns = 0, ready_ns = 0; std::array<View, kViews> v; };

class Sight : public Perception {
public:
    Sight(const Names& who, const Delays& d, Errors::Profile errors, const Figures& figures, uint64_t seed) : map_(who.map == "product"), tracks_(who.tracks == "product"), d_(d), errors_(errors, seed, figures), truth_(make_truth(d, seed)) {
        for (int k = 0; k < kViews; ++k) {
            meteor::NetView& n = geo_[size_t(k)];
            const double r = chair::kPi / 180;
            n.view = uint32_t(k), n.camera = uint8_t(k), n.cam_x = float(kLens[k][0]), n.cam_y = float(kLens[k][1]), n.cam_z = float(kLens[k][2]), n.yaw = float(kLens[k][3] * r), n.pitch = float(kLens[k][4] * r);
            n.fx = n.fy = float(kW / 2.0 / std::tan(kHalfFov)), n.cx = kW / 2.f, n.cy = kH / 2.f, n.w = kW, n.h = kH, n.sim_truth = true;
            for (int i = 0; i < kNum; ++i) rays_[size_t(k)][size_t(i)] = meteor::ray(n, i % kW + 0.5, i / kW + 0.5);
        }
    }
    void pose(const chair::PoseAt& p) override { poses_.add(p); truth_->pose(p); }
    void look(uint64_t now, const World& w, const chair::PoseAt& p) override {
        if (!map_ || !tracks_) truth_->look(now, w, p);
        line_.emplace_back();
        Look& q = line_.back();
        q.t_ns = now, q.ready_ns = now + uint64_t(d_.look * 1e6);
        travel_ += seq_ > 1 ? std::hypot(p.p.x - last_.x, p.p.y - last_.y) : 0, last_ = p.p;
        w.around(p.p.x, p.p.y, 9.5, people_);
        for (int k = 0; k < kViews; ++k) draw(w, p.p, k, now, q.v[size_t(k)]);
        ++seq_;
    }
    void know(uint64_t now, chair::MapView& map, chair::Tracks& tracks) override {
        for (; !line_.empty() && line_.front().ready_ns <= now; line_.pop_front()) {
            Look& q = line_.front();
            meteor::NetView v[kViews];
            for (size_t k = 0; k < kViews; ++k) {
                View& a = q.v[k];
                a.n.cls = a.cls.data(), a.n.cls_conf = a.cls_conf.data(), a.n.use = a.use.data(), a.n.use_conf = a.use_conf.data(), a.n.dist_m = a.dist.data(), a.n.dist_conf = a.dist_conf.data();
                v[k] = a.n;
                if (map_) ground_.add(v[k], poses_);
            }
            views_ = q.t_ns;
            if (map_) ground_.settle(now, poses_);
#ifdef WITH_TRACKS
            if (tracks_) tracker_.look(v, kViews, poses_);
            if (map_ && tracks_) passed(ground_, tracker_.at(now), 0);
#endif
        }
        if (!map_ || !tracks_) truth_->know(now, map, tracks);
        if (map_) map = ground_.view();
#ifdef WITH_TRACKS
        if (tracks_) tracks = tracker_.at(now);
#endif
    }

    void starts(uint64_t now, const chair::PoseAt& p) override {
        if (!map_) return;
        const chair::Tracks* people = nullptr;
#ifdef WITH_TRACKS
        chair::Tracks now_here;
        if (tracks_) now_here = tracker_.at(now), people = &now_here;
#endif
        const int n = vouch(ground_, p, now, people, 0);
        if (std::getenv("LOOP_VOUCH")) std::fprintf(stderr, "vouch %.2f: %d cells\n", double(now) * 1e-9 - 100, n);
    }
    uint64_t views_ns() const override { return views_; }

private:
    void draw(const World& w, const chair::Pose2& p, int k, uint64_t now, View& out) {
        out.n = geo_[size_t(k)], out.n.t_ns = now, out.n.seq = seq_;
        const double c = std::cos(p.heading), s = std::sin(p.heading), ox = p.x + out.n.cam_x * c - out.n.cam_y * s, oy = p.y + out.n.cam_x * s + out.n.cam_y * c, oz = out.n.cam_z;
        for (size_t i = 0; i < size_t(kNum); ++i) {
            const meteor::Ray& r = rays_[size_t(k)][i];
            const double flat = std::hypot(r.x, r.y), ux = (r.x * c - r.y * s) / flat, uy = (r.x * s + r.y * c) / flat, up = r.z / flat;
            double far = up < 0 ? oz / -up : 1e9;                // horizontal m to the ground
            Cls cls = Cls::wall;                                 // above everything: far away
            Use use = Use::unknown;
            bool hit = false;
            uint32_t who = 0;
            for (const Person& m : people_) {
                const double dx = m.x - ox, dy = m.y - oy, a = dx * ux + dy * uy, b = dx * uy - dy * ux;
                if (a <= 0 || std::fabs(b) >= m.half) continue;
                const double d = a - std::sqrt(m.half * m.half - b * b), z = oz + up * d;
                if (d > 0 && d < far && z < kTall) far = d, cls = Cls::person, who = m.id + 1, hit = true;
            }
            const double most = std::min(far, 8.2);
            for (double d = 0.1; d < most; d += 0.1) {           // things that stand
                const Place at = w.at(ox + ux * d, oy + uy * d);
                if (tall(at.cls) > 0 && oz + up * d < tall(at.cls)) { far = d - 0.05, cls = at.cls, hit = true; break; }
            }
            if (!hit && far < 1e8) {
                const Place at = w.at(ox + ux * far, oy + uy * far);
                cls = at.cls == Cls::kerb || at.cls == Cls::ramp ? Cls::stairs_or_drop : at.cls, use = at.use;
            }
            const bool low = cls == Cls::stairs_or_drop, near = far < 1e8;
            const double wx = near ? ox + ux * far : 0, wy = near ? oy + uy * far : 0, ex = who ? r.z * 2 : wx, ey = who ? 0 : wy;      // a person's patches lie on the person
            double d = near ? far / flat : 99;
            d *= errors_.stretch(cls, d, who, wx, wy, seq_);
            const Errors::Cell q = near ? errors_.cell(cls, use, low, who, ex, ey, travel_) : Errors::Cell{cls, use, 254};
            out.cls[i] = uint8_t(q.cls), out.use[i] = uint8_t(q.cls == Cls::floor ? q.use : Use::unknown), out.cls_conf[i] = q.cls == Cls::unknown ? 0 : q.sure, out.use_conf[i] = q.cls == Cls::floor ? q.sure : 0;
            out.dist[i] = float(std::clamp(d, double(meteor::kNearM), double(meteor::kFarM))), out.dist_conf[i] = 200;
        }
    }
    bool map_, tracks_;
    Delays d_;
    Errors errors_;
    double travel_ = 0;
    chair::Pose2 last_;
    std::unique_ptr<Perception> truth_;
    std::array<meteor::NetView, kViews> geo_{};
    std::array<std::array<meteor::Ray, kNum>, kViews> rays_{};
    std::deque<Look> line_;
    std::vector<Person> people_;
    uint32_t seq_ = 1;
    uint64_t views_ = 0;
    ground::PoseHistory poses_;
    ground::GroundMap ground_;
#ifdef WITH_TRACKS
    tracks::Tracker tracker_;
#endif
};

}  // namespace

std::unique_ptr<Perception> make_sight(const Names& who, const Delays& d, uint64_t seed) {
#ifndef WITH_TRACKS
    if (who.tracks == "product") return nullptr;
#endif
    Errors::Profile p;
    Figures f;
    if (!Errors::named(who.errors, p) || (!who.figures.empty() && !f.read(who.figures))) return nullptr;
    return std::make_unique<Sight>(who, d, p, f, seed);
}

}  // namespace chairloop
#else
namespace chairloop { std::unique_ptr<Perception> make_sight(const Names&, const Delays&, uint64_t) { return nullptr; } }
#endif
