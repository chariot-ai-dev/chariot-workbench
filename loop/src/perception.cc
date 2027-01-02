// perception.cc: what the chair may know. "truth": the drawn world itself as map and tracks, with the delay of the pictures, people's places
// measured a little wrong, and nothing seen beyond what the map holds. sim_truth, never evidence of seeing.
#include <algorithm>
#include <deque>

#include "rng.hh"
#include "stages.hh"

namespace chairloop {
namespace {

constexpr int kN = 160;                                          // as the product's ground map: 0.10 m, 8 m each way
constexpr float kRes = 0.10f, kFirst = -7.95f;
constexpr double kSees = 9.0, kOff = 0.05;                       // m people are known of, and how badly their places are measured (crowd/drivers.py)

struct Picture {
    uint64_t t_ns = 0, ready_ns = 0;
    chair::PoseAt pose;
    std::vector<uint8_t> cls, use, age;
    chair::Tracks tracks;
};

class Truth : public Perception {
public:
    Truth(const Delays& d, uint64_t seed) : d_(d), dice_(seed, 3) {}
    void pose(const chair::PoseAt&) override {}
    void look(uint64_t now, const World& world, const chair::PoseAt& p) override {
        Picture q;
        if (!spare_.empty()) q = std::move(spare_.back()), spare_.pop_back();
        q.t_ns = now, q.ready_ns = now + uint64_t(d_.look * 1e6), q.pose = p;
        q.cls.assign(size_t(kN) * kN, 0), q.use.assign(size_t(kN) * kN, 0), q.age.assign(size_t(kN) * kN, 0);
        const double c = std::cos(p.p.heading), s = std::sin(p.p.heading);
        for (int y = 0; y < kN; ++y) for (int x = 0; x < kN; ++x) {
            const double a = kFirst + x * kRes, b = kFirst + y * kRes;
            const Place at = world.at(p.p.x + a * c - b * s, p.p.y + a * s + b * c);
            const size_t i = size_t(y) * kN + size_t(x);
            q.cls[i] = uint8_t(at.cls), q.use[i] = uint8_t(at.use);
            if (at.cls == chair::Cls::unknown) q.age[i] = 255;
        }
        world.around(p.p.x, p.p.y, kSees, people_);
        std::sort(people_.begin(), people_.end(), [&](const Person& a, const Person& b) { return std::hypot(a.x - p.p.x, a.y - p.p.y) < std::hypot(b.x - p.p.x, b.y - p.p.y); });
        q.tracks = {};
        q.tracks.t_ns = now, q.tracks.epoch = p.epoch;
        for (const Person& m : people_) {
            const double u = (m.x - p.p.x) * c + (m.y - p.p.y) * s, v = (m.y - p.p.y) * c - (m.x - p.p.x) * s;
            for (double a = -0.2; a <= 0.21; a += kRes) for (double b = -0.2; b <= 0.21; b += kRes) {      // they stand on the map as well
                const int ix = int(std::floor((u + a - kFirst) / kRes + 0.5)), iy = int(std::floor((v + b - kFirst) / kRes + 0.5));
                if (ix >= 0 && iy >= 0 && ix < kN && iy < kN && std::hypot(a, b) < m.half) q.cls[size_t(iy) * kN + size_t(ix)] = uint8_t(chair::Cls::person), q.use[size_t(iy) * kN + size_t(ix)] = 0;
            }
            if (q.tracks.n == q.tracks.t.size()) continue;
            chair::Track& t = q.tracks.t[q.tracks.n++];
            t = {};
            t.id = m.id, t.kind = chair::TrackKind::person, t.radius = float(m.half), t.seen_ns = now, t.looks = ++looks_[m.id];
            t.x = float(m.x + dice_.normal(0, kOff)), t.y = float(m.y + dice_.normal(0, kOff)), t.vx = float(m.vx), t.vy = float(m.vy);
            t.p_xx = t.p_yy = float(kOff * kOff), t.sigma_v = 0.1f;
        }
        line_.push_back(std::move(q));
    }
    void know(uint64_t now, chair::MapView& map, chair::Tracks& tracks) override {
        while (!line_.empty() && line_.front().ready_ns <= now) {
            if (has_.t_ns) spare_.push_back(std::move(has_));
            has_ = std::move(line_.front()), line_.pop_front();
        }
        map = {}, tracks = {};
        if (!has_.t_ns) return;
        map.t_ns = has_.t_ns, map.epoch = has_.pose.epoch, map.pose = has_.pose.p, map.res = kRes, map.x0 = map.y0 = kFirst, map.nx = map.ny = kN;
        map.cls = has_.cls.data(), map.use = has_.use.data(), map.age = has_.age.data();
        tracks = has_.tracks;
        const float dt = float(double(now - has_.t_ns) * 1e-9);
        tracks.t_ns = now;
        for (uint32_t i = 0; i < tracks.n; ++i) tracks.t[i].x += tracks.t[i].vx * dt, tracks.t[i].y += tracks.t[i].vy * dt;
    }

    uint64_t views_ns() const override { return has_.t_ns; }

private:
    Delays d_;
    Dice dice_;
    std::deque<Picture> line_;
    std::vector<Picture> spare_;
    std::vector<Person> people_;
    std::array<uint32_t, 512> looks_{};
    Picture has_;
};

}  // namespace

std::unique_ptr<Perception> make_truth(const Delays& d, uint64_t seed) { return std::make_unique<Truth>(d, seed); }

}  // namespace chairloop
