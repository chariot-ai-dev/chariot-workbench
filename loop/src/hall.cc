#include "hall.hh"

#include <algorithm>
#include <limits>

#include "chair/numbers.hh"

namespace chairloop {
namespace {

constexpr double kK = 1.5, kT0 = 3.0, kTau = 0.54, kMost = 6.0, kFaster = 1.3, kLate = 0.8, kPi = chair::kPi;
constexpr double F = chair::num::hull_front, R = chair::num::hull_rear;
constexpr double kDiscs[5][3] = {{F - 0.15, 0.17, 0.21}, {F - 0.15, -0.17, 0.21}, {0.15 - R, 0.17, 0.21}, {0.15 - R, -0.17, 0.21}, {(F - R) / 2, 0, 0.36}};
constexpr double kInf = std::numeric_limits<double>::infinity(), kStands = 99;

struct Way { double share, turn; };
struct Scene { const char* name; std::vector<Way> ways; bool walls; };
const std::vector<Scene>& scenes() {
    static const std::vector<Scene> s = {
        {"with", {{1, 0}}, true}, {"against", {{1, kPi}}, true}, {"both", {{.5, 0}, {.5, kPi}}, true}, {"across", {{.5, kPi / 2}, {.5, -kPi / 2}}, false},
        {"streams", {{.5, 0}, {.5, kPi}}, true},
        {"busy", {{.40, 0}, {.35, kPi}, {.08, kPi / 2}, {.07, -kPi / 2}, {.10, kStands}}, false},
        {"mixed", {{.35, 0}, {.25, kPi}, {.15, kPi / 2}, {.15, -kPi / 2}, {.10, kStands}}, false}};
    return s;
}

}  // namespace

Hall::Hall(const std::string& scene, double density, uint64_t seed, double late, bool narrow) : dice_(seed) {
    const Scene* s = nullptr;
    for (const Scene& q : scenes()) if (scene == q.name) s = &q;
    if (!s) return;
    name = scene;
    walls = s->walls;
    wide = walls || narrow ? kWide : kFar;
    start = {2, 0, 0, 0, 0};
    route = {{2 + kGoal + 2, 0, 0}}, finish_x = 2 + kGoal;      // it does not slow down for the end
    goal_way = kGoal, settle = 6, most = 3 * kGoal;
    const int n = int(std::lround(density * kLong * wide));
    double sum = 0;
    size_t k = 0;
    for (const Way& w : s->ways) {
        sum += w.share;
        const size_t to = size_t(std::lround(sum * n));
        for (; k < to; ++k) {
            const double fast = w.turn == kStands ? 0 : std::clamp(dice_.normal(1.3, 0.2), 0.6, 1.9), t = w.turn == kStands ? 0 : w.turn;
            p.push_back({0, 0, 0, 0, std::cos(t) * fast, std::sin(t) * fast, std::nan(""), false});
        }
    }
    for (Walker& q : p) q.late = dice_.uniform() < late;
    if (scene == "streams" || scene == "busy") {                 // those along the hall: streams of 2 m side by side, one this way, one that
        const double one = kWide / 4;
        const int first = dice_.below(2);
        for (Walker& q : p) {
            const int band = 2 * dice_.below(int(wide / one) / 2) + (first ^ int(q.wx < 0));
            const double y = -wide / 2 + (band + 0.15 + 0.7 * dice_.uniform()) * one;
            if (std::fabs(q.wx) > 0.1) q.home = y;
        }
    }
    places();
    for (Walker& q : p) q.vx = q.wx, q.vy = q.wy;
}

void Hall::places() {                                            // apart from each other and from the chair's start
    size_t n = 0;
    for (double apart = 0.9; n < p.size(); apart *= 0.9)
        for (int tries = 0; tries < 3000 && n < p.size(); ++tries) {
            const double x = dice_.uniform() * kLong, free = dice_.uniform() * (wide - 0.6) + 0.3 - wide / 2, y = std::isnan(p[n].home) ? free : p[n].home;
            bool ok = std::hypot(x - 2.35, y) > 1.3;
            for (size_t i = 0; ok && i < n; ++i) {
                double dx = p[i].x - x, dy = p[i].y - y;
                nearest(dx, dy);
                ok = std::hypot(dx, dy) > apart;
            }
            if (ok) p[n].x = x, p[n].y = y, ++n;
        }
}

void Hall::nearest(double& dx, double& dy) const {
    dx -= kLong * std::nearbyint(dx / kLong);
    if (!walls) dy -= wide * std::nearbyint(dy / wide);
}

// on one with another at (wx, wy) from them, and their own speed less the other's; r: touching; only if that is within so many s
void Hall::push(double wx, double wy, double vx, double vy, double r, double within, double& ax, double& ay) const {
    const double a = vx * vx + vy * vy, b = wx * vx + wy * vy, d2 = wx * wx + wy * wy, d = std::sqrt(d2);
    ax = ay = 0;
    if (d < 1e-9) return;
    if (d < r) r = 0.99 * d;
    const double disc = b * b - a * (d2 - r * r);
    if (b > 1e-6 && disc > 1e-9) {
        const double root = std::sqrt(disc), t = std::max((b - root) / a, 0.05);
        if (t < within) {
            const double size = kK * std::exp(-t / kT0) / (a * t * t) * (2 / t + 1 / kT0);
            ax = -size * (vx - (vx * b - wx * a) / root);
            ay = -size * (vy - (vy * b - wy * a) / root);
        }
    }
    if (within > 0 && d < 2.0) {                                 // nobody likes to stand skin to skin
        const double close = std::max(0.0, 0.10 - (d - r)) * 20;
        ax -= close * wx / d;
        ay -= close * wy / d;
    }
}

void Hall::law(const Body& c) {
    const double co = std::cos(c.h), si = std::sin(c.h);
    a_.assign(p.size(), {0, 0});
    for (size_t i = 0; i < p.size(); ++i) {
        const Walker& q = p[i];
        double ax = (q.wx - q.vx) / kTau, ay = (q.wy - q.vy) / kTau, fx, fy;
        for (size_t j = 0; j < p.size(); ++j) {
            if (j == i) continue;
            double dx = p[j].x - q.x, dy = p[j].y - q.y;
            nearest(dx, dy);
            push(dx, dy, q.vx - p[j].vx, q.vy - p[j].vy, 2 * kBody, kInf, fx, fy);
            ax += fx, ay += fy;
        }
        if (!std::isnan(q.home)) ay += std::clamp(0.5 * (q.home - q.y), -0.3, 0.3) / kTau;
        double bx = 0, by = 0, most = -1;                        // the chair is five discs; the one that pushes most
        for (const auto& k : kDiscs) {
            double dx = c.x + k[0] * co - k[1] * si - q.x, dy = c.y + k[0] * si + k[1] * co - q.y;
            nearest(dx, dy);
            push(dx, dy, q.vx - c.v * co, q.vy - c.v * si, kBody + k[2], q.late ? kLate : kInf, fx, fy);
            if (std::hypot(fx, fy) > most) most = std::hypot(fx, fy), bx = fx, by = fy;
        }
        ax += bx, ay += by;
        if (walls) ay -= (q.y > 0 ? 1 : q.y < 0 ? -1 : 0) * 4.0 * std::exp(-(wide / 2 - std::fabs(q.y) - kBody) / 0.12);
        if (noise > 0) ax += dice_.normal(0, noise), ay += dice_.normal(0, noise);
        const double n = std::hypot(ax, ay), f = std::min(1.0, kMost / std::max(n, 1e-9));
        a_[i] = {ax * f, ay * f};
    }
    for (size_t i = 0; i < p.size(); ++i) {
        Walker& q = p[i];
        q.vx += a_[i][0] * kDt, q.vy += a_[i][1] * kDt;
        const double n = std::hypot(q.vx, q.vy), f = std::min(1.0, std::max(kFaster * std::hypot(q.wx, q.wy), 0.5) / std::max(n, 1e-9));
        q.vx *= f, q.vy *= f;
    }
}

void Hall::step(const Body& chair, double dt) {                  // the law speaks every kDt, between its words they go straight on
    if (left_ < 1e-9) law(chair), left_ = kDt;
    left_ -= dt;
    for (Walker& q : p) {
        q.x += q.vx * dt, q.y += q.vy * dt;
        q.x -= kLong * std::floor(q.x / kLong);
        if (walls) q.y = std::clamp(q.y, -wide / 2 + kBody, wide / 2 - kBody);
        else q.y -= wide * std::floor((q.y + wide / 2) / wide);
    }
}

void Hall::around(double x, double y, double reach, std::vector<Person>& out) const {
    out.clear();
    for (size_t i = 0; i < p.size(); ++i) {
        double dx = p[i].x - x, dy = p[i].y - y;
        nearest(dx, dy);
        if (std::hypot(dx, dy) < reach) out.push_back({x + dx, y + dy, p[i].vx, p[i].vy, kBody, uint32_t(i + 1), p[i].late});
    }
}

Place Hall::at(double, double y) const {                         // without walls it repeats to the sides, and there is floor everywhere
    if (walls && std::fabs(y) >= wide / 2) return {chair::Cls::wall, chair::Use::unknown};
    return {chair::Cls::floor, chair::Use::sidewalk};
}

double Hall::flow() const {
    double a = 0, b = 0;
    for (const Walker& q : p) a += q.vx * q.wx + q.vy * q.wy, b += q.wx * q.wx + q.wy * q.wy;
    return b > 0 ? a / b : 1;
}

}  // namespace chairloop
