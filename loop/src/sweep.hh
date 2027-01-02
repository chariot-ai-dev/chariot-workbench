// sweep.hh: small geometry for the stand-ins: the outline against a map's cells, and its gap to people. The invariants do not use it.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace chairloop {

namespace n = chair::num;

inline bool walkable(const chair::MapView& m, uint32_t i, bool people_count = false) {
    const auto c = chair::Cls(m.cls[i]);
    if (m.age[i] == 255) return false;
    if (c == chair::Cls::person) return !people_count;           // the tracks hold them
    return (c == chair::Cls::floor || c == chair::Cls::ramp) && (chair::Use(m.use[i]) == chair::Use::sidewalk || chair::Use(m.use[i]) == chair::Use::unknown);
}

// For every cell the m to the nearest one that is no way (eight neighbours, in two passes): a little too large off the axes, at most 8 %.
class Room {
public:
    void make(const chair::MapView& m) {
        m_ = m;
        d_.assign(size_t(m.nx) * m.ny, 99);
        const int X = int(m.nx), Y = int(m.ny);
        auto at = [&](int x, int y) -> float { return x < 0 || y < 0 || x >= X || y >= Y ? 0.f : d_[size_t(y) * X + x]; };
        const float a = m.res, b = m.res * 1.41421356f;
        for (size_t i = 0; i < d_.size(); ++i) if (!walkable(m, uint32_t(i))) d_[i] = 0;
        for (int y = 0; y < Y; ++y) for (int x = 0; x < X; ++x) {
            float& q = d_[size_t(y) * X + x];
            q = std::min({q, at(x - 1, y) + a, at(x, y - 1) + a, at(x - 1, y - 1) + b, at(x + 1, y - 1) + b});
        }
        for (int y = Y - 1; y >= 0; --y) for (int x = X - 1; x >= 0; --x) {
            float& q = d_[size_t(y) * X + x];
            q = std::min({q, at(x + 1, y) + a, at(x, y + 1) + a, at(x + 1, y + 1) + b, at(x - 1, y + 1) + b});
        }
    }
    double at(double x, double y) const {                        // odom; outside the map there is no room
        const chair::Pose2 p = chair::compose(chair::inverse(m_.pose), {x, y, 0});
        uint32_t i;
        return m_.cell(p.x, p.y, i) ? std::max(0.0, double(d_[i]) - m_.res / 2) : 0.0;
    }
    double outline(const chair::Pose2& p, double more = 0) const {      // the least room on the outline, the hull made larger by `more`
        const double c = std::cos(p.heading), s = std::sin(p.heading), f = n::hull_front + more, r = n::hull_rear + more, h = n::hull_side + more;
        double least = 99;
        for (int k = 0; k <= 5; ++k) for (int e : {-1, 1}) {
            const double a = -r + (f + r) * k / 5;
            least = std::min(least, at(p.x + a * c - e * h * s, p.y + a * s + e * h * c));
        }
        return std::min(least, at(p.x + f * c, p.y + f * s));
    }

private:
    chair::MapView m_;
    std::vector<float> d_;
};

// m from the outline at p to a circle; ahead: how far its nearest point lies in the direction of travel, -1 .. 1
inline double gap(const chair::Pose2& p, double x, double y, double radius, double* ahead = nullptr) {
    const double c = std::cos(p.heading), s = std::sin(p.heading), dx = x - p.x, dy = y - p.y, a = dx * c + dy * s, b = dy * c - dx * s;
    const double i = a - std::clamp(a, -n::hull_rear, n::hull_front), j = b - std::clamp(b, -n::hull_side, n::hull_side), far = std::hypot(i, j);
    if (ahead) *ahead = i / std::max(far, 1e-9);
    return far - radius;
}

}  // namespace chairloop
