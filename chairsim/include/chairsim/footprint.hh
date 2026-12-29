// footprint.hh: does the chair's outline touch a box, and how far is it away? Plain 2-D geometry in ONE planar frame
// (any handedness, the same for both rectangles); yaw in radians.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace chairsim {

struct Rect { double cx, cy, yaw, hx, hy; };   // centre, heading, half extents along / across the heading

inline std::array<std::array<double, 2>, 4> corners(const Rect& r) {
    const double c = std::cos(r.yaw), s = std::sin(r.yaw);
    std::array<std::array<double, 2>, 4> p{};
    const double sx[4] = {1, 1, -1, -1}, sy[4] = {1, -1, -1, 1};
    for (int i = 0; i < 4; ++i)
        p[i] = {r.cx + c * sx[i] * r.hx - s * sy[i] * r.hy, r.cy + s * sx[i] * r.hx + c * sy[i] * r.hy};
    return p;
}

// separating-axis test of two oriented rectangles (touching counts as overlap)
inline bool overlap(const Rect& a, const Rect& b) {
    const auto pa = corners(a), pb = corners(b);
    const double axes[4][2] = {{std::cos(a.yaw), std::sin(a.yaw)}, {-std::sin(a.yaw), std::cos(a.yaw)},
                               {std::cos(b.yaw), std::sin(b.yaw)}, {-std::sin(b.yaw), std::cos(b.yaw)}};
    for (const auto& ax : axes) {
        double amin = 1e300, amax = -1e300, bmin = 1e300, bmax = -1e300;
        for (const auto& p : pa) { const double d = p[0] * ax[0] + p[1] * ax[1]; amin = std::min(amin, d); amax = std::max(amax, d); }
        for (const auto& p : pb) { const double d = p[0] * ax[0] + p[1] * ax[1]; bmin = std::min(bmin, d); bmax = std::max(bmax, d); }
        if (amax < bmin || bmax < amin) return false;
    }
    return true;
}

inline double point_segment(const std::array<double, 2>& p, const std::array<double, 2>& a, const std::array<double, 2>& b) {
    const double vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
    double t = L2 > 0 ? ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2 : 0.0;
    t = std::max(0.0, std::min(1.0, t));
    return std::hypot(p[0] - (a[0] + t * vx), p[1] - (a[1] + t * vy));
}

// the gap between two rectangles: 0 when they overlap, else the exact edge-to-edge distance
inline double gap(const Rect& a, const Rect& b) {
    if (overlap(a, b)) return 0.0;
    const auto pa = corners(a), pb = corners(b);
    double d = 1e300;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            d = std::min(d, point_segment(pa[i], pb[j], pb[(j + 1) % 4]));
            d = std::min(d, point_segment(pb[i], pa[j], pa[(j + 1) % 4]));
        }
    return d;
}

// the chair's outline, measured from base_link
struct Footprint { double front_m, rear_m, half_width_m, height_m; };

// the outline at a base_link pose (x, y, yaw in the same planar frame)
inline Rect chair_rect(double x, double y, double yaw, const Footprint& f) {
    const double off = (f.front_m - f.rear_m) / 2.0;
    return {x + off * std::cos(yaw), y + off * std::sin(yaw), yaw, (f.front_m + f.rear_m) / 2.0, f.half_width_m};
}

}  // namespace chairsim
