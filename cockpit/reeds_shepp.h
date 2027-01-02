// The shortest ways of a car that goes ahead and back, from (0, 0, 0) to a pose: J. A. Reeds and L. A. Shepp, "Optimal paths for a car that goes both
// forwards and backwards", Pacific Journal of Mathematics 145 (1990), section 8. All candidates, not only the shortest: that one may hit something.
// Lengths are for the radius 1. Each candidate is driven in thought and kept only if it ends at the pose.
#pragma once
#include <array>
#include <cmath>
#include <functional>
#include <vector>

namespace reeds_shepp {
struct Piece { int turn; double length; };                     // TURN 1 left, -1 right, 0 straight; LENGTH under 0: back. In a bend it is the angle
using Way = std::vector<Piece>;
constexpr double PI = 3.14159265358979323846;
inline double wrap(double a) { return std::remainder(a, 2 * PI); }

inline void move(double& x, double& y, double& h, int turn, double s) {
    if (!turn) { x += s * std::cos(h); y += s * std::sin(h); return; }
    x += turn * (std::sin(h + turn * s) - std::sin(h));
    y -= turn * (std::cos(h + turn * s) - std::cos(h));
    h += turn * s;
}

inline std::vector<Way> ways(double gx, double gy, double gh) {
    std::vector<Way> out;
    const auto keep = [&](const Way& w) {
        double x = 0, y = 0, h = 0;
        for (const Piece& p : w) move(x, y, h, p.turn, p.length);
        if (std::hypot(x - gx, y - gy) < 1e-6 && std::abs(wrap(h - gh)) < 1e-6) out.push_back(w);
    };
    using Formula = std::function<Way(double, double, double)>;
    const double q = PI / 2;
    const auto tau_omega = [](double u, double v, double a, double b, double h) {
        const double d = wrap(u - v), A = std::sin(u) - std::sin(d), B = std::cos(u) - std::cos(d) - 1;
        const double t = std::atan2(b * A - a * B, a * A + b * B) + (2 * (std::cos(d) - std::cos(v) - std::cos(u)) + 3 < 0 ? PI : 0);
        return std::array<double, 2>{wrap(t), wrap(t - u + v - h)};
    };
    const std::vector<Formula> formulas{
        [&](double x, double y, double h) -> Way {             // left, straight, left
            const double a = x - std::sin(h), b = y - 1 + std::cos(h), t = std::atan2(b, a);
            return {{1, t}, {0, std::hypot(a, b)}, {1, wrap(h - t)}};
        },
        [&](double x, double y, double h) -> Way {             // left, straight, right
            const double a = x + std::sin(h), b = y - 1 - std::cos(h), r = a * a + b * b;
            if (r < 4) return {};
            const double u = std::sqrt(r - 4), t = wrap(std::atan2(b, a) + std::atan2(2, u));
            return {{1, t}, {0, u}, {-1, wrap(t - h)}};
        },
        [&](double x, double y, double h) -> Way {             // left, right, left
            const double a = x - std::sin(h), b = y - 1 + std::cos(h), r = std::hypot(a, b);
            if (r > 4) return {};
            const double u = -2 * std::asin(r / 4), t = wrap(std::atan2(b, a) + u / 2 + PI);
            return {{1, t}, {-1, u}, {1, wrap(h - t + u)}};
        },
        [&](double x, double y, double h) -> Way {             // four bends, the two in the middle against each other
            const double a = x + std::sin(h), b = y - 1 - std::cos(h), r = (2 + std::hypot(a, b)) / 4;
            if (r > 1) return {};
            const double u = std::acos(r);
            const auto [t, v] = tau_omega(u, -u, a, b, h);
            return {{1, t}, {-1, u}, {1, -u}, {-1, v}};
        },
        [&](double x, double y, double h) -> Way {             // ... the two in the middle the same way
            const double a = x + std::sin(h), b = y - 1 - std::cos(h), r = (20 - a * a - b * b) / 16;
            if (r < 0 || r > 1) return {};
            const double u = -std::acos(r);
            const auto [t, v] = tau_omega(u, u, a, b, h);
            return {{1, t}, {-1, u}, {1, u}, {-1, v}};
        },
        [&](double x, double y, double h) -> Way {             // left, a quarter right, straight, left
            const double a = x - std::sin(h), b = y - 1 + std::cos(h), r = std::hypot(a, b);
            if (r < 2) return {};
            const double w = std::sqrt(r * r - 4), t = wrap(std::atan2(b, a) + std::atan2(w, -2));
            return {{1, t}, {-1, -q}, {0, 2 - w}, {1, wrap(h - q - t)}};
        },
        [&](double x, double y, double h) -> Way {             // left, a quarter right, straight, right
            const double a = x + std::sin(h), b = y - 1 - std::cos(h), r = std::hypot(a, b);
            if (r < 2) return {};
            const double t = std::atan2(a, -b);
            return {{1, t}, {-1, -q}, {0, 2 - r}, {-1, wrap(t + q - h)}};
        },
        [&](double x, double y, double h) -> Way {             // left, a quarter right, straight, a quarter left, right
            const double a = x + std::sin(h), b = y - 1 - std::cos(h), r = std::hypot(a, b);
            if (r < 2) return {};
            const double u = 4 - std::sqrt(r * r - 4);
            if (u > 0) return {};
            const double t = wrap(std::atan2((4 - u) * a - 2 * b, -2 * a + (u - 4) * b));
            return {{1, t}, {-1, -q}, {0, u}, {1, -q}, {-1, wrap(t - h)}};
        }};
    for (const Formula& f : formulas)
        for (int back : {1, -1}) for (int side : {1, -1}) for (int reversed : {0, 1}) {    // in a mirror, and from the other end
            double x = gx, y = gy, h = gh;
            if (reversed) { x = gx * std::cos(gh) + gy * std::sin(gh); y = gx * std::sin(gh) - gy * std::cos(gh); }
            Way w = f(back * x, side * y, back * side * h);
            for (Piece& p : w) { p.length *= back; p.turn *= side; }
            if (reversed) w = Way(w.rbegin(), w.rend());
            if (!w.empty()) keep(w);
        }
    return out;
}
}  // namespace reeds_shepp
