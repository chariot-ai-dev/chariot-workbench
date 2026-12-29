// ground_fit.hh: the ground height under each wheel contact (base_link x, y) -> a least-squares plane z = a + b x + c y in
// the chair's own frame -> height a, pitch atan(b) (+ nose up), roll atan(c) (+ left side up). A kerb therefore shows as a
// jump of pitch and roll, not as a fall. Plain math; nothing feeds it yet (the CARLA prober was not migrated).
#pragma once
#include <cmath>
#include <vector>

namespace chairsim {

struct Contact { double x, y; };          // base_link (m)
struct GroundPlane { double z = 0, pitch = 0, roll = 0; bool ok = false; };

// heights[i] = the ground under contacts[i] (NaN: no hit, left out); needs 3 contacts not on one line
inline GroundPlane fit_plane(const std::vector<Contact>& c, const std::vector<double>& heights) {
    double n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sz = 0, sxz = 0, syz = 0;
    for (size_t i = 0; i < c.size() && i < heights.size(); ++i) {
        const double z = heights[i];
        if (!std::isfinite(z)) continue;
        n += 1; sx += c[i].x; sy += c[i].y; sxx += c[i].x * c[i].x; syy += c[i].y * c[i].y; sxy += c[i].x * c[i].y;
        sz += z; sxz += c[i].x * z; syz += c[i].y * z;
    }
    GroundPlane g;
    if (n < 3) return g;
    // [n sx sy; sx sxx sxy; sy sxy syy] [a b c]' = [sz sxz syz]'
    const double m[3][3] = {{n, sx, sy}, {sx, sxx, sxy}, {sy, sxy, syy}}, r[3] = {sz, sxz, syz};
    auto det = [](const double q[3][3]) {
        return q[0][0] * (q[1][1] * q[2][2] - q[1][2] * q[2][1]) - q[0][1] * (q[1][0] * q[2][2] - q[1][2] * q[2][0]) +
               q[0][2] * (q[1][0] * q[2][1] - q[1][1] * q[2][0]);
    };
    const double d = det(m);
    if (std::fabs(d) < 1e-9) return g;    // collinear contacts
    double s[3];
    for (int k = 0; k < 3; ++k) {          // Cramer
        double q[3][3];
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) q[i][j] = j == k ? r[i] : m[i][j];
        s[k] = det(q) / d;
    }
    g.z = s[0]; g.pitch = std::atan(s[1]); g.roll = std::atan(s[2]); g.ok = true;
    return g;
}

}  // namespace chairsim
