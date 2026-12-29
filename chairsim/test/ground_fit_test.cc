// ground_fit_test: the 4-contact plane fit (chairsim/ground_fit.hh)
#include <cmath>
#include <cstdio>
#include <limits>
#include "chairsim/ground_fit.hh"
using namespace chairsim;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
int main() {
    const std::vector<Contact> c = {{0, 0.27}, {0, -0.27}, {0.54, 0.24}, {0.54, -0.24}};   // four contacts for the test, not the chair's
    // flat at 1.5 m
    auto g = fit_plane(c, {1.5, 1.5, 1.5, 1.5});
    CHECK(g.ok && std::fabs(g.z - 1.5) < 1e-12 && std::fabs(g.pitch) < 1e-12 && std::fabs(g.roll) < 1e-12, "flat");
    // a 1:12 ramp up ahead (pitch + nose up) and a 2 % cross slope, left side up (roll +)
    const double b = 1.0 / 12, k = 0.02;
    std::vector<double> h;
    for (const auto& q : c) h.push_back(0.3 + b * q.x + k * q.y);
    g = fit_plane(c, h);
    CHECK(g.ok && std::fabs(g.z - 0.3) < 1e-12 && std::fabs(g.pitch - std::atan(b)) < 1e-12 && std::fabs(g.roll - std::atan(k)) < 1e-12,
          "ramp z %g pitch %g roll %g", g.z, g.pitch, g.roll);
    // one contact missing (NaN): 3 still fit the same plane
    h[2] = std::numeric_limits<double>::quiet_NaN();
    g = fit_plane(c, h);
    CHECK(g.ok && std::fabs(g.pitch - std::atan(b)) < 1e-12, "3 contacts");
    // two missing: no fit
    h[3] = h[2];
    CHECK(!fit_plane(c, h).ok, "2 contacts");
    // a kerb under the left caster only (+0.10): a pitch AND roll jump, not a fall (the v1 limit)
    g = fit_plane(c, {0, 0, 0.10, 0});
    CHECK(g.ok && g.pitch > 0 && g.roll > 0 && g.z < 0.01, "kerb under one caster: z %g pitch %g roll %g", g.z, g.pitch, g.roll);
    std::printf("ground_fit_test: %s\n", fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
