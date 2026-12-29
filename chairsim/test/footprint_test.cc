// footprint_test: the chair's contact geometry (chairsim/footprint.hh)
#include <cmath>
#include <cstdio>
#include "chairsim/footprint.hh"
using namespace chairsim;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
// round numbers for the test, not the chair's outline
static const Footprint kBody{0.80, 0.20, 0.32, 1.0};
int main() {
    const Rect chair = chair_rect(0, 0, 0, kBody);   // x -0.20..0.80, y -0.32..0.32
    CHECK(std::fabs(chair.cx - 0.30) < 1e-12 && std::fabs(chair.hx - 0.50) < 1e-12, "chair rect %g %g", chair.cx, chair.hx);
    Rect box{1.30, 0, 0, 0.25, 0.25};                            // its near face at x 1.05: gap 0.25
    CHECK(!overlap(chair, box) && std::fabs(gap(chair, box) - 0.25) < 1e-9, "gap ahead %g", gap(chair, box));
    box.cx = 0.95; CHECK(overlap(chair, box) && gap(chair, box) == 0.0, "touch / overlap ahead");
    Rect behind{-0.60, 0, 0, 0.2, 0.2};                          // its face at -0.40: gap 0.20 behind the rear
    CHECK(std::fabs(gap(chair, behind) - 0.20) < 1e-9, "gap behind %g", gap(chair, behind));
    Rect side{0.3, 0.62, 0, 0.5, 0.2};                           // beside: face at y 0.42, gap 0.10
    CHECK(std::fabs(gap(chair, side) - 0.10) < 1e-9, "gap side %g", gap(chair, side));
    Rect diag{1.0, 0.6, M_PI / 4, 0.1, 0.1};                     // a rotated box off the front-left corner (0.8, 0.32)
    const double g = gap(chair, diag);
    const double corner = std::hypot(1.0 - 0.8, 0.6 - 0.32) - 0.1;   // the diamond's nearest vertex lies toward the corner
    CHECK(g > 0 && g <= corner + 1e-9 && g > corner - 0.08, "gap diag %g (vertex bound %g)", g, corner);
    const Rect turned = chair_rect(0, 0, M_PI / 2, kBody);   // facing +y: the front at y 0.80
    Rect north{0, 1.0, 0, 0.1, 0.1};
    CHECK(std::fabs(gap(turned, north) - 0.10) < 1e-9, "turned gap %g", gap(turned, north));
    std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
