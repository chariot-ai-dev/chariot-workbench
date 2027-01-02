// hall_check: read a hall's state, walk it on without dice, print where everybody is. tools/hall_check.py compares that with crowd/hall.py.
#include <cstdio>
#include <cstdlib>

#include "hall.hh"

int main() {
    char scene[32];
    int n, steps;
    double v;
    if (std::scanf("%31s %d %d %lf", scene, &n, &steps, &v) != 4) return 2;
    chairloop::Hall h(scene, 0, 0, 0, true);
    h.noise = 0;
    for (int i = 0; i < n; ++i) {
        chairloop::Hall::Walker w{};
        int late;
        if (std::scanf("%lf %lf %lf %lf %lf %lf %lf %d", &w.x, &w.y, &w.vx, &w.vy, &w.wx, &w.wy, &w.home, &late) != 8) return 2;
        w.late = late != 0;
        h.p.push_back(w);
    }
    chairloop::Body c{2, 0, 0.1, v, 0};
    for (int k = 0; k < steps; ++k) {
        h.step(c, chairloop::Hall::kDt);
        c.x += v * chairloop::Hall::kDt;
    }
    for (const auto& w : h.p) std::printf("%.12f %.12f %.12f %.12f\n", w.x, w.y, w.vx, w.vy);
}
