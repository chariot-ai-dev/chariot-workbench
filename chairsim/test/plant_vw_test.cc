// plant_vw_test: the body (v, w) input of chair_plant.hh: straight, arc radius = v / w, turn in place, the v / w limits,
// the curvature kept under wheel saturation, the motor lag. The parameters are the test's own, not the chair's.
#include <cmath>
#include <cstdio>
#include "chairsim/chair_plant.hh"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static chairsim::PlantParams fixture() {
    chairsim::PlantParams p;
    p.track_m = 0.54; p.wheel_speed_max = 1.5; p.wheel_accel_max = 1.0; p.motor_tau_s = 0.15;
    p.pwm_min = 1000; p.pwm_trim = 1500; p.pwm_max = 2000; p.deadband = 0.02; p.v_max = 1.5; p.v_reverse_max = 0.5;
    return p;
}
static void run(chairsim::ChairPlant& c, double v, double w, double secs, double dt = 0.0025) {
    for (int i = 0, n = int(std::lround(secs / dt)); i < n; ++i) c.step_vw(v, w, dt);
}

int main() {
    const auto P = fixture();
    CHECK(!chairsim::PlantParams().valid(), "default parameters must be invalid (no second copy of the numbers)");
    CHECK(P.valid(), "fixture invalid");
    {   // straight: settles at v, no yaw, no lateral motion
        chairsim::ChairPlant c(P); run(c, 1.0, 0.0, 6.0);
        CHECK(std::fabs(c.v - 1.0) < 1e-6 && std::fabs(c.yaw) < 1e-12 && std::fabs(c.y) < 1e-12, "straight v %.6f yaw %g y %g", c.v, c.yaw, c.y);
    }
    {   // arc: steady radius v / w (fit a circle on the steady part)
        chairsim::ChairPlant c(P); run(c, 0.8, 0.5, 5.0);
        const double x0 = c.x, y0 = c.y, h0 = c.yaw;
        run(c, 0.8, 0.5, 2.0);
        const double R = 0.8 / 0.5, cx = x0 - R * std::sin(h0), cy = y0 + R * std::cos(h0);
        const double r = std::hypot(c.x - cx, c.y - cy);
        CHECK(std::fabs(c.v - 0.8) < 1e-6 && std::fabs(c.w - 0.5) < 1e-6, "arc v %.6f w %.6f", c.v, c.w);
        CHECK(std::fabs(r - R) / R < 0.01, "arc radius %.4f vs %.4f", r, R);
    }
    {   // turn in place: no translation, w reached
        chairsim::ChairPlant c(P); run(c, 0.0, 1.0, 3.0);
        CHECK(std::hypot(c.x, c.y) < 1e-9 && std::fabs(c.w - 1.0) < 1e-6 && std::fabs(c.v) < 1e-12, "turn in place x %g y %g w %.6f", c.x, c.y, c.w);
        CHECK(std::fabs(c.vl + c.vr) < 1e-12 && std::fabs(c.vr - 0.27) < 1e-6, "turn in place wheels %.6f %.6f", c.vl, c.vr);
    }
    {   // limits: forward, reverse, yaw rate
        chairsim::ChairPlant c(P); run(c, 3.0, 0.0, 6.0);
        CHECK(std::fabs(c.v - 1.5) < 1e-6, "v_max: %.6f", c.v);
        chairsim::ChairPlant r(P); run(r, -2.0, 0.0, 6.0);
        CHECK(std::fabs(r.v + 0.5) < 1e-6, "v_reverse_max: %.6f", r.v);
        double vl, vr; c.wheel_cmds(0.0, 50.0, vl, vr);
        CHECK(std::fabs((vr - vl) / P.track_m - P.w_limit()) < 1e-9 && std::fabs(vr - 1.5) < 1e-9, "w limit: %.4f", (vr - vl) / P.track_m);
    }
    {   // saturation keeps the curvature: v 1.5, w 2.0 -> outer wheel 2.04 > 1.5: both scaled
        chairsim::ChairPlant c(P); double vl, vr; c.wheel_cmds(1.5, 2.0, vl, vr);
        const double v = (vl + vr) / 2, w = (vr - vl) / P.track_m;
        CHECK(std::fabs(w / v - 2.0 / 1.5) < 1e-12 && std::fabs(std::max(std::fabs(vl), std::fabs(vr)) - 1.5) < 1e-12,
              "curvature %.6f vs %.6f, outer %.4f", w / v, 2.0 / 1.5, std::max(vl, vr));
    }
    {   // the lag: a small step (below the accel limit's reach) reaches 63 % at tau
        chairsim::ChairPlant c(P); run(c, 0.1, 0.0, P.motor_tau_s);
        CHECK(std::fabs(c.v / 0.1 - (1 - std::exp(-1.0))) < 0.01, "lag at tau: %.4f of the step", c.v / 0.1);
        chairsim::ChairPlant a(P); run(a, 1.5, 0.0, 0.5);   // a big step: the accel limit (1.0 m/s2) binds
        CHECK(a.v <= 0.5 + 1e-9 && a.v > 0.45, "accel limit: v %.4f after 0.5 s", a.v);
    }
    {   // non-finite command -> stop command
        chairsim::ChairPlant c(P); double vl, vr; c.wheel_cmds(NAN, 1.0, vl, vr);
        CHECK(vl == 0 && vr == 0, "NaN command: %g %g", vl, vr);
    }
    {   // a step without a positive dt changes nothing
        chairsim::ChairPlant c(P); run(c, 1.0, 0.2, 1.0);
        const double x = c.x, v = c.v, a = c.dvdt;
        c.step_vw(1.0, 0.2, 0.0); c.step(1800, 1800, -1.0); c.step(1800, 1800, NAN);
        CHECK(c.x == x && c.v == v && c.dvdt == a, "dt <= 0 moved the chair");
    }
    {   // the servo input: both wheels forward, a turn to the left, an invalid pulse stops the wheel
        chairsim::ChairPlant c(P);
        for (int i = 0; i < 2400; ++i) c.step(1750, 1750, 0.0025);
        CHECK(std::fabs(c.v - 0.75) < 1e-6 && c.yaw == 0, "servo forward v %.6f", c.v);
        for (int i = 0; i < 400; ++i) c.step(1700, 1800, 0.0025);
        CHECK(c.w > 0 && c.yaw > 0, "the right wheel faster turns left: w %.4f", c.w);
        for (int i = 0; i < 4000; ++i) c.step(0, 2300, 0.0025);
        CHECK(std::fabs(c.v) < 1e-6, "invalid pulses: v %.6f", c.v);
    }
    std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
