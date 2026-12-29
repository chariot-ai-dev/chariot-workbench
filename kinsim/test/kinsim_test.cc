// kinsim alone: an acceleration step with its lag, a constant steer giving a circle, no reverse, and what is refused.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "kinsim/kinsim.hh"

using namespace kinsim;

// a car, for the test only: nothing here is the chair's
static Params car() {
    Params p;
    p.wheelbase = 3.0; p.max_steer = 1.2; p.steer_rate = 3.0; p.accel_tau = 0.11; p.dead_time = 0.05; p.accel_max = 3.5;
    p.decel_max = 7.0; p.kv = 2.5; p.t0 = 0.23; p.kt = 9.5; p.kb = 7.0; p.drag = 0.05;
    return p;
}

int main() {
    assert(!Params().valid());
    bool refused = false;
    try { Model none{Params()}; } catch (const std::invalid_argument&) { refused = true; }
    assert(refused);
    const Params p = car();
    assert(p.valid());
    Model m(p);
    Command c;
    c.path = 2;
    c.accel = 2.0;
    for (int i = 0; i < 100; ++i) m.step(c, 0.01);           // 1 s
    assert(std::fabs(m.state().a - 2.0) < 0.02);             // lag settled
    assert(m.state().v > 1.6 && m.state().v < 2.0);          // ~ 2 * (1 - 0.05 - 0.11)
    // a circle: steer for R = 50 m at 10 m/s
    State s0; s0.v = 10;
    Model k(p, s0);
    Command cc; cc.path = 0; cc.speed = 10; cc.accel = 2;
    cc.steer = std::atan(p.wheelbase / 50.0);                // + left (the contract): a left turn
    for (int i = 0; i < 5000; ++i) k.step(cc, 0.01);         // 50 s
    const double r = std::hypot(k.state().x - 0.0, k.state().y - 50.0);
    assert(std::fabs(r - 50.0) < 0.5);
    // no reverse
    Model b(p, s0);
    Command br; br.path = 2; br.accel = -6.0;
    for (int i = 0; i < 500; ++i) b.step(br, 0.01);
    assert(b.state().v == 0.0);
    // the pedals: full throttle speeds up, the brake stops
    Model t(p);
    Command pe; pe.path = 1; pe.throttle = 0.5;
    for (int i = 0; i < 300; ++i) t.step(pe, 0.01);
    assert(t.state().v > 3);
    pe.throttle = 0; pe.brake = 1;
    for (int i = 0; i < 300; ++i) t.step(pe, 0.01);
    assert(t.state().v == 0.0);
    // a command that is not finite, or a path it does not know, brakes to a stand; the state stays finite
    for (int bad = 0; bad < 3; ++bad) {
        Model f(p, s0);
        Command nc; nc.path = bad == 2 ? 3 : 0; nc.speed = bad == 0 ? NAN : 10; nc.steer = bad == 1 ? NAN : 0;
        for (int i = 0; i < 500; ++i) f.step(nc, 0.01);
        assert(f.state().v == 0.0 && std::isfinite(f.state().x) && f.state().steer == 0.0);
    }
    // a step without a positive time changes nothing
    Model z(p, s0);
    z.step(c, 0); z.step(c, -1); z.step(c, NAN);
    assert(z.state().t == 0 && z.state().x == 0);
    std::printf("kinsim_test: OK (v after 1 s at 2 m/s^2: %.3f; circle radius %.2f m)\n", m.state().v, r);
    return 0;
}
