#include "kinsim/kinsim.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinsim {

bool Params::valid() const {
    for (double d : {wheelbase, max_steer, steer_rate, accel_tau, dead_time, accel_max, decel_max, kv, t0, kt, kb, drag})
        if (!std::isfinite(d) || d < 0) return false;
    return wheelbase > 0 && max_steer < M_PI / 2 && accel_max > 0 && decel_max > 0;
}

Model::Model(Params p, State s0) : p_(p), s_(s0) {
    if (!p_.valid()) throw std::invalid_argument("kinsim: incomplete or impossible parameters");
}

void Model::step(const Command& command, double dt) {
    if (!(dt > 0)) return;
    Command c = command;
    const bool finite = std::isfinite(c.steer) && std::isfinite(c.speed) && std::isfinite(c.accel) &&
                        std::isfinite(c.throttle) && std::isfinite(c.brake);
    if (!finite || c.path > 2) {
        c = Command{};
        c.steer = std::isfinite(command.steer) ? command.steer : s_.steer;
        c.accel = -p_.decel_max;
    }
    // 1. steering (+ left, the contract): clamp; rate-limit
    double d_cmd = std::max(-p_.max_steer, std::min(p_.max_steer, c.steer));
    const double dmax = p_.steer_rate * dt;
    s_.steer = std::max(s_.steer - dmax, std::min(s_.steer + dmax, d_cmd));
    // 2. the desired acceleration by path
    double a_des;
    if (c.path == 1) {
        a_des = c.brake > 0 ? -p_.kb * c.brake
                            : std::max(0.0, p_.kt * (c.throttle - p_.t0)) - p_.drag * s_.v;
    } else if (c.path == 0) {
        const double lim = c.accel > 0 ? c.accel : 3.0;
        a_des = std::max(-lim, std::min(lim, p_.kv * (c.speed - s_.v)));
    } else {
        a_des = c.accel;
    }
    a_des = std::max(-p_.decel_max, std::min(p_.accel_max, a_des));
    // 3. dead time, then a first-order lag
    delay_.push_back(a_des);
    const size_t n = static_cast<size_t>(std::lround(p_.dead_time / dt));
    double a_in = a_des;
    if (delay_.size() > n) { a_in = delay_.front(); delay_.pop_front(); }
    else a_in = s_.a;
    s_.a += (a_in - s_.a) * std::min(1.0, dt / std::max(1e-6, p_.accel_tau));
    // 4. no reverse: standing, a braking acceleration holds
    double v = s_.v + s_.a * dt;
    if (v < 0) { v = 0; if (s_.a < 0) s_.a = 0; }
    // 5. kinematics at the rear axle (the mean speed over the step)
    const double vm = 0.5 * (s_.v + v);
    s_.x += vm * std::cos(s_.heading) * dt;
    s_.y += vm * std::sin(s_.heading) * dt;
    s_.heading += vm / p_.wheelbase * std::tan(s_.steer) * dt;
    while (s_.heading > M_PI) s_.heading -= 2 * M_PI;
    while (s_.heading < -M_PI) s_.heading += 2 * M_PI;
    s_.v = v;
    s_.t += dt;
}

}  // namespace kinsim
