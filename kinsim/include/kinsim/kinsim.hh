// kinsim: a vehicle that steers with its front wheels (a single-track model at the REAR AXLE, in ENU), driven by the actuation
// contract AckermannCmd: path 0 speed + acceleration limit, 1 throttle / brake, 2 signed acceleration. Its actuators have a
// steering rate limit, a dead time and a first-order lag on the acceleration, and limits; there is no reverse.
// THIS IS NOT THE CHAIR, which steers with its driven wheels and can turn on the spot: that is //chairsim. kinsim closes the
// loop for planner and controller code written against AckermannCmd, with no simulator.
#pragma once

#include <deque>
#include <limits>

namespace kinsim {

// Every value belongs to one vehicle and has no default: Model refuses a set that is not complete.
struct Params {
    static constexpr double kUnset = std::numeric_limits<double>::quiet_NaN();
    double wheelbase = kUnset;       // m
    double max_steer = kUnset;       // rad at the wheels, below pi / 2
    double steer_rate = kUnset;      // rad/s, the vehicle's (not the controller's limit)
    double accel_tau = kUnset;       // s, first-order lag of the acceleration
    double dead_time = kUnset;       // s, before the lag
    double accel_max = kUnset;       // m/s^2 the vehicle can do
    double decel_max = kUnset;       // m/s^2
    double kv = kUnset;              // path 0: speed loop, 1/s
    double t0 = kUnset, kt = kUnset, kb = kUnset;   // path 1: acceleration = kt (throttle - t0), braking = kb brake
    double drag = kUnset;            // m/s^2 per m/s, rolling + air (coasting)
    bool valid() const;
};

struct State {
    double x = 0, y = 0, heading = 0;   // ENU, rear axle
    double v = 0, a = 0, steer = 0;     // m/s, m/s^2, rad at the wheels (+ left)
    double t = 0;                       // s since start
};

struct Command {
    unsigned path = 2;                  // 0 speed with an |accel| limit, 1 pedals, 2 accel; any other brakes to a stand
    double steer = 0;                   // rad at the wheels, + LEFT (the contract)
    double speed = 0, accel = 0;
    double throttle = 0, brake = 0;
};

class Model {
public:
    // Throws std::invalid_argument when p is not valid().
    explicit Model(Params p, State s0 = {});
    // Advance by dt (s, > 0; any other step is ignored) under command c, held for the whole step. A command that is not
    // finite brakes to a stand with the steering held.
    void step(const Command& c, double dt);
    const State& state() const { return s_; }
    const Params& params() const { return p_; }
private:
    Params p_;
    State s_;
    std::deque<double> delay_;          // desired accelerations within the dead time
};

}  // namespace kinsim
