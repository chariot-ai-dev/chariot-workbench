// chair_plant.hh: the simulated chair: a KINEMATIC differential drive. Per wheel a first-order motor lag and one limit
// on the change of speed; no mass, no slip, no casters, no slope, no brake. It says nothing about the real chair's braking.
// State in a local ENU frame (x, y, yaw); body = base_link (x forward, y left, z up), the middle of the drive axle.
//
// TWO INPUTS, ONE PLANT:
//   step(pwm_left, pwm_right, dt)  ArduRover's skid-steer servo outputs (the simulator and the vehicle controller)
//   step_vw(v, w, dt)              body speed and yaw rate at base_link: clamped to [-v_reverse_max, v_max] and |w| <= w_max,
//                                  wheel speeds v -+ w track / 2, scaled down TOGETHER when one exceeds wheel_speed_max
//                                  (the curvature w / v is kept), then the same lag, limit and arc.
// The numbers come from files only (chair_files.hh): the defaults are NaN, valid() says whether all are set.
// tools/chair_plant.py is the same model in Python; CI compares the two.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

namespace chairsim {

struct PlantParams {
    static constexpr double kUnset = std::numeric_limits<double>::quiet_NaN();
    double track_m = kUnset, wheel_speed_max = kUnset, wheel_accel_max = kUnset, motor_tau_s = kUnset;
    double pwm_min = kUnset, pwm_trim = kUnset, pwm_max = kUnset, deadband = kUnset;
    // the body-command limits (step_vw); w_max <= 0: the wheels' own limit 2 * wheel_speed_max / track_m
    double v_max = kUnset, v_reverse_max = kUnset, w_max = 0.0;
    bool valid() const {
        for (double d : {track_m, wheel_speed_max, wheel_accel_max, motor_tau_s, pwm_min, pwm_trim, pwm_max, deadband,
                         v_max, v_reverse_max})
            if (!std::isfinite(d)) return false;
        return track_m > 0 && wheel_speed_max > 0 && wheel_accel_max > 0 && motor_tau_s > 0 && pwm_min < pwm_trim &&
               pwm_trim < pwm_max && deadband >= 0 && deadband < 1 && v_max > 0 && v_reverse_max >= 0;
    }
    double w_limit() const { return w_max > 0 ? w_max : 2.0 * wheel_speed_max / track_m; }
};

class ChairPlant {
public:
    explicit ChairPlant(const PlantParams& p) : p_(p) {}
    double x = 0, y = 0, yaw = 0, vl = 0, vr = 0, v = 0, w = 0, dvdt = 0;
    const PlantParams& params() const { return p_; }

    double u_of(double pwm) const {
        if (!(pwm >= 800 && pwm <= 2200)) return 0.0;                      // missing / invalid
        double u = (pwm - p_.pwm_trim) / (pwm > p_.pwm_trim ? p_.pwm_max - p_.pwm_trim : p_.pwm_trim - p_.pwm_min);
        u = std::max(-1.0, std::min(1.0, u));
        return std::fabs(u) < p_.deadband ? 0.0 : u;
    }
    // one wheel toward its speed command: the first-order lag (exact), then the acceleration limit
    double wheel_to(double vw, double v_cmd, double dt) const {
        const double v_lag = vw + (v_cmd - vw) * (1.0 - std::exp(-dt / p_.motor_tau_s));
        const double a = p_.wheel_accel_max * dt;
        return vw + std::max(-a, std::min(a, v_lag - vw));
    }
    double wheel(double vw, double pwm, double dt) const { return wheel_to(vw, u_of(pwm) * p_.wheel_speed_max, dt); }

    // ArduRover's servos. dt must be greater than 0; any other step is ignored.
    void step(double pwm_left, double pwm_right, double dt) {
        if (!(dt > 0)) return;
        const double v_old = v;
        vl = wheel(vl, pwm_left, dt);
        vr = wheel(vr, pwm_right, dt);
        integrate(v_old, dt);
    }

    // the body command (v m/s at base_link, w rad/s, + left)
    void step_vw(double v_cmd, double w_cmd, double dt) {
        if (!(dt > 0)) return;
        double vc, wc;
        wheel_cmds(v_cmd, w_cmd, vc, wc);
        const double v_old = v;
        vl = wheel_to(vl, vc, dt);
        vr = wheel_to(vr, wc, dt);
        integrate(v_old, dt);
    }
    // the wheel speed commands of a body command (limits applied; the curvature kept under saturation)
    void wheel_cmds(double v_cmd, double w_cmd, double& v_left, double& v_right) const {
        if (!std::isfinite(v_cmd) || !std::isfinite(w_cmd)) v_cmd = w_cmd = 0.0;
        v_cmd = std::max(-p_.v_reverse_max, std::min(p_.v_max, v_cmd));
        const double wl = p_.w_limit();
        w_cmd = std::max(-wl, std::min(wl, w_cmd));
        v_left = v_cmd - w_cmd * p_.track_m / 2.0;
        v_right = v_cmd + w_cmd * p_.track_m / 2.0;
        const double m = std::max(std::fabs(v_left), std::fabs(v_right));
        if (m > p_.wheel_speed_max) { const double k = p_.wheel_speed_max / m; v_left *= k; v_right *= k; }
    }

private:
    void integrate(double v_old, double dt) {
        v = (vr + vl) / 2.0;
        w = (vr - vl) / p_.track_m;
        const double yw = yaw;
        if (std::fabs(w) > 1e-9) {
            x += v / w * (std::sin(yw + w * dt) - std::sin(yw));
            y += -v / w * (std::cos(yw + w * dt) - std::cos(yw));
        } else {
            x += v * std::cos(yw) * dt;
            y += v * std::sin(yw) * dt;
        }
        yaw = std::atan2(std::sin(yw + w * dt), std::cos(yw + w * dt));
        dvdt = (v - v_old) / dt;
    }
    PlantParams p_;
};

}  // namespace chairsim
