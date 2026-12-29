// sitl_json.hh: the simulated chair as the physics of the ArduPilot simulator (its JSON backend). The simulator
// (--model JSON --sim-address <address> --sim-port-out <port>) sends a servo packet per physics step (SERVO1 = left,
// SERVO3 = right, skid steering) and waits for our state, one JSON line: its clock is the plant's. Paced to real time
// (realtime 1.0; 0 = as fast as the simulator). Frames: the plant in ENU from its start pose; ArduPilot gets NED from the
// start and a forward-right-down body; flat ground (roll = pitch = 0). A restart of the simulator (its frame counter goes
// back) resets the plant. Anyone who can send to the port drives the plant, so it listens on the loopback address
// unless told otherwise.
#pragma once
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <thread>

#include "chairsim/chair_plant.hh"

namespace chairsim {

struct SitlJsonOptions {
    std::string bind = "127.0.0.1";   // the address to listen on
    uint16_t port = 9032;          // UDP: SITL's --sim-port-out
    double x0 = 0, y0 = 0, h0 = 0; // ENU start (rad)
    double realtime = 1.0;         // sim / wall speed cap (0 = as fast as SITL)
    double pose_hz = 50.0;         // on_pose's rate
    std::string log_path;          // plant.csv (t, pwm_l, pwm_r, x, y, heading, v_l, v_r, v, w); "" = none
    const char* tag = "chairsim";
};

// The plant's state as ArduPilot wants it: NED from the start (x0, y0), forward-right-down body.
inline std::string state_json(const ChairPlant& p, double t_sim, double x0, double y0) {
    constexpr double kG = 9.80665;
    double yn = M_PI / 2 - p.yaw;
    yn = std::atan2(std::sin(yn), std::cos(yn));
    char out[768];
    std::snprintf(out, sizeof out,
        "{\"timestamp\":%.6f,\"imu\":{\"gyro\":[0,0,%.9f],\"accel_body\":[%.9f,%.9f,%.6f]},"
        "\"position\":[%.9f,%.9f,0],\"attitude\":[0,0,%.9f],\"velocity\":[%.9f,%.9f,0]}\n",
        t_sim, -p.w, p.dvdt, -p.v * p.w, -kG, p.y - y0, p.x - x0, yn, p.v * std::sin(p.yaw), p.v * std::cos(p.yaw));
    return out;
}

// Runs until stop; on_pose(t_sim, plant) at pose_hz (sim time). false when the port cannot be bound
// or the log cannot be written.
inline bool run_sitl_json(const PlantParams& pp, const SitlJsonOptions& o, const std::atomic<bool>& stop,
                          const std::function<void(double, const ChairPlant&)>& on_pose) {
    auto now_s = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(o.port); 
    if (fd < 0 || ::inet_pton(AF_INET, o.bind.c_str(), &a.sin_addr) != 1 || ::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) {
        std::fprintf(stderr, "[%s] cannot listen on UDP %s:%u\n", o.tag, o.bind.c_str(), o.port);
        if (fd >= 0) ::close(fd);
        return false;
    }
    timeval tv{0, 200000}; ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    FILE* log = o.log_path.empty() ? nullptr : std::fopen(o.log_path.c_str(), "w");
    if (!log && !o.log_path.empty()) {
        std::fprintf(stderr, "[%s] cannot write %s\n", o.tag, o.log_path.c_str());
        ::close(fd);
        return false;
    }
    if (log) std::fprintf(log, "t_s,pwm_left,pwm_right,x_m,y_m,yaw_rad,v_left,v_right,v,w\n");
    ChairPlant p(pp);
    p.x = o.x0; p.y = o.y0; p.yaw = o.h0;
    std::fprintf(stderr, "[%s] SITL JSON physics on UDP %s:%u, start ENU %.2f %.2f %.1f deg\n", o.tag, o.bind.c_str(), o.port, o.x0, o.y0,
                 o.h0 * 180 / M_PI);
    double t_sim = 0, wall0 = -1, next_pose = 0; uint32_t last_frame = 0; bool connected = false;
    uint8_t buf[256];
    while (!stop) {
        sockaddr_in from{}; socklen_t fl = sizeof from;
        const ssize_t n = ::recvfrom(fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr*>(&from), &fl);
        if (n != 40) continue;                                   // HHI16H: magic, rate, frame, pwm[16]
        uint16_t magic, rate; uint32_t frame; uint16_t pwm[16];
        std::memcpy(&magic, buf, 2); std::memcpy(&rate, buf + 2, 2); std::memcpy(&frame, buf + 4, 4); std::memcpy(pwm, buf + 8, 32);
        if (magic != 18458 || rate == 0) continue;
        if (connected && frame < last_frame) {                   // SITL restarted: the plant from the start
            p = ChairPlant(pp); p.x = o.x0; p.y = o.y0; p.yaw = o.h0; t_sim = 0; next_pose = 0; wall0 = now_s();
            std::fprintf(stderr, "[%s] SITL restarted: the plant from the start\n", o.tag);
        }
        if (!connected) { connected = true; wall0 = now_s(); std::fprintf(stderr, "[%s] SITL connected, %u Hz\n", o.tag, rate); }
        last_frame = frame;
        const double dt = 1.0 / rate;
        p.step(pwm[0], pwm[2], dt);
        t_sim += dt;
        if (t_sim >= next_pose) { if (on_pose) on_pose(t_sim, p); next_pose += 1.0 / o.pose_hz; }
        if (log) std::fprintf(log, "%.6f,%u,%u,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", t_sim, pwm[0], pwm[2], p.x, p.y, p.yaw, p.vl, p.vr, p.v, p.w);
        const std::string out = state_json(p, t_sim, o.x0, o.y0);
        ::sendto(fd, out.data(), out.size(), 0, reinterpret_cast<sockaddr*>(&from), fl);
        if (o.realtime > 0) {                                    // never ahead of the wall clock
            const double ahead = t_sim / o.realtime - (now_s() - wall0);
            if (ahead > 0.002) std::this_thread::sleep_for(std::chrono::duration<double>(ahead));
        }
    }
    if (log) std::fclose(log);
    ::close(fd);
    return true;
}

}  // namespace chairsim
