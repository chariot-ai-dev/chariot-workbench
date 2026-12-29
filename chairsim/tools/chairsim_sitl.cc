// chairsim_sitl: the simulated chair as the physics of the ArduPilot simulator (chairsim/sitl_json.hh).
//   chairsim_sitl <chair_plant.geometry.json> <chair_drive.json> [--port 9032] [--bind 127.0.0.1] [--log plant.csv]
//                 [--realtime 1] [--start x,y,heading_deg]
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "chairsim/chair_files.hh"
#include "chairsim/sitl_json.hh"

static std::atomic<bool> g_stop{false};

static int usage(const std::string& why) {
    std::fprintf(stderr, "chairsim_sitl: %s\nusage: chairsim_sitl <chair_plant.geometry.json> <chair_drive.json> [--port N] "
                         "[--bind address] [--log csv] [--realtime r] [--start x,y,heading_deg]\n", why.c_str());
    return 2;
}

int main(int argc, char** argv) {
    if (argc < 3) return usage("two files are needed");
    chairsim::Chair chair;
    std::string err;
    if (!chairsim::load_chair(argv[1], argv[2], chair, &err)) { std::fprintf(stderr, "chairsim_sitl: %s\n", err.c_str()); return 2; }
    chairsim::SitlJsonOptions o;
    o.tag = "chairsim_sitl";
    for (int i = 3; i < argc; i += 2) {
        const std::string k = argv[i];
        if (i + 1 >= argc) return usage(k + " needs a value");
        const char* v = argv[i + 1];
        char* end = nullptr;
        if (k == "--port") {
            const long n = std::strtol(v, &end, 10);
            if (*end || n < 1 || n > 65535) return usage("not a port: " + std::string(v));
            o.port = static_cast<uint16_t>(n);
        } else if (k == "--realtime") {
            o.realtime = std::strtod(v, &end);
            if (end == v || *end || !(o.realtime >= 0)) return usage("not a pace: " + std::string(v));
        } else if (k == "--start") {
            double h = 0;
            if (std::sscanf(v, "%lf,%lf,%lf", &o.x0, &o.y0, &h) != 3) return usage("not x,y,heading: " + std::string(v));
            o.h0 = h * M_PI / 180.0;
        } else if (k == "--bind") o.bind = v;
        else if (k == "--log") o.log_path = v;
        else return usage("unknown " + k);
    }
    std::signal(SIGTERM, [](int) { g_stop = true; });
    std::signal(SIGINT, [](int) { g_stop = true; });
    const auto& p = chair.plant;
    std::fprintf(stderr, "chairsim_sitl: track %.3f m, wheel speed up to %.2f m/s, change of speed up to %.2f m/s^2, lag %.3f s\n",
                 p.track_m, p.wheel_speed_max, p.wheel_accel_max, p.motor_tau_s);
    if (!chair.guessed.empty()) std::fprintf(stderr, "chairsim_sitl: GUESSED, not measured: %s\n", chair.guessed.c_str());
    return chairsim::run_sitl_json(p, o, g_stop, nullptr) ? 0 : 1;
}
