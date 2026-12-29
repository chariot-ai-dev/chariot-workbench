// sitl_json_test: the simulator's side of the JSON physics, played over the loopback: the packet's layout, the frames, the
// reset after a restart, and what is ignored. The parameters are the test's own, not the chair's.
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "chairsim/sitl_json.hh"

using namespace chairsim;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static double field(const std::string& s, const std::string& key, int index = 0) {
    size_t i = s.find("\"" + key + "\":");
    if (i == std::string::npos) return NAN;
    i += key.size() + 3;
    if (s[i] == '[') ++i;
    while (index-- > 0) i = s.find(',', i) + 1;
    return std::strtod(s.c_str() + i, nullptr);
}

int main() {
    PlantParams p;
    p.track_m = 0.5; p.wheel_speed_max = 2; p.wheel_accel_max = 1; p.motor_tau_s = 0.1; p.pwm_min = 1000; p.pwm_trim = 1500;
    p.pwm_max = 2000; p.deadband = 0.02; p.v_max = 2; p.v_reverse_max = 1;

    {   // frames: the chair faces east (ENU yaw 0): ArduPilot's east is y, its heading 90 deg; left turn = negative yaw rate
        ChairPlant c(p);
        c.x = 3; c.y = 5; c.yaw = 0; c.v = 1; c.w = 0.5;
        const std::string s = state_json(c, 1.5, 1, 1);
        CHECK(field(s, "position", 0) == 4 && field(s, "position", 1) == 2, "position %s", s.c_str());
        CHECK(std::fabs(field(s, "attitude", 2) - M_PI / 2) < 1e-6, "heading %s", s.c_str());
        CHECK(field(s, "velocity", 0) == 0 && field(s, "velocity", 1) == 1, "velocity %s", s.c_str());
        CHECK(field(s, "gyro", 2) == -0.5 && field(s, "accel_body", 1) == -0.5 && field(s, "accel_body", 2) < -9.8, "imu %s", s.c_str());
    }

    // a free port: taken once, then given back
    int f = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t al = sizeof a;
    if (::bind(f, reinterpret_cast<sockaddr*>(&a), sizeof a) || ::getsockname(f, reinterpret_cast<sockaddr*>(&a), &al)) return 2;
    ::close(f);

    SitlJsonOptions o; o.port = ntohs(a.sin_port); o.realtime = 0;
    std::atomic<bool> stop{false};
    bool ran = false;
    std::thread th([&] { ran = run_sitl_json(p, o, stop, nullptr); });
    f = ::socket(AF_INET, SOCK_DGRAM, 0);
    timeval tv{0, 100000}; ::setsockopt(f, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    auto send = [&](uint32_t frame, uint16_t left, uint16_t right, uint16_t magic = 18458, uint16_t rate = 400) -> std::string {
        uint8_t b[40]; uint16_t pwm[16] = {left, 0, right};
        std::memcpy(b, &magic, 2); std::memcpy(b + 2, &rate, 2); std::memcpy(b + 4, &frame, 4); std::memcpy(b + 8, pwm, 32);
        ::sendto(f, b, sizeof b, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
        char r[1024]; const ssize_t n = ::recv(f, r, sizeof r, 0);
        return n > 0 ? std::string(r, size_t(n)) : "";
    };
    std::string s;
    for (int i = 0; i < 50 && s.empty(); ++i) s = send(1, 1500, 1500);   // until it listens
    CHECK(!s.empty() && s.back() == '\n', "no answer");
    CHECK(field(s, "position", 0) == 0 && field(s, "position", 1) == 0, "at rest it stands: %s", s.c_str());
    for (uint32_t k = 100; k < 900; ++k) s = send(k, 1800, 1800);        // 2 s forward
    CHECK(field(s, "position", 1) > 1.0 && std::fabs(field(s, "position", 0)) < 1e-9, "forward is east here: %s", s.c_str());
    const double y = field(s, "position", 1);
    CHECK(send(900, 1800, 1800, 1).empty(), "a packet with a wrong magic was answered");
    CHECK(send(900, 1800, 1800, 18458, 0).empty(), "a packet with rate 0 was answered");
    s = send(900, 1800, 1800);
    CHECK(field(s, "position", 1) > y && field(s, "position", 1) < y + 0.01, "one step on: %s", s.c_str());
    s = send(5, 1500, 1500);                                             // the simulator restarted
    CHECK(field(s, "position", 1) == 0 && field(s, "timestamp") < 0.01, "not reset: %s", s.c_str());
    stop = true; th.join(); ::close(f);
    CHECK(ran, "the loop failed");

    SitlJsonOptions bad = o; bad.bind = "not an address";
    CHECK(!run_sitl_json(p, bad, stop, nullptr), "listened on a wrong address");
    bad = o; bad.log_path = "/nonexistent/plant.csv";
    CHECK(!run_sitl_json(p, bad, stop, nullptr), "a log that cannot be written was accepted");
    std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
