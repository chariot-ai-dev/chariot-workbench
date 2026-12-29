// chair_files_test: what load_chair accepts and refuses. Argument 1: the tracked chair_drive.json. The geometry is made up
// here: the chair's own is generated in the chariot master.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "chairsim/chair_files.hh"

using namespace chairsim;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static std::string tmp(const std::string& name, const std::string& text) {
    const char* d = std::getenv("TEST_TMPDIR");
    const std::string p = std::string(d ? d : ".") + "/" + name;
    std::ofstream(p) << text;
    return p;
}
static std::string swap(std::string s, const std::string& a, const std::string& b) {
    const size_t i = s.find(a);
    CHECK(i != std::string::npos, "the test's own text lacks '%s'", a.c_str());
    return i == std::string::npos ? s : s.replace(i, a.size(), b);
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const std::string drive_path = argv[1];
    std::stringstream ss; ss << std::ifstream(drive_path).rdbuf();
    const std::string drive = ss.str();
    // a note that names a key before the key itself: a search for the name would read the wrong place
    const std::string geo = R"({"note": "track_m: 9", "track_m": 0.5, "wheel_radius_m": 0.2,
        "footprint": {"front_m": 0.7, "rear_m": 0.1, "half_width_m": 0.3, "height_m": 1.0}})";
    const std::string g = tmp("geometry.json", geo);
    Chair c; std::string err;
    CHECK(load_chair(g, drive_path, c, &err), "refused: %s", err.c_str());
    CHECK(c.plant.valid() && c.plant.track_m == 0.5 && c.wheel_radius_m == 0.2, "geometry");
    CHECK(c.footprint.front_m == 0.7 && c.footprint.rear_m == 0.1 && c.footprint.half_width_m == 0.3, "outline");
    CHECK(c.guessed.find("wheel_accel_max_mps2") != std::string::npos, "braking and speeding up are a guess: '%s'", c.guessed.c_str());

    auto refused = [&](const std::string& what, const std::string& gp, const std::string& dp) {
        Chair q; q.wheel_radius_m = 7; std::string e;
        const bool ok = load_chair(gp, dp, q, &e);
        CHECK(!ok && !e.empty() && q.wheel_radius_m == 7, "%s was accepted", what.c_str());
        std::printf("refused, %s: %s\n", what.c_str(), e.substr(e.rfind('/') + 1).c_str());
    };
    refused("no geometry file", g + ".none", drive_path);
    refused("no track", tmp("g1.json", swap(geo, "\"track_m\": 0.5, ", "")), drive_path);
    refused("track 0", tmp("g2.json", swap(geo, "\"track_m\": 0.5", "\"track_m\": 0")), drive_path);
    refused("track as text", tmp("g3.json", swap(geo, "\"track_m\": 0.5", "\"track_m\": \"0.5\"")), drive_path);
    refused("no outline", tmp("g4.json", R"({"track_m": 0.5, "wheel_radius_m": 0.2})"), drive_path);
    refused("broken JSON", tmp("g5.json", geo.substr(0, 40)), drive_path);
    refused("not an object", tmp("g6.json", "[]"), drive_path);
    refused("a drive value without a status", g, tmp("d1.json", swap(drive, "\"status\": \"guess\", ", "")));
    refused("a null drive value", g, tmp("d2.json", swap(drive, "\"value\": 1.0", "\"value\": null")));
    refused("acceleration 0", g, tmp("d3.json", swap(drive, "\"value\": 1.0", "\"value\": 0")));
    refused("servo range upside down", g, tmp("d4.json", swap(drive, "\"value\": 2000", "\"value\": 1200")));
    refused("a drive file that is a list", g, tmp("d5.json", "[1]"));
    std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
