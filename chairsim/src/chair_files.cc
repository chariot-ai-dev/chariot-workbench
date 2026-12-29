#include "chairsim/chair_files.hh"

#include <cmath>
#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

namespace chairsim {
namespace {

using nlohmann::json;

json read(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot read " + path);
    try {
        return json::parse(f);
    } catch (const json::exception& e) {
        throw std::runtime_error(path + ": " + e.what());
    }
}

double number(const json& o, const char* key, const std::string& where) {
    if (!o.is_object() || !o.contains(key) || !o[key].is_number()) throw std::runtime_error(where + ": no number for " + key);
    const double v = o[key].get<double>();
    if (!std::isfinite(v)) throw std::runtime_error(where + ": " + key + " is not finite");
    return v;
}

double positive(const json& o, const char* key, const std::string& where) {
    const double v = number(o, key, where);
    if (v <= 0) throw std::runtime_error(where + ": " + key + " must be greater than 0");
    return v;
}

}  // namespace

bool load_chair(const std::string& geometry_path, const std::string& drive_path, Chair& out, std::string* err) {
    try {
        const json g = read(geometry_path), d = read(drive_path);
        Chair c;
        c.plant.track_m = positive(g, "track_m", geometry_path);
        c.wheel_radius_m = positive(g, "wheel_radius_m", geometry_path);
        const json fp = g.value("footprint", json::object());
        const std::string in_fp = geometry_path + ": footprint";
        c.footprint = {positive(fp, "front_m", in_fp), positive(fp, "rear_m", in_fp), positive(fp, "half_width_m", in_fp),
                       positive(fp, "height_m", in_fp)};

        const json values = d.is_object() ? d.value("values", json::object()) : json::object();
        const struct { const char* key; double* to; } keys[] = {
            {"wheel_speed_max_mps", &c.plant.wheel_speed_max}, {"wheel_accel_max_mps2", &c.plant.wheel_accel_max},
            {"motor_tau_s", &c.plant.motor_tau_s}, {"v_max_mps", &c.plant.v_max}, {"v_reverse_max_mps", &c.plant.v_reverse_max},
            {"deadband", &c.plant.deadband}, {"pwm_min", &c.plant.pwm_min}, {"pwm_trim", &c.plant.pwm_trim}, {"pwm_max", &c.plant.pwm_max}};
        for (const auto& k : keys) {
            const json e = values.value(k.key, json::object());
            *k.to = number(e, "value", drive_path + ": " + k.key);
            const auto s = e.find("status");
            const std::string status = s != e.end() && s->is_string() ? s->get<std::string>() : "";
            if (status != "measured" && status != "nominal" && status != "guess" && status != "convention")
                throw std::runtime_error(drive_path + ": " + k.key + " has no status (measured, nominal, guess, convention)");
            if (status == "guess") c.guessed += (c.guessed.empty() ? "" : ", ") + std::string(k.key);
        }
        if (!c.plant.valid()) throw std::runtime_error(drive_path + ": the values do not fit together");
        out = c;
        return true;
    } catch (const std::exception& e) {
        if (err) *err = e.what();
        return false;
    }
}

}  // namespace chairsim
