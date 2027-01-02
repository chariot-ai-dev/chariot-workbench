// errors.hh: how wrong the drawn views are. Wrong cells are patches that lie in the world, not single random cells; a distance is wrong by
// object, not by cell.
//   none      no errors       raw   all of the figures
//   repaired  the same classes, the distances as the decoder is to give them when the floor is its ruler: expected, not measured
// THE FIGURES HERE ARE INVENTED: round numbers of a plausible size, so that everything runs without others. Those that were measured on a network
// belong to that network and lie beside it, in a file that figures=FILE names (Figures::read). Every row says which were used.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>

#include "chair/chair.hh"

namespace chairloop {

struct Figures {
    // What a kind of cell is taken for. stays: share of the patches that never come right; turns: m until the others do
    struct Row { double stays, turns; struct { double share; chair::Cls cls; chair::Use use; } to[4]; };
    struct Band { double bias, half; };                          // of a distance, at 0.65, 1.5, 3 and 5.75 m; half of the cells are within bias +- half
    std::string name = "INVENTED";
    Row walk{0.5, 0.5, {{0.02, kFloor, chair::Use::road}, {0.01, kFloor, chair::Use::terrain}, {0.01, chair::Cls::stairs_or_drop, kNo}, {0.005, kThing, kNo}}},
        road{0.5, 0.5, {{0.05, kFloor, chair::Use::sidewalk}, {0.01, kThing, kNo}, {0, kNone, kNo}, {0, kNone, kNo}}},
        grass{0.5, 0.5, {{0.05, kFloor, chair::Use::sidewalk}, {0.02, kFloor, chair::Use::road}, {0.01, kThing, kNo}, {0, kNone, kNo}}},
        person{0.2, 0.5, {{0.05, kThing, kNo}, {0.005, kFloor, chair::Use::sidewalk}, {0, kNone, kNo}, {0, kNone, kNo}}},
        thing{0.2, 0.5, {{0.005, kFloor, chair::Use::sidewalk}, {0, kNone, kNo}, {0, kNone, kNo}, {0, kNone, kNo}}},
        small{0.2, 0.5, {{0.02, kFloor, chair::Use::sidewalk}, {0, kNone, kNo}, {0, kNone, kNo}, {0, kNone, kNo}}};
    Band far_person[4] = {{.1, .2}, {.1, .1}, {.05, .05}, {0, .05}}, far_thing[4] = {{.2, .1}, {.2, .1}, {.2, .1}, {.1, .1}}, far_ground[4] = {{.1, 0}, {.1, 0}, {.1, 0}, {.1, 0}};
    double mended[4] = {.05, .05, .05, .05};                     // the bias of things and people that is expected after the repair
    double unsure = 0.3, bend = 1;                               // of the wrong cells: the share under 200 of 255 in confidence, and how the others rise from there
    double same = 0.7;                                           // how much of an object's error stays from picture to picture

    // One line a figure: `name WORD`, `walk STAYS TURNS SHARE CLS USE ...` (numbers of chair::Cls and chair::Use; road grass person thing small alike),
    // `far_person BIAS HALF` four times in a line (far_thing, far_ground), `mended` four, `same` one, `sure` UNSURE BEND. All of them, or it is refused: no mixture.
    bool read(const std::string& path) {
        std::ifstream f(path);
        unsigned got = 0;
        for (std::string line; std::getline(f, line);) {
            std::istringstream in(line);
            std::string k;
            if (!(in >> k) || k[0] == '#') continue;
            auto row = [&](Row& r) {
                in >> r.stays >> r.turns;
                bool ok = bool(in) && r.turns > 0;
                for (auto& t : r.to) { int c, u; if (in >> t.share >> c >> u) t.cls = chair::Cls(c), t.use = chair::Use(u); else t = {0, kNone, kNo}; }
                return ok;
            };
            auto bands = [&](Band (&b)[4]) { for (Band& q : b) in >> q.bias >> q.half; return bool(in); };
            bool ok = true;
            unsigned bit = 0;
            if (k == "name") ok = bool(in >> name), bit = 1;
            else if (k == "walk") ok = row(walk), bit = 2;
            else if (k == "road") ok = row(road), bit = 4;
            else if (k == "grass") ok = row(grass), bit = 8;
            else if (k == "person") ok = row(person), bit = 16;
            else if (k == "thing") ok = row(thing), bit = 32;
            else if (k == "small") ok = row(small), bit = 64;
            else if (k == "far_person") ok = bands(far_person), bit = 128;
            else if (k == "far_thing") ok = bands(far_thing), bit = 256;
            else if (k == "far_ground") ok = bands(far_ground), bit = 512;
            else if (k == "mended") { for (double& m : mended) in >> m; ok = bool(in), bit = 1024; }
            else if (k == "same") ok = bool(in >> same) && same >= 0 && same <= 1, bit = 2048;
            else if (k == "sure") ok = bool(in >> unsure >> bend) && unsure > 0 && unsure < 1, bit = 4096;
            else ok = false;
            if (!ok) return false;
            got |= bit;
        }
        return got == 8191;
    }

private:
    static constexpr chair::Cls kFloor = chair::Cls::floor, kThing = chair::Cls::other_obstacle, kNone = chair::Cls::unknown;
    static constexpr chair::Use kNo = chair::Use::unknown;
};

class Errors {
public:
    enum class Profile : uint8_t { none, raw, repaired };
    static bool named(const std::string& s, Profile& p) {
        if (s == "none") p = Profile::none;
        else if (s == "raw") p = Profile::raw;
        else if (s == "repaired") p = Profile::repaired;
        else return false;
        return true;
    }
    Errors(Profile p, uint64_t seed, const Figures& f = {}) : p_(p), seed_(seed * 0x9E3779B97F4A7C15ull + 77), f_(f) {}

    struct Cell { chair::Cls cls; chair::Use use; uint8_t sure; };
    // What the network says of a cell: of the thing `object` (a person's number; 0: the place itself), met at x, y in the world. low: a thing under 25 cm.
    // travel: m the chair has gone so far; what it sees wrong, it sees right again after a while, or never
    Cell cell(chair::Cls cls, chair::Use use, bool low, uint32_t object, double x, double y, double travel) const {
        using chair::Cls;
        using chair::Use;
        const Cell right{cls, use, 254};
        if (p_ == Profile::none || cls == Cls::unknown) return right;
        const bool floor = cls == Cls::floor || cls == Cls::ramp;
        const Figures::Row& r = floor ? (use == Use::road ? f_.road : use == Use::terrain ? f_.grass : f_.walk) : cls == Cls::person ? f_.person : low ? f_.small : f_.thing;
        // patches with crooked edges
        const double a = object ? x * 3 : x + 0.2 * std::sin(2.9 * y + double(seed_ % 7)), b = object ? y * 3 : y + 0.2 * std::sin(3.3 * x + double(seed_ % 5));
        const uint64_t at = mix(mix(mix(seed_, uint64_t(int64_t(std::floor(a / kPatch)))), uint64_t(int64_t(std::floor(b / kPatch)))), uint64_t(&r == &f_.walk ? 1 : &r == &f_.road ? 2 : &r == &f_.grass ? 3 : 4) * 100000 + object);
        const bool stays = part(mix(at, 1)) < r.stays;
        double u = part(mix(at, stays ? 2 : 1000 + uint64_t(travel / r.turns + part(mix(at, 3)))));
        for (const auto& t : r.to) {
            if (t.share <= 0) break;
            if (u < t.share) {
                const double c = part(mix(mix(at, 5), uint64_t(u * 1e6)));      // sure of it all the same
                return {t.cls, t.use, uint8_t(c < f_.unsure ? 120 + c / f_.unsure * 80 : 200 + 54 * std::pow((c - f_.unsure) / (1 - f_.unsure), f_.bend))};
            }
            u -= t.share;
        }
        return right;
    }
    // By what the distance is multiplied. dice: a standard normal number for this object in this picture, and one for it in all pictures
    double stretch(chair::Cls cls, double metres, uint32_t object, double x, double y, uint32_t picture) const {
        using chair::Cls;
        if (p_ == Profile::none) return 1;
        const bool floor = cls == Cls::floor || cls == Cls::ramp, raw = p_ == Profile::raw;
        const Figures::Band* q = cls == Cls::person ? f_.far_person : floor ? f_.far_ground : f_.far_thing;
        static constexpr double mid[4] = {0.65, 1.5, 3, 5.75};
        int i = 0;
        while (i < 2 && metres > mid[i + 1]) ++i;
        const double f = std::clamp((metres - mid[i]) / (mid[i + 1] - mid[i]), 0.0, 1.0);
        auto at = [&](auto get) { return get(i) * (1 - f) + get(i + 1) * f; };
        const double bias = raw ? at([&](int k) { return q[k].bias; }) : floor ? 0.01 : at([&](int k) { return f_.mended[k]; });
        const double sigma = at([&](int k) { return q[k].half; }) / 0.6745;
        if (sigma <= 0) return 1 + bias;
        const uint64_t who = object ? mix(seed_ + 9, object) : mix(mix(seed_ + 9, uint64_t(int64_t(std::floor(x)))), uint64_t(int64_t(std::floor(y))));
        const double z = std::sqrt(f_.same) * normal(who) + std::sqrt(1 - f_.same) * normal(mix(who, picture));
        return std::max(0.3, 1 + bias + sigma * std::clamp(z, -2.5, 2.5));
    }

private:
    static constexpr double kPatch = 0.6;                       // m
    static uint64_t mix(uint64_t a, uint64_t b) {
        uint64_t z = a * 0x9E3779B97F4A7C15ull + b + 0x632BE59BD9B4E019ull;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull, z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    static double part(uint64_t h) { return double(mix(h, 11) >> 11) * 0x1p-53; }
    static double normal(uint64_t h) { return std::sqrt(-2 * std::log(1 - part(mix(h, 21)))) * std::cos(2 * chair::kPi * part(mix(h, 22))); }
    Profile p_;
    uint64_t seed_;
    Figures f_;
};

}  // namespace chairloop
