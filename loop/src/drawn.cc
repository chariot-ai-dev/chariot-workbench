// drawn.cc: small drawn places without a crowd: a sidewalk beside a road, a road across it, a narrow place, a tight corner, places to park in.
#include "chair/numbers.hh"
#include "hall.hh"

namespace chairloop {
namespace {

using chair::Cls;
using chair::Use;
constexpr Place kWalk{Cls::floor, Use::sidewalk}, kRoad{Cls::floor, Use::road}, kWall{Cls::wall, Use::unknown}, kKerb{Cls::kerb, Use::unknown},
    kThing{Cls::other_obstacle, Use::unknown};

struct Patch { double x0, y0, x1, y1; Place is; };

class Drawn : public World {
public:
    double sets_off = 1e9;                                       // the chair's front there: the first person walks
    std::vector<Patch> ground;                                   // the last one that covers a point says what is there; none: unknown
    std::vector<Person> people;
    Place at(double x, double y) const override {
        for (auto q = ground.rbegin(); q != ground.rend(); ++q)
            if (x >= q->x0 && x < q->x1 && y >= q->y0 && y < q->y1) return q->is;
        return {};
    }
    void step(const Body& c, double dt) override { if (c.x + chair::num::hull_front > sets_off && !people.empty() && people[0].vy == 0 && people[0].y > 2) people[0].vy = -1.5; for (Person& p : people) p.x += p.vx * dt, p.y += p.vy * dt; }
    void around(double x, double y, double reach, std::vector<Person>& out) const override {
        out.clear();
        for (const Person& p : people) if (std::hypot(p.x - x, p.y - y) < reach) out.push_back(p);
    }
};

}  // namespace

std::vector<std::string> world_names() {
    return {"with", "against", "both", "across", "streams", "busy", "mixed", "sidewalk", "kerb", "narrow", "corner", "stepout", "alley", "field", "park_nose", "park_back", "park_side"};
}

std::unique_ptr<World> make_world(const std::string& name, double density, uint64_t seed, double late) {
    const bool narrow = !name.empty() && name.back() == '8';            // busy8 mixed8 across8: the halls of the first tables
    auto hall = std::make_unique<Hall>(narrow ? name.substr(0, name.size() - 1) : name, density, seed, late, narrow);
    if (!hall->name.empty()) return hall;
    auto d = std::make_unique<Drawn>();
    Dice dice(seed, 7);
    const double y = 0.3 * (dice.uniform() - 0.5), h = 0.2 * (dice.uniform() - 0.5);      // no two runs begin alike
    d->name = name, d->start = {0, y, h, 0, 0}, d->most = 90;
    auto strip = [&](double x0, double x1, double half) {        // pavement along x; the road on its right, a house on its left
        d->ground = {{x0 - 3, -half - 6, x1 + 3, -half, kRoad}, {x0 - 3, -half - 0.1, x1 + 3, -half, kKerb}, {x0 - 3, -half, x1 + 3, half, kWalk},
                     {x0 - 3, half, x1 + 3, half + 0.3, kWall}};
    };
    if (name == "sidewalk") {
        strip(-2, 24, 1.1);
        d->route = {{20, 0, 0}};
    } else if (name == "kerb") {                                 // a road across: it stands before it and hands over
        strip(-2, 24, 1.1);
        d->ground.push_back({12, -7, 27, 1.1, kRoad});
        d->ground.push_back({12, -1.1, 12.1, 1.1, kKerb});
        d->route = {{20, 0, 0}};
        d->end = End::hand_over;
    } else if (name == "narrow") {                               // a thing against the house leaves 1.20 m between it and the kerb
        strip(-2, 24, 1.1);
        d->ground.push_back({8, 0.1, 9, 1.1, kThing});
        d->route = {{20, 0, 0}};
    } else if (name == "stepout" || name == "alley") {           // an opening between houses; out of it somebody walks at 1.5 m/s, or nobody does
        strip(-2, 24, 1.1);
        d->ground.push_back({-5, 1.1, 27, 6, kWall}), d->ground.push_back({10, 1.1, 11.2, 5, kWalk});
        d->route = {{20, 0, 0}};
        if (name == "stepout") d->people.push_back({10.6, 3.2, 0, 0, 0.22, 1}), d->sets_off = 10.6 - 0.5 - 0.15 * double(seed % 20);
    } else if (name == "field") {                                // nothing but ground, for tests that only need room
        d->ground = {{-500, -500, 500, 500, kWalk}};
        d->start = {0, 0, 0, 0, 0}, d->route = {{30, 0, 0}};
    } else if (name == "corner") {                               // to the left between walls, 1.60 m wide
        d->ground = {{-3, -3, 12, 12, kWall}, {-3, -0.8, 8.8, 0.8, kWalk}, {7.2, -0.8, 8.8, 11, kWalk}};
        d->route = {{6.2, 0, 0}, {8, 2.2, chair::kPi / 2}, {8, 8, chair::kPi / 2}};
    } else if (name == "park_nose" || name == "park_back" || name == "park_side") {      // a room, and a bay in its left wall, or a place along it
        d->ground = {{-4, -3, 7, 4, kWall}, {-3, -2, 6, 1.5, kWalk}};
        d->start = {0, -0.4 + y, h, 0, 0};
        d->end = End::pose, d->most = 120;
        const double deep = 0.95 * (chair::num::hull_front + chair::num::hull_rear);
        const double mid = (chair::num::hull_front - chair::num::hull_rear) / 2;
        if (name == "park_side") {
            d->ground.push_back({0.4, 1.0, 1.4, 1.5, kThing});
            d->ground.push_back({3.4, 1.0, 4.4, 1.5, kThing});
            d->route = {{2.4 - mid, 0.95, 0}};
        } else {
            d->ground.push_back({2.0, 1.5, 3.1, 1.5 + deep + 0.25, kWalk});
            const double at = 1.5 + deep / 2;
            d->route = {name == "park_nose" ? chair::Pose2{2.55, at - mid, chair::kPi / 2} : chair::Pose2{2.55, at + mid, -chair::kPi / 2}};
        }
    } else {
        return nullptr;
    }
    double x = d->start.x, z = d->start.y;
    for (const chair::Pose2& q : d->route) d->goal_way += std::hypot(q.x - x, q.y - z), x = q.x, z = q.y;
    return d;
}

}  // namespace chairloop
