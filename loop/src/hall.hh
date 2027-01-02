// hall.hh: the airport hall of crowd/hall.py in C++: same walkers' law (Karamouzas, Skinner, Guy, PRL 113, 238701, 2014, written from its formula), same
// scenes, same numbers; only the dice are others. tools/hall_check.py compares the two step by step.
#pragma once
#include <array>

#include "rng.hh"
#include "world.hh"

namespace chairloop {

class Hall : public World {
public:
    static constexpr double kLong = 30, kWide = 8, kFar = 20, kGoal = 24, kBody = 0.22, kDt = 0.05;
    // A hall repeats: along every kLong, and without walls to the sides, too. Every kWide, as in crowd/hall.py, who leaves the chair 4 m to its
    // left comes back 4 m to its right, in plain view: `narrow`, the first version of these worlds. Now every kFar: nobody comes back nearer than 10 m.
    Hall(const std::string& scene, double density, uint64_t seed, double late, bool narrow = false);

    Place at(double x, double y) const override;
    void step(const Body& chair, double dt) override;
    void around(double x, double y, double reach, std::vector<Person>& out) const override;
    double flow() const override;

    struct Walker { double x, y, vx, vy, wx, wy, home; bool late; };      // home: the y they keep to, NaN: none
    std::vector<Walker> p;
    bool walls = true;
    double wide = kWide;                                         // m across: between the walls, or until it repeats
    double noise = 0.15;                                         // m/s2
    void law(const Body& chair);                                 // the new speeds for the next kDt

private:
    void places();
    void nearest(double& dx, double& dy) const;
    void push(double wx, double wy, double vx, double vy, double r, double within, double& ax, double& ay) const;
    Dice dice_;
    double left_ = 0;                                            // s until the law speaks again
    std::vector<std::array<double, 2>> a_;
};

}  // namespace chairloop
