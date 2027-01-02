// world.hh: what is true around the chair: ground, things and people, in metres in one fixed frame (x ahead at the start, y left).
// The stages never read it: perception (perception.hh) turns it into what the chair may know.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "chair/chair.hh"

namespace chairloop {

struct Place { chair::Cls cls = chair::Cls::unknown; chair::Use use = chair::Use::unknown; };

struct Person { double x = 0, y = 0, vx = 0, vy = 0, half = 0.22; uint32_t id = 0; bool late = false; };

struct Body { double x = 0, y = 0, h = 0, v = 0, w = 0; };        // the chair: middle of the rear axle

enum class End : uint8_t { reach, pose, hand_over };               // what a good run ends with: the goal; its pose; standing before something

class World {
public:
    virtual ~World() = default;
    virtual Place at(double x, double y) const = 0;
    virtual void step(const Body& chair, double dt) = 0;           // a small step; the people's law has its own, longer one
    virtual void around(double x, double y, double reach, std::vector<Person>& out) const = 0;   // nearest first is not promised
    virtual double flow() const { return 1; }                      // how fast the people get on, as a share of what they wish

    std::string name;
    Body start;
    std::vector<chair::Pose2> route;                               // the goals one after the other; the last one ends the run
    End end = End::reach;
    double finish_x = 1e9;                                          // or: across this line is there, too
    double goal_way = 0, settle = 0, most = 60;                    // m from the start to the end; s before the chair may go; s a run may take
};

// hall: with against both across streams busy mixed (crowd/hall.py); drawn: sidewalk kerb narrow corner, park_nose park_back park_side.
// Null: no such world.
std::unique_ptr<World> make_world(const std::string& name, double density, uint64_t seed, double late);
std::vector<std::string> world_names();

}  // namespace chairloop
