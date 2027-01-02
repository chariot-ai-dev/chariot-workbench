// watch.hh: what must hold on every tick, whoever decides. Its own geometry, from the drawn truth, sharing nothing with the stages or the stand-ins.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "chair/chair.hh"
#include "world.hh"

namespace chairloop {

enum class Broken : uint8_t { ground, thing, touch, permit, speed, no_stop, no_stop_plan, near, count };      // near: nearer than person_stop, and by its own motion nearer still
const char* broken_name(Broken);

struct Found { double t; Broken what; double x, y; };            // the first of each time it begins; odom

// Who closes a gap that is under person_stop: each tick is asked twice, with only the chair moved and with only the person moved.
struct Closing { double time = 0, longest = 0, least = 1e9; int times = 0; double since = -1; };      // s in all, s at a stretch, the smallest gap meanwhile, m

// A person is touched. It is the chair's touch too when it did not stand, whoever came: only a chair that had braked to rest was merely walked into.
struct Touch {
    double t = 0, x = 0, y = 0;                                  // when; where the person is
    uint32_t id = 0;
    double v = 0, w = 0, ours = 0, theirs = 0;                   // the chair's motion; m/s towards the other just before: that side of the chair, turning too, and the person
    double pushed = 0;                                           // m that the chair's own motion went on into them while it lasted
    bool stood() const { return v > -kStands && v < kStands && w > -kStands && w < kStands; }
    static constexpr double kStands = 0.02;                      // m/s, rad/s
};

class Watch {
public:
    static constexpr size_t kKinds = size_t(Broken::count);
    // one tick. told: the command that the chair obeys now is to move. permit: the last one that reached the planner. plan: the last one that reached the follower
    void tick(double t, uint64_t now_ns, const World&, const Body&, bool told, const chair::Permit&, const chair::Plan&);
    std::array<int, kKinds> times{};                             // how often each began
    std::vector<Found> found;
    Closing chair, rolls, person;                                // the chair's own motion; that part of it while it was told to stand already; the person's
    std::vector<Touch> touches;
    bool nears() const { return on_[size_t(Broken::near)]; }     // at this moment
    double nearest = 1e9;                                        // m, outline to a person, now

private:
    void say(Broken, bool is, double t, double x, double y);
    std::array<bool, kKinds> on_{};
    std::vector<Person> near_, were_;
    std::vector<std::pair<uint32_t, size_t>> held_;             // who is touched now, and its place in touches
    Body was_;
    double t_was_ = -1;
    double no_permit_since_ = -1, v_then_ = 0;
};

}  // namespace chairloop
