// stages.hh: the chain as the loop sees it: one small interface for each product core, and who stands behind it in this run.
//   "standin"  a simple right version of this folder (standins.cc): to start with, and to find out what a product core changes
//   "product"  the core of its own repository (product.cc), when it was there at build time
//   "apart"    (follow) the product's follower, but not in one step with its last check
//   "open"     forbids nothing (rules, check): only to find out which stage makes the chair stand
// "best" takes the product core if there is one, else the stand-in. Every row of a table says which one it was.
#pragma once
#include <memory>
#include <string>

#include "chair/chair.hh"
#include "world.hh"

namespace chairloop {

struct Seen { uint64_t now_ns = 0; chair::PoseAt pose; chair::MapView map; chair::Tracks tracks; chair::Nears nears; uint64_t views_ns = 0; };      // views_ns: capture of the newest picture of every camera

class Rules {
public:
    virtual ~Rules() = default;
    virtual chair::Permit step(const Seen&, const chair::Stick&, const chair::Wish&) = 0;
    virtual void plan(const chair::Plan&) {}                     // the newest one: whose room they measure
    virtual std::string why() const { return ""; }
};
class Plans {
public:
    virtual ~Plans() = default;
    virtual void step(const Seen&, const chair::Permit&, chair::Plan& out) = 0;
    virtual std::string why() const { return ""; }               // a word for the record
};
class Follows {
public:
    virtual ~Follows() = default;
    virtual bool step(uint64_t now_ns, const chair::PoseAt&, const chair::Plan&, float& v, float& w) = 0;
    virtual void left(const chair::Plan&, bool refused, float v, float w) { (void)refused, (void)v, (void)w; }      // what the last check made of it
};
class Checks {
public:
    virtual ~Checks() = default;
    virtual chair::Check check(const Seen&, float v, float w, bool by_hand) = 0;
};

// Follower and last check together, as the product calls them: 50 times a second the command that may leave.
struct Sent { float v = 0, w = 0, asked_v = 0, asked_w = 0; bool on_way = false; chair::Check check; };
class Guards {
public:
    virtual ~Guards() = default;
    virtual Sent step(const Seen&, const chair::Plan&, const chair::Permit&, bool self) = 0;      // self: false while nobody has told it to drive
};

// What the chair may know. look(): the cameras take a picture now. map(), tracks(): what has come out of pictures whose work was done by `now`.
class Perception {
public:
    virtual ~Perception() = default;
    virtual void pose(const chair::PoseAt&) = 0;
    virtual void look(uint64_t now_ns, const World&, const chair::PoseAt& truth) = 0;
    virtual void know(uint64_t now_ns, chair::MapView&, chair::Tracks&) = 0;
    virtual void starts(uint64_t, const chair::PoseAt&) {}        // a person says go: they stand for the ground under the chair, which no lens sees
    virtual uint64_t views_ns() const = 0;                       // capture of the newest picture that is in
};

struct Delays {                                                  // ms. Perception: measured on the board, capture to result
    double look_every = 67, look = 55, pose = 10, rules_every = 100, rules = 5, plan_every = 100, plan = 40, drive_every = 20, command = 20;
};

struct Names { std::string map = "truth", tracks = "truth", rules = "best", plan = "best", follow = "best", check = "best", errors = "repaired", figures, figures_name = "INVENTED"; };      // errors: of the drawn views (errors.hh), when map or tracks are the product's; figures: the file with measured ones

// Null: no such stage in this build. `name` becomes what "best" meant.
std::unique_ptr<Rules> make_rules(std::string& name);
std::unique_ptr<Plans> make_plans(std::string& name);
std::unique_ptr<Follows> make_follows(std::string& name);
std::unique_ptr<Checks> make_checks(std::string& name);
std::unique_ptr<Guards> make_guards(Names&);                     // follow and check: the product's one step when both are "product", else the two after each other
std::unique_ptr<Perception> make_perception(Names&, const Delays&, uint64_t seed);
std::unique_ptr<Perception> make_truth(const Delays&, uint64_t seed);      // perception.cc, by itself

// product.cc: null when the core was not there at build time
std::unique_ptr<Rules> product_rules();
bool rules_stand_in();                                           // the core says itself that it is only a stand-in with the final interface
std::unique_ptr<Plans> product_plans();
std::unique_ptr<Follows> product_follows(bool lenient);                // lenient: a refused command is not a refused plan, and the speed goes on from the measured one
std::unique_ptr<Checks> product_checks();
std::unique_ptr<Guards> product_guards();

}  // namespace chairloop
