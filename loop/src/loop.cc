#include "loop.hh"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <set>

#include "chair/numbers.hh"
#include "chairsim/chair_plant.hh"
#include "sweep.hh"

namespace chairloop {
namespace {

using chair::Command;
constexpr double kTick = 0.01;
constexpr uint64_t kTickNs = 10000000, kStart = 100000000000ull;  // the clock does not begin at 0: that means "not known"

template <class T>
class Line {                                                     // what a stage says is heard later
public:
    void put(uint64_t ready, T v) { q_.push_back({ready, std::move(v)}); }
    bool take(uint64_t now, T& out) {
        bool any = false;
        while (!q_.empty() && q_.front().first <= now) out = std::move(q_.front().second), q_.pop_front(), any = true;
        return any;
    }

private:
    std::deque<std::pair<uint64_t, T>> q_;
};

const char* const kCommands[] = {"stop", "go", "slow", "creep", "wait", "yield", "detour", "back_up", "follow", "park", "hand_over"};
const char* const kReasons[] = {"none", "person", "group", "thing", "road", "crossing", "unknown_ground", "no_room", "step", "traffic", "goal", "asked", "fault", "brake", "no_stick", "no_pose", "no_map", "no_tracks"};
template <size_t N, class E> const char* word(const char* const (&names)[N], E e) { return size_t(e) < N ? names[size_t(e)] : "?"; }

chairsim::PlantParams plant() {
    chairsim::PlantParams p;                                     // the two guesses are chair_drive.json's; all else is the chair's table
    p.track_m = chair::num::track, p.wheel_speed_max = chair::num::speed_max + chair::num::turn_max * chair::num::track / 2, p.wheel_accel_max = chair::num::decel_sure, p.motor_tau_s = 0.15;
    p.pwm_min = 1000, p.pwm_trim = 1500, p.pwm_max = 2000, p.deadband = 0.02, p.v_max = chair::num::speed_max, p.v_reverse_max = chair::num::speed_back, p.w_max = chair::num::turn_max;
    return p;
}

struct Order { float v = 0, w = 0; uint64_t t_ns = 0; };

class Clocked {
public:
    Clocked(Cost& c) : c_(c), t_(std::chrono::steady_clock::now()) {}
    ~Clocked() {
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_).count();
        c_.sum_us += us, c_.max_us = std::max(c_.max_us, us), ++c_.n;
    }

private:
    Cost& c_;
    std::chrono::steady_clock::time_point t_;
};

// r road, k kerb or drop, p person, # thing, . way, , ground of unknown use, ? not seen; the chair looks up
char letter(chair::Cls c, chair::Use u, bool seen) {
    if (!seen || c == chair::Cls::unknown) return '?';
    if (c == chair::Cls::person) return 'p';
    if (c != chair::Cls::floor && c != chair::Cls::ramp) return c >= chair::Cls::wall ? '#' : 'k';
    return u == chair::Use::sidewalk ? '.' : u == chair::Use::unknown ? ',' : 'r';
}
void picture(const World& w, const chair::MapView& m) {
    const double c = std::cos(m.pose.heading), s = std::sin(m.pose.heading);
    for (int ix = 115; ix >= 60; --ix) {
        std::string a, b;
        for (int iy = 110; iy >= 50; --iy) {
            const size_t i = size_t(iy) * m.nx + size_t(ix);
            const double x = m.x0 + ix * m.res, y = m.y0 + iy * m.res;
            const bool hull = x < chair::num::hull_front && x > -chair::num::hull_rear && std::fabs(y) < chair::num::hull_side;
            const Place p = w.at(m.pose.x + x * c - y * s, m.pose.y + x * s + y * c);
            a += hull ? 'O' : letter(chair::Cls(m.cls[i]), chair::Use(m.use[i]), m.age[i] != 255), b += hull ? 'O' : letter(p.cls, p.use, true);
        }
        std::fprintf(stderr, "%5.2f %s  %s\n", double(m.x0 + ix * m.res), a.c_str(), b.c_str());
    }
}

// for eyes: the thing nearest to the outline, as the rules get it (a cell of the map, a track), and what truly is nearest: a person, something that stands
void holds(double t, const World& w, const Body& b, const Seen& s, const chair::Permit& permit, const std::string& why) {
    auto hull = [](double x, double y) { return std::hypot(std::max({-chair::num::hull_rear - x, 0.0, x - chair::num::hull_front}), std::max(std::fabs(y) - chair::num::hull_side, 0.0)); };
    struct At { double d = 99, x = 0, y = 0; int what = -1, more = 0; } cell, track, body, stands;
    auto least = [&](At& a, double x, double y, double half, int what, int more) { const double d = hull(x, y) - half; if (d < a.d) a = {d, x, y, what, more}; };
    const double c = std::cos(b.h), sn = std::sin(b.h);
    const chair::Pose2 to_map = chair::compose(chair::inverse(s.map.pose), s.pose.p), from_map = chair::inverse(to_map);
    for (uint32_t i = 0; s.map.valid() && i < uint32_t(s.map.nx) * s.map.ny; ++i) {
        const chair::Cls k = chair::Cls(s.map.cls[i]);
        if (k < chair::Cls::wall || k == chair::Cls::person) continue;
        const chair::Pose2 q = chair::compose(from_map, {s.map.x0 + (i % s.map.nx) * s.map.res, s.map.y0 + (i / s.map.nx) * s.map.res, 0});
        least(cell, q.x, q.y, 0.05, int(k), s.map.age[i]);
    }
    At closed;                                                   // the nearest cell that is not free for walking and that nobody can be seen on: unseen 1, ground of unknown use 2, a road or an edge 3
    int near_by[4] = {};                                         // how many of each within 0.3 m
    for (uint32_t i = 0; s.map.valid() && i < uint32_t(s.map.nx) * s.map.ny; ++i) {
        const chair::Cls k = chair::Cls(s.map.cls[i]);
        const chair::Use u = chair::Use(s.map.use[i]);
        const bool ground = k == chair::Cls::floor || k == chair::Cls::ramp;
        const int why = s.map.age[i] == 255 || k == chair::Cls::unknown ? 1 : ground ? (u == chair::Use::sidewalk ? 0 : u == chair::Use::unknown ? 2 : 3) : k == chair::Cls::kerb || k == chair::Cls::stairs_or_drop ? 3 : 0;
        if (!why) continue;
        const chair::Pose2 q = chair::compose(from_map, {s.map.x0 + (i % s.map.nx) * s.map.res, s.map.y0 + (i / s.map.nx) * s.map.res, 0});
        least(closed, q.x, q.y, 0.05, why, 0), near_by[why] += hull(q.x, q.y) < 0.3;
    }
    for (uint32_t i = 0; i < s.tracks.n; ++i) { const chair::Track& q = s.tracks.t[i]; const float dt = float(double(s.now_ns - s.tracks.t_ns) * 1e-9); const chair::Pose2 at = chair::compose(chair::inverse(s.pose.p), {q.x + q.vx * dt, q.y + q.vy * dt, 0}); least(track, at.x, at.y, q.radius, int(q.kind), int(q.id)); }
    std::vector<Person> all;
    w.around(b.x, b.y, 4, all);
    auto mine = [&](double x, double y) { return chair::Pose2{(x - b.x) * c + (y - b.y) * sn, -(x - b.x) * sn + (y - b.y) * c, 0}; };
    for (const Person& m : all) { const auto q = mine(m.x, m.y); least(body, q.x, q.y, m.half, int(m.id), 0); }
    for (double x = -3; x < 4; x += 0.05) for (double y = -3; y < 3; y += 0.05) { const chair::Cls k = w.at(b.x + x * c - y * sn, b.y + x * sn + y * c).cls; if (k >= chair::Cls::wall && k != chair::Cls::person) least(stands, x, y, 0.025, int(k), 0); }
    std::fprintf(stderr, "HOLDS %.1f %s/%s %s | not free: kind %d %.2f (%.2f %.2f), within 0.3 m: unseen %d, no use %d, road %d | thing cell %d %.2f (%.2f %.2f) age %d | track kind %d %.2f (%.2f %.2f) id %d | true person %d %.2f (%.2f %.2f) | true thing %d %.2f (%.2f %.2f) | map %s age %.0f ms, %u tracks age %.0f ms, epochs %u %u %u\n", t, word(kCommands, permit.command), word(kReasons, permit.reason), why.c_str(), closed.what, closed.d, closed.x, closed.y, near_by[1], near_by[2], near_by[3],
                 cell.what, cell.d, cell.x, cell.y, cell.more, track.what, track.d, track.x, track.y, track.more, body.what, body.d, body.x, body.y, stands.what, stands.d, stands.x, stands.y,
                 s.map.valid() ? "valid" : "NOT VALID", double(s.now_ns - s.map.t_ns) * 1e-6, s.tracks.n, double(s.now_ns - s.tracks.t_ns) * 1e-6, s.pose.epoch, s.map.epoch, s.tracks.epoch);
}

int every(double ms) { return std::max(1, int(std::lround(ms / (kTick * 1e3)))); }
uint64_t after(uint64_t now, double ms) { return now + uint64_t(ms * 1e6); }

}  // namespace

Row run(const Setup& setup, std::FILE* rec) {
    Row r;
    r.setup = setup;
    const Delays& d = setup.delay;
    auto world = make_world(setup.world, setup.density, setup.seed, setup.late);
    auto rules = make_rules(r.setup.who.rules);
    auto plans = make_plans(r.setup.who.plan);
    auto guards = make_guards(r.setup.who);
    auto sees = make_perception(r.setup.who, d, setup.seed);
    if (!world || !rules || !plans || !guards || !sees) {
        r.error = std::string("not in this build:") + (world ? "" : " world") + (rules ? "" : " rules") + (plans ? "" : " plan") + (guards ? "" : " follow/check") + (sees ? "" : " map/tracks");
        return r;
    }
    chairsim::ChairPlant chair(plant());
    chair.x = world->start.x, chair.y = world->start.y, chair.yaw = world->start.h;
    Body body = world->start;
    const Body begin = body;
    std::vector<Person> people;

    Line<chair::PoseAt> poses;
    Line<chair::Permit> permits;
    Line<chair::Plan> plan_line;
    Line<Order> orders;
    Seen seen;
    chair::Permit permit;
    chair::Plan plan, fresh;
    chair::Check check;
    Order order, asked;
    chair::Stick stick;
    chair::Wish wish;
    std::deque<chair::Wish> wishes;
    bool followed = false, engaged = false, resumes = false;
    size_t leg = 0;
    double stands = 0, longest = 0, brake_at = 0, stood = 0, flow = 0, asked_to_go = 0;
    std::string stands_for;
    int flows = 0, moves = 0;
    std::set<uint32_t> beside;
    Watch watch;
    uint64_t hash = 1469598103934665603ull;
    auto mix = [&](double v) { uint64_t b; std::memcpy(&b, &v, 8); for (int i = 0; i < 8; ++i) hash = (hash ^ ((b >> (8 * i)) & 255)) * 1099511628211ull; };
    auto say = [&](chair::WishKind k, chair::Pose2 at = {}, bool heading = false) { chair::Wish w; w.kind = k, w.at = at, w.has_heading = heading, w.source = 1, w.valid_ms = 2000; wishes.push_back(w); };
    auto next_goal = [&] { const bool park = world->end == End::pose && leg + 1 == world->route.size(); say(park ? chair::WishKind::park : chair::WishKind::goal, world->route[leg], park); };

    const int settle = int(std::lround(world->settle / kTick)), warm = 50, last = settle + warm + int(world->most / kTick);      // warm: pictures and poses come before the person says go
    for (int k = 0; k < last && !r.done; ++k) {
        const uint64_t now = kStart + uint64_t(k) * kTickNs;
        const double t = (k - settle - warm) * kTick;
        const bool counts = t >= 0;

        // the world goes on, and the chair with what last reached its controller
        world->step(body, kTick);
        orders.take(now, order);
        const bool drives = engaged && order.t_ns && now - order.t_ns <= uint64_t((chair::num::command_age_max + chair::num::brake_delay) * 1e9);
        chair.step_vw(drives ? order.v : 0, drives ? order.w : 0, kTick);
        body = {chair.x, chair.y, chair.yaw, chair.v, chair.w};
        mix(body.x), mix(body.y), mix(body.h), mix(body.v);

        if (k % 2 == 0) {                                        // the controller's estimate
            chair::PoseAt p;
            p.t_ns = now, p.epoch = 1, p.p = {body.x, body.y, body.h}, p.v = float(body.v), p.w = float(body.w), p.clock_err_ms = 1;
            poses.put(after(now, d.pose), p);
        }
        for (chair::PoseAt p; poses.take(now, p);) seen.pose = p, sees->pose(p);
        if (k % every(d.look_every) == 0) { Clocked c(r.cost["look"]); chair::PoseAt p; p.t_ns = now, p.epoch = 1, p.p = {body.x, body.y, body.h}, p.v = float(body.v), p.w = float(body.w); sees->look(now, *world, p); }

        // the person: says where to; says it again a second after the chair gave itself back or closed its brake
        stick.t_ns = now, stick.link = true, stick.button = false, stick.ahead = stick.right = 0;
        if (k == settle + warm) next_goal();                      // a goal is also the word to go
        if (counts && engaged && std::hypot(world->route[leg].x - body.x, world->route[leg].y - body.y) < 1.2 && leg + 1 < world->route.size()) ++leg, next_goal();
        const bool gives_back = permit.command == Command::hand_over && world->end != End::hand_over;
        if (counts && engaged && !stick.brake_closed && (stands > chair::num::stand_to_brake || (gives_back && stands > 1))) {
            stick.brake_closed = true, engaged = false, brake_at = t, ++r.handed;
            ++r.gave[(gives_back ? "chair: " : "brake: ") + stands_for + (plans->why().empty() ? "" : ", plan " + plans->why())];
        }
        if (counts && !engaged && r.handed && t - brake_at > 1 && t - asked_to_go > 1 && world->end != End::hand_over) say(chair::WishKind::go), asked_to_go = t, resumes = true;
        if (resumes && engaged && t - asked_to_go > 0.5) {       // it has forgotten where to: say it again
            resumes = false;
            if (!permit.has_goal) next_goal();
        }
        const bool asks = permit.command == Command::wait && permit.reason == chair::Reason::asked;      // "shall I park there so?"
        if (counts && asks && t - asked_to_go > 0.5) say(chair::WishKind::yes), asked_to_go = t;
        if (setup.wish > chair::num::speed_start && engaged && permit.v_max > 0 && permit.v_max < setup.wish - 0.05 && permit.command == Command::go && t - asked_to_go > 1) say(chair::WishKind::faster), asked_to_go = t;
        stick.driver = engaged ? chair::Driver::self : chair::Driver::nobody;

        const bool rule = k % every(d.rules_every) == 0, think = k % every(d.plan_every) == every(d.plan_every) / 2, drive = k % every(d.drive_every) == 0;
        if (rule || think || drive) { Clocked c(r.cost["know"]); seen.now_ns = now; sees->know(now, seen.map, seen.tracks), seen.views_ns = sees->views_ns(); }
        if (const char* at = rule ? std::getenv("LOOP_MAP") : nullptr; at && std::fabs(t - std::atof(at)) < 0.05 && seen.map.valid()) picture(*world, seen.map);      // for eyes: the map beside the truth
        if (rule) {
            if (!wishes.empty()) {
                wish = wishes.front(), wishes.pop_front();
                wish.seq = uint32_t(++moves), wish.t_ns = now;
                if (wish.kind != chair::WishKind::faster) sees->starts(now, seen.pose);
                if (wish.kind == chair::WishKind::go || wish.kind == chair::WishKind::goal || wish.kind == chair::WishKind::park) engaged = true, stick.brake_closed = false, stick.driver = chair::Driver::self, stands = 0;      // the grip on the stick opens it
            }
            Clocked c(r.cost["rules"]);
            if (plan.seq) rules->plan(plan);
            permits.put(after(now, d.rules), rules->step(seen, stick, wish));
        }
        permits.take(now, permit);
        if (think) {
            { Clocked c(r.cost["plan"]); plans->step(seen, permit, fresh); }
            plan_line.put(after(now, d.plan), fresh);
        }
        plan_line.take(now, plan);
        if (drive) {
            Sent q;
            { Clocked c(r.cost["guard"]); q = guards->step(seen, plan, permit, engaged); }
            followed = q.on_way, check = q.check, asked = {q.asked_v, q.asked_w, now};
            Order o{q.v, q.w, now};
            orders.put(after(now, d.command + chair::num::brake_delay * 1e3), o);
            if (counts) {
                r.permit_v += permit.fresh(now) ? permit.v_max : 0, r.asked_v += std::fabs(asked.v), r.sent_v += std::fabs(o.v);
                r.plan_v += plan.result == chair::PlanResult::good && plan.n_way ? std::fabs(plan.way[std::min(plan.n_way - 1, 5u)].v) : 0;
            }
        }
        if (!counts) continue;

        if (std::getenv("LOOP_THING") && k % 10 == 0 && (permit.command == Command::stop || permit.command == Command::hand_over)) holds(t, *world, body, seen, permit, rules->why());

        // what came of it
        watch.tick(t, now, *world, body, drives && (order.v != 0 || order.w != 0), permit, plan);
        world->around(body.x, body.y, 4, people);
        std::set<uint32_t> by;
        for (const Person& m : people) {
            double own;
            const double far = gap({body.x, body.y, body.h}, m.x, m.y, m.half, &own);
            r.least = std::min(r.least, far);
            if (std::fabs(body.v) > 0.3 && (far < 0.2 || (far < 0.3 && beside.count(m.id)))) {
                if (!beside.count(m.id)) ++r.close;
                by.insert(m.id);
            }
        }
        beside = by;
        const bool slow = std::fabs(body.v) < 0.05;
        stands = slow ? stands + kTick : 0, longest = std::max(longest, stands), stood += slow * kTick;
        flow += world->flow(), ++flows;
        if (slow) {
            const bool may = permit.fresh(now) && permit.v_max >= 0.05 && permit.command != Command::stop && permit.command != Command::wait && permit.command != Command::hand_over;
            float top = 0;
            for (uint32_t i = 0; i < plan.n_way && plan.way[i].t < 1.5f; ++i) top = std::max(top, std::fabs(plan.way[i].v));
            std::string q = !engaged ? "person" : !may ? std::string("rules ") + word(kCommands, permit.command) + "/" + word(kReasons, permit.reason) + (rules->why().empty() ? "" : " " + rules->why())
                          : plan.result != chair::PlanResult::good ? "plan " + plans->why() : top < 0.05 ? "plan stands"
                          : check.result == chair::CheckResult::stopped ? std::string("check ") + word(kReasons, check.reason) : !followed || std::fabs(asked.v) < 0.02 ? "follow" : "starts";
            r.stands[q] += kTick, stands_for = q;
        }

        const chair::Pose2 goal = world->route.back();
        const double left = std::hypot(goal.x - body.x, goal.y - body.y);
        r.off_m = left, r.off_deg = std::fabs(chair::wrap(goal.heading - body.h)) * 180 / chair::kPi, r.t = t + kTick;
        switch (world->end) {
            case End::reach: r.done = body.x >= world->finish_x || (leg + 1 == world->route.size() && left < 0.5); break;
            case End::pose: r.done = stands > 1 && left < 0.06 && r.off_deg < 3.5; break;
            case End::hand_over: r.done = stands > 3 && std::hypot(body.x - begin.x, body.y - begin.y) > 8 && permit.command != Command::go; break;
        }
        if (rec && drive) {
            std::fprintf(rec, "%.2f %.4f %.4f %.4f %.3f %.3f | %s %s %.2f %u %d | %d %u %s | %.3f %.3f | %d %s %.2f %.2f | %.2f", t, body.x, body.y, body.h, body.v, body.w, word(kCommands, permit.command),
                         word(kReasons, permit.reason), double(permit.v_max), permit.generation, int(permit.fresh(now)), int(plan.result), plan.n_way, plans->why().c_str(), double(asked.v), double(asked.w), int(check.result),
                         word(kReasons, check.reason), double(check.x), double(check.y), watch.nearest > 99 ? 99 : watch.nearest);
            if (k % 10 == 0) for (const Person& m : people) std::fprintf(rec, " %u:%.2f,%.2f", m.id, m.x, m.y);
            std::fputc('\n', rec);
        }
    }
    r.ok = true;
    const double all = std::max(r.t, kTick), steps = all / (d.drive_every * 1e-3);
    const double gone = world->finish_x < 1e8 ? body.x - begin.x : std::max(0.0, world->goal_way - (r.done ? 0 : r.off_m));
    r.pace = gone / all, r.stood = stood / all, r.longest = longest, r.flow = flow / std::max(1, flows);
    for (double* v : {&r.permit_v, &r.plan_v, &r.asked_v, &r.sent_v}) *v /= steps;
    r.touches = watch.touches;
    for (const Touch& q : r.touches) ++(q.stood() ? r.walked : r.hits);
    r.own = watch.chair, r.rolls = watch.rolls, r.theirs = watch.person;
    r.broken = watch.times, r.found = watch.found, r.hash = hash;
    return r;
}

}  // namespace chairloop
