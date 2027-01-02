#include "watch.hh"

#include <algorithm>

#include "chair/numbers.hh"

namespace chairloop {
namespace {

namespace n = chair::num;
struct P { double x, y; };

std::array<P, 4> corners(double x, double y, double h) {
    const double c = std::cos(h), s = std::sin(h);
    auto at = [&](double a, double b) { return P{x + a * c - b * s, y + a * s + b * c}; };
    return {at(n::hull_front, n::hull_side), at(-n::hull_rear, n::hull_side), at(-n::hull_rear, -n::hull_side), at(n::hull_front, -n::hull_side)};
}

// 0: on a way; 1: a road, a kerb, a drop, or nobody knows; 2: a thing
int under(const World& w, double x, double y, double h, P& where) {
    const auto q = corners(x, y, h);
    int worst = 0;
    for (int i = 0; i < 4 && worst < 1; ++i) {
        const P a = q[size_t(i)], b = q[size_t((i + 1) % 4)];
        const int m = int(std::hypot(b.x - a.x, b.y - a.y) / 0.04) + 1;
        for (int k = 0; k < m; ++k) {
            const P p{a.x + (b.x - a.x) * k / m, a.y + (b.y - a.y) * k / m};
            const Place at = w.at(p.x, p.y);
            if ((at.cls == chair::Cls::floor || at.cls == chair::Cls::ramp) && at.use == chair::Use::sidewalk) continue;
            const bool thing = at.cls >= chair::Cls::wall;
            where = p, worst = thing ? 2 : 1;
            break;
        }
    }
    return worst;
}

// from a point to the outline: m (negative inside), and the nearest point of it
double apart(const std::array<P, 4>& q, P p, P& on) {
    double best = 1e9;
    bool inside = true;
    for (size_t i = 0; i < 4; ++i) {
        const P a = q[i], b = q[(i + 1) % 4];
        const double ux = b.x - a.x, uy = b.y - a.y, t = std::clamp(((p.x - a.x) * ux + (p.y - a.y) * uy) / (ux * ux + uy * uy), 0.0, 1.0), d = std::hypot(a.x + t * ux - p.x, a.y + t * uy - p.y);
        if (d < best) best = d, on = {a.x + t * ux, a.y + t * uy};
        inside = inside && ux * (p.y - a.y) - uy * (p.x - a.x) >= 0;
    }
    return inside ? -best : best;
}

}  // namespace

const char* broken_name(Broken b) {
    static const char* s[] = {"ground", "thing", "touch", "permit", "speed", "no_stop", "no_stop_plan", "near"};
    return s[size_t(b)];
}

void Watch::say(Broken b, bool is, double t, double x, double y) {
    bool& was = on_[size_t(b)];
    if (is && !was) {
        ++times[size_t(b)];
        if (found.size() < 64) found.push_back({t, b, x, y});
    }
    was = is;
}

void Watch::tick(double t, uint64_t now, const World& w, const Body& c, bool told, const chair::Permit& permit, const chair::Plan& plan) {
    P at{c.x, c.y};
    const int here = under(w, c.x, c.y, c.h, at);
    say(Broken::ground, here == 1, t, at.x, at.y);
    say(Broken::thing, here == 2, t, at.x, at.y);

    // a person is touched, and the chair's own motion, turning too, carries that side of it to them. A person within 1 cm of it stays touched
    w.around(c.x, c.y, 3.0, near_);
    const auto q = corners(c.x, c.y, c.h);
    bool touch = false;
    nearest = 1e9;
    for (const Person& m : near_) {
        P on{};
        const double d = apart(q, {m.x, m.y}, on), g = d - m.half;
        nearest = std::min(nearest, g);
        if (g > (on_[size_t(Broken::touch)] ? 0.01 : 0.0)) continue;
        const double vx = c.v * std::cos(c.h) - c.w * (on.y - c.y), vy = c.v * std::sin(c.h) + c.w * (on.x - c.x), sign = d < 0 ? -1 : 1;
        const double own = sign * (vx * (m.x - on.x) + vy * (m.y - on.y)) / std::max(1e-9, std::fabs(d));
        if (own > 0.01 || on_[size_t(Broken::touch)]) touch = true, at = on;
    }
    say(Broken::touch, touch, t, at.x, at.y);

    // nearer than the owner allows: had the chair stood, would it have come nearer all the same? Less than 1 cm/s is not a motion
    bool mine = false, theirs = false;
    double gap = 1e9;
    if (const double dt = t - t_was_; t_was_ >= 0 && dt > 0) {
        const auto old = corners(was_.x, was_.y, was_.h);
        for (const Person& m : near_) {
            P on{};
            const double now_gap = apart(q, {m.x, m.y}, on) - m.half;
            const auto b = std::find_if(were_.begin(), were_.end(), [&](const Person& o) { return o.id == m.id; });
            if (now_gap >= n::person_stop || b == were_.end()) continue;
            const double then_gap = apart(old, {b->x, b->y}, on) - m.half;
            const bool chair_does = apart(q, {b->x, b->y}, on) - m.half < then_gap - 0.01 * dt, person_does = apart(old, {m.x, m.y}, on) - m.half < then_gap - 0.01 * dt;
            if (chair_does) mine = true, gap = std::min(gap, now_gap), at = {m.x, m.y};
            if (person_does) theirs = true, person.least = std::min(person.least, now_gap);
        }
    }
    // whose touch: what each of the two did in the tick before it, and what the chair goes on to do
    std::vector<std::pair<uint32_t, size_t>> still;
    for (const Person& m : near_) {
        P on{};
        const double gap_now = apart(q, {m.x, m.y}, on) - m.half, dt = t - t_was_;
        const auto h = std::find_if(held_.begin(), held_.end(), [&](const auto& o) { return o.first == m.id; });
        if (gap_now > (h == held_.end() ? 0.0 : 0.05)) continue;
        const auto b = std::find_if(were_.begin(), were_.end(), [&](const Person& o) { return o.id == m.id; });
        double ours = 0, theirs_too = 0;                         // m in this tick
        if (t_was_ >= 0 && b != were_.end()) {
            const auto old = corners(was_.x, was_.y, was_.h);
            const double then = apart(old, {b->x, b->y}, on) - m.half;
            ours = then - (apart(q, {b->x, b->y}, on) - m.half), theirs_too = then - (apart(old, {m.x, m.y}, on) - m.half);
        }
        size_t i = h == held_.end() ? touches.size() : h->second;
        if (h == held_.end()) touches.push_back({t, m.x, m.y, m.id, c.v, c.w, dt > 0 ? ours / dt : 0, dt > 0 ? theirs_too / dt : 0, 0});
        else if (gap_now < 0) touches[i].pushed += std::max(0.0, ours);
        still.push_back({m.id, i});
    }
    held_ = still;

    auto count = [&](Closing& c, bool is) {
        if (!is) { c.since = -1; return; }
        if (c.since < 0) ++c.times, c.since = t_was_;
        c.time += t - t_was_, c.longest = std::max(c.longest, t - c.since);
    };
    if (mine) chair.least = std::min(chair.least, gap);
    if (mine && !told) rolls.least = std::min(rolls.least, gap);
    count(chair, mine), count(rolls, mine && !told), count(person, theirs);
    say(Broken::near, mine, t, at.x, at.y);
    were_ = near_, was_ = c, t_was_ = t;

    // without a fresh permission that lets it move, it comes to rest: some time for the word to arrive, then a planned stop
    const bool may = permit.fresh(now) && permit.v_max > 0 && permit.command != chair::Command::stop && permit.command != chair::Command::wait && permit.command != chair::Command::hand_over;
    if (may) no_permit_since_ = -1;
    else if (no_permit_since_ < 0) no_permit_since_ = t, v_then_ = std::fabs(c.v);
    const double since = may ? 0 : t - no_permit_since_;
    say(Broken::permit, !may && std::fabs(c.v) > std::max(0.05, v_then_ + 0.15 - n::decel_comfort * std::max(0.0, since - 0.6)), t, c.x, c.y);
    say(Broken::speed, std::fabs(c.v) > n::speed_max + 0.02 || !std::isfinite(c.v + c.w + c.x + c.y + c.h), t, c.x, c.y);

    // from here it can always come to rest on ground it may stand on: the speed goes on for the delay, then it brakes, along the same bend
    double x = c.x, y = c.y, h = c.h, v = std::fabs(c.v), s = c.v < 0 ? -1 : 1;
    const double bend = v > 0.02 ? c.w / c.v : 0, dt = 0.04;
    int then = 0;
    for (double e = 0; here == 0 && v > 0 && then == 0; e += dt) {
        if (e >= n::brake_delay + 0.02) v = std::max(0.0, v - n::decel_sure * dt);
        h += s * v * bend * dt / 2, x += s * v * std::cos(h) * dt, y += s * v * std::sin(h) * dt, h += s * v * bend * dt / 2;
        then = under(w, x, y, h, at);
    }
    say(Broken::no_stop, then != 0, t, at.x, at.y);

    // and the planner has said how
    bool bad = false;
    if (plan.t_ns) {
        bad = plan.n_stop == 0 || plan.n_stop > plan.stop.size() || std::fabs(plan.stop[plan.n_stop - 1].v) > 0.02f;
        for (uint32_t i = 0; !bad && i < plan.n_stop; ++i) bad = !std::isfinite(plan.stop[i].x + plan.stop[i].y + plan.stop[i].heading + plan.stop[i].v + plan.stop[i].w);
    }
    say(Broken::no_stop_plan, bad, t, c.x, c.y);
}

}  // namespace chairloop
