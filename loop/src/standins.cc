// standins.cc: STAND-INS, none of them is the chair's. Simple versions of the four deciding stages, so that the loop ran before the cores were
// there, and to compare a core with. They share sweep.hh with each other, which the product's stages must not.
#include "stages.hh"
#include "sweep.hh"

namespace chairloop {
namespace {

using chair::Command;
using chair::PlanResult;
using chair::Reason;

// ---- rules: go to the goal; slower the nearer somebody is on the way of the next second; stop when something is missing
class StandinRules : public Rules {
public:
    explicit StandinRules(bool open) : open_(open) {}
    chair::Permit step(const Seen& s, const chair::Stick& stick, const chair::Wish& wish) override {
        if (wish.seq != heard_) {
            heard_ = wish.seq;
            if (wish.kind == chair::WishKind::goal || wish.kind == chair::WishKind::park) goal_ = wish.at, has_ = true, park_ = wish.kind == chair::WishKind::park, ++out_.generation;
            if (wish.kind == chair::WishKind::go || wish.kind == chair::WishKind::resume) ++out_.generation;
            if (wish.kind == chair::WishKind::stop) has_ = false;
        }
        ++out_.seq, out_.t_ns = s.now_ns, out_.valid_ms = 500, out_.has_goal = has_, out_.goal = goal_, out_.room = float(n::person_slow);
        say(Command::stop, Reason::fault, 0);
        if (!s.map.valid() || !s.pose.t_ns || !s.tracks.t_ns || s.now_ns - s.map.t_ns > uint64_t(n::view_age_stop * 1e9) || s.now_ns - s.pose.t_ns > uint64_t(n::pose_age_max * 1e9)) return out_;
        if (stick.driver != chair::Driver::self || stick.brake_closed) return say(Command::stop, Reason::brake, 0), out_;
        if (!has_) return say(Command::stop, Reason::none, 0), out_;
        say(park_ ? Command::park : Command::go, Reason::none, n::speed_max);
        if (open_) return out_;
        double least = 99;
        const double dt = 0.1;
        chair::Pose2 p = s.pose.p;
        for (int k = 0; k <= 10; ++k) {                          // one second on as now
            for (uint32_t i = 0; i < s.tracks.n; ++i) {
                const chair::Track& t = s.tracks.t[i];
                double own;
                const double g = gap(p, t.x + t.vx * k * dt, t.y + t.vy * k * dt, t.radius, &own);
                if (own > 0.3) least = std::min(least, g);
            }
            p.heading += s.pose.w * dt, p.x += s.pose.v * std::cos(p.heading) * dt, p.y += s.pose.v * std::sin(p.heading) * dt;
        }
        if (least < n::person_stop) say(Command::wait, Reason::person, 0);
        else if (least < n::person_creep) say(Command::creep, Reason::person, n::speed_creep);
        else if (least < n::person_slow) say(Command::slow, Reason::person, n::speed_slow);
        return out_;
    }

private:
    void say(Command c, Reason r, double v) { out_.command = c, out_.reason = r, out_.v_max = float(v); }
    chair::Permit out_;
    chair::Pose2 goal_;
    bool open_, has_ = false, park_ = false;
    uint32_t heard_ = 0;
};

// ---- planner: 17 places beside the straight way to the goal times four speeds, each driven out for four seconds, the cheapest is taken
class StandinPlans : public Plans {
public:
    void step(const Seen& s, const chair::Permit& permit, chair::Plan& out) override {
        out.seq++, out.t_ns = s.now_ns, out.epoch = s.pose.epoch, out.permit_seq = permit.seq, out.generation = permit.generation, out.result = PlanResult::stop, out.n_way = 0;
        why_ = "permit";
        chair::Pose2 p = s.pose.p;                               // where it is now
        const double late = std::min(0.2, double(s.now_ns - s.pose.t_ns) * 1e-9), v0 = s.pose.v, w0 = s.pose.w;
        move(p, v0, w0, late);
        stop(p, v0, w0, out);
        const bool go = permit.fresh(s.now_ns) && permit.v_max > 0 && permit.has_goal && s.map.valid() && permit.command != Command::stop && permit.command != Command::wait && permit.command != Command::hand_over;
        if (!go) return;
        room_.make(s.map);
        const double left = std::hypot(permit.goal.x - p.x, permit.goal.y - p.y);
        if (left < 0.15) { why_ = "arrived"; return; }
        const double to = std::atan2(permit.goal.y - p.y, permit.goal.x - p.x), limit = std::min({double(permit.v_max), n::speed_max, std::sqrt(2 * 0.5 * n::decel_comfort * left)});
        double best = 1e9;
        const double room_now = room_.outline(p);
        for (int side = -8; side <= 8; ++side)
            for (double f : {1.0, 0.66, 0.33, 0.15}) {
                const double e = side * 0.2, c = cost(s, p, v0, w0, to, e, f * limit, room_now) + 0.25 * std::fabs(e - last_) + 1.5 * (1 - f);
                if (c < best) best = c, best_ = trial_;
                if (c == best) best_e_ = e;
            }
        if (best > 500) { why_ = "no way"; return; }
        last_ = best_e_;
        why_ = "way";
        out.result = PlanResult::good, out.n_way = kSteps + 1;
        for (int k = 0; k <= kSteps; ++k) out.way[size_t(k)] = best_[size_t(k)];
        stop(p, v0, best_[2].w, out);
    }
    std::string why() const override { return why_; }

private:
    static constexpr int kSteps = 40;
    static constexpr double kDt = 0.1;
    using Trial = std::array<chair::PlanPoint, kSteps + 1>;
    static void move(chair::Pose2& p, double v, double w, double dt) {
        p.heading += w * dt / 2, p.x += v * std::cos(p.heading) * dt, p.y += v * std::sin(p.heading) * dt, p.heading += w * dt / 2;
    }
    static void stop(chair::Pose2 p, double v, double w, chair::Plan& out) {
        const double bend = std::fabs(v) > 0.05 ? w / v : 0;
        for (out.n_stop = 0; out.n_stop < 24; ++out.n_stop) {
            out.stop[out.n_stop] = {float(out.n_stop * kDt), float(p.x), float(p.y), float(p.heading), float(v), float(v * bend)};
            if (v == 0) { ++out.n_stop; break; }
            const double v1 = v > 0 ? std::max(0.0, v - n::decel_comfort * kDt) : std::min(0.0, v + n::decel_comfort * kDt);
            move(p, (v + v1) / 2, (v + v1) / 2 * bend, kDt);
            v = v1;
        }
    }
    double cost(const Seen& s, chair::Pose2 p, double v, double w, double to, double e, double want, double room_now) {
        const double c = std::cos(to), d = std::sin(to), x0 = p.x, y0 = p.y;
        double sum = 0;
        trial_[0] = {0, float(p.x), float(p.y), float(p.heading), float(v), float(w)};
        for (int k = 1; k <= kSteps; ++k) {
            const double along = (p.x - x0) * c + (p.y - y0) * d + std::max(0.9, 1.2 * v), tx = x0 + along * c - e * d, ty = y0 + along * d + e * c;
            const double off = chair::wrap(std::atan2(ty - p.y, tx - p.x) - p.heading), most = std::min(n::turn_max, std::max(v, 0.1) / n::turn_radius_min);
            w += std::clamp(std::clamp(2.0 * off, -most, most) - w, -n::turn_accel_max * kDt, n::turn_accel_max * kDt);
            const double pace = want * std::clamp(1.2 - std::fabs(off), 0.3, 1.0);
            v += std::clamp(pace - v, -n::decel_comfort * kDt, n::accel_max * kDt);
            move(p, v, w, kDt);
            trial_[size_t(k)] = {float(k * kDt), float(p.x), float(p.y), float(p.heading), float(v), float(w)};
            const double t = k * kDt, r = room_.outline(p), fade = k < 25 ? 1 : 0.5;
            if (r < n::road_stop && r < room_now - 0.02) return 1e6;
            sum += kDt * (2.0 * std::max(0.0, 0.3 - r) / 0.3);
            for (uint32_t i = 0; i < s.tracks.n; ++i) {
                const chair::Track& q = s.tracks.t[i];
                double own;
                const double g = gap(p, q.x + q.vx * t, q.y + q.vy * t, q.radius, &own), part = std::clamp(v / 0.3, 0.15, 1.0) * fade;
                if (g < 0.8) sum += kDt * part * (12 * (0.8 - g) * (0.8 - g) / 0.64 + (g < 0.3 ? 60 * (0.3 - g) * (0.3 - g) / 0.09 : 0));
            }
        }
        return sum + 1.0 * (n::speed_max * 4 - ((p.x - x0) * c + (p.y - y0) * d)) + 0.3 * std::fabs(e);
    }
    Room room_;
    Trial trial_{}, best_{};
    double last_ = 0, best_e_ = 0;
    std::string why_;
};

// ---- follower: the plan's speeds at this moment, put right by how far beside it the chair is
class StandinFollows : public Follows {
public:
    bool step(uint64_t now, const chair::PoseAt& p, const chair::Plan& plan, float& v, float& w) override {
        v = w = 0;
        if (!plan.t_ns || plan.epoch != p.epoch || now < plan.t_ns || now - p.t_ns > uint64_t(n::pose_age_max * 1e9)) return false;
        const double t = double(now - plan.t_ns) * 1e-9;
        const bool way = plan.result == PlanResult::good && plan.n_way > 1 && t < n::plan_age_max;
        const chair::PlanPoint* q = way ? plan.way.data() : plan.stop.data();
        const uint32_t m = way ? plan.n_way : plan.n_stop;
        if (!m) return false;
        const chair::PlanPoint at = point(q, m, double(p.t_ns) * 1e-9 - double(plan.t_ns) * 1e-9), next = point(q, m, t + 0.25);      // what it commands now shows later
        const double c = std::cos(at.heading), s = std::sin(at.heading), dx = at.x - p.p.x, dy = at.y - p.p.y;
        const double ahead = dx * c + dy * s, aside = dy * c - dx * s, off = chair::wrap(at.heading - p.p.heading);
        if (next.v == 0) return true;
        v = float(std::clamp(next.v + 0.8 * ahead * (way ? 1 : 0), next.v > 0 ? 0.0 : -n::speed_back, next.v > 0 ? n::speed_max : 0.0));
        w = float(std::clamp(next.w + 1.2 * off + 1.5 * aside * (v > 0 ? 1 : -1), -n::turn_max, n::turn_max));
        return true;
    }

private:
    static chair::PlanPoint point(const chair::PlanPoint* q, uint32_t m, double t) {
        uint32_t i = 1;
        while (i + 1 < m && q[i].t < t) ++i;
        if (m < 2) return q[0];
        const double f = std::clamp((t - q[i - 1].t) / std::max(1e-6, double(q[i].t - q[i - 1].t)), 0.0, 1.0);
        auto mix = [&](float a, float b) { return float(a + (b - a) * f); };
        return {float(t), mix(q[i - 1].x, q[i].x), mix(q[i - 1].y, q[i].y), float(q[i - 1].heading + f * chair::wrap(q[i].heading - q[i - 1].heading)), mix(q[i - 1].v, q[i].v), mix(q[i - 1].w, q[i].w)};
    }
};

// ---- last check: this command, then a stop: does the outline leave the way, or does the chair come too near to somebody
class StandinChecks : public Checks {
public:
    chair::Check check(const Seen& s, float v, float w, bool by_hand) override {
        chair::Check out;
        out.result = chair::CheckResult::passed;
        out.map_age_ms = float(double(s.now_ns - s.map.t_ns) * 1e-6), out.pose_age_ms = float(double(s.now_ns - s.pose.t_ns) * 1e-6);
        auto no = [&](Reason r, double x, double y) {
            out.result = by_hand ? chair::CheckResult::warned : chair::CheckResult::stopped, out.reason = r;
            const chair::Pose2 q = chair::compose(chair::inverse(s.pose.p), {x, y, 0});
            out.x = float(q.x), out.y = float(q.y);
            return out;
        };
        if (!std::isfinite(v) || !std::isfinite(w) || !s.map.valid() || !s.pose.t_ns || s.map.epoch != s.pose.epoch || out.map_age_ms > n::view_age_stop * 1e3 || out.pose_age_ms > n::pose_age_max * 1e3) return no(Reason::fault, 0, 0);
        if (v == 0 && w == 0) return out;
        chair::Pose2 p = s.pose.p;
        double u = s.pose.v, a = s.pose.w, t = 0;
        const double dt = 0.05, asked = out.pose_age_ms * 1e-3 + 0.02 + n::brake_delay, lead = (double(s.now_ns) - double(s.tracks.t_ns)) * 1e-9;
        const double bend = std::fabs(v) > 0.05 ? w / v : 0;
        double first[32];
        for (uint32_t i = 0; i < s.tracks.n; ++i) first[i] = gap(p, s.tracks.t[i].x, s.tracks.t[i].y, s.tracks.t[i].radius);
        const double here = corner_room(s, p);
        while (t < 4) {                                          // it takes the command up, then it brakes
            if (t < asked) u += std::clamp(double(v) - u, -n::decel_sure * dt, n::accel_max * dt), a += std::clamp(double(w) - a, -n::turn_accel_max * dt, n::turn_accel_max * dt);
            else u = u > 0 ? std::max(0.0, u - n::decel_sure * dt) : std::min(0.0, u + n::decel_sure * dt), a = u * bend;
            t += dt;
            p.heading += a * dt, p.x += u * std::cos(p.heading) * dt, p.y += u * std::sin(p.heading) * dt;
            const double r = corner_room(s, p);
            if (r <= 0 && r < here + 1e-6) return no(Reason::road, p.x, p.y);
            for (uint32_t i = 0; i < s.tracks.n; ++i) {
                const chair::Track& q = s.tracks.t[i];
                double own;
                const double g = gap(p, q.x + q.vx * (t + lead), q.y + q.vy * (t + lead), q.radius, &own);
                if (g < n::person_stop && g < first[i] - 0.01 && own * (u >= 0 ? 1 : -1) > 0.3) return no(Reason::person, q.x, q.y);
            }
            if (t >= asked && u == 0) break;
        }
        return out;
    }

private:
    static double corner_room(const Seen& s, const chair::Pose2& p) {       // 1: every point of the outline is on a way; 0: one is not
        const double c = std::cos(p.heading), d = std::sin(p.heading), h = n::hull_side + 0.05, f = n::hull_front + 0.05, r = n::hull_rear + 0.05;
        const chair::Pose2 inv = chair::inverse(s.map.pose);
        for (int k = 0; k <= 12; ++k) for (int e = -1; e <= 1; ++e) {
            if (e == 0 && k != 0 && k != 12) continue;
            const double a = -r + (f + r) * k / 12;
            const chair::Pose2 q = chair::compose(inv, {p.x + a * c - e * h * d, p.y + a * d + e * h * c, 0});
            uint32_t i;
            if (!s.map.cell(q.x, q.y, i) || !walkable(s.map, i)) return 0;
        }
        return 1;
    }
};

class OpenChecks : public Checks {
    chair::Check check(const Seen&, float, float, bool) override { chair::Check c; c.result = chair::CheckResult::passed; return c; }
};

template <class T, class S, class P>
std::unique_ptr<T> pick(std::string& name, S standin, P product, std::unique_ptr<T> open) {
    if (name == "best" || name == "product") {
        auto p = product();
        if (p || name == "product") { name = "product"; return p; }
        name = "standin";
    }
    if (name == "standin") return standin();
    return name == "open" ? std::move(open) : nullptr;
}

}  // namespace

std::unique_ptr<Rules> make_rules(std::string& name) {
    auto r = pick<Rules>(name, [] { return std::make_unique<StandinRules>(false); }, product_rules, std::make_unique<StandinRules>(true));
    if (name == "product" && rules_stand_in()) name = "product's-stand-in";
    return r;
}
std::unique_ptr<Plans> make_plans(std::string& name) { return pick<Plans>(name, [] { return std::make_unique<StandinPlans>(); }, product_plans, nullptr); }
std::unique_ptr<Follows> make_follows(std::string& name) {
    if (name == "lenient") return product_follows(true);
    if (name == "apart") return product_follows(false);
    return pick<Follows>(name, [] { return std::make_unique<StandinFollows>(); }, [] { return product_follows(false); }, nullptr);
}
namespace {
class Apart : public Guards {
public:
    Apart(std::unique_ptr<Follows> f, std::unique_ptr<Checks> c) : f_(std::move(f)), c_(std::move(c)) {}
    Sent step(const Seen& s, const chair::Plan& plan, const chair::Permit&, bool) override {
        Sent o;
        o.on_way = f_->step(s.now_ns, s.pose, plan, o.asked_v, o.asked_w);      // not on the way: on its way to stop, or 0
        o.check = c_->check(s, o.asked_v, o.asked_w, false);
        const bool pass = o.check.result == chair::CheckResult::passed;
        if (pass) o.v = o.asked_v, o.w = o.asked_w;
        f_->left(plan, !pass, o.v, o.w);
        return o;
    }

private:
    std::unique_ptr<Follows> f_;
    std::unique_ptr<Checks> c_;
};
}  // namespace

std::unique_ptr<Guards> make_guards(Names& who) {
    if ((who.follow == "best" || who.follow == "product") && (who.check == "best" || who.check == "product")) {
        if (auto g = product_guards()) return who.follow = who.check = "product", std::move(g);
    }
    auto f = make_follows(who.follow);
    auto c = make_checks(who.check);
    return f && c ? std::make_unique<Apart>(std::move(f), std::move(c)) : nullptr;
}
std::unique_ptr<Checks> make_checks(std::string& name) { return pick<Checks>(name, [] { return std::make_unique<StandinChecks>(); }, product_checks, std::make_unique<OpenChecks>()); }

}  // namespace chairloop
