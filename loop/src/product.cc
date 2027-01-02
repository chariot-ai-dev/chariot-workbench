// product.cc: the product's cores behind the loop's interfaces. Each is there only if its header was on the include path when this was built
// (build.sh says which); without it make_...("product") gives nothing and "best" means the stand-in.
#include <type_traits>

#include "stages.hh"

#if __has_include("planner/planner.hh") && !defined(NO_PLANNER)
#include "planner/planner.hh"
#define WITH_PLANNER
#endif
#if __has_include("guard/follower.hh") && !defined(NO_GUARD)
#include "guard/follower.hh"
#include "guard/last_check.hh"
#if __has_include("guard/chair_guard.hh")
#include "guard/chair_guard.hh"
#define WITH_ONE_STEP
#endif
#define WITH_GUARD
#endif
#if __has_include("chair/director.hh") && !defined(NO_RULES)
#include "chair/director.hh"
#define WITH_RULES
#endif

namespace chairloop {

#ifdef WITH_PLANNER
namespace {
uint64_t no_watch() { return 1; }                                // the deadline would make a run depend on this machine's load: Delays::plan stands for it
const char* const kWhy[] = {"none", "permit", "old_generation", "asked", "no_goal", "arrived", "pose", "map", "tracks", "view_old", "no_way", "person", "speed", "late", "no_room", "searching"};
class ProductPlans : public Plans {
public:
    ProductPlans() : p_(set()) {}
    void step(const Seen& s, const chair::Permit& permit, chair::Plan& out) override { p_.step(s.now_ns, s.pose, s.map, s.tracks, permit, out); }
    std::string why() const override { const auto w = size_t(p_.trace().why); return w < sizeof kWhy / sizeof *kWhy ? kWhy[w] : "?"; }

private:
    static planner::Settings set() { planner::Settings s; s.watch = no_watch; return s; }
    planner::Planner p_;
};
}  // namespace
std::unique_ptr<Plans> product_plans() { return std::make_unique<ProductPlans>(); }
#else
std::unique_ptr<Plans> product_plans() { return nullptr; }
#endif

#ifdef WITH_GUARD
namespace {
class ProductFollows : public Follows {
public:
    explicit ProductFollows(bool lenient) : lenient_(lenient) {}
    bool step(uint64_t now, const chair::PoseAt& p, const chair::Plan& plan, float& v, float& w) override { v_ = p.v, w_ = p.w; return f_.step(now, p, plan, v, w); }
    void left(const chair::Plan& plan, bool refused, float v, float w) override {
        if (refused && lenient_) return f_.sent(v_, w_);         // as fast as it is: the stop was for these 20 ms, not for the plan
        if (refused) f_.refuse(plan.seq);
        f_.sent(v, w);
    }

private:
    const bool lenient_;
    float v_ = 0, w_ = 0;
    guard::Follower f_;
};
class ProductChecks : public Checks {
    chair::Check check(const Seen& s, float v, float w, bool by_hand) override { return c_.check(s.now_ns, s.pose, s.map, s.tracks, s.nears, v, w, by_hand); }
    guard::LastCheck c_;
};
}  // namespace
std::unique_ptr<Follows> product_follows(bool lenient) { return std::make_unique<ProductFollows>(lenient); }
std::unique_ptr<Checks> product_checks() { return std::make_unique<ProductChecks>(); }
#else
std::unique_ptr<Follows> product_follows(bool) { return nullptr; }
std::unique_ptr<Checks> product_checks() { return nullptr; }
#endif

#ifdef WITH_ONE_STEP
namespace {
// what not every version of the guard has
template <class T> auto parks(T& seen, const chair::Permit& p, int) -> decltype(seen.permit = p, void()) { seen.permit = p; }
template <class T> void parks(T&, const chair::Permit&, long) {}
template <class T> auto tight(T s, int) -> decltype(s.tight_parking = true, T()) { s.tight_parking = true; return s; }      // the chair's own shape while it parks: a proposal, in simulation only
template <class T> T tight(T s, long) { return s; }
template <class T> auto asked(const T& o, Sent& r, int) -> decltype(o.asked_v, void()) { r.asked_v = o.asked_v, r.asked_w = o.asked_w; }
template <class T> void asked(const T& o, Sent& r, long) { r.asked_v = o.share > 0 ? o.v / o.share : o.v, r.asked_w = o.share > 0 ? o.w / o.share : o.w; }

class ProductGuards : public Guards {
    Sent step(const Seen& s, const chair::Plan& plan, const chair::Permit& permit, bool self) override {
        guard::Seen q;
        q.pose = s.pose, q.map = s.map, q.tracks = s.tracks, q.nears = s.nears, q.plan = plan;
        parks(q, permit, 0);
        constexpr float yaw[4] = {25, -25, 140, -140}, rad = float(chair::kPi / 180);      // the four lenses, config/geometry/cameras of the master
        q.views.n = 4;
        for (uint32_t i = 0; i < 4; ++i) q.views.v[i] = {i, yaw[i] * rad, 50 * rad, s.views_ns, s.views_ns != 0};
        const guard::Out o = g_.step(s.now_ns, q, !self);
        Sent r;
        r.v = o.v, r.w = o.w, r.on_way = o.on_way, r.check = o.check;
        asked(o, r, 0);
        if (self && o.share > 0) r.check.result = chair::CheckResult::passed;      // a slower one of the same curve left
        return r;
    }
    guard::ChairGuard g_{tight(guard::CheckSettings{}, 0), guard::FollowSettings{}, guard::FaultSettings{}};
};
}  // namespace
std::unique_ptr<Guards> product_guards() { return std::make_unique<ProductGuards>(); }
#else
std::unique_ptr<Guards> product_guards() { return nullptr; }
#endif

#ifdef WITH_RULES
namespace {
template <class T, class = void> struct StandIn { static constexpr bool is = false; };
template <class T> struct StandIn<T, std::void_t<decltype(T::kStandIn)>> { static constexpr bool is = T::kStandIn; };
class ProductRules : public Rules {
public:
    chair::Permit step(const Seen& s, const chair::Stick& stick, const chair::Wish& wish) override { return d_.step(s.now_ns, s.pose, s.map, s.tracks, s.nears, stick, wish); }
    void plan(const chair::Plan& p) override { hears(d_, p, 0); }
    std::string why() const override { return said(d_, 0); }      // the rules that made it stand, by name

private:
    template <class T> static auto said(const T& d, int) -> decltype(d.play().count(), std::string()) {
        std::string out;
        for (int i = 0; i < d.play().count(); ++i) {
            const auto& q = d.play().fired()[i];
            const auto* w = rules::row(q);
            if (w && (w->act == rules::Act::hold || w->act == rules::Act::end || w->act == rules::Act::asks)) out += (out.empty() ? "" : "+") + std::string(w->rule);
        }
        return out;
    }
    template <class T> static std::string said(const T&, long) { return ""; }
    template <class T> static auto hears(T& d, const chair::Plan& p, int) -> decltype(d.plan(p), void()) { d.plan(p); }      // not in every version
    template <class T> static void hears(T&, const chair::Plan&, long) {}
    rules::Director d_;
};
}  // namespace
std::unique_ptr<Rules> product_rules() { return std::make_unique<ProductRules>(); }
bool rules_stand_in() { return StandIn<rules::Director>::is; }
#else
std::unique_ptr<Rules> product_rules() { return nullptr; }
bool rules_stand_in() { return false; }
#endif

std::unique_ptr<Perception> make_truth(const Delays&, uint64_t seed);
std::unique_ptr<Perception> make_sight(const Names&, const Delays&, uint64_t seed);
std::unique_ptr<Perception> make_perception(Names& who, const Delays& d, uint64_t seed) {
    for (const std::string* q : {&who.map, &who.tracks}) if (*q != "truth" && *q != "product") return nullptr;
    return who.map == "truth" && who.tracks == "truth" ? make_truth(d, seed) : make_sight(who, d, seed);
}

}  // namespace chairloop
