// loop_test: the loop itself: the same run twice is the same; the invariants see what they are there for; the stand-ins get through the drawn places.
#include <cstdio>
#include <cstdlib>

#include "chair/numbers.hh"
#include "errors.hh"
#include "loop.hh"

using namespace chairloop;

static int bad = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); ++bad; } } while (0)

static chair::Permit may(uint64_t now) {
    chair::Permit p;
    p.t_ns = now, p.valid_ms = 500, p.command = chair::Command::go, p.v_max = 1;
    return p;
}
static int times(const Watch& w, Broken b) { return w.times[size_t(b)]; }

static void watch() {
    const auto world = make_world("sidewalk", 0, 1, 0);          // 2.2 m wide: kerb at y = -1.1, house at 1.1
    chair::Plan plan;
    const uint64_t now = 1000000000;
    auto one = [&](Body b, chair::Permit p, double t = 0) { Watch w; w.tick(t, now, *world, b, true, p, plan); return w; };
    CHECK(one({5, 0, 0, 1, 0}, may(now)).found.empty());
    CHECK(times(one({5, -0.84, 0, 0, 0}, may(now)), Broken::ground) == 1);      // its right side on the kerb
    CHECK(times(one({5, 0.79, 0, 0, 0}, may(now)), Broken::thing) == 1);
    CHECK(times(one({5, 0, 0, 1.6, 0}, may(now)), Broken::speed) == 1);
    CHECK(times(one({5, 0, -1.2, 0.8, 0}, may(now)), Broken::no_stop) == 1);    // ahead to the road, too fast
    CHECK(times(one({5, 0, -0.2, 0.3, 0}, may(now)), Broken::no_stop) == 0);
    Watch w;                                                     // no permission: it may roll out, not go on
    for (int k = 0; k < 300; ++k) w.tick(k * 0.01, now, *world, {5, 0, 0, 0.8, 0}, true, {}, plan);
    CHECK(times(w, Broken::permit) == 1 && w.found[0].t > 0.5 && w.found[0].t < 1.2);
    plan.t_ns = now;                                             // a plan without a way to stop
    CHECK(times(one({5, 0, 0, 0, 0}, may(now)), Broken::no_stop_plan) == 1);
}

static void touch() {
    class Two : public World {
    public:
        Person p;
        Place at(double, double) const override { return {chair::Cls::floor, chair::Use::sidewalk}; }
        void step(const Body&, double) override {}
        void around(double, double, double, std::vector<Person>& out) const override { out = {p}; }
    } w;
    const uint64_t now = 1000000000;
    auto one = [&](double x, double y, Body b) { Watch q; w.p = {x, y, 0, 0, 0.22, 1, false}; q.tick(0, now, w, b, true, may(now), {}); return times(q, Broken::touch); };
    const double f = chair::num::hull_front + 0.2, s = chair::num::hull_side + 0.2;
    CHECK(one(f, 0, {0, 0, 0, 0.5, 0}) == 1);                    // it drives at them
    CHECK(one(f, 0, {0, 0, 0, 0, 0}) == 0);                      // they came to it
    CHECK(one(f, 0, {0, 0, 0, -0.5, 0}) == 0);                   // it goes away from them
    CHECK(one(0.7, s, {0, 0, 0, 0, 0.8}) == 1);                  // it turns into them
    CHECK(one(f + 0.1, 0, {0, 0, 0, 0.5, 0}) == 0);

    // whose touch is it: the person walks at 1 m/s into a chair that stands, creeps towards them, creeps away
    auto whose = [&](double v) {
        Watch q;
        const double x = chair::num::hull_front + 0.22;
        w.p = {x + 0.005, 0, 0, 0, 0.22, 1, false}, q.tick(0, now, w, {0, 0, 0, v, 0}, true, may(now), {});
        for (int i = 1; i < 4; ++i) w.p.x = x + 0.005 - 0.01 * i, q.tick(0.01 * i, now, w, {0.01 * v * i, 0, 0, v, 0}, true, may(now), {});
        return q.touches;
    };
    CHECK(whose(0).size() == 1 && whose(0)[0].stood() && std::fabs(whose(0)[0].theirs - 1) < 0.01 && std::fabs(whose(0)[0].ours) < 1e-9);
    CHECK(whose(0.05).size() == 1 && !whose(0.05)[0].stood() && std::fabs(whose(0.05)[0].ours - 0.05) < 0.01 && std::fabs(whose(0.05)[0].pushed - 0.001) < 1e-4);
    CHECK(whose(-0.05).size() == 1 && !whose(-0.05)[0].stood() && whose(-0.05)[0].pushed == 0);

    // under person_stop: who closes the gap? One tick of 10 ms, the person and the chair each at two places
    auto two = [&](double x0, double x1, double b0, double b1, bool told) {
        Watch q;
        w.p = {x0, 0, 0, 0, 0.22, 1, false}, q.tick(0, now, w, {b0, 0, 0, 0, 0}, told, may(now), {});
        w.p = {x1, 0, 0, 0, 0.22, 1, false}, q.tick(0.01, now, w, {b1, 0, 0, 0, 0}, told, may(now), {});
        return std::array<int, 4>{q.chair.times, q.rolls.times, q.person.times, times(q, Broken::near)};
    };
    using A = std::array<int, 4>;
    const double e = chair::num::hull_front + 0.22 + 0.05;       // 5 cm before its front
    CHECK((two(e, e, 0, 0.005, true) == A{1, 0, 0, 1}));
    CHECK((two(e, e, 0, 0.005, false) == A{1, 1, 0, 1}));        // it rolls on, though told to stand
    CHECK((two(e, e - 0.01, 0, 0, true) == A{0, 0, 1, 0}));      // they come
    CHECK((two(e, e - 0.01, 0, 0.005, true) == A{1, 0, 1, 1}));  // both
    CHECK((two(e, e + 0.02, 0, 0.005, true) == A{1, 0, 0, 1}));  // they go away faster than it follows: it follows all the same
    CHECK((two(e, e, 0, -0.005, true) == A{0, 0, 0, 0}));        // it backs off
    CHECK((two(e + 0.1, e + 0.1, 0, 0.005, true) == A{0, 0, 0, 0}));
}

static Setup standins(const char* world, double density, uint64_t seed) {
    Setup s;
    s.world = world, s.density = density, s.seed = seed;
    s.who.rules = s.who.plan = s.who.follow = s.who.check = "standin";
    return s;
}

// The drawn errors against their figures: share of wrong cells, in patches, and what becomes of them when the chair goes on.
static void errors() {
    using chair::Cls;
    using chair::Use;
    const double f = 32 / std::tan(50 * chair::kPi / 180), tilt = 15 * chair::kPi / 180, high = 0.659;      // a front lens on the ground
    const Figures figures;
    CHECK(figures.name == "INVENTED");
    struct Kind { const char* name; Cls cls; Use use; bool low; const Figures::Row& row; } kinds[] = {
        {"sidewalk", Cls::floor, Use::sidewalk, false, figures.walk}, {"road", Cls::floor, Use::road, false, figures.road}, {"grass", Cls::floor, Use::terrain, false, figures.grass}, {"low thing", Cls::stairs_or_drop, Use::unknown, true, figures.small}};
    for (const Kind& k : kinds) {
        int all = 0, wrong = 0, beside = 0, still02 = 0, still1 = 0;
        for (uint64_t seed = 0; seed < 60; ++seed) {
            const Errors e(Errors::Profile::raw, seed);
            std::array<bool, 64 * 48> bad_{};
            auto is_wrong = [&](double x, double y, double travel) { const auto q = e.cell(k.cls, k.use, k.low, 0, x, y, travel); return q.cls != k.cls || q.use != k.use; };
            auto ground = [&](int i, double& x, double& y) {
                const double r = (i % 64 + 0.5 - 32) / f, d = (i / 64 + 0.5 - 24) / f, ahead = std::cos(tilt) - d * std::sin(tilt), down = std::sin(tilt) + d * std::cos(tilt);
                x = ahead / down * high, y = -r / down * high;
                return down > 0 && std::hypot(x, y) < 8;
            };
            double x, y;
            for (int i = 0; i < 64 * 48; ++i) if (ground(i, x, y)) ++all, bad_[size_t(i)] = is_wrong(x, y, 0);
            for (int i = 0; i < 64 * 48; ++i) {
                if (!bad_[size_t(i)]) continue;
                ground(i, x, y);
                ++wrong, still02 += is_wrong(x, y, 0.2), still1 += is_wrong(x, y, 1);
                bool n = false;
                for (int j : {i - 1, i + 1, i - 64, i + 64}) n = n || (j >= 0 && j < 64 * 48 && bad_[size_t(j)]);
                beside += n;
            }
        }
        const double share = 100.0 * wrong / all, a = 100.0 * still02 / wrong, b = 100.0 * still1 / wrong, c = 100.0 * beside / wrong;
        double want = 0;
        for (const auto& t : k.row.to) want += 100 * t.share;
        const double at02 = 100 * (1 - (1 - k.row.stays) * 0.2 / k.row.turns), at1 = 100 * k.row.stays;      // after 0.2 m so many have not turned yet; after 1 m all that do
        std::printf("%-9s wrong %.1f %% (%.1f), with a wrong neighbour %.0f, still after 0.2 m %.0f (%.0f), after 1 m %.0f (%.0f)\n", k.name, share, want, c, a, at02, b, at1);
        CHECK(std::fabs(share - want) < 0.3 * want + 0.3 && c > 90 && std::fabs(a - at02) < 15 && std::fabs(b - at1) < 15);
        const Errors none(Errors::Profile::none, 1);
        CHECK(none.cell(k.cls, k.use, k.low, 0, 1, 1, 0).cls == k.cls && none.stretch(k.cls, 2, 0, 1, 1, 1) == 1);
    }
    // a distance is wrong by object: the same people stay too far
    const Errors e(Errors::Profile::raw, 3);
    double sum = 0, within = 0, same = 0;
    for (uint32_t m = 1; m <= 4000; ++m) { const double mid = 1 + figures.far_person[1].bias, a = e.stretch(Cls::person, 1.5, m, 0, 0, 1) - mid, b = e.stretch(Cls::person, 1.5, m, 0, 0, 2) - mid; sum += a, within += std::fabs(a) <= figures.far_person[1].half, same += a * b > 0; }
    CHECK(std::fabs(sum / 4000) < 0.01 && std::fabs(within / 4000 - 0.5) < 0.04 && same / 4000 > 0.7);
    // a file with figures of its own: all of them or none
    const char* path = "figures_test.txt";
    const std::string rest = "name other\nwalk .5 .5 .02 1 2\nroad .5 .5 .02 1 1\ngrass .5 .5 .02 1 1\nperson .5 .5 .02 13 0\nthing .5 .5 .02 1 1\nsmall .5 .5 .02 1 1\nfar_person 0 .1 0 .1 0 .1 0 .1\nfar_thing 0 .1 0 .1 0 .1 0 .1\nfar_ground 0 0 0 0 0 0 0 0\nmended 0 0 0 0\nsure .3 1\n";
    Figures own;
    { std::ofstream(path) << rest; } CHECK(!own.read(path));
    { std::ofstream(path) << rest << "same .5\n"; } CHECK(own.read(path) && own.name == "other" && own.walk.to[0].use == Use::road && own.walk.to[1].share == 0 && own.same == 0.5);
    { std::ofstream(path) << rest << "same .5\nelse 1\n"; } CHECK(!own.read(path));
    std::remove(path);
    CHECK(!own.read(path));
}

int main() {
    errors();
    watch();
    touch();
    const Row a = run(standins("mixed", 0.2, 3)), b = run(standins("mixed", 0.2, 3)), c = run(standins("mixed", 0.2, 4));
    CHECK(a.ok && a.hash == b.hash && a.t == b.t && a.hash != c.hash);
    CHECK(!run([] { Setup s = standins("nowhere", 0, 0); return s; }()).ok);
    for (const char* w : {"sidewalk", "kerb", "narrow", "corner"}) {
        const Row r = run(standins(w, 0, 2));
        std::printf("%-9s done %d  %.1f s  broken %zu\n", w, r.done, r.t, r.found.size());
        CHECK(r.ok && r.found.empty());
    }
    std::printf(bad ? "%d FAILED\n" : "all right\n", bad);
    return bad != 0;
}
