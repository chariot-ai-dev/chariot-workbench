// The search of manoeuvre.py: hybrid A* over (x, y, heading) of the rear axle's middle, each move checked with the whole outline.
//   g++ -std=c++20 -O3 -fPIC -shared cockpit/manoeuvre.cc -o libmanoeuvre.so
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <vector>

#include "reeds_shepp.h"

namespace {
constexpr double PI = 3.14159265358979323846;
struct Move { int kind; double ds, dh; };                      // 1 ahead, -1 back, 0 turns on the spot
struct Node { double x, y, h, cost; int kind; int64_t from; };
double wrap(double a) { return std::remainder(a, 2 * PI); }
}  // namespace

// MAPS: three of ni x nj metres, to the nearest edge, the nearest thing, and the nearest plant (under 0: into its leaves), cells of FINE m from
// (x0, y0) on, rows along x. RIM: nr points round the outline, in order, NEXT m apart. LINE: nl points x y heading metres-along. START x y h. NEED: the
// least room to each. STEP m and TURN rad of one move. OUT: x y h kind of each pose, the start first. → how many, 0: no way, -1: more than fit into MOST
// GOAL x y h, or null: then the line says where to. With it the last piece is exact: turn, drive, turn (ahead or back), tried from every eighth pose. AWAY:
// the search starts in the parking place and goes out of it, and what it finds is driven the other way round: ahead costs what back does, and
// back what ahead does. BACK: what a metre back costs, in metres ahead. RADIUS m of the tightest bend, as a car's (Ackermann), and then the last piece
// is one of Reeds and Shepp; 0: it turns on the spot
extern "C" int manoeuvre(const float* maps, int ni, int nj, double x0, double y0, double fine, const double* rim, int nr, double next, double centre,
                         const double* line, int nl, const double* start, const double* need, double past, double STEP, double TURN, int limit, double* out, int most, const double* goal, int away, double back, double radius) {
    const bool spot = radius <= 0;
    const double sharp = spot ? 1.9 : 1 / radius, soft = spot ? 0.7 : 0.4 / radius;
    const double CELL = STEP / 2;
    const int ROUND = int(std::lround(2 * PI / TURN));
    std::vector<Move> moves;
    for (double b : {0.0, soft, -soft, sharp, -sharp}) moves.push_back({1, STEP, b * STEP});
    for (double b : {0.0, sharp, -sharp}) moves.push_back({-1, -STEP, b * STEP});
    if (spot) { moves.push_back({0, 0, TURN}); moves.push_back({0, 0, -TURN}); }
    const double ahead_costs = away ? back : 1, back_costs = away ? 1 : back;
    auto free = [&](double x, double y, double h, double& least, double more = 0) {      // MORE m to a plant than needed
        const double c = std::cos(h), s = std::sin(h);
        const auto room = [&](int k) {                         // m more than needed at point K of the rim; -9: too near, or off the map
            const double u = rim[2 * k], v = rim[2 * k + 1];
            const double a = (x + u * c - v * s - x0) / fine - 0.5, b = (y + u * s + v * c - y0) / fine - 0.5;
            const int i = int(std::floor(a)), j = int(std::floor(b));
            if (i < 0 || j < 0 || i + 1 >= ni || j + 1 >= nj) return -9.0;
            const double p = a - i, q = b - j;                 // between four cells
            double spare = 9;
            for (int g = 0; g < 3; ++g) {
                const float* r = maps + (size_t(g) * ni + i) * nj + j;
                const double d = (1 - p) * ((1 - q) * r[0] + q * r[1]) + p * ((1 - q) * r[nj] + q * r[nj + 1]);
                if (d < need[g] + (g == 2 ? more : 0)) return -9.0;
                spare = std::min(spare, d - need[g]);
                least = std::min(least, g ? d + 0.05 : d);
            }
            return spare;
        };
        for (int k = 0; k < nr; k += 3) {                      // every third; between them only where it is near
            const double d = room(k);
            if (d < 0) return false;
            if (d < 2 * next && (room((k + 1) % nr) < 0 || room((k + 2) % nr) < 0 || room((k + nr - 1) % nr) < 0)) return false;
        }
        return true;
    };
    auto on = [&](const Node& q, double& beside, double& off) {
        const double x = q.x + centre * std::cos(q.h), y = q.y + centre * std::sin(q.h);
        int k = 0; double best = 1e9;
        for (int i = 0; i < nl; ++i) {
            const double d = std::hypot(line[4 * i] - x, line[4 * i + 1] - y);
            if (d < best) { best = d; k = i; }
        }
        beside = best; off = std::abs(wrap(q.h - line[4 * k + 2]));
        return line[4 * k + 3];
    };
    auto key = [&](const Node& q) {
        const int64_t k = (int64_t(std::lround(wrap(q.h) / TURN)) + ROUND) % ROUND;
        return (int64_t(std::lround((q.x - x0) / CELL)) * 100000 + std::lround((q.y - y0) / CELL)) * ROUND + k;
    };
    // the poses after Q of turn, drive, turn to the goal, the shorter drive first; empty: something is in the way
    const auto as_a_car = [&](const Node& q) {
        const double dx = (goal[0] - q.x) / radius, dy = (goal[1] - q.y) / radius, c = std::cos(q.h), s = std::sin(q.h);
        std::vector<std::pair<double, reeds_shepp::Way>> found;
        for (auto& w : reeds_shepp::ways(dx * c + dy * s, -dx * s + dy * c, goal[2] - q.h)) {
            double cost = 0;
            int was = 0;
            for (const auto& p : w) {
                if (std::abs(p.length) < 1e-9) continue;
                const int kind = p.length > 0 ? 1 : -1;
                cost += radius * std::abs(p.length) * (kind > 0 ? ahead_costs : back_costs) + (was && was != kind ? 0.25 : 0);
                was = kind;
            }
            found.push_back({cost, std::move(w)});
        }
        std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (const auto& [cost, w] : found) {
            std::vector<Node> way;
            double x = 0, y = 0, h = 0, least = 9;             // in the radius, from Q
            bool good = true;
            for (const auto& p : w) {
                const int n = int(std::ceil(radius * std::abs(p.length) / STEP - 1e-9));
                for (int i = 0; good && i < n; ++i)
                    for (int half : {0, 1}) {
                        reeds_shepp::move(x, y, h, p.turn, p.length / n / 2);
                        const Node at{q.x + radius * (x * c - y * s), q.y + radius * (x * s + y * c), q.h + h, 0, p.length > 0 ? 1 : -1, -1};
                        good = good && free(at.x, at.y, at.h, least);
                        if (half) way.push_back(at);
                    }
                if (!good) break;
            }
            if (good) return way;
        }
        return std::vector<Node>{};
    };
    const auto shot = [&](const Node& q) {
        if (!spot) return as_a_car(q);
        std::vector<Node> got;
        const double d = std::hypot(goal[0] - q.x, goal[1] - q.y), to = std::atan2(goal[1] - q.y, goal[0] - q.x);
        double cheapest = 1e9;
        for (int kind : {1, -1}) {
            if (d < 1e-6 && kind < 0) break;
            const double h = d < 1e-6 ? goal[2] : kind > 0 ? to : to + PI;
            for (int r1 : {0, 1}) for (int r2 : {0, 1}) {      // either way round
                double a = wrap(h - q.h), b = wrap(goal[2] - h);
                if (r1) a -= std::copysign(2 * PI, a);
                if (r2) b -= std::copysign(2 * PI, b);
                const double cost = d * (kind > 0 ? ahead_costs : back_costs) + 0.75 * (std::abs(a) + std::abs(b));
                if (cost >= cheapest) continue;
                std::vector<Node> way;
                double x = q.x, y = q.y, g = q.h, least = 9;
                bool good = true;
                const auto add = [&](int k, double ds, double dh) {
                    const int n = std::max(1, int(std::ceil(std::max(std::abs(ds) / STEP, std::abs(dh) / TURN) - 1e-9)));
                    for (int i = 0; good && i < n; ++i) {
                        for (double part : {0.5, 1.0}) good = good && free(x + part * ds / n * std::cos(g), y + part * ds / n * std::sin(g), g + part * dh / n, least);
                        x += ds / n * std::cos(g); y += ds / n * std::sin(g); g += dh / n;
                        way.push_back({x, y, g, 0, k, -1});
                    }
                };
                if (std::abs(a) > 1e-6) add(0, 0, a);
                if (d > 1e-6) add(kind, kind * d, 0);
                if (std::abs(b) > 1e-6) add(0, 0, b);
                if (good) { got = way; cheapest = cost; }
            }
        }
        return got;
    };
    std::vector<Node> all{{start[0], start[1], start[2], 0, 9, -1}};
    std::unordered_map<int64_t, double> best{{key(all[0]), 0}};
    using Item = std::pair<double, int64_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> heap;
    heap.push({0, 0});
    double beside, off;
    const double begin = goal ? 0 : on(all[0], beside, off);
    for (int looked = 0; !heap.empty() && looked < limit; ++looked) {
        const int64_t at = heap.top().second; heap.pop();
        const Node q = all[at];
        if (q.cost > best[key(q)] + 1e-9) continue;
        if (goal && looked % 8 == 0) {
            const auto end = shot(q);
            if (!end.empty() || (std::hypot(goal[0] - q.x, goal[1] - q.y) < 1e-6 && std::abs(wrap(goal[2] - q.h)) < 1e-6)) {
                std::vector<Node> way(end.rbegin(), end.rend());
                for (int64_t i = at; i >= 0; i = all[i].from) way.push_back(all[i]);
                if (int(way.size()) > most) return -1;
                for (size_t i = 0; i < way.size(); ++i) {
                    const Node& p = way[way.size() - 1 - i];
                    double* o = out + 4 * i;
                    o[0] = p.x; o[1] = p.y; o[2] = p.h; o[3] = p.kind;
                }
                return int(way.size());
            }
        }
        if (!goal && on(q, beside, off) - begin >= past && beside < 0.5 && off < 0.6 && free(q.x, q.y, q.h, beside, std::max(0.0, 0.03 - need[2]))) {      // and out of the leaves
            std::vector<int64_t> way;
            for (int64_t i = at; i >= 0; i = all[i].from) way.push_back(i);
            if (int(way.size()) > most) return -1;
            for (size_t i = 0; i < way.size(); ++i) {
                const Node& p = all[way[way.size() - 1 - i]];
                double* o = out + 4 * i;
                o[0] = p.x; o[1] = p.y; o[2] = p.h; o[3] = p.kind;
            }
            return int(way.size());
        }
        for (const Move& m : moves) {
            const double mid = q.h + m.dh / 2;
            double least = 9;
            Node p{q.x + m.ds * std::cos(mid), q.y + m.ds * std::sin(mid), q.h + m.dh, 0, m.kind, at};
            p.cost = q.cost + (m.kind > 0 ? ahead_costs * STEP : m.kind < 0 ? back_costs * STEP : 0.7 * TURN) + (q.kind != 9 && q.kind != m.kind ? 0.25 : 0) + 0.05 * std::abs(m.dh);
            const int64_t z = key(p);
            const auto it = best.find(z);
            if (it != best.end() && p.cost >= it->second - 1e-9) continue;     // first what costs little to ask
            if (!free(p.x, p.y, p.h, least)) continue;
            p.cost += STEP * std::max(0.0, 1 - least / 0.3);   // rather in the middle
            if (it != best.end() && p.cost >= it->second - 1e-9) continue;
            if (!free(q.x + m.ds / 2 * std::cos(mid), q.y + m.ds / 2 * std::sin(mid), q.h + m.dh / 2, least)) continue;
            best[z] = p.cost;
            all.push_back(p);
            if (goal) {
                heap.push({p.cost + std::hypot(goal[0] - p.x, goal[1] - p.y), int64_t(all.size()) - 1});
                continue;
            }
            const double s = on(p, beside, off);
            heap.push({p.cost + std::max(0.0, past - (s - begin)) + 0.5 * std::max(0.0, beside - 0.5), int64_t(all.size()) - 1});
        }
    }
    return 0;
}
