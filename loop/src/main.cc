// chair_loop: one run, or a table of many.
//   chair_loop run world=busy density=.1 seed=3 [rec=FILE]        one run, its row, and its record
//   chair_loop replay ...                                         the same run twice: are they the same
//   chair_loop score OUT.jsonl [jobs=4]                           the fixed table: every version of the product is compared by it, run by run: runs may be added, none changes
//   chair_loop seen OUT.jsonl [jobs=4] [errors=none|raw|repaired] [figures=FILE] the same kind of table with map and tracks from drawn views with drawn errors (errors.hh)
//   chair_loop table OUT.jsonl worlds=busy,mixed,streams densities=.1,.2,.3 seeds=8 [start=0] [jobs=4]       many, one process for each run
// For all: rules= plan= follow= check= (best, standin, product, open; follow=apart, lenient), map= tracks= (truth, product), late=.2 wish=1.5, and the delays in ms:
// look_every look pose rules_every rules plan_every plan drive_every command
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

#include "errors.hh"
#include "loop.hh"

using namespace chairloop;

#ifndef LOOP_PARTS
#error "build.sh says which product cores, and of which commit, are in this program"
#endif

namespace {

// what stood behind each part in this run: a product's commit, a stand-in, the truth
std::string parts(const Names& who) {
    std::map<std::string, std::string> in;
    std::stringstream q(LOOP_PARTS);
    for (std::string a; q >> a;) in[a.substr(0, a.find('='))] = a.substr(a.find('=') + 1);
    const std::pair<const char*, std::pair<const char*, const std::string*>> all[] = {{"map", {"ground", &who.map}}, {"tracks", {"tracks", &who.tracks}}, {"rules", {"rules", &who.rules}},
                                                                                         {"plan", {"planner", &who.plan}}, {"follow", {"guard", &who.follow}}, {"check", {"guard", &who.check}}};
    std::string s;
    for (const auto& [name, w] : all) s += std::string(s.empty() ? "" : " ") + name + "=" + (*w.second == "product" || *w.second == "lenient" || *w.second == "apart" ? in[w.first] + (*w.second == "product" ? "" : ":" + *w.second) : *w.second == "truth" ? "truth" : "STAND-IN:" + *w.second);
    return s;
}

using Words = std::map<std::string, std::string>;
std::vector<std::string> split(const std::string& s, char by = ',') {
    std::vector<std::string> out;
    std::stringstream in(s);
    for (std::string q; std::getline(in, q, by);) out.push_back(q);
    return out;
}

Setup setup(const Words& w) {
    Setup s;
    for (const auto& [k, v] : w) {
        const double d = std::atof(v.c_str());
        Delays& q = s.delay;
        if (k == "world") s.world = v;
        else if (k == "density") s.density = d;
        else if (k == "seed") s.seed = std::strtoull(v.c_str(), nullptr, 10);
        else if (k == "late") s.late = d;
        else if (k == "wish") s.wish = d;
        else if (k == "rules") s.who.rules = v;
        else if (k == "plan") s.who.plan = v;
        else if (k == "follow") s.who.follow = v;
        else if (k == "check") s.who.check = v;
        else if (k == "map") s.who.map = v;
        else if (k == "errors") s.who.errors = v;
        else if (k == "figures") {
            Figures f;
            if (!f.read(v)) { std::cerr << "no figures in " << v << "\n"; std::exit(2); }
            s.who.figures = v, s.who.figures_name = f.name;
        }
        else if (k == "tracks") s.who.tracks = v;
        else if (k == "look_every") q.look_every = d;
        else if (k == "look") q.look = d;
        else if (k == "pose") q.pose = d;
        else if (k == "rules_every") q.rules_every = d;
        else if (k == "rules_ms") q.rules = d;
        else if (k == "plan_every") q.plan_every = d;
        else if (k == "plan_ms") q.plan = d;
        else if (k == "drive_every") q.drive_every = d;
        else if (k == "command") q.command = d;
        else if (k != "rec" && k != "worlds" && k != "densities" && k != "seeds" && k != "start" && k != "jobs") { std::cerr << "unknown word: " << k << "\n"; std::exit(2); }
    }
    return s;
}

std::string json(const Row& r) {
    std::ostringstream o;
    const Setup& s = r.setup;
    o.precision(5);
    auto who = [](const char* n, const Closing& c) {
        std::ostringstream q;
        q.precision(4);
        q << ",\"" << n << "\":{\"times\":" << c.times << ",\"s\":" << c.time << ",\"longest\":" << c.longest << ",\"least\":" << c.least << "}";
        return q.str();
    };
    o << "{\"world\":\"" << s.world << "\",\"density\":" << s.density << ",\"seed\":" << s.seed << ",\"late\":" << s.late << ",\"wish\":" << s.wish << ",\"chain\":\"" << s.who.map << "/" << s.who.tracks << "/" << s.who.rules << "/"
      << s.who.plan << "/" << s.who.follow << "/" << s.who.check << (s.who.map == "product" || s.who.tracks == "product" ? "/errors " + s.who.errors + (s.who.errors == "none" ? "" : " " + s.who.figures_name) : "") << "\",\"parts\":\"" << parts(s.who) << "\",\"ok\":" << r.ok << ",\"error\":\"" << r.error << "\",\"done\":" << r.done << ",\"t\":" << r.t << ",\"pace\":" << r.pace << ",\"stood\":" << r.stood
      << ",\"longest\":" << r.longest << ",\"least\":" << r.least << ",\"hits\":" << r.hits << ",\"walked\":" << r.walked << ",\"close\":" << r.close << who("own", r.own) << who("rolls", r.rolls) << who("theirs", r.theirs) << ",\"handed\":" << r.handed << ",\"flow\":" << r.flow << ",\"off_m\":" << r.off_m
      << ",\"off_deg\":" << r.off_deg << ",\"permit_v\":" << r.permit_v << ",\"plan_v\":" << r.plan_v << ",\"asked_v\":" << r.asked_v << ",\"sent_v\":" << r.sent_v << ",\"hash\":\"" << std::hex << r.hash << std::dec << "\",\"stands\":{";
    const char* c = "";
    for (const auto& [k, v] : r.stands) o << c << "\"" << k << "\":" << v, c = ",";
    o << "},\"gave\":{", c = "";
    for (const auto& [k, v] : r.gave) o << c << "\"" << k << "\":" << v, c = ",";
    o << "},\"broken\":{", c = "";
    for (size_t i = 0; i < r.broken.size(); ++i) if (r.broken[i]) o << c << "\"" << broken_name(Broken(i)) << "\":" << r.broken[i], c = ",";
    o << "},\"found\":[", c = "";
    for (const Found& f : r.found) o << c << "[" << f.t << ",\"" << broken_name(f.what) << "\"," << f.x << "," << f.y << "]", c = ",";
    o << "],\"touches\":[", c = "";
    for (const Touch& q : r.touches) o << c << "[" << q.t << "," << q.id << "," << q.v << "," << q.w << "," << q.ours << "," << q.theirs << "," << q.pushed << "]", c = ",";
    o << "],\"us\":{", c = "";
    for (const auto& [k, v] : r.cost) o << c << "\"" << k << "\":[" << v.sum_us / std::max(1, v.n) << "," << v.max_us << "]", c = ",";
    o << "}}";
    return o.str();
}

// one process for each run: a core that crashes ends its own run, and is a row that says so
int table(const std::string& path, Words w, const std::string& what) {
    if (what == "seen") w.emplace("map", "product"), w.emplace("tracks", "product");
    auto get = [&](const char* k, const char* other) { const auto q = w.find(k); return q == w.end() ? std::string(other) : q->second; };
    std::vector<Setup> todo;
    auto add = [&](const std::string& worlds, const std::string& densities, int seeds, int start) {
        for (const std::string& world : split(worlds)) for (const std::string& d : split(densities)) for (int k = 0; k < seeds; ++k) {
            Setup s = setup(w);
            s.world = world, s.density = std::atof(d.c_str()), s.seed = uint64_t(start + k);
            todo.push_back(s);
        }
    };
    if (what == "seen") add("busy,mixed,streams", "0.1,0.2", 8, 0), add("sidewalk,kerb,narrow,corner,park_nose,park_back,park_side", "0", 4, 0);
    else if (what == "score") add("busy,mixed,streams", "0.1,0.2,0.3", 8, 0), add("busy,mixed,streams", "0.1,0.2", 8, 8), add("sidewalk,kerb,narrow,corner,park_nose,park_back,park_side", "0", 4, 0);
    else add(get("worlds", "busy,mixed,streams"), get("densities", "0.1,0.2,0.3"), std::atoi(get("seeds", "8").c_str()), std::atoi(get("start", "0").c_str()));
    if (!std::ofstream(path, std::ios::trunc)) { std::cerr << "cannot write " << path << "\n"; return 2; }
    const int jobs = std::max(1, std::atoi(get("jobs", "4").c_str()));
    int runs = 0, bad = 0;
    std::map<pid_t, size_t> who;
    size_t next = 0;
    while (next < todo.size() || runs) {
        if (next < todo.size() && runs < jobs) {
            const pid_t pid = fork();
            if (pid < 0) { std::cerr << "no new process\n"; return 2; }
            if (pid == 0) {
                const Row r = run(todo[next]);
                const std::string line = json(r) + "\n";
                std::FILE* f = std::fopen(path.c_str(), "a");    // one write for a line: they do not mix
                std::setvbuf(f, nullptr, _IOFBF, line.size() + 1);
                std::fwrite(line.data(), 1, line.size(), f);
                std::fclose(f);
                _exit(r.ok ? 0 : 3);
            }
            who[pid] = next++, ++runs;
            continue;
        }
        int st = 0;
        const pid_t pid = wait(&st);
        --runs;
        if (!WIFEXITED(st) || WEXITSTATUS(st)) {
            ++bad;
            Row r;
            r.setup = todo[who[pid]], r.error = WIFSIGNALED(st) ? "crashed, signal " + std::to_string(WTERMSIG(st)) : "";
            if (WIFSIGNALED(st)) std::ofstream(path, std::ios::app) << json(r) << "\n";
        }
    }
    std::cerr << todo.size() << " runs, " << bad << " without a result\n";
    return bad ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    Words w;
    for (int i = what == "table" || what == "score" || what == "seen" ? 3 : 2; i < argc; ++i) {
        const std::string a = argv[i];
        const size_t e = a.find('=');
        if (e == std::string::npos) { std::cerr << "key=value, not " << a << "\n"; return 2; }
        w[a.substr(0, e)] = a.substr(e + 1);
    }
    if (what == "run") {
        std::FILE* f = w.count("rec") ? std::fopen(w["rec"].c_str(), "w") : nullptr;
        const Row r = run(setup(w), f);
        if (f) std::fprintf(f, "# %s\n", parts(r.setup.who).c_str()), std::fclose(f);
        std::cout << json(r) << "\n";
        return r.ok ? 0 : 3;
    }
    if (what == "replay") {
        const Row a = run(setup(w)), b = run(setup(w));
        std::cout << (a.ok && a.hash == b.hash ? "same " : "DIFFERENT ") << std::hex << a.hash << " " << b.hash << "\n";
        return a.ok && a.hash == b.hash ? 0 : 1;
    }
    if ((what == "table" || what == "score" || what == "seen") && argc > 2) return table(argv[2], w, what);
    std::cerr << "chair_loop run|replay|table OUT.jsonl  key=value ...   (src/main.cc says which)\n";
    return 2;
}
