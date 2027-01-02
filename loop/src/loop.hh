// loop.hh: one run of the whole chain in a drawn world, on a simulated clock. Same settings and seed: the same run, bit for bit.
#pragma once
#include <cstdio>
#include <map>
#include <string>

#include "stages.hh"
#include "watch.hh"

namespace chairloop {

struct Setup {
    std::string world = "busy";
    double density = 0.1, late = 0.2, people_off = 0;
    uint64_t seed = 0;
    double wish = 1.5;                                           // m/s the person wishes: they say "faster" until they have it
    Names who;
    Delays delay;
};

struct Cost { double sum_us = 0, max_us = 0; int n = 0; };       // real time of this machine: never in the record

struct Row {
    Setup setup;
    bool ok = false, done = false;                               // ok: the run took place
    std::string error;
    double t = 0, pace = 0, stood = 0, longest = 0, least = 1e9, flow = 0, off_m = 0, off_deg = 0;      // as crowd/drivers.py names them
    std::vector<Touch> touches;                                 // each, and whose it was
    int hits = 0, walked = 0, close = 0, handed = 0;
    double permit_v = 0, plan_v = 0, asked_v = 0, sent_v = 0;    // mean m/s that each stage let through
    std::map<std::string, int> gave;                            // why it was handed to the person: the chair's own word, or what it stood for until its brake closed
    std::map<std::string, double> stands;                        // s it stood, by the first stage that wanted it, and its word
    Closing own, rolls, theirs;                                  // who closes a gap under person_stop: watch.hh
    std::array<int, Watch::kKinds> broken{};
    std::vector<Found> found;
    std::map<std::string, Cost> cost;
    uint64_t hash = 0;
};

// record: one line for each 20 ms, null: none. README.md says what stands in it
Row run(const Setup&, std::FILE* record = nullptr);

}  // namespace chairloop
