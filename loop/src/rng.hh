// rng.hh: dice that fall the same on every machine: the standard library's distributions are not fixed by its standard.
#pragma once
#include <cmath>
#include <cstdint>

namespace chairloop {

class Dice {
public:
    explicit Dice(uint64_t seed, uint64_t stream = 0) : s_(seed * 0x9E3779B97F4A7C15ull ^ (stream + 1) * 0xD1B54A32D192ED03ull) {}
    uint64_t next() {                                            // splitmix64
        uint64_t z = (s_ += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uniform() { return double(next() >> 11) * 0x1.0p-53; }
    double normal(double mean, double sigma) {
        const double a = uniform(), b = uniform();
        return mean + sigma * std::sqrt(-2 * std::log(1 - a)) * std::cos(6.283185307179586 * b);
    }
    int below(int n) { return int(next() % uint64_t(n)); }

private:
    uint64_t s_;
};

}  // namespace chairloop
