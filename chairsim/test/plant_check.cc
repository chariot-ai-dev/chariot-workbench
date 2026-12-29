// plant_check: chair_plant.hh on a trace of servo outputs, for the comparison with tools/chair_plant.py.
//   plant_check <geometry.json> <drive.json> <trace.csv> <out.csv> <dt>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "chairsim/chair_files.hh"

int main(int argc, char** argv) {
    if (argc != 6) { std::fprintf(stderr, "plant_check geometry.json drive.json trace.csv out.csv dt\n"); return 2; }
    chairsim::Chair chair;
    std::string err;
    if (!chairsim::load_chair(argv[1], argv[2], chair, &err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 2; }
    const double dt = std::atof(argv[5]);
    FILE* in = std::fopen(argv[3], "r"); FILE* out = std::fopen(argv[4], "w");
    char line[256];
    if (!in || !out || !(dt > 0) || !std::fgets(line, sizeof line, in)) return 2;
    std::fprintf(out, "t_s,x_m,y_m,yaw_rad,v_left,v_right,v,w\n");
    chairsim::ChairPlant p(chair.plant);
    double t, l, r;
    while (std::fscanf(in, "%lf,%lf,%lf", &t, &l, &r) == 3) {
        p.step(l, r, dt);
        std::fprintf(out, "%.4f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f\n", t, p.x, p.y, p.yaw, p.vl, p.vr, p.v, p.w);
    }
    std::fclose(in);
    return std::fclose(out) ? 2 : 0;
}
