// chair_files.hh: the numbers of the simulated chair, from two files and nowhere else:
//   geometry  config/geometry/plant/chair_plant.geometry.json of the chariot master, generated from chariot-device:
//             track, wheel radius, outline
//   drive     chairsim/chair_drive.json: speed, acceleration, lag, servo range, each with its status
// A missing key, a value that is not a finite number, or an impossible one is an error; there are no defaults.
#pragma once
#include <string>

#include "chairsim/chair_plant.hh"
#include "chairsim/footprint.hh"

namespace chairsim {

struct Chair {
    PlantParams plant;
    Footprint footprint;          // the outline, without a safety margin
    double wheel_radius_m = 0;    // not used by the plant: a wheel's speed is its rim speed
    std::string guessed;          // the names of the drive values whose status is "guess", for the log
};

// false + *err when a file cannot be used; `out` is then unchanged.
bool load_chair(const std::string& geometry_path, const std::string& drive_path, Chair& out, std::string* err);

}  // namespace chairsim
