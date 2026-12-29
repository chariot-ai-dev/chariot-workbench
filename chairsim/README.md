# chairsim

The simulated chair: servo outputs or a speed command in, position and speed out. It can be the physics of the ArduPilot
simulator, so that the real vehicle software drives it.

**What it is not.** It is a kinematic model: two driven wheels, each with a delay (first-order lag) and one limit on how fast its
speed changes. It has **no mass**, no person in it, no battery, no slip, no casters, no slopes, no kerbs and no brake. Therefore:

- **It proves nothing about the braking distance of the real chair.** Its stop is the guessed limit below, not physics.
- It does not tip, slide, get stuck or pull to one side.
- A test that passes here shows that the software works together. It does not show that the chair is safe.

## Where the numbers come from

| value | known how | from |
|---|---|---|
| distance between the driven wheels; outline to the front and to the rear | measured | the master's `config/geometry/plant/chair_plant.geometry.json`, generated from chariot-device |
| wheel radius; outline to the side; height | nominal: the maker's page | the same file |
| **full speed, change of speed (also braking), delay, reverse speed, dead band** | **guessed** | [chair_drive.json](chair_drive.json) |
| servo range | ArduPilot's convention | the same |
| mass, centre of mass, friction | **missing**; no file has them and the model uses none | |

`manifest.json` beside the geometry file has the status of each measured value. The numbers are read when the program starts; a
missing or impossible one stops it. `chairsim_sitl` prints which values are guessed. To replace a guess, change `chair_drive.json`
and name the measurement in `source`.

## Parts

| | |
|---|---|
| `chair_plant.hh` | the model: `step(left, right, dt)` for servo outputs, `step_vw(v, w, dt)` for speed and yaw rate |
| `chair_files.hh` | `load_chair(geometry, drive, ...)`: the numbers from the two files |
| `footprint.hh` | does the outline touch a box, and how far away is it |
| `ground_fit.hh` | the plane under four wheel contacts; nothing feeds it yet |
| `sitl_json.hh`, `chairsim_sitl` | the chair as the physics of the ArduPilot simulator (`--model JSON`) |
| `tools/chair_plant.py` | the same model in Python, only to check the C++ one |

Frame: `base_link`, the middle of the driven axle, x forward, y left, yaw positive to the left.

## Use

```sh
G=<chariot master>/config/geometry/plant/chair_plant.geometry.json
bazel test //chairsim/...
bazel build //chairsim:all
chairsim/tools/chair_plant.py cross-check bazel-bin/chairsim/plant_check $G chairsim/chair_drive.json
bazel-bin/chairsim/chairsim_sitl $G chairsim/chair_drive.json        # then ardurover --model JSON --sim-port-out 9032
```

`chairsim_sitl` listens on this machine only. `--bind <address>` opens it to others: whoever can reach the port moves the simulated
chair, there is no authentication.

In C++, from another package of this repository or from a test in chariot-testing:

```cpp
chairsim::Chair chair;  std::string err;
if (!chairsim::load_chair(geometry_path, drive_path, chair, &err)) { /* err says why */ }
chairsim::ChairPlant plant(chair.plant);
plant.step_vw(0.8, 0.0, 0.0025);            // plant.x, plant.y, plant.yaw, plant.v, plant.w
```

Production repositories (chariot-motion among them) may not depend on this one, tests included (ADR-005). A test that closes the
loop between motion and the simulated chair belongs here.
