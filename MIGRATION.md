# Migration record

`sumo/` is new and has no entry here.

## 2026-12-29: kinsim from carla_ws@4a5556c

| Field | Content |
|---|---|
| Source | The prototype workspace carla_ws, `main` at `4a5556c`: `kinsim/`. |
| Destination | `kinsim/`. |
| Split method | A clean snapshot, without history, as for chairsim below. |
| Changed | The parameters had a car's numbers as defaults; now there are none, and an incomplete set is refused. A command that is not finite, or with a path it does not know, brakes to a stand (before: steering to the limit, or read as an acceleration). |
| Unchanged | The equations for valid commands. |
| Left behind | The node around it (`KinSim`), which belongs to the prototype's CARLA stack. |

## 2026-12-29: the simulated chair from carla_ws@4a5556c

| Field | Content |
|---|---|
| Source | The prototype workspace carla_ws, `main` at `4a5556c`: `chairsim/`. `chairsim/tools/chair_plant.py` and the drive values come from chariot_ws, `main` at `7a03231`: `tools/plant/chair_plant.py`, `config/chair_plant.json`. |
| Destination | `chairsim/`. |
| Split method | A clean snapshot of the files, without their history: the old commit messages name people, machines and unpublished results. |
| Changed | The numbers. The prototype had track, wheel radius and outline in its own file, with an older track. They are now read from the geometry that the chariot master generates from chariot-device; only drive values are kept here, each with a status. The file is read with a JSON library instead of a search for the key's name. Impossible values are refused, and a step without a positive time is ignored. `chairsim_sitl` listens on the loopback address by default (before: on every address), takes two files, and refuses bad arguments. The Python model takes the same two files; its stored reference trajectory is replaced by a direct comparison. |
| Unchanged | The equations and their order (`ChairPlant`), the contact geometry, the plane fit, the packet format and frames of the simulator's JSON physics. |
| New tests | `chair_files_test`, `sitl_json_test`; two cases in `plant_vw_test`. |
| Left behind | Everything that needs CARLA: the harness nodes, the scenario manager, the ground prober. Its deployment files. |
| Licence | Project-owned; no licence file in the source. Apache-2.0 here. No third-party code is copied; the JSON library is a build dependency ([NOTICE](NOTICE)). |
| Archive pointer | The prototype repositories stay as they are until migration acceptance. |
