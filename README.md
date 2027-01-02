# chariot-workbench

V1 simulation workbench with CARLA: harness, plants, truth, scenarios, nightly.

| | |
|---|---|
| Boundary | External: simulation (ADR-003) |
| Governing docs | [CH-DES-006-workbench-and-simulation](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-006-workbench-and-simulation.md), [ADR-003-verification-stages-and-carla](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-003-verification-stages-and-carla.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | carla_ws, spr truth producers, viz devviz, road, workbench nightly |
| Status | `sumo/` is new; `chairsim/` and `kinsim/` came from the prototype ([MIGRATION.md](MIGRATION.md)). The rest is a skeleton. |

## Layout

| Path | Purpose |
|---|---|
| `carla/` | CARLA harness nodes, scenario manager, SimTick, sidecar |
| `chairsim/` | the simulated chair, also as the ArduPilot simulator's physics; kinematic, most drive values guessed ([README](chairsim/README.md)) |
| `kinsim/` | a vehicle that steers with its front wheels, for code written against `AckermannCmd`; not the chair ([README](kinsim/README.md)) |
| `truth/` | simulation-only truth producers (SprTruth, lane truth) |
| `adapters/` | CARLA camera to camingest view |
| `capture/` | simulator capture, writing the contracts recording schema |
| `sumo/` | the chair's rules in SUMO: network, motion, judge ([README](sumo/README.md)) |
| `cockpit/` | the chair in CARLA under a person's hand, from a browser ([README](cockpit/README.md)) |
| `cards/` | scenario cards; `cards/sumo/` for SUMO |
| `road/` | road domain used by the car decision stack |
| `devviz/` | developer visualization (XVIZ/streetscape) |
| `nightly/` | nightly cascade and ledger |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
