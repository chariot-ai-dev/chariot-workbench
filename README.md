# chariot-workbench

V1 simulation workbench with CARLA: harness, plants, truth, scenarios, nightly.

| | |
|---|---|
| Boundary | External: simulation (ADR-003) |
| Governing docs | [CH-DES-006-workbench-and-simulation](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-006-workbench-and-simulation.md), [ADR-003-verification-stages-and-carla](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-003-verification-stages-and-carla.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | carla_ws, spr truth producers, viz devviz, road, workbench nightly |
| Status | `sumo/` is built and new; the rest is a skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `carla/` | CARLA harness nodes, scenario manager, SimTick, sidecar |
| `chairsim/` | chair plant (ArduRover SITL JSON physics) |
| `kinsim/` | kinematic world loop (V1 control-only) |
| `truth/` | simulation-only truth producers (SprTruth, lane truth) |
| `adapters/` | CARLA camera to camingest view |
| `capture/` | simulator capture, writing the contracts recording schema |
| `sumo/` | the chair's rules in SUMO: network, motion, judge ([README](sumo/README.md)) |
| `cards/` | scenario cards; `cards/sumo/` for SUMO |
| `road/` | road domain used by the car decision stack |
| `devviz/` | developer visualization (XVIZ/streetscape) |
| `nightly/` | nightly cascade and ledger |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
