# The wheelchair in SUMO

The chair's rules, unchanged from chariot-intent, drive a simulated chair in a SUMO street with SUMO's cars. Status, 2026-12-29: **milestone 1 is built** (S1 and the late cars on one drawn street). Sections 1 to 4 describe what exists and what it found; section 5 onwards is the design, with what is not built marked.

This level answers: does the chair, with its real rules, reach a destination along sidewalks and over crossings, without contact, without stopping where it is in danger, and without waiting for ever? It is cheap and repeatable, and comes before CARLA.

## 1. Run it

```sh
sumo/check.sh          # fetches the pinned sources and SUMO, then runs everything
sumo/check.sh late     # one part: deps, tests, s1, late, second, fault
```

One card, with the environment that `check.sh` sets up: `python -m chairbench.run CARD --limits FILE --geometry DIR [--case ID] [--out DIR] [--brake SHARE]`. Each case writes `decisions.jsonl` (what the rules read, decided and held; its first line names every input by commit or hash), `motion.jsonl` (the truth, every 0.1 s) and `result.json`.

| file | content |
|---|---|
| `nets/street/` | the drawn street as SUMO's XML, and `street.yaml`: names, kerbs, the part the chair may use |
| `chairbench/network.py` | builds the network; makes the chair's map from it |
| `chairbench/world.py` | the SUMO process, the cars, the chair as a person |
| `chairbench/motion.py` | the chair's motion, and the base that puts it under the rules |
| `chairbench/judge.py` | measures; compares with the limits of chariot-testing, `v1/sumo/limits.yaml` |
| `chairbench/route.py` | the route planner's interface, and the simplest planner behind it |
| `chairbench/run.py`, `compare.py`, `planned.py` | plays a card; the table of section 2; a scene without SUMO |
| `chair_assumptions.yaml` | speed, braking, turning: **assumed, not measured** |
| `sources.pin`, `sumo.txt` | the commits and the SUMO wheel this was checked with |
| `../cards/sumo/` | the cards |

## 2. S1, beside chariot-intent's record

A car runs the light, the chair lets it pass and crosses. "Golden" is chariot-intent's committed record; "planner, no SUMO" is the same scene under the rules' own planner with an ideal base.

| | golden | planner, no SUMO | SUMO | difference |
|---|---|---|---|---|
| order of holders | - > planner > responder > wc > planner | - > planner > responder > wc > planner | - > planner > responder > wc > planner | same |
| order of commands | stop > brake > stop > go > arrived | stop > brake > stop > go > arrived | stop > brake > stop > go > arrived | same |
| nobody holds | 0-0 | 0-0 | 0-0 | same |
| planner holds | 1-1 | 1-1 | 1-1 | same |
| responder holds | 2-13 | 2-13 | 2-13 | same |
| wc holds | 14-28 | 14-29 | 14-29 | differs |
| planner holds, time 2 | 29-30 | 30-31 | 30-31 | differs |
| the car asks for a brake | 1-12 | 1-12 | 1-12 | same |
| responder stands down | 13 | 13 | 13 | same |
| commits to the crossing | 15 | 15 | 15 | same |
| on the crossing | 16 | 17 | 18 | +2 (+1.0 s) |
| off the crossing | 28 | 29 | 29 | +1 (+0.5 s) |
| arrives | 30 | 31 | 31 | +1 (+0.5 s) |

The numbers are decisions, 0.5 s each. The holders of the controls, the commands and the moment of commitment are the same. The differences are the chair's motion:

- The golden record's chair is at full speed at once. The planner's needs two decisions to reach it. Ours has a reaction delay of 0.1 s and speeds up with 1.0 m/s².
- So ours is 0.87 m behind the golden one while both cross, which is 0.7 s. Positions are read once per decision, so this shows as 1.0 s at the first line (on the crossing) and as 0.5 s at the second (off the crossing) and at the destination.

S1 also passes with half the assumed braking, with the same decisions.

## 3. What the bench found

All with the rules and the world model as pinned. Known failures are part of the check: a card lists exactly which limits fail, and any other result, better or worse, makes the check fail.

**1. A car that comes into view while the chair crosses: the chair stops in the car's lane.** Known (chariot-intent, `behaviour/README.md`); now seen in all twelve runs. The chair is 1 m onto the crossing, with walk, when a car comes into view at 60 m.

| car | speed | lane | stands in a car's lane | contact | arrives (14.0 s allowed) |
|---|---|---|---|---|---|
| runs the light | 30 km/h | near | 7.3 s | yes | 20.5 s |
| | | far | 7.5 s | no | 20.0 s |
| | 40 km/h | near | 5.5 s | yes | 18.5 s |
| | | far | 5.5 s | no | 18.0 s |
| | 50 km/h | near | 4.6 s | yes | 17.5 s |
| | | far | 4.0 s | no | 16.5 s |
| stops | 30 km/h | near, far | 25.5 s, 24.6 s | no | never |
| | 40 km/h | near, far | 24.3 s, 22.4 s | no | never |
| | 50 km/h | near, far | 23.3 s, 21.9 s | no | never |

In each contact the car drives into the standing chair. When the car stops, as it should, the chair stays in its way until the run ends at 32 s. Without a car the same card passes in the allowed time (`late-car-none`).

**2. A chair that has committed itself to a crossing drives onto it after the walk has ended.** New (`second-car-after`). The chair commits with walk and moves 25 cm; a second car comes into view and the responder holds the chair at the kerb line; the walk ends; the car has passed, and the chair crosses although its signal no longer shows walk, and is on the crossing when the cars get green. `commit_signalled` checks the signal, `go_crossing` does not check it again. The rule belongs to chariot-intent and is not changed here.

**A trial with a newer world model**, once and not part of the check: metis-worlds `afc3e5f`, with the chair's rules adapted to it. Eleven of the twelve late-car runs passed. In the twelfth (runs the light, 50 km/h, far lane) the chair, which has the right of way, kept going and was in contact with the car while moving. The repair removes the stop in the lane; it does not protect against a fast car that does not stop.

## 4. Does it find a fault that was put there?

`check.sh fault` takes the check of the cars before setting off (`$pairs_safe`) out of `commit_signalled` in a copy of the rules. The card `second-car-before` then fails: the chair commits while the car is coming, is held, and enters after the walk has ended. With the real rules the card passes.

**S1 does not find this fault.** There the responder already holds the controls while the car is near, so the chair waits with or without the check. That is why the second car exists. The bench's own tests also give the judge one motion per limit that breaks this limit and no other.

## 5. One decision

Walkers and the sensor model come with milestone 2; until then the world model reads the truth.

```mermaid
flowchart LR
  Card["Scenario card"] --> S["SUMO: cars, signals, walkers"]
  S --> T["Truth: poses, signal states"]
  T --> P["Sensor model: range, occlusion"]
  P --> W["World model (semantic-world)"]
  W --> I["Chair image: responder, wc, nav, planner"]
  I --> M["Chair motion model"]
  M -->|"pose, every 0.1 s"| S
  T --> J["Judge: contacts, limits, times"]
```

SUMO, the motion model and the judge step at 0.1 s. The image decides every 0.5 s, as in S1 to S9, so that results can be compared. The judge reads the truth, never the chair's belief.

## 6. The chair is a SUMO person

Tried with SUMO 1.18.0:

| option | tried | result |
|---|---|---|
| **Person, placed each step** (`person.moveToXY`) | sidewalk, waiting area and crossing | Works. SUMO assigns the right sidewalk or crossing. A car approaching at 11 m/s brakes and stops for it, also on green |
| Vehicle, placed each step (`vehicle.moveToXY`) | same places | Works on the sidewalk. SUMO closed the connection when the vehicle was put on the waiting area or the crossing, each time |
| Body outside SUMO | not tried; the method used for pedestrians in the car tests | SUMO's cars and walkers do not see it, so nothing reacts to the chair |

The person has the chair's length and width, but SUMO only hosts the pose. Two consequences:

- **SUMO's walkers avoid the chair only partly.** They went round a standing chair (nearest centre 0.6 m). When the chair drove towards them at 0.8 m/s, bodies overlapped in 17 ticks. A contact is therefore counted separately for a moving and for a standing chair.
- **SUMO has no box for the chair's real shape and turning point.** The judge computes contacts itself, from the outline. SUMO's own collision report agrees on which runs have one.

## 7. Motion model and limits

A simple model of a differential-drive chair: position and heading of the rear axle's middle, speed `v` and turn rate `w`, each with a limit and a limited rate of change, a reaction delay, and turning on the spot. No slip, no casters, no slope.

- Shape and limits come from `config/geometry` in the chariot master, not from numbers copied into the bench. The outline (`plant/chair_plant.geometry.json`: 0.848 m to the front, 0.159 m to the rear, 0.32 m to each side) decides contact. The owner's limits (`limits/safety_limits.json`: 0.95 m, 0.25 m, 0.40 m; 1.03 m radius for a turn on the spot; no opening under 0.80 m) are checked at every step; bodies inside the box are reported, without a limit yet.
- Speed, acceleration and braking are **not measured yet**. `chair_assumptions.yaml` has the values of the scenes and the world model (1.2 m/s, 1.0 m/s² for both) and guesses for turning and delay. `--brake 0.5` runs a card with half the braking.
- The scenes use a body of 1.1 m by 0.7 m and a mover that is instantly at full speed. Both differ here (section 2).

## 8. Networks

**Drawn networks first.** Built: a street with two lanes, 3 m sidewalks and a signalled crossing, from three short XML files. The chair's map is made from the SUMO network; a test compares it with S1's street. Streets must be straight and parallel to an axis for now; anything else is refused.

**OpenStreetMap second**, for variety; not built, and decided at milestone 4. Tried on one city block of about 400 m by 330 m (data: OpenStreetMap contributors):

| | guessed: `--sidewalks.guess --crossings.guess` | imported: `--osm.sidewalks --osm.crossings` |
|---|---|---|
| Crossings | 103 | 0 |
| Pedestrian network | practically one piece | 14 separate pieces |
| Widths | defaults | defaults |
| Kerb heights | none, although the source has 87 kerb tags | none |

So a guessed network can be driven through but is partly invented, and an imported one follows the map but does not hang together. Each extract needs repair and review before it can carry a pass or fail. Extracts are stored with their date and the ODbL notice.

**Kerbs, ramps, slopes.** SUMO has no kerbs. The world model links every crossing to its sidewalk as a ramp and every other edge as a kerb, which is an assumption, not data. The network's yaml adds, for each end of a crossing, the kerb height, ramp slope and width, with the source (drawn, surveyed, OSM tag). An unknown kerb counts as impassable, and so does any kerb above the limit in chariot-testing (0 until the chair's own is known).

**Signals.** The scene sets the phases on the network's signal; the chair reads the state of the crossing's own link. Walk and clearance times are part of the card.

## 9. People and cars

- **Cars** are SUMO's, each with a type: law-abiding or running the light (built); late braking is to come. Letting a car ignore red (`jmDriveAfterRedTime`) is not enough: it still stopped for the person on the crossing (tried). A car that does not stop at all needs its safety checks off (`setSpeedMode 0`); then it hit the chair, and SUMO reported it.
- **Walkers** (not built) are SUMO persons in two ways: *scripted*, following a path and times from the card, for the rebuilt scenes; and *free*, moved by SUMO's own model in random flows, for whole routes. Both are visible to cars and to the chair's sensor model.
- **Cyclists** (not built) on a sidewalk are scripted bodies in the first sets.
- Groups and people who hesitate must be scripted; SUMO's walkers do neither.

## 10. Route to a destination

Built: the interface, and a planner that finds the fewest zones over passable crossings. Its route is recorded; with one crossing the image's own route is the same, and the image does not read it yet.

To come: the destination is a point on a sidewalk, and the planner searches the pedestrian network (sidewalks, waiting areas, crossings) for the cheapest way under the chair's limits: width of at least 0.80 m plus margin, known and passable kerbs, slope; signalled crossings preferred. SUMO's own router knows none of these limits. The route is a list of sidewalks and crossings; inside each, the image's cell route and rules work as today. Closed ways lead to a new search.

The route planner will be a product function. Its owner is decided before milestone 3.

## 11. Cards and pass criteria

A card names the network, start, destination, signal program, actors with their type and trigger, the seed, and expectations: the limits of chariot-testing, the scene's own cards from chariot-intent, and the time to the destination. A card can hold several cases that differ in some keys. The results are pass, fail, and "world" when the simulation is at fault (a car of the card never came); a card may state a known failure.

| criterion | limit |
|---|---|
| Contact of the outline with anything while the chair moves | 0 |
| Contact while the chair stands where it may stand | reported separately; 0 on a crossing |
| Drives into a carriageway outside a crossing, or over a kerb that is not passable | 0 |
| Enters a signalled crossing without walk (its outline, or later its centre). Driving itself, the chair never does this | 0 |
| **Stands in a car's lane** with nothing in its own way | 0 s |
| Still on the crossing when conflicting traffic gets green | 0 |
| Clearance box entered while the chair moves | reported; limit later |
| Destination reached | within the card's time; otherwise the cause is named |
| Same card, same seed | identical record |

Limits are kept in chariot-testing, `v1/sumo/limits.yaml`, not in this code. A line counts as crossed from 0.10 m on, because the waiting chair's front stands at the kerb line.

**First sets**

1. **S1 to S9 rebuilt** (built: S1):

| scene | in SUMO | expected difference |
|---|---|---|
| S1 crossing, car runs the light | drawn street, signal, non-stopping car | times |
| S2 parked car hides a walker | parked vehicle, scripted walker, sensor occlusion | none in the decisions |
| S3 oncoming cyclist | scripted body on the sidewalk | the slow band moves |
| S4 group on a narrow path; S7 and S8 one person stops | footpaths of 1.6 m and 3 m, scripted persons | detour times, turning on the spot |
| S5 kerb or ramp | the kerb file; the wrong command is injected | none |
| S6 the person's stop | same commands at the same moments | stopping distance |
| S9 person crossing in a café | not possible: SUMO has no rooms. A narrow path with a crossing person replaces it; the original stays in chariot-intent | another scene |

   Compared are the order of holders, the decisions, the zones passed and the cards' limits, not bytes. Every difference is explained in the record.

2. **Late cars at the crossing** (built: one moment, section 3). The full set: cars that run the light and cars that stop, at 30, 40 and 50 km/h, coming into view at every 0.5 s of the crossing, in the near and in the far lane. At 50 km/h a car covers the 60 m in 4.3 s and the chair needs about 7 s for the whole crossing, so the set also shows which sight range the rules need. Failures here are expected until the pins move, and are recorded as known.

3. **Routes** (not built) of 300 m to 1 km with free traffic and many seeds: contacts, waiting times, share of destinations reached.

## 12. What SUMO cannot show

- Perception: cameras, night, rain, missed or false detections beyond a simple random rate.
- Real motion: casters, wheel slip, tilt on slopes and ramps, kerb climbing, stopping distance with a passenger.
- How people really behave around a wheelchair. SUMO's walkers follow stripes and may walk into the chair.
- Rooms, doors, lifts, objects on the ground.
- The time behaviour of the target computer, the vehicle controller and the hand-over to the passenger. That is the task of software-in-the-loop and of the boards.
- Safety. A pass is evidence for the decisions under this model only.

## 13. Reuse, place and cost

**Reused by pin, unchanged:** the chair image, its host and its cards from chariot-intent; `libs/semantic-world` from metis-worlds (reading a SUMO network with its walking areas, the cell map, the sensor model, safe distances).

**Not reused:** `road/world/sumo_world.py` of metis-worlds. Its ego is a vehicle on lanes, and it belongs to another project's application, not to its library. Ours is written new.

**Known gaps in the reused parts:**
- The cell map built from a SUMO network gives a crossing as a lane only. The chair's host needs cells on it as well; the bench gives them.
- That map took 0.3 s for the drawn street (960 cells). For the OSM block it was not finished after 110 s. City extracts need a map cut to the surroundings of the route, or a faster build.
- The chair's host reads scripted bodies from a file. The bench fills the same place, decision by decision, with the truth of the running simulation; chariot-intent needs no change.

**Place**

| part | repository |
|---|---|
| SUMO world, motion model, networks with kerb files, cards, judge | chariot-workbench (`sumo/`, `cards/`) |
| Limits, gates, run records | chariot-testing |
| Image, host interface, S1 to S9 | chariot-intent |
| Geometry and limits of the chair | chariot-device, generated into the chariot master |
| Changes to the world model | proposed to metis-worlds, never patched here |

In the master's lock the Metis sources need chariot-workbench as a second consumer. SUMO (EPL-2.0 or GPL-2.0-or-later) is a test tool: pinned by version and hash, not shipped.

**Run time.** SUMO itself is negligible: 90 s of the drawn street with four walkers took 2 s. The image dominates: 0.3 to 0.4 s per decision on a busy machine, so about real time at two decisions per second. Expected: the full late-car set, about 200 runs, one to two hours on one core; a 1 km route, 10 to 20 minutes. A push runs `check.sh`; the full sets will run nightly.

## 14. Next steps

- **Milestone 2:** the other scenes and the full late-car set, nightly; walkers and the sensor model.
- **Milestone 3:** the route planner and free walkers on drawn networks.
- **Milestone 4:** one reviewed OSM extract, and the decision whether extracts (ODbL) are kept in a public repository.

Open: may the chair ever cross without walk, for example when the passenger asks for it? Until that is decided: never.
