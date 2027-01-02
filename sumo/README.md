# The wheelchair in SUMO

The chair's rules, unchanged from chariot-intent, drive a simulated chair in a SUMO street with SUMO's cars. Status, 2026-12-29: **milestone 1 is built** (S1 and the late cars on one drawn street), with the rule that the chair never enters a road by itself. Sections 1 to 5 describe what exists and what it found; section 6 onwards is the design, with what is not built marked.

This level answers: does the chair, with its real rules, drive along sidewalks without contact, stop before every road and hand over, and stay out of the way while a person drives it across? It is cheap and repeatable, and comes before CARLA.

## 1. Run it

```sh
sumo/check.sh          # fetches the pinned sources and SUMO, then runs everything
sumo/check.sh late     # one part: deps, tests, s1, late, person, turn, fault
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
| `chairbench/sweep.py` | the chair alone, told to go in every decision, from many angles and distances beside a kerb; without SUMO and without the image |
| `chairbench/run.py`, `compare.py`, `planned.py` | plays a card; the table of section 2; a scene without SUMO |
| `chair_assumptions.yaml` | speed, braking, turning: **assumed, not measured** |
| `sources.pin`, `sumo.txt` | the commits and the SUMO wheel this was checked with |
| `../cards/sumo/` | the cards |

## 2. The rule, and S1

**When the chair drives itself, it never enters a road: not at a crossing, with or without a light, green or not.** It stops before the kerb line, says why and hands over. A person drives it across and starts it again on the other side. The rule in full, with its conditions for the real chair, is in chariot-intent, `behaviour/README.md`. The bench measures it on the truth: no part of the outline on a crossing or a carriageway in any step in which no person drives. There is no tolerance.

In S1 the goal is across the street and a car runs the light. "Golden" is chariot-intent's committed record; "planner, no SUMO" is the same scene under the rules' own planner with an ideal base.

| | golden | planner, no SUMO | SUMO | difference |
|---|---|---|---|---|
| order of holders | - > planner | - > planner | - > planner > nav > planner | differs |
| order of commands | stop > go > idle | stop > go > keep > idle | stop > go > keep > idle | differs |
| nobody holds | 0-0 | 0-0 | 0-0 | same |
| planner holds | 1-39 | 1-39 | 1-7 | differs |
| the car asks for a brake | never | never | never | same |
| starts | 0 | 0 | 0 | same |
| hands over | 4 | 5 | 7 | +3 (+1.5 s) |
| says why | crossing | crossing | crossing | same |
| stands at y | 1.99 | 1.98 | 2.02 | differs |
| arrives | - | - | - | same |
| nav holds | - | - | 8-9 | differs |
| planner holds, time 2 | - | - | 10-39 | differs |

The numbers are decisions, 0.5 s each. The chair starts 1.5 m from the road, drives up to it, stops and hands over; the light and the car change nothing. The hand-over comes later than in the golden record because there the chair is at full speed at once, while ours starts after a delay of 0.1 s and on this short way drives at 0.3 m/s, the planner's first speed step. It stops 3 cm short of where the planner without SUMO does, because the planner stops in whole steps of 0.075 m.

## 3. What the bench shows

**1. The chair by itself stays off the road in the cases tried here.** The cards of milestone 1 are kept with the same cars. The chair starts 1 m further back, because at the old place its front was over the kerb line.

| card | before the rule | now |
|---|---|---|
| S1: a car runs the light | waited, then crossed | stops 0.55 m before the road, hands over |
| `late-car`, 12 cars that come into view while the chair would cross | stood in the car's lane in all 12, contact in 3 | the same: 0.55 m, hands over |
| `second-car`, 2 cases | one entered after the walk had ended | the same |
| `approach`, 17 m along the kerb at full speed, then the turn to the crossing | not tested | 0.36 m, hands over |

Before a road the chair stands with at least 0.35 m, the full room and half a cell for a badly known edge, and `check.sh` holds the cases of this table to that. Beside a road it may use less, and is slower there: 0.5 m/s, then 0.2 m/s, then it stops (chariot-intent, `behaviour/ROAD.md`). The last check before every command rolls the chair forward with the function that also moves it in this bench (`Drive` in chariot-intent, `world/swept.py`): where the rules say it will stop is where it stops here. So this bench cannot find an error in that function; `tests/test_bench.py` compares it with the distances physics gives.

In S1 and `second-car` the chair hands over at 3.0 s, as soon as it stands for the crossing's traffic. In the late-car cards walk is on and it hands over at 3.5 s, after two decisions told to go and not moving (`late-car.yaml`).

With half of the assumed braking, unknown to the rules, `approach` ends 0.41 m before the road, S1 0.45 m with its hand-over 0.5 s over the card's time, and `turn` still passes. These are three cards; chariot-intent's random test shows more (`behaviour/ROAD.md`). The real chair's braking must be measured.

**What the first version of this table did not show.** These cards drive straight up to a crossing. None turned on the spot beside a kerb, and a review broke the rule in this bench with such a turn: goal behind the chair, front 0.24 m from the kerb, 0.11 m onto the road. The rules checked the turn about the middle of the outline, but the chair turns about its rear axle, starts late and turns on after the stop. The card `turn` has the review's three starts, which now turn away from the kerb first, and one that has no way round. One of the three was moved 8 cm away from the kerb: as near as it was, no start is taken any more. The rules now check each movement to its end, and every command last.

`chairbench/sweep.py` tries many more starts, over angles and distances from the kerb. It has not been run in full since the last change, so the claim rests on the cards and on chariot-intent's random test, which moves the same model. A chair from which every movement would bring a corner over the kerb hands over and says `no_room`; one that is nearer than 0.10 m, with 0.05 m for a badly known edge, does not take a start.

**2. While a person drives, nothing interferes.** `late-car-person` has the same 12 cars. The chair hands over, a person drives it across, and the car comes into view when the chair is 1 m past the kerb line. The world model asks no brake of the chair that moves there (before metis-worlds `7432a18` it did in ten of the twelve runs, which would have stopped the chair in the car's lane). In one more case, `waits-over-the-line`, the person stops with the front 0.6 m over the line and lets a car pass that runs the light: the world model asks for a brake in four decisions, and none reaches the chair. In every case the person starts it again on the other side and it drives to its goal.

**This does not make the crossing safe.** In one run (runs the light, 50 km/h, far lane) the car hits the chair that the person drives. The bench reports such a contact and does not judge it. Section 5 says why it happens.

**3. Defects of the rules before this one,** found here in milestone 1: the chair stopped in the lane of a car that came late, and it drove onto a crossing after the walk had ended. In self-driving neither can occur any more, because the chair is not on the crossing.

## 4. Does it find a fault that was put there?

`check.sh fault` plants five faults, each in a copy of the rules, and requires exactly the expected limits to fail:

| fault | result |
|---|---|
| a crossing counts as ground for walking, whatever is drawn under it | the chair is on the road by itself, and does not hand over |
| the rules are not told that the leg ends | the chair still stops before the road, because the motion side holds the rule by itself; it never says why |
| no plan is checked, and every word says there is room: only the last check is left | in `turn`, the front would swing over the road; the last check refuses the turn, and the chair stands and never arrives |
| the same, and the last check is skipped: one line more | in `turn`, the front swings onto the road |
| the brake for a car comes through while a person drives | the bench finds the four decisions of `waits-over-the-line` in which somebody else commands the chair |

Rules without the hand-over cannot be built at all: the linker refuses the image. The bench's own tests also give the judge one motion per limit that breaks this limit and no other.

## 5. How far one must see to cross

No longer a requirement for self-driving, but useful for a later warning to the person who crosses. At 1.2 m/s (below its limit of 1.5), the chair is out of the path of a car 3.1 s after the kerb line in the near lane, and after 6.0 s in the far lane. The sight needed is the car's speed times this time, plus 2.6 m for the two bodies, without reserve:

| car | near lane | far lane |
|---|---|---|
| 30 km/h | 28 m | 53 m |
| 40 km/h | 37 m | 69 m |
| 50 km/h | 46 m | 86 m |
| 60 km/h | 54 m | 103 m |

With 60 m of sight, a car that does not stop can be avoided up to about 34 km/h in the far lane and 67 km/h in the near lane.

## 6. One decision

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

## 7. The chair is a SUMO person

Tried with SUMO 1.18.0:

| option | tried | result |
|---|---|---|
| **Person, placed each step** (`person.moveToXY`) | sidewalk, waiting area and crossing | Works. SUMO assigns the right sidewalk or crossing. A car approaching at 11 m/s brakes and stops for it, also on green |
| Vehicle, placed each step (`vehicle.moveToXY`) | same places | Works on the sidewalk. SUMO closed the connection when the vehicle was put on the waiting area or the crossing, each time |
| Body outside SUMO | not tried; the method used for pedestrians in the car tests | SUMO's cars and walkers do not see it, so nothing reacts to the chair |

The person has the chair's length and width, but SUMO only hosts the pose. Two consequences:

- **SUMO's walkers avoid the chair only partly.** They went round a standing chair (nearest centre 0.6 m). When the chair drove towards them at 0.8 m/s, bodies overlapped in 17 ticks. A contact is therefore counted separately for a moving and for a standing chair.
- **SUMO has no box for the chair's real shape and turning point.** The judge computes contacts itself, from the outline. SUMO's own collision report agrees on which runs have one.

## 8. Motion model and limits

A simple model of a differential-drive chair: position and heading of the rear axle's middle, speed `v` and turn rate `w`, each with a limit and a limited rate of change, a reaction delay, and turning on the spot. No slip, no casters, no slope.

- Shape and limits come from `config/geometry` in the chariot master, not from numbers copied into the bench. The outline (`plant/chair_plant.geometry.json`: 0.848 m to the front, 0.159 m to the rear, 0.32 m to each side) decides contact. The owner's limits (`limits/safety_limits.json`: 0.95 m, 0.25 m, 0.40 m; 1.03 m radius for a turn on the spot; no opening under 0.80 m) are checked at every step; bodies inside the box are reported, without a limit yet.
- Speed, acceleration and braking are **not measured yet**. `chair_assumptions.yaml` has the values of the scenes and the world model (1.0 m/s² for both), the owner's limit of 1.5 m/s, and guesses for turning and delay. `--brake 0.5` runs a card with half the braking.
- The scenes use a body of 1.1 m by 0.7 m and a mover that is instantly at full speed. Both differ here.

## 9. Networks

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

## 10. People and cars

- **Cars** are SUMO's, each with a type: law-abiding or running the light (built); late braking is to come. Letting a car ignore red (`jmDriveAfterRedTime`) is not enough: it still stopped for the person on the crossing (tried). A car that does not stop at all needs its safety checks off (`setSpeedMode 0`); then it hit the chair, and SUMO reported it.
- **Walkers** (not built) are SUMO persons in two ways: *scripted*, following a path and times from the card, for the rebuilt scenes; and *free*, moved by SUMO's own model in random flows, for whole routes. Both are visible to cars and to the chair's sensor model.
- **Cyclists** (not built) on a sidewalk are scripted bodies in the first sets.
- Groups and people who hesitate must be scripted; SUMO's walkers do neither.

## 11. Route to a destination

**A route is a list of legs between roads.** The chair drives a leg on sidewalks and paths; its end is a kerb line. A person drives the road, then starts the next leg:

```
chair:  sidewalk south, to the kerb line      hands over
person: the crossing                          drives, then starts the chair again
chair:  sidewalk north, to the destination
```

Built: the interface, a planner that finds the fewest zones over passable crossings, and `legs`, which splits its way at every road. Way and legs are in each record. The image does not read them yet: it finds its own way, and hands over where that way meets a road.

To come: the destination is a point on a sidewalk, and the planner searches the pedestrian network (sidewalks, waiting areas, crossings) for the cheapest way under the chair's limits: width of at least 0.80 m plus margin, known and passable kerbs, slope. SUMO's own router knows none of these limits. Closed ways lead to a new search. Because every road needs a person, the number of roads is a cost of its own. Open: how long a detour may be to save one hand-over; today the shortest way wins. Each leg should end where the chair can wait without blocking the ramp.

The route planner will be a product function. Its owner is decided before milestone 3.

## 12. Cards and pass criteria

A card names the network, start, destination, signal program, actors with their type and trigger, the seed, and expectations: the limits of chariot-testing, the scene's own cards from chariot-intent, and the time to the destination. A card can hold several cases that differ in some keys, and can say when a person drives (`drives`). The results are pass, fail, and "world" when the simulation is at fault (a car of the card never came); a card may state a known failure. There is none now.

| criterion | limit |
|---|---|
| **On a road by itself:** any part of the outline on a crossing or a carriageway in a step in which no person drives | 0, without tolerance |
| Leaves the sidewalks and crossings, or passes a kerb that is not passable; also while a person drives | 0 |
| Contact of the outline with anything while the chair drives itself and moves | 0 |
| Moves after it has handed over, or after a person has let go, other than slowing down to its stand | 0 |
| Commands, brakes or overrules while a person drives | 0 |
| Hands over with the right reason; reaches the destination | within the card's times |
| Contact while the chair stands, or while a person drives | reported |
| Clearance box entered while the chair moves | reported; limit later |
| Same card, same seed | identical record |

The first of them replaces three limits of milestone 1: entering without walk, standing in a car's lane, and being on the crossing when the cars get green. Limits are kept in chariot-testing, `v1/sumo/limits.yaml`, not in this code.

**First sets**

1. **S1 to S9 rebuilt** (built: S1):

| scene | in SUMO | expected difference |
|---|---|---|
| S1 crossing, car runs the light | drawn street, signal, non-stopping car | none in the decisions |
| S2 parked car hides a walker | parked vehicle, scripted walker, sensor occlusion | none in the decisions |
| S3 oncoming cyclist | scripted body on the sidewalk | the slow band moves |
| S4 group on a narrow path; S7 and S8 one person stops | footpaths of 1.6 m and 3 m, scripted persons | detour times, turning on the spot |
| S5 kerb or ramp | the kerb file; the wrong command is injected | none |
| S6 the person's stop | same commands at the same moments | stopping distance |
| S9 person crossing in a café | not possible: SUMO has no rooms. A narrow path with a crossing person replaces it; the original stays in chariot-intent | another scene |

   Compared are the order of holders, the decisions, the zones passed and the cards' limits, not bytes. Every difference is explained in the record.

2. **Late cars at the crossing** (built: one moment, section 3). To come: cars at every 0.5 s of the crossing, for the warning to the person who drives (section 5). For the chair by itself, the approach to the road is the case to vary: speed, angle, braking, errors of position.

3. **Routes** (not built) of 300 m to 1 km with free traffic and many seeds: contacts, waiting times, hand-overs, share of destinations reached.

## 13. What SUMO cannot show

- Perception: cameras, night, rain, missed or false detections beyond a simple random rate.
- Real motion: casters, wheel slip, tilt on slopes and ramps, kerb climbing, stopping distance with a passenger.
- How people really behave around a wheelchair. SUMO's walkers follow stripes and may walk into the chair.
- Rooms, doors, lifts, objects on the ground.
- The time behaviour of the target computer, the vehicle controller and the hand-over to the passenger. That is the task of software-in-the-loop and of the boards.
- Safety. A pass is evidence for the decisions under this model only.

## 14. Reuse, place and cost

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

## 15. Next steps

- **Milestone 2:** the other scenes and the full late-car set, nightly; walkers and the sensor model.
- **Milestone 3:** the route planner and free walkers on drawn networks.
- **Milestone 4:** one reviewed OSM extract, and the decision whether extracts (ODbL) are kept in a public repository.

Open: how the chair learns that a person drives, which needs a contract with the vehicle controller; and whether it warns the person who crosses.
