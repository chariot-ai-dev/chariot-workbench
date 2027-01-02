# cockpit

Drive the simulated chair by hand in CARLA 0.9.15, from a browser. The page and its server are `cockpit/` of chariot-hmi.

```sh
cp cockpit/cockpit.conf.example cockpit/cockpit.conf     # hosts and paths; not in git
cockpit/cockpit.sh start Town04      # or Town02, Town10HD; never Town05, the blind test town
cockpit/cockpit.sh open              # the address, with the code for driving
cockpit/cockpit.sh restart           # new code or town, same code for driving: open pages keep their link
cockpit/cockpit.sh stop
```

On the server CARLA and the sidecar run in one container without a network; `forward.py` passes one private address on to its socket.
`start TOWN local` uses a CARLA that already runs on this machine, on 127.0.0.1. **The local mode is untested.**

## The rule of the joystick (`joystick.py`)

| | |
|---|---|
| button and push | drive by hand, forward or back; also out of automatic |
| the same, forward for 2 s | automatic is ready. Let both go: the chair goes on by itself |
| both let go earlier, or after driving back | stop |
| button alone | stop, at the press |
| stick alone, standing | nothing |
| stick alone, in automatic | forward / back: 0.2 m/s faster / slower (0.4 to 1.2, starts at 0.8). Left / right: the way at the next fork |
| no word for 0.3 s, page hidden, picture older than 1 s | stop, in automatic too |

Nobody lets go of both in the same instant: whichever goes first, the other has 0.35 s to follow. A notch counts once past half way, and
again only after the middle. After a stop in automatic the parking brake closes after 5 s, else at once.

**Automatic is a stand-in, not our planner** (`follow.py`): it follows the middle of the pavement from CARLA's map, straight on at a fork
unless told otherwise. The car road is closed to it, steps over 20 mm too. When a guard stops it, it hands the chair back and says why.
It drives by a map of the room around it (how far the nearest thing is, for each place) and takes the cheapest way through, so in a narrow place
both sides are alike. People, bicycles and other chairs share that way (`share.py`): for each it plans both ways, theirs and its own, and learns
from what they do whether they make way. It starts with the guess that they do (0.6) and never needs it: it keeps a way to stop.
`course.py` follows each of them with four motions at once (goes on, left, right, stops), so a step aside is seen after about 0.8 s.
It stands only where there is no way past, and goes on by itself once there is one, but where a thing leaves no room it stops before it and hands over. It never chooses a way over a
street where the pavement goes on round the corner; after 5 s of standing the parking brake closes and a
person starts it again. After 2 s of standing for a person who stands still it backs up 0.8 m, or 0.5 m, if that is free, to get room to steer round them; twice at one place.

## What is the chair's own, and what stands in for it

| | |
|---|---|
| the egg, camera places, outline | the chair's own: chariot-hmi `surround/`, the master's `config/geometry` |
| the last check, the words of the room beside the chair, the highest step (40 mm for the rider) | chariot-intent `guard.refuses`, `margin`, called as they are |
| how these act while a person drives | **made here** (`rider.py`): chariot-intent applies them only to a chair that drives itself |
| motion | `chairsim`: kinematic, full speed 1.5 m/s and braking are guesses, no mass, no dead time |
| ground, steps, objects, people | **the simulator's truth** (`ground.py`), and the page says so. The camera model's answer goes there as another class |
| the chair's planner, rules in Metis, autopilot and boards | **not connected** |

- A stop (button, silence, old picture) stands until all was let go and button and stick are pushed again.
- By hand the person has full control: steps, unknown ground, things and people are said and neither stop nor slow the chair. What still stops
  it: letting go, no word from the joystick, an old picture. Only automatic is held by the guards.
- Where automatic's simple plan finds no way, it stands and searches for a manoeuvre (`manoeuvre.py`, `.cc`): it swings out as a car does,
  backs up. It keeps 0.10 m from a kerb or step and 0.03 m from things; in the last resort the tips of leaves give way, up to 0.05 m. It hands over when
  that finds nothing either. Each question to the search is kept in the output folder.
- Taken onto a car road by hand, automatic follows its edge, with the cars, and hands over before a crossing. The simulator's own cars are told to
  stop behind the chair, which has no body there (not tested).
- Told of are only people and vehicles that a line from one of the cameras reaches, and 0.5 s after.
- The stick steers like a car (Ackermann): sideways is the angle of a front wheel, 0.570 m ahead of the axle, so a push gives the same bend at every
  speed. The less it is pushed ahead, the more the chair turns on the spot. The largest angle and the limits of turning are guesses (`rider.py`).
- A coming vehicle is said and never braked for: a person drives the chair across.
- The chair has no body in CARLA: people do not see it and walk through it.
- Nobody watching for 10 s: the world stands still.

`COCKPIT_CONF=other.conf` runs a second cockpit beside the first, for trying changes.

Tests: `python3 -m unittest discover -s cockpit/tests`. `tests/drive.py` drives a running cockpit without a browser, `tests/person.py` puts
a person in its way.

## Lamps and sounds (`signals.py`)

The rules are chariot-vehicle's `signals/`, the same C++ as on the chair, compiled here with g++; without them the chair drives the same. Automatic tells them which way it
is about to go (a fork chosen and within 6 m, a parking place, or its way 2 s on leading 0.45 m to the side for 0.3 s), that it waits for a person, that it backs up;
by hand the stick held to one side for 0.3 s (0.4 of a full push) blinks. Dark is the simulator's sun under 3 degrees. People in CARLA do not hear the chime; those of
`crowd/` can. All these numbers are guesses.

## Parking, and wishes in words

Touch a place in the EGG picture, say how to stand there, and answer the chair's question (`parking.py`; `METISC` in the configuration, else there is no
parking). It stands 0.30 m from a road, an edge or unknown ground. The chair's rules decide: chariot-intent, `behaviour/domains/park_domain.llp`.

A voice assistant takes the same way as the page: `POST /ask` with the driver's token and one intent of chariot-intent's `behaviour/domains/task/intent.yaml`:

    {"intent": "PARK", "spot": "LEFT", "stand": "BACK"}      {"intent": "TURN", "way": "RIGHT"}      {"intent": "STOP"}      {"intent": "YES"}
    {"intent": "PARK", "spot": "TOUCHED", "stand": "ANY", "u": 0.41, "v": 0.30, "seen": 1234}       the point in the picture of that number
    {"say": "park on the right"}                              only the sentences of that file: no speech or language model runs here

What became of it stands in the log, and the chair's question in `/state` under `parking.asks`. Words bring no power of their own: the driver's page has to be
open, the button stops the chair as ever, and nothing said releases the brake by itself.
