# Parking: the experiment behind it

A person touches a place, or says one, and how to stand there: nose first, back first, or along the wall. In the cockpit this is `../cockpit/parking.py`; here
are made places to measure it on. All ways are a car's (Ackermann: bends of 0.5 m at least, ahead and back, no turning on the spot), so the same code serves
another vehicle with its own measures.

- **Geometry** (`../cockpit/manoeuvre.py`): a search from the parking place out to the chair, driven the other way round, with the shortest ways of Reeds and
  Shepp as the exact last piece. In tight places the small way out is found in 0.1 s where the search towards the place takes seconds.
- **Putting it right**: out of the place a little way and straight in again. Pieces of a few centimetres are lost in the error of its own place.
- **The Lie bracket** as a car's four arcs (`4 R (1 - cos a)` aside and nothing ahead): exact and without a search, but the shortest ways hold it already and
  are quicker. It stays as a comparison (`car`).
- **Rules** (chariot-intent, `behaviour/domains/park_domain.llp`): they see words, never numbers. Nothing moves before the person's yes; three corrections at most.

| Place, corridor 1.5 m | as a car | if it could turn on the spot | four arcs alone |
|---|---|---|---|
| bay 0.75 m, back first | 24 s, 1 change of direction | 24 s, 1 change | - |
| bay 0.75 m, nose first | 25 s, 2 changes | 22 s, none | - |
| gap 1.30 m long, sideways | no way | 24 s, 1 change | no way |
| gap 1.40 m | 24 s, 3 changes | 24 s, 1 change | no way |
| gap 1.60 m | 24 s, 2 changes | 23 s, 1 change | 76 s, 20 changes |

The chair is 1.01 m long and 0.64 m wide. With its own place off by 1 or 2 cm (80 runs, bays of 0.90 m, gaps of 1.40 and 1.60 m) it touched something once. In
the gap of 1.40 m it often ends up to 8 degrees askew: there is no room to straighten up. A gap should be 1.60 m.

With a car's measures, scaled down (4.5 m x 1.8 m, bends of 5 m, lane of 6 m): bays of 2.3 m back and nose first, a gap of 6.0 m sideways; 5.5 m no way.
Geometry only, not driven.

Made places, the chair's assumed motion and steering angle, nobody walking into it on the way.

    python3 park.py [table | noise | car]
    METISC=<metis-lang>/src/metisc python3 story.py [stories | finish]
