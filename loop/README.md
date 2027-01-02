# loop

The chair's whole chain joined in one program on a simulated clock: drawn world, map and tracks, rules, planner, follower, last check, chair. The product's
C++ cores are linked as they are, without Theia. **A simulation: nothing here is evidence about the real chair.** Its walkers, its chair and its views are models.

| File | |
|---|---|
| `src/loop.cc` | the clock (10 ms), who speaks when, the delay of every stage, the person who says where to, the measures |
| `src/stages.hh` | the interfaces of the stages, and which version of each a run takes |
| `src/product.cc`, `src/sight.cc` | the product's cores behind them; `sight.cc` draws the network's views for the ground map and the tracks |
| `src/errors.hh` | how wrong those views are: `errors=none`, `raw`, `repaired` (expected after the decoder is mended). The figures in the source are INVENTED; measured ones belong to a network and lie beside it: `figures=FILE` |
| `src/standins.cc` | **stand-ins** of rules, planner, follower, last check: simple, to compare with and to fill gaps |
| `src/hall.cc` | the walkers of `crowd/hall.py`, step by step the same (`tools/hall_check.py`); other dice, so single runs are not the same. Without walls they repeat every 20 m to the sides; `across8 busy8 mixed8` are the first version, 8 m as in `hall.py`, where somebody who left on one side came back 4 m away on the other, in plain view |
| `src/drawn.cc` | sidewalk, road across, narrow place, corner, three parking places |
| `src/watch.cc` | what must hold on every tick, by code of its own and from the drawn truth |

```sh
CONTRACTS=... PLANNER=... GUARD=... RULES=... GROUND=... TRACKS=... PERCEPTION=... ./build.sh     # folders of the repositories, or the word stand-in: each must be named
build/loop_test && tools/hall_check.py build/hall_check
build/chair_loop run world=busy density=.2 seed=3 rec=run.txt
build/chair_loop replay world=busy density=.2 seed=3
build/chair_loop score out.jsonl jobs=4 && tools/show.py out.jsonl            # the fixed table, 148 runs; old=before.jsonl: against the version before, run by run
build/chair_loop seen out.jsonl jobs=4 errors=repaired      # map and tracks from drawn views with drawn errors
build/chair_loop table out.jsonl densities=.1,.2,.3 seeds=8 jobs=4 && tools/show.py out.jsonl [by=world]
```

Every row, the last line of every record and the head of every table name what stood behind each part: a product's commit (`+changed`: with edits), `STAND-IN`, or the truth.

**Invariants:** `ground` the outline is on a road, a kerb or unknown ground; `thing` it is in a thing; `touch` a person is touched and the chair's own motion, turning too, leads
there (1 cm/s is enough); `permit` it goes on without a fresh permission; `speed` over the limit; `no_stop` braking now, along the same bend, it would leave the way; `no_stop_plan` the plan
says no way to stop.

**Whose touch** (`touches`: time, person, v, w, m/s towards the other just before it by the chair and by the person, m pushed on while it lasted): the chair's (`hits`) when it did
not stand, whoever came, for it had not braked in time; `walked` only when it stood (under 2 cm/s and 0.02 rad/s). Nearer than `person_stop`, a tick in which both close the gap
counts for both (`own`, `theirs`).

**A line of the record** (every 20 ms): time, x y heading v w | command reason limit generation fresh | plan's result, points, its word | asked v w | check's result, reason, place |
m to the nearest person, then every 100 ms the people near as id:x,y.

**Where it stands** (`stands`): the first stage of the chain, from the rules on, that wants no motion, with its own word; `starts`: none does, the chair has not moved yet.
To find the stage that costs most, replace one at a time by a stand-in, or by `open` (rules, check).

The chair gives itself back after 5 s of standing; here its person says "go on" a second later, and it is counted (`handed`), as in `crowd/real.py`.
While it parks, the last check takes the chair's own shape here instead of the owner's driving box (`tight_parking`): a proposal, not agreed, and off in the product.
The planner's stopwatch is held still: its time in a run is the setting `plan_ms`, not this machine's load, or no run could be repeated.
