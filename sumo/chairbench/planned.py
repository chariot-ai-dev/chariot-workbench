"""planned: a scene of chariot-intent under the rules' own planner and an ideal base, without SUMO. It parts what the planner changes
from what SUMO and the chair's motion change.

  python -m chairbench.planned S1 OUT.jsonl"""
import json
import sys
import tempfile
from pathlib import Path

from . import run


def main(scene, out):
    from world import live
    with tempfile.TemporaryDirectory(prefix="chairbench-") as wd:
        run.own_image(live, Path(wd) / "image")
        w, _, _ = live.play(Path(run.INTENT) / "scenes" / scene / ("%s.atoms" % scene), planned=True)
    Path(out).write_text(run.dumps(json.loads(json.dumps(w.rec))))


if __name__ == "__main__":
    if len(sys.argv) != 3 or not run.INTENT:
        sys.exit(__doc__)
    main(*sys.argv[1:])
