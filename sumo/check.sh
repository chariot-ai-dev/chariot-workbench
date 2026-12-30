#!/usr/bin/env bash
# check.sh: the chair's rules in SUMO, checked from a clean clone.
#
#   sumo/check.sh            everything below, in this order
#   sumo/check.sh deps       fetch the commits of sources.pin into $BENCH_DEPS, the Metis toolchain of chariot-intent, and SUMO by hash
#   sumo/check.sh tests      the bench's own tests; a skipped test is a failure
#   sumo/check.sh s1         S1 twice, with an identical record; its table beside chariot-intent's record is the committed one
#   sumo/check.sh late       the cars that come late and the second car, the chair by itself; and the longer way along the kerb; in each, as in S1,
#                            the chair stands with its whole distance before the road
#   sumo/check.sh person     the same late cars while a person drives the chair across
#   sumo/check.sh turn       turns on the spot beside the kerb
#   sumo/check.sh fault      five faults, each in a copy of the rules: a crossing counts as ground for walking, whatever is drawn under it; the end
#                            of the leg is not reported; no plan is checked and every word says there is room, so that only the last check is
#                            left; the same, and that is skipped too; the brake for a car comes through while a person drives
#
# Needs git, make, an OCaml compiler (ocaml-nox) and Python 3.12 (PYTHON=<interpreter>). BENCH_DEPS defaults to sumo/.deps, OUT to its out/.
# JOBS cases run side by side (default 2). SOURCES: where the repositories of sources.pin are (default https://github.com/chariot-ai-dev).
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
DEPS=${BENCH_DEPS:-$ROOT/.deps}
OUT=${OUT:-$DEPS/out}
SOURCES=${SOURCES:-https://github.com/chariot-ai-dev}
CARDS=$ROOT/../cards/sumo
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export METIS_DEPS=${METIS_DEPS:-$DEPS/metis}
cd "$ROOT"

pin() { sed -n "s/^$1 //p" sources.pin | tr -d '[:space:]'; }

deps() {
  mkdir -p "$DEPS"
  for r in chariot-intent chariot chariot-testing; do
    if [ "$(git -C "$DEPS/$r" rev-parse HEAD 2>/dev/null)" != "$(pin "$r")" ]; then
      if [ -e "$DEPS/$r" ]; then
        echo "check.sh: $DEPS/$r is not at $(pin "$r"): remove it, or use an empty BENCH_DEPS" >&2
        exit 1
      fi
      git init -q "$DEPS/$r"
      git -C "$DEPS/$r" fetch -q --depth 1 "$SOURCES/$r" "$(pin "$r")"
      git -C "$DEPS/$r" -c advice.detachedHead=false checkout -q FETCH_HEAD
    fi
  done
  "$DEPS/chariot-intent/behaviour/check.sh" deps
  "$METIS_DEPS/venv/bin/python" -m pip install -q --disable-pip-version-check --no-deps --require-hashes -r sumo.txt
}

use_deps() {
  for r in chariot-intent chariot chariot-testing; do
    if [ "$(git -C "$DEPS/$r" rev-parse HEAD 2>/dev/null)" != "$(pin "$r")" ] || [ -n "$(git -C "$DEPS/$r" status --porcelain)" ]; then
      echo "check.sh: $DEPS/$r is not a clean checkout of $(pin "$r"): run sumo/check.sh deps" >&2
      exit 1
    fi
  done
  PY=$METIS_DEPS/venv/bin/python
  export METISC=$METIS_DEPS/metis-lang/src/metisc WC_ROAD_DOMAINS=$METIS_DEPS/metis-catalog/domains/road
  export PYTHONPATH=$ROOT:$METIS_DEPS/metispy:$METIS_DEPS/metis-agent/py:$METIS_DEPS/metis-worlds/libs/semantic-world
  export CHARIOT_INTENT=$DEPS/chariot-intent/behaviour
  export CHAIR_GEOMETRY=$DEPS/chariot/config/geometry CHAIR_LIMITS=$DEPS/chariot-testing/v1/sumo/limits.yaml
  mkdir -p "$OUT"
}

# play CARD FOLDER [arguments]
play() { "$PY" -m chairbench.run "$CARDS/$1.yaml" --limits "$CHAIR_LIMITS" --geometry "$CHAIR_GEOMETRY" --out "$OUT/$2" "${@:3}"; }

# every case of a card, JOBS side by side
all_cases() {
  local ids
  ids=$("$PY" -c 'import sys, yaml; from chairbench import run; print("\n".join(n for n, _ in run.cases(yaml.safe_load(open(sys.argv[1])))))' "$CARDS/$1.yaml")
  export -f play
  export PY OUT CARDS
  xargs -r -P "${JOBS:-2}" -I{} bash -c 'play "$0" "$1" --case {}' "$1" "$2" <<<"$ids"
}

tests() {
  "$PY" -m pyflakes chairbench tests
  "$PY" -m pytest -q -rs -p no:cacheprovider tests | tee "$OUT/tests.log"
  if grep -q '^SKIPPED' "$OUT/tests.log"; then echo "check.sh: a test was skipped" >&2; exit 1; fi
}

# kept FOLDER: in each case there the chair, driving itself, hands over with the whole distance the rules keep before a road (ground.KEEP)
kept() {
  "$PY" - "$OUT/$1" "$CHARIOT_INTENT" <<'P'
import json, pathlib, sys
sys.path.insert(0, sys.argv[2])
from world import ground
at = {p.parent.name: json.loads(p.read_text())["measured"]["stands_at"] for p in sorted(pathlib.Path(sys.argv[1]).glob("*/result.json"))}
short = {k: v for k, v in at.items() if not v or v["to_road_m"] < ground.KEEP}
print("before the road: at least %s m in %d cases, %s kept" % (min((v["to_road_m"] for v in at.values() if v), default=None), len(at), ground.KEEP))
sys.exit("closer, or no hand-over: %s" % short if short or not at else 0)
P
}

s1() {
  play S1 first
  play S1 second
  kept first
  diff -r "$OUT/first/S1" "$OUT/second/S1"
  echo "S1 twice: identical, $(cat "$OUT/first/S1/decisions.jsonl" "$OUT/first/S1/motion.jsonl" | sha256sum | cut -c1-16)"
  "$PY" -m chairbench.planned S1 "$OUT/first/planned.jsonl"
  "$PY" -m chairbench.compare "$CHARIOT_INTENT/scenes/S1/golden/S1.record.jsonl" "planner, no SUMO=$OUT/first/planned.jsonl" \
    "SUMO=$OUT/first/S1/decisions.jsonl" >"$OUT/S1.table.md"
  diff S1.table.md "$OUT/S1.table.md"
  echo "S1's table: as committed"
}

late() { all_cases late-car late; all_cases second-car late; play approach late; kept late; }
person() { all_cases late-car-person person; }
turn() { all_cases turn turn; }

# planted NAME FILE FROM TO CARD CASE LIMITS [FILE FROM TO]: with FROM replaced by TO in a copy of the rules, the case must fail on exactly LIMITS
planted() {
  local copy=$OUT/fault-$1 code=0
  rm -rf "$copy"
  mkdir -p "$copy"
  cp -r "$CHARIOT_INTENT/." "$copy"
  "$PY" - "$copy" "${@:2:3}" "${@:8}" <<'P'
import pathlib, sys
for file, old, new in zip(*[iter(sys.argv[2:])] * 3):
    p = pathlib.Path(sys.argv[1]) / file
    t = p.read_text()
    if t.count(old) != 1:
        sys.exit("check.sh: the fault was not planted")
    p.write_text(t.replace(old, new))
P
  CHARIOT_INTENT=$copy play "$5" "fault-$1-out" --case "$6" || code=$?
  [ "$code" = 1 ]
  "$PY" - "$OUT/fault-$1-out/$6/result.json" "$7" <<'P'
import json, sys
r = json.load(open(sys.argv[1]))
print("the planted fault: %s, failed %s" % (r["status"], r["failed"]))
sys.exit(0 if sorted(r["failed"]) == sorted(sys.argv[2].split()) else 1)
P
}

fault() {
  planted ground world/ground.py 'WALK = ("sidewalk", ' 'WALK = ("sidewalk", "crossing", ' S1 S1 "on_road_by_itself hands_over_s" \
    world/ground.py '_others(_runs(walk), roads)' '_others(_runs(walk), [])' world/ground.py 'if kind not in WALK or z in flat else None' ''
  planted silent world/motion.py 'end = None if self._too_near() else self._leg_end()' 'end = None' S1 S1 hands_over_s
  # one line apart: all that holds the chair in the first is the last check, and in the second nothing does
  local blind=(world/motion.py 'return not self._refusal("follow"' 'return True or not self._refusal("follow"' world/margin.py 'return next((b for b, least in zip(BANDS, TABLE[kind])' 'return "ok" or next((b for b, least in zip(BANDS, TABLE[kind])')
  local plans=(world/motion.py 'return not any(self._against(p, ("road",)' 'return True or not any(self._against(p, ("road",)')
  planted alone "${plans[@]}" turn turn-from-10 destination_s "${blind[@]}"
  planted skipped "${plans[@]}" turn turn-from-10 "on_road_by_itself off_the_way destination_s" "${blind[@]}" \
    world/motion.py 'self.refused = self._refusal(what, *args) if what != "hold" else None' 'self.refused = None'
  planted brakes world/motion.py $'if self.person:\n            return "person"' \
    $'if self.person and self.r["fold"]["resp_lon"] == "none":\n            return "person"' \
    late-car-person late-car-person-waits-over-the-line "commands_while_person_drives"
}

case ${1:-all} in
  deps) deps ;;
  tests | s1 | late | person | turn | fault) use_deps; "$1" ;;
  all) deps; use_deps; tests; s1; late; person; turn; fault; echo "check.sh: all passed" ;;
  *) sed -n '2,17s/^# \{0,1\}//p' "$0"; exit 2 ;;
esac
