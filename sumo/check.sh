#!/usr/bin/env bash
# check.sh: the chair's rules in SUMO, checked from a clean clone.
#
#   sumo/check.sh            everything below, in this order
#   sumo/check.sh deps       fetch the commits of sources.pin into $BENCH_DEPS, the Metis toolchain of chariot-intent, and SUMO by hash
#   sumo/check.sh tests      the bench's own tests; a skipped test is a failure
#   sumo/check.sh s1         S1 twice, with an identical record; its table beside chariot-intent's record is the committed one
#   sumo/check.sh late       the cars that come late; the known failures fail exactly as their cards say
#   sumo/check.sh second     the second car
#   sumo/check.sh fault      in a copy of the rules, the check of the cars before setting off is taken out: a card must fail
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

s1() {
  play S1 first
  play S1 second
  diff -r "$OUT/first/S1" "$OUT/second/S1"
  echo "S1 twice: identical, $(cat "$OUT/first/S1/decisions.jsonl" "$OUT/first/S1/motion.jsonl" | sha256sum | cut -c1-16)"
  "$PY" -m chairbench.planned S1 "$OUT/first/planned.jsonl"
  "$PY" -m chairbench.compare "$CHARIOT_INTENT/scenes/S1/golden/S1.record.jsonl" "planner, no SUMO=$OUT/first/planned.jsonl" \
    "SUMO=$OUT/first/S1/decisions.jsonl" >"$OUT/S1.table.md"
  diff S1.table.md "$OUT/S1.table.md"
  echo "S1's table: as committed"
}

late() { all_cases late-car late; }
second() { all_cases second-car second; }

fault() {
  local copy=$OUT/fault-rules rule='^  commit_signalled \[dyn\] : '
  rm -rf "$copy"
  mkdir -p "$copy"
  cp -r "$CHARIOT_INTENT/." "$copy"
  rm -rf "$copy/domains/build"
  sed -i "/$rule/s/ \* \\\$pairs_safe//" "$copy/domains/wc_domain.llp"
  if grep "$rule" "$copy/domains/wc_domain.llp" | grep -q pairs_safe || ! grep -q "$rule" "$copy/domains/wc_domain.llp"; then
    echo "check.sh: the fault was not planted" >&2
    exit 1
  fi
  local code=0
  CHARIOT_INTENT=$copy play second-car fault --case second-car-before || code=$?
  "$PY" - "$OUT/fault/second-car-before/result.json" <<'P'
import json, sys
r = json.load(open(sys.argv[1]))
print("the planted fault: %s, failed %s" % (r["status"], r["failed"]))
sys.exit(0 if r["status"] == "fail" and "entered_without_walk" in r["failed"] else 1)
P
  [ "$code" = 1 ]
}

case ${1:-all} in
  deps) deps ;;
  tests | s1 | late | second | fault) use_deps; "$1" ;;
  all) deps; use_deps; tests; s1; late; second; fault; echo "check.sh: all passed" ;;
  *) sed -n '2,14s/^# \{0,1\}//p' "$0"; exit 2 ;;
esac
