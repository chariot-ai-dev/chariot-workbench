#!/usr/bin/env bash
# build.sh [OUT]: the loop with plain g++. Where a product core is, its folder says: PLANNER, GUARD (chariot-motion), RULES (chariot-intent), GROUND, TRACKS
# (chariot-spatial), PERCEPTION (chariot-perception), CONTRACTS. Each must be named: a folder, or the word stand-in. A folder without the core ends the build.
set -euo pipefail
from=$PWD; cd "$(dirname "$0")"
: "${CONTRACTS:?the folder of chariot-contracts}"
out=${1:-build}; [[ $out == /* ]] || [ $# = 0 ] || out=$from/$out; mkdir -p "$out/o"
flags=(-std=c++17 "-O${O:-2}" -Wall -Wextra ${MORE:-} -I"$CONTRACTS/include" -I../chairsim/include -Isrc)
src=(src/*.cc); parts=""
named() {                                # NAME FOLDER HEADER: the folder, absolute; nothing for a stand-in
    [ "$2" = stand-in ] && return 0
    [ -n "$2" ] || { echo "build.sh: where is $1? Set ${1^^} to the folder of its repository, or to stand-in" >&2; return 1; }
    [ -f "$from/$2/$3" ] && { cd "$from/$2"; pwd; return 0; }
    [ -f "$2/$3" ] && [[ "$2" == /* ]] && { echo "$2"; return 0; }
    echo "build.sh: $1: no $3 in '$2' (seen from $from). No stand-in takes its place unasked" >&2; return 1
}
commit() {                               # what this folder is; a changed file in it is said, too
    if [ -f "$1/COMMIT" ]; then cat "$1/COMMIT"; else echo "$(git -C "$1" rev-parse --short HEAD)$([ -z "$(git -C "$1" status --porcelain -- "$2")" ] || echo +changed)"; fi
}
core() {                                 # NAME FOLDER HEADER SUBFOLDER: its sources are all .cc of the subfolder but tests and nodes
    local at f=() q c; at=$(named "$1" "$2" "$3") || exit 2
    [ -n "$at" ] || { parts+=" $1=stand-in"; echo "  $1: stand-in, as asked"; return 0; }
    while IFS= read -r q; do f+=("$q"); done < <(find "$at/$4" -maxdepth 2 -name '*.cc' ! -path '*test*' ! -path '*node*' ! -path '*bench*' ! -path '*tool*' ! -name '*main*')
    c=$(commit "$at" "$4"); flags+=(-I"$at"); src+=(${f[@]+"${f[@]}"}); parts+=" $1=$c"; echo "  $1: product $c"
}
core planner "${PLANNER:-}" planner/planner.hh planner
core guard "${GUARD:-}" guard/last_check.hh guard
core rules "${RULES:-}" chair/director.hh chair
core ground "${GROUND:-}" ground/ground_map.hh ground
core tracks "${TRACKS:-}" tracks/tracker.hh tracks
views=$(named perception "${PERCEPTION:-}" meteor/net_out.hh) || exit 2          # only the network's output format: without it there are no drawn views
[ -z "$views" ] || flags+=(-I"$views")
flags+=("-DLOOP_PARTS=\"${parts# }\"")
objs=()
for s in "${src[@]}"; do o="$out/o/$(echo "$s" | tr '/' '_').o"; echo "$s"$'\t'"$o"; done |
    xargs -P "${J:-4}" -d '\n' -I{} bash -c 'IFS=$'"'\t'"' read -r s o <<< "$1"; shift; g++ "$@" -c "$s" -o "$o"' _ {} "${flags[@]}"
for s in "${src[@]}"; do objs+=("$out/o/$(echo "$s" | tr '/' '_').o"); done
lib=(); for o in "${objs[@]}"; do [[ $o == *src_main.cc.o ]] || lib+=("$o"); done
g++ "${objs[@]}" ${LIBS:-} -o "$out/chair_loop"
for t in loop_test hall_check; do g++ "${flags[@]}" test/$t.cc "${lib[@]}" ${LIBS:-} -o "$out/$t"; done
echo "with:$parts" | tee "$out/WITH"
