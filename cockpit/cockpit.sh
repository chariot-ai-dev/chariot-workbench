#!/usr/bin/env bash
# The cockpit: drive the simulated chair by hand from a browser.
#   cockpit.sh start [TOWN] [server|local]    Town04 (default), Town02 or Town10HD
#   cockpit.sh open                           the address, with the code for driving in it
#   cockpit.sh restart [TOWN]                 stop and start; the code for driving and so the link stay the same
#   cockpit.sh status | stop
# Hosts, addresses and paths stand in cockpit.conf beside this file, or in $COCKPIT_CONF (not in git; see cockpit.conf.example).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); repos=$(dirname "$(dirname "$here")")
conf=${COCKPIT_CONF:-$here/cockpit.conf}; run=${conf%.conf}.running
[ -f "$conf" ] || { echo "no $conf: copy cockpit.conf.example and fill it in"; exit 1; }
. "$conf"
NAME=${NAME:-chariot-test-cockpit}; PORT=${PORT:-8470}
if [ "${1:-}" = restart ]; then
  was=$(cat "$run" 2>/dev/null || echo server)
  KEEP=1 "$0" stop || true
  KEEP=1 exec "$0" start "${2:-Town04}" "$was"
fi
cmd=${1:-}; town=${2:-Town04}; where=${3:-server}
if [ "$cmd" != start ]; then town=; where=$(cat "$run" 2>/dev/null || echo server); fi

on_server() {        # runs the script on standard input there, with our settings before it
  { for v in ROOT NAME PORT ADDRESS IMAGE GPU CPUS MEMORY CARLA CARLA_PY CARLA_LIBS PYTHON_HOME PYTHON VK_ICD LENS MORE KEEP town; do printf '%s=%q\n' "$v" "${!v:-}"; done; cat; } | ssh -o BatchMode=yes "$SERVER" 'bash -s'
}

case $town in ''|Town02|Town04|Town10HD) ;; Town10) town=Town10HD ;; *) echo "$town is not for the cockpit: Town02, Town04 or Town10HD. Town05 is the blind test town."; exit 1;; esac

case $cmd-$where in
start-server)
  ssh -o BatchMode=yes "$SERVER" "mkdir -p '$ROOT/src' '$ROOT/out' '$ROOT/home'"
  (cd "$repos" && rsync -aR --delete --exclude __pycache__ --exclude "*.conf" --exclude "*.running" --exclude .running chariot-hmi/cockpit chariot-hmi/surround chariot-workbench/cockpit \
     chariot-workbench/chairsim chariot-workbench/sumo/chairbench chariot-workbench/sumo/chair_assumptions.yaml chariot-intent/behaviour/world chariot-intent/behaviour/domains \
     chariot-vehicle/signals chariot/config/geometry "$SERVER:$ROOT/src/")
  if [ -n "${METISC:-}" ]; then rsync -a "$METISC" "$SERVER:$ROOT/src/metisc"; else ssh -o BatchMode=yes "$SERVER" "rm -f '$ROOT/src/metisc'"; fi
  if [ -n "${LENS:-}" ]; then rsync -a "$LENS" "$SERVER:$ROOT/src/lens.json"; else ssh -o BatchMode=yes "$SERVER" "rm -f '$ROOT/src/lens.json'"; fi
  on_server <<'S'
set -euo pipefail
docker ps -q --filter "name=^$NAME$" | grep -q . && { echo "already running: cockpit.sh stop first"; exit 1; }
rm -f "$ROOT/out/ui.sock"; [ -n "$KEEP" ] || rm -f "$ROOT/out/code"
docker run -d --rm --init --name "$NAME" --device "nvidia.com/gpu=$GPU" -e NVIDIA_DRIVER_CAPABILITIES=all --user "$(id -u):$(id -g)" --network none \
  --cpuset-cpus "$CPUS" --cpu-shares 512 --memory "${MEMORY:-24g}" --pids-limit 4096 -v "$CARLA:/carla:ro" -v "$CARLA_PY:/py:ro" -v "$CARLA_LIBS:/gfx:ro" \
  -v "$PYTHON_HOME:ro" -v "$VK_ICD:/nv.json:ro" -e VK_ICD_FILENAMES=/nv.json -v "$ROOT/src:/src:ro" -v "$ROOT/out:/out" -v "$ROOT/home:/chome" \
  -v /etc/localtime:/etc/localtime:ro -e HOME=/chome -e PYTHONPATH=/py -e PYTHONDONTWRITEBYTECODE=1 "$IMAGE" bash /src/chariot-workbench/cockpit/carla.sh "${town}_Opt" >/dev/null
docker exec "$NAME" g++ -std=c++20 -O3 -march=native -fPIC -shared -pthread /src/chariot-hmi/cockpit/egg.cc /src/chariot-hmi/surround/surround.cc -o /out/libegg.so
lens=${MORE:-}; [ -x "$ROOT/src/metisc" ] && lens="$lens --metisc /src/metisc"; [ -f "$ROOT/src/lens.json" ] && lens="$lens --lens /src/lens.json"; [ -n "$KEEP" ] && lens="$lens --keep-code"
docker exec -d "$NAME" bash -c "for i in \$(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/2000) 2>/dev/null && break; sleep 1; done; sleep 3
  exec $PYTHON -u /src/chariot-workbench/cockpit/sidecar.py --town $town --hmi /src/chariot-hmi/cockpit --intent /src/chariot-intent/behaviour \
  --geometry /src/chariot/config/geometry --egg /out/libegg.so --out /out --socket /out/ui.sock $lens >/out/sidecar.log 2>&1"
for i in $(seq 180); do
  [ -S "$ROOT/out/ui.sock" ] && curl -s --max-time 3 --unix-socket "$ROOT/out/ui.sock" http://localhost/state | grep -q '"speed"' && break
  docker ps -q --filter "name=^$NAME$" | grep -q . || { echo "the simulator ended:"; tail -3 "$ROOT/out/carla.log"; exit 1; }
  sleep 1
done
[ "$i" -lt 180 ] || { echo "it does not come up:"; tail -5 "$ROOT/out/sidecar.log"; exit 1; }
# the forwarder: on one address only, never on all
a=${ADDRESS:-$(tailscale ip -4 | head -1)}
[ -n "$a" ] || { echo "no address to listen on"; exit 1; }
for p in $(seq "$PORT" $((PORT + 9))); do
  setsid nohup python3 "$ROOT/src/chariot-hmi/cockpit/forward.py" "$a" "$p" "$ROOT/out/ui.sock" >"$ROOT/out/forward.log" 2>&1 </dev/null &
  f=$!
  sleep 1
  if grep -q listening "$ROOT/out/forward.log"; then echo "$f" >"$ROOT/out/forward.pid"; echo "$a:$p" >"$ROOT/out/address"; echo "$town runs. Now: cockpit.sh open"; exit 0; fi
done
echo "no free port from $PORT on"; exit 1
S
  echo server >"$run";;
open-server)
  on_server <<'S'
[ -S "$ROOT/out/ui.sock" ] && [ -f "$ROOT/out/address" ] || { echo "not running"; exit 1; }
echo "http://$(cat "$ROOT/out/address")/#$(cat "$ROOT/out/code")"
echo "(who only watches gets http://$(cat "$ROOT/out/address")/ )"
S
  ;;
status-server)
  on_server <<'S'
docker ps --filter "name=^$NAME$" --format '{{.Names}} {{.Status}}'
curl -s --max-time 3 --unix-socket "$ROOT/out/ui.sock" 'http://localhost/state?after=1000000000' || echo "no answer"; echo
S
  ;;
stop-server)
  on_server <<'S'
p=$(cat "$ROOT/out/forward.pid" 2>/dev/null || true)                      # only ours: the number alone could be another program's by now
if [ -n "$p" ] && tr '\0' ' ' <"/proc/$p/cmdline" 2>/dev/null | grep -qF "forward.py" && tr '\0' ' ' <"/proc/$p/cmdline" | grep -qF "$ROOT/out/ui.sock"; then kill "$p" && echo "forwarder ended"; fi
docker ps -q --filter "name=^$NAME$" | grep -q . && docker kill "$NAME" >/dev/null && echo "simulator ended"
rm -f "$ROOT/out/ui.sock" "$ROOT/out/forward.pid" "$ROOT/out/address"; [ -n "$KEEP" ] || rm -f "$ROOT/out/code"
S
  rm -f "$run";;
start-local)         # a CARLA that already runs on this machine, port 2000. UNTESTED
  mkdir -p "$LOCAL_OUT"
  g++ -std=c++20 -O3 -fPIC -shared -pthread "$repos/chariot-hmi/cockpit/egg.cc" "$repos/chariot-hmi/surround/surround.cc" -o "$LOCAL_OUT/libegg.so"
  PYTHONPATH=${LOCAL_CARLA_PY:-} setsid nohup "$LOCAL_PYTHON" -u "$here/sidecar.py" --town "$town" --hmi "$repos/chariot-hmi/cockpit" --intent "$repos/chariot-intent/behaviour" \
    --geometry "$repos/chariot/config/geometry" --egg "$LOCAL_OUT/libegg.so" --out "$LOCAL_OUT" --port "$PORT" ${METISC:+--metisc "$METISC"} ${LENS:+--lens "$LENS"} ${MORE:-} >"$LOCAL_OUT/sidecar.log" 2>&1 </dev/null &
  echo $! >"$LOCAL_OUT/sidecar.pid"; echo local >"$run"; echo "started, untested mode; messages in $LOCAL_OUT/sidecar.log";;
open-local) echo "http://127.0.0.1:$PORT/#$(cat "$LOCAL_OUT/code")";;
status-local) curl -s --max-time 3 "http://127.0.0.1:$PORT/state?after=1000000000" || echo "no answer";;
stop-local)
  p=$(cat "$LOCAL_OUT/sidecar.pid"); tr '\0' ' ' <"/proc/$p/cmdline" 2>/dev/null | grep -qF "$here/sidecar.py" && kill "$p" && echo ended
  rm -f "$run" "$LOCAL_OUT/code" "$LOCAL_OUT/sidecar.pid";;
*) sed -n '2,7s/^# \{0,1\}//p' "$0"; exit 2;;
esac
