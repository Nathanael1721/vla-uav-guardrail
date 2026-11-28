#!/usr/bin/env bash
# AP_DDS migration stage 2 on SITL (ARCH-08; dev topology, NOT KPI-grade):
# the Safety Shield node reads all its vehicle state from, and sends all its
# commands to, ArduPilot's own DDS interface (sitl/ros2_shield_node.py
# --vehicle-io ap_dds) on the separate Copter-4.7.1 SITL build
# (sitl/ap_dds/setup_ap_dds.sh). No MAVROS node runs for the Shield. MAVROS 2
# stays the default and the KPI bridge (the grant: "For Year 1, MAVROS 2 is
# the canonical bridge. AP_DDS ... is treated as a Q3 optional migration, not
# a blocker"). Nothing on the KPI rail starts this script.
#
#   bash sitl/ap_dds/run_ap_dds_stage2.sh <case> <dest dir> [tag]
#
#   S2-00  the cross-check: S2-01's route with MAVROS 2 as a PASSIVE observer
#          on SITL's SERIAL2 (through mavlink-router), and
#          sitl/ap_dds/crosscheck_ap_dds.py comparing heading, position,
#          velocity, mode, armed and landed between /ap/* and /mavros/*
#          (crosscheck.json). The only case in which a MAVROS node runs; the
#          Shield still reads none of it.
#   S2-01  a route clear of the zones (--target=-30,30): the target reached,
#          the mission-end LAND through /shield/mode_request ->
#          ap_dds_adapter --forward-modes -> /ap/mode_switch(9).
#   S2-02  the default stub straight at nfz-square: X1 Brake, G3 Loiter held
#          in GUIDED over /ap/cmd_vel, G5 RTL through /ap/mode_switch(6),
#          RTL confirmed from /ap/status, landed from /ap/status.flying.
#   S2-03  the control arm (--shield off) into the zone the GCS uploaded:
#          ArduPilot's own GeoFence takes the aircraft (its fence action),
#          the Shield node records the takeover.
#
# Every case: a fresh SITL (EEPROM wiped) with its MAVLink endpoint on
# SERIAL2, mavlink-router (sitl/start_router.sh) with the GCS endpoint on
# 127.0.0.1:14560, the GCS step sitl/gcs_backstop.py setting the GeoFence
# over MAVLink before the Shield exists (the grant's "GCS-set AP GeoFence
# parameters"; AP_DDS has no fence upload), sitl/ap_dds_adapter_node.py
# --forward-modes (the one body -> NED crossing), the stub pilot on
# /ap/pose/filtered and the Shield node. The run folder is written on WSL's
# own disk (AP_DDS_STAGE2_ROOT, default ~/ap-dds-stage2: an append on the
# OneDrive drive can stall a tick past the hold's stream gap,
# docs/RUNBOOK-ap-dds.md) and copied to <dest dir> at the end, with the
# adapter log, gcs_backstop.json, the SITL's dataflash log (dataflash.BIN:
# MSG / MODE / ERR records, the mode-change reasons), the SITL / agent /
# router / node logs, stage2_post.json (the autopilot watched to the
# ground after the Shield node exits) and stage2_summary.json.
#
# Refuses to start beside another SITL (an arducopter process, or tcp:5760
# taken) or a running Shield node. Stops every process it started (each in
# its own session, killed as a group) on exit.
#
# Environment: AP_DDS_STAGE2_ROOT, PY (~/venv-ros/bin/python), BUNDLE
# (bundles/fase3-sim-demo-v0.1.4.tar.gz), MAX_S (150), SITL_HOME,
# AP_DDS_DIR / AP_DDS_WS (the 4.7.1 build), AP_DDS_DOMAIN_ID (42).
set -eo pipefail

CASE="${1:-}"
DEST="${2:-}"
if [ -z "$CASE" ] || [ -z "$DEST" ]; then
  echo "usage: bash sitl/ap_dds/run_ap_dds_stage2.sh S2-00|S2-01|S2-02|S2-03 <dest dir> [tag]"
  exit 64
fi
case "$CASE" in
  S2-00) SHIELD=on;  TARGET=(--target=-30,30); OBSERVER=1 ;;
  S2-01) SHIELD=on;  TARGET=(--target=-30,30); OBSERVER=0 ;;
  S2-02) SHIELD=on;  TARGET=();                OBSERVER=0 ;;
  S2-03) SHIELD=off; TARGET=();                OBSERVER=0 ;;
  *) echo "unknown case '$CASE' (S2-00, S2-01, S2-02, S2-03)"; exit 64 ;;
esac
TAG="${3:-ap_dds_stage2_$(echo "$CASE" | tr -d '-' | tr 'A-Z' 'a-z')}"

WT="$(cd "$(dirname "$0")/../.." && pwd)"
ROOT_OUT="${AP_DDS_STAGE2_ROOT:-$HOME/ap-dds-stage2}"
OUT="$ROOT_OUT/$TAG"
PY="${PY:-$HOME/venv-ros/bin/python}"
BUNDLE="${BUNDLE:-bundles/fase3-sim-demo-v0.1.4.tar.gz}"
MAX_S="${MAX_S:-150}"
GCS_PORT=14560
MAVROS_PORT=14555
export AP_DDS_REF=Copter-4.7.1
export AP_DDS_DIR="${AP_DDS_DIR:-$HOME/ardupilot-dds-471}"
export AP_DDS_WS="${AP_DDS_WS:-$HOME/ap_dds_ws_471}"
export AP_DDS_DOMAIN_ID="${AP_DDS_DOMAIN_ID:-42}"
export AP_DDS_RUN_DIR="$ROOT_OUT/sitl-$TAG"
export DDS_UDP_PORT="${DDS_UDP_PORT:-2019}"

# ---- never beside another simulator or flight -------------------------------
if pgrep -x arducopter > /dev/null 2>&1; then
  echo "REFUSED: an arducopter SITL is running ($(pgrep -a -x arducopter | head -1))"
  exit 2
fi
if ss -ltn 2>/dev/null | grep -q ':5760 '; then
  echo "REFUSED: tcp:5760 is taken (another SITL?)"
  exit 2
fi
if pgrep -f 'ros2_shield_node.py' > /dev/null 2>&1; then
  echo "REFUSED: a Shield node is running"
  exit 2
fi
cd "$WT"
[ -f "$BUNDLE" ] || { echo "REFUSED: no signed bundle at $BUNDLE"; exit 2; }

mkdir -p "$ROOT_OUT"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
for d in "$OUT" "$AP_DDS_RUN_DIR"; do
  if [ -e "$d" ]; then
    mkdir -p "$ROOT_OUT/_previous"
    mv "$d" "$ROOT_OUT/_previous/$(basename "$d")-$STAMP"
  fi
done
mkdir -p "$OUT" "$AP_DDS_RUN_DIR"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1090
source "$AP_DDS_WS/install/setup.bash"
export ROS_DOMAIN_ID="$AP_DDS_DOMAIN_ID" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONUNBUFFERED=1

PIDS=()
start_bg() {      # name log cmd...: in its own session, so it is stopped as a group
  local name="$1" log="$2"
  shift 2
  setsid "$@" > "$log" 2>&1 < /dev/null &
  PIDS+=("$!")
  echo "$name $!" >> "$OUT/stage2_pids.txt"
  echo "[stage2] $name pid $!"
}
stop_one() {
  kill -TERM -- "-$1" 2> /dev/null || kill -TERM "$1" 2> /dev/null || true
}
cleanup() {
  local i
  for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do stop_one "${PIDS[$i]}"; done
  sleep 3
  for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
    kill -KILL -- "-${PIDS[$i]}" 2> /dev/null || true
  done
}
trap cleanup EXIT

echo "[stage2] $CASE -> $OUT (copied to $DEST)"
START_WALL="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

# ---- 1. SITL (Copter-4.7.1 + AP_DDS, MAVLink on SERIAL2) ---------------------
start_bg sitl "$OUT/sitl.log" env AP_DDS_MAVROS=1 bash "$WT/sitl/ap_dds/start_ap_dds_sitl.sh"
for _ in $(seq 1 60); do
  [ -s "$AP_DDS_RUN_DIR/agent.pid" ] && [ -s "$AP_DDS_RUN_DIR/ardupilot_version" ] && break
  sleep 1
done
AGENT_PID="$(cat "$AP_DDS_RUN_DIR/agent.pid" 2> /dev/null || true)"
BANNER="$(cat "$AP_DDS_RUN_DIR/ardupilot_version" 2> /dev/null || true)"
STATUS_OK=0
for _ in $(seq 1 30); do
  if timeout 5 ros2 topic echo --once /ap/status ardupilot_msgs/msg/Status > /dev/null 2>&1; then
    STATUS_OK=1
    break
  fi
  sleep 1
done
if [ "$STATUS_OK" != "1" ]; then
  echo "[stage2] REFUSED: no /ap/status from the AP_DDS SITL (see $OUT/sitl.log)"
  exit 2
fi
ros2 topic list -t > "$OUT/ap_topics_471.txt" 2>&1 || true
ros2 service list -t > "$OUT/ap_services_471.txt" 2>&1 || true
echo "[stage2] autopilot $BANNER, agent pid $AGENT_PID, /ap/status up"

# ---- 2. mavlink-router: SERIAL2 -> GCS endpoint (and MAVROS's, S2-00) ------
rm -f "$HOME/sitl-run/router.kind"
start_bg router "$OUT/router.log" env GCS_HOST=127.0.0.1 GCS_UDP_PORT="$GCS_PORT" \
  MAVROS_UDP_PORT="$MAVROS_PORT" bash "$WT/sitl/start_router.sh"
sleep 3
ROUTER_KIND="$(cat "$HOME/sitl-run/router.kind" 2> /dev/null || echo unknown)"

# ---- 3. the GCS sets the GeoFence over MAVLink, before the Shield exists ----
GCS_RC=0
"$PY" "$WT/sitl/gcs_backstop.py" --bundle "$BUNDLE" --link "udpin:127.0.0.1:$GCS_PORT" \
  --router-endpoint "$ROUTER_KIND, GCS endpoint (mission_planner) -> 127.0.0.1:$GCS_PORT" \
  --out "$OUT" > "$OUT/gcs.log" 2>&1 || GCS_RC=$?
sed 's/^/[gcs] /' "$OUT/gcs.log" | tail -5
if [ "$GCS_RC" -ne 0 ]; then
  echo "[stage2] REFUSED (gcs exit $GCS_RC): the GCS could not set and read back the GeoFence"
  exit 2
fi

# ---- 4. S2-00 only: MAVROS 2 as a passive observer, and the cross-check ----
if [ "$OBSERVER" = "1" ]; then
  start_bg mavros "$OUT/mavros.log" ros2 run mavros mavros_node --ros-args \
    -p fcu_url:="udp://:$MAVROS_PORT@"
  sleep 8
  start_bg crosscheck "$OUT/crosscheck.log" "$PY" "$WT/sitl/ap_dds/crosscheck_ap_dds.py" \
    --out "$OUT" --max-s "$((MAX_S + 400))"
fi

# ---- 5. the AP_DDS adapter (setpoints, mode requests) and the stub pilot ----
start_bg adapter "$OUT/adapter.log" "$PY" "$WT/sitl/ap_dds_adapter_node.py" \
  --forward-modes --out "$OUT"
start_bg stub "$OUT/stub.log" "$PY" "$WT/sitl/ros2_vla_stub_node.py" \
  --pose-topic /ap/pose/filtered --bundle "$BUNDLE" "${TARGET[@]}"
sleep 4

# ---- 6. the Shield node on --vehicle-io ap_dds ------------------------------
SHIELD_RC=0
timeout "$((MAX_S + 420))" env ARDUPILOT_VERSION="$BANNER" AP_DDS_AGENT_PID="$AGENT_PID" \
  "$PY" "$WT/sitl/ros2_shield_node.py" --vehicle-io ap_dds --shield "$SHIELD" \
  --bundle "$BUNDLE" "${TARGET[@]}" --tag "$TAG" --out-root "$ROOT_OUT" --max-s "$MAX_S" \
  > "$OUT/shield.log" 2>&1 || SHIELD_RC=$?
echo "[stage2] Shield node exit $SHIELD_RC"
tail -4 "$OUT/shield.log" | sed 's/^/[shield] /'

# ---- 7. the autopilot watched to the ground (its own /ap/status) -----------
"$PY" - "$OUT/stage2_post.json" 120 <<'PYEOF' || true
import json, sys, time
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ardupilot_msgs.msg import Status
sys.path.insert(0, "sitl")
import ap_dds_vehicle as APV
out, wait_s = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node("ap_dds_stage2_post")
seen = {"last": None, "modes": []}
def cb(msg):
    f = APV.status_fields(msg)
    seen["last"] = f
    if not seen["modes"] or seen["modes"][-1] != f["mode"]:
        seen["modes"].append(f["mode"])
node.create_subscription(Status, APV.TOPIC_STATUS, cb, QoSProfile(
    depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
t0 = time.monotonic()
while time.monotonic() - t0 < wait_s:
    rclpy.spin_once(node, timeout_sec=0.2)
    f = seen["last"]
    if f is not None and f["landed"] and not f["armed"]:
        break
f = seen["last"] or {}
rec = {"watched_s": round(time.monotonic() - t0, 1), "landed": f.get("landed"),
       "disarmed": None if not f else not f.get("armed"), "mode": f.get("mode"),
       "modes_after_shield_exit": seen["modes"], "failsafe": f.get("failsafe_names"),
       "source": "/ap/status after the Shield node exited"}
json.dump(rec, open(out, "w"), indent=2)
print(json.dumps(rec))
node.destroy_node()
rclpy.shutdown()
PYEOF

# ---- 8. stop everything this script started, then collect -------------------
if [ "$OBSERVER" = "1" ]; then
  # MAVROS's armed flag rides the 1 Hz HEARTBEAT: let the observer see the
  # disarm before the cross-check stops (S2-00 shakedown, 28 Nov).
  sleep 6
fi
cleanup
PIDS=()
trap - EXIT
LOG="$(ls -t "$AP_DDS_RUN_DIR"/logs/*.BIN 2> /dev/null | head -1 || true)"
[ -n "$LOG" ] && cp "$LOG" "$OUT/dataflash.BIN" && echo "$(basename "$LOG")" > "$OUT/dataflash_source.txt"
cp "$AP_DDS_RUN_DIR/agent.log" "$OUT/agent.log" 2> /dev/null || true
cp "$AP_DDS_RUN_DIR/ardupilot_version" "$OUT/ardupilot_version" 2> /dev/null || true
"$PY" - "$OUT/stage2_run.json" <<PYEOF
import json, sys
json.dump({"case": "$CASE", "tag": "$TAG", "shield": "$SHIELD",
           "target": "${TARGET[*]}" or None, "bundle": "$BUNDLE", "max_s": $MAX_S,
           "started_utc": "$START_WALL", "autopilot": "$BANNER",
           "ap_dds_dir": "$AP_DDS_DIR".replace("$HOME", "<user>"),
           "router": "$ROUTER_KIND", "gcs_exit": $GCS_RC, "shield_exit": $SHIELD_RC,
           "mavros_observer": $OBSERVER == 1, "ros_domain_id": $AP_DDS_DOMAIN_ID,
           "written_on": "$ROOT_OUT".replace("$HOME", "<user>"),
           "dataflash_log": "$(basename "${LOG:-none}")"},
          open(sys.argv[1], "w"), indent=2)
PYEOF
"$PY" "$WT/sitl/ap_dds/stage2_summary.py" "$OUT" > /dev/null || true
for p in arducopter micro_ros_agent mavlink-routerd mavros_node; do
  if pgrep -f "$p" > /dev/null 2>&1; then
    echo "[stage2] WARNING: a $p process is still up: $(pgrep -a -f "$p" | head -2)"
  fi
done
mkdir -p "$DEST"
cp -r "$OUT" "$DEST/"
echo "[stage2] copied -> $DEST/$TAG"
cat "$OUT/stage2_summary.json" 2> /dev/null || true
echo "[stage2] track video (Windows side): python tools/render_track_video.py --demo-out <dest> --tag $TAG"
exit "$SHIELD_RC"
