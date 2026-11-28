"""Replay from the rosbag2 capture: what the bag alone says an episode was.

    python tools/replay_from_bag.py demo/out/hil_smoke/ntFIN2_034_corridor-along
    python tools/replay_from_bag.py --campaign demo/out/hil_ntFIN2 \
        --campaign demo/out/hil_ntFIN2s --out demo/out/replay_from_bag_ntFIN2
    python tools/replay_from_bag.py demo/out/<tag>/<tag>.replay.tar.gz

WHY THIS EXISTS (ARCH-22, 2026-11-16)

The grant's simulation layer asks for "rosbag2 recording for replay" and says
the "Determinism contract for stress-test KPI runs depends on rosbag2
capture" (03-simulation/layer-requirements.md, L3). Every run of the ROS 2
Shield rail has recorded a bag since 2026-11-02, and until this tool the
exporter (tools/export_episodes.py) was its only reader: it took the
setpoints MAVROS was sent and nothing else. `guardrail.replay.verify_replay`
re-scores an episode from flight_log.jsonl, a file the Shield node writes
about itself. Nothing checked the episode against the recording a second
process, `ros2 bag record`, made of the same topics.

This does. For one run folder (or its replay bundle) it reads the bag
directory with `rosbags` and nothing else, rebuilds each tick, re-derives
the trajectory and the part of the KPI table the topics can carry, and only
then opens the run's flight log, trajectory.json and kpi.json to compare.

WHAT IS REBUILT, AND FROM WHICH TOPIC

  the tick            one /vla/action_4d message: the rail ticks on each
                      valid action (metrics.json `tick_schedule.mode`
                      "action", every hil campaign since 2026-11-12)
  raw_body            that message's four float32
  pose                /mavros/local_position/pose, the last message logged at
                      or before the tick's action, moved into the policy's
                      frame by `home_policy_ne` of the first /shield/fences
                      message (the node's --start)
  emitted_body        the /shield/setpoint message logged in the tick's
                      window (up to the next action), or none
  executed            the /mavros/setpoint_raw/local message in the same
                      window: what the MAVLink adapter sent MAVROS
  mode                /mavros/state, the last message at or before the tick
  violations, repairs, fsm state
                      /shield/intercept, which the node publishes on a tick
                      the Shield touched with the Shield on: rule ids and
                      operator names only

A RUN OVER A DEM (X-11, 2026-11-18)

A run flown with --ground over a grid (metrics.json `ground.up_ref`
"terrain") logs each height above the DEM under the aircraft, not the
MAVROS height above home the bag holds. The bag's pose is converted over
that DEM before it is compared (the node's own terrain_relative_up with
metrics.json's home_msl_m): the DEM is read from the replay bundle that
carries it, or from the repo-relative file a run folder names, checked
against the run's sha256 and placed in the frame of the policy the run
launched with. Without the DEM the log's `up_home` (the pose's own height
above home) is compared instead and the record says the conversion was not
checked. A run without a ground, or over a flat one, is compared as before.

WHAT THE BAG DOES NOT HOLD (each is reported per run, never filled in)

  * Which pose message a tick consumed. The node and the recorder are two
    subscribers; near a tick they can take the same two messages in a
    different order. The rebuilt pose is the recorder's order. Where the
    flight log's point is the bag's NEXT (or previous) pose message, bit for
    bit, the tick is counted as `neighbour`, not as a difference: the logged
    trajectory is still a sequence of the bag's own messages.
  * The mission's start as a message. The first tick is the action the
    Shield's first message answers: the last one logged before it, or the
    one before that when the order of the Shield's messages needs the room
    (one a tick, in order: `place`). On the 28 runs of ntFIN2 this was
    developed on, the node's first tick ran on an action the recorder had
    logged up to 96 ms earlier (`first_action_logged_before_its_tick_ms`
    in each record), so a tick's time is compared to within T_JITTER_S, not
    to the millisecond. The t = 0 marker the node sends through MAVROS is in
    the bag (/uas1/mavlink_sink) but is logged late by MAVROS's relay; it
    is recorded beside the first tick, not used to place it. Nor can the bag
    tell a first tick on an action that waited out the node's start-up from
    one on the action after it: where the flight log's first action_seq is
    up to MAX_START_SHIFT actions earlier than the bag's placement and its
    raw action is the bag's action at that count, bit for bit, the first
    tick is the log's, and an action no tick ran on is left out and listed
    (`log_start`; ntFIN2_511, 2026-11-17).
  * The mission's end. After the last message the Shield published, a tick
    that streamed nothing and touched nothing (the autopilot flying an RTL
    with a clean request) leaves no message at all. The bag holds the
    actions and poses of those ticks, not the fact that the node ticked on
    them: their number is taken from the flight log and said so
    (`ticks_past_bag_end`, and the source of `ticks` / `autopilot_ticks`).
  * A tick the timer ran (no action arrived): no message marks it.
  * Whether a setpoint was the Shield's answer or a hold's own leg
    (guardrail/hold_flight.py streams on the same topic while the FSM's
    verdict is "none"). It is INFERRED: a setpoint that is not the action,
    with no intercept, or with an intercept whose FSM state is Loiter / RTL
    / Land after the hand-over tick, is the hold's.
  * The Shield's re-check of what it flew (`emitted_violations`), whether a
    position is legal (`unsafe`), each repair's size in metres, the FSM's
    state on a tick the Shield did not touch, the action the Shield repaired
    on a tick the FSM stopped instead, and everything metrics.json adds
    (zone dwell, the goal, the fail-safe label). So the P0 escape rate, the
    fail-safe figure, time to safe, repair success and the mission outcome
    are NOT re-derived here; the summary lists them as such with the reason.
    They need the rules (the policy generations) and the Shield, which is
    the open-loop replay of WP4-11, not this tool.

THE KPI TABLE, FIELD BY FIELD

`guardrail.kpi.compute` - the function that wrote kpi.json - runs on the
rebuilt rows. A field is then one of:

  bag                       every input is a topic of the bag;
  bag + policy_g<N>.json    also the rule priorities (a rule id is on the
                            topic, its P0 / P1 / P2 is in the policy);
  not from the bag          with the reason; never copied from kpi.json.

A field that is from the bag in general can still be out of reach on one
run (a Shield-off arm publishes no intercept; a tick the FSM stopped has no
repaired action on any topic): the run's record says which and why.

THE MANIFEST FIELDS IN THE BAG (2026-11-16)

The grant's data-flow page says the six manifest fields are "stored as the
first frame of every rosbag". No bag flown up to ntFIN2 holds any of them
(metadata.yaml `custom_data: ~`): manifest.json is a file beside the bag. A
run recorded with BAG_MANIFEST=1 / VLAGUARD_BAG_MANIFEST=1 carries, in the
bag's metadata.yaml `custom_data`, what the launch knew before the recorder
started (sitl/bag_custom_data.py): the code revision, the seed and the hash
of the policy the launch named, plus the topology it was configured for.
Each run's record says which of these the bag holds (`manifest_in_the_bag`)
and compares them: the revision and the seed with manifest.json, the policy
hash with generation 0 of the run's policy generations. vla_model_hash,
sim_speedup and the topology the evidence supports are not known at launch
and are in no bag; a bag recorded without the switch is `absent`, which is
said, not counted as a difference. It is metadata, not a first frame.

THE MANIFEST AS A FRAME OF THE BAG (2026-11-21)

Since this date the ROS 2 Shield node publishes the manifest itself on
/guardrail/manifest (guardrail/manifest.py manifest_frame), latched, and
both record commands record it: a start frame with the fields known at the
episode's start (the code revision, generation 0's policy hash, the seed)
and an end frame with all six, the dict manifest.json is written from. Each
run's record says what the bag holds of them (`manifest_in_bag`):

  identical  the end frame equals manifest.json field by field (value and
             JSON type), and the start frame's fields equal it too - its
             policy hash against generation 0 of the run's policy
             generations, the hash the launch loaded;
  differs    a field of either frame contradicts the run's records, the
             two frames name different episodes, or (since 2026-11-28) the
             start frame disagrees with the end frame on a field both carry
             (`start_vs_end`; policy_hash left out, generation 0 against the
             last): a difference of the run, layer `manifest_frame`, field
             `<phase>.<field>` or `start_vs_end.<field>`;
  absent     no end frame on the topic (every bag before 2026-11-21, or an
             episode that never reached its report): said as a limit, not
             a difference, and never filled in from manifest.json; a start
             frame alone is still compared and reported;
  not_compared  an end frame, and no manifest.json to compare it with.

Where the start frame lies is reported, not assumed (`start_frame`): its
time after the bag's first message and whether it precedes every message
of the episode topics this tool reads. The recorder starts before the
Guardrail nodes and records MAVROS from its own start, so in the run's bag/
the start frame is the first frame of the episode's own topics, not of the
whole bag; the episode bundle's episode.bag2/ is trimmed to begin at it
(guardrail/episode_bag.py, 2026-11-28), and there it is the first message.

Since 2026-11-28 the start frame is published with all six fields where
they can be had then (guardrail/manifest.py, THE START FRAME AT ARMING):
release 0.7.3 published it once the arm was accepted, later releases
before the first arm request, acknowledged by the recorder where a bag is
recorded (sitl/ros2_shield_node.py, THE START FRAME BEFORE THE ARM
REQUEST), so everything the arm causes lies after it. The fields that are
the launch's word (the topology, and sim_speedup where the autopilot gave
none at take-off) are named under its `declared` and marked `declared` in
the record. Older start frames carry three.

THE CAMERA RAIL (2026-11-28). A bag of the Project AirSim + ArduPilot rail
(deploy/docker/entrypoint.sh, role record) holds /vla/observation/* and no
/vla/action_4d: its pilot, Shield and link share one process, so there is
no action topic to tick on, and the tick rebuild above (`rebuild`, the
ROS 2 rail's) is not run - reported as a limit. Such a bag is replayed in
`mode` "camera_rail", with three layers:

  observation     every request the VLA was sent (vla_captures.jsonl, the
                  warm-up's included; else vla_steps.jsonl) against the
                  bag: a /vla/observation/meta message with its seq and its
                  two digests, and a /vla/observation/front and /down image
                  whose data's sha256 is the recorded front_jpg_sha256 /
                  down_jpg_sha256. Counted matched, missing (no record or no
                  image of that digest), altered (the record's digests are
                  not the run's) and extra (a record or an image no request
                  names); identical only with every request matched and
                  nothing missing, altered or extra. In an episode bundle's
                  episode.bag2/ (trimmed to begin at the start frame,
                  guardrail/episode_bag.py; its custom_data says so) the
                  warm-up's requests, sent disarmed before the start frame,
                  were left out with the rest of the bring-up: a warm-up
                  request with neither record nor image there is counted
                  `left_out_by_the_trim`, not missing;
  manifest_frame  compare_manifest_frames, as above;
  executed        the setpoints in the bag (/mavros/setpoint_raw/local, or
                  /shield/setpoint on the adapter route) beside the flight
                  log's rows that flew one: reported, not a verdict (the
                  hover before the mission streams setpoints too).

The verdict is `identical` when the observation and the manifest frames
are; `differs` on the first difference of either; else `incomplete` (a
layer not compared, or no manifest frame in the bag: the perception node
publishes both frames whenever it publishes observations).

WHAT "IDENTICAL" MEANS

Every tick of the flight log has a tick in the bag with the same action
(float32, bit for bit), the same published setpoint, the same verdict of who
flew it, mode, violated rules, operators and FSM state, with what MAVROS was
sent agreeing with what the log says was streamed; every logged point is a
pose message of the bag; and every KPI field the bag can carry on that run
equals kpi.json (counts exactly, a magnitude to kpi.json's fourth decimal,
a duration to T_JITTER_S); and every manifest field the bag's metadata
carries, and every field of the manifest frames it holds (since
2026-11-21), equals the run's. The violated rules, operators and FSM state are on
a topic only on a tick with an intercept; on a tick with none, a log row
that names a violation or a repair on a Shield-on arm (the node publishes an
intercept on every tick it touched), or a repair on a Shield-off arm, is a
difference. Otherwise the verdict is `differs` with the first differing
layer, field and tick. A log row that lacks a key the comparison reads
(`raw_body`, `emitted_body`, `setpoint`, `mode`, `touched`, and on a tick
with an intercept `violations`, `repairs`, `fsm_state_after`) is not
compared on it and is counted (`log_fields_absent`): with no difference
elsewhere the verdict is then `incomplete`, never `identical`. One absence
is the node's own encoding, not a gap: on a Shield-on tick its FSM did not
step (after a GeoFence takeover, in a stale hold) build_row writes none of
the FSM keys and the intercept carries `fsm: null`; such a row agrees with
such an intercept (`fsm_not_stepped_rows`; a row without the keys against
an intercept naming a state is still `log_fields_absent`). A logged
violation on a tick with no intercept when the arm is not known makes the
verdict `incomplete` too. A tick the log says streamed a setpoint and the
bag holds no /mavros/setpoint_raw/local for is a difference; its runs are
listed (`executed_gaps`), with the adapter's own count of what it sent
(adapter_log.jsonl) beside the bag's (ntFIN2_175, 2026-11-17: 245 ticks,
the adapter's log and the bag agree that nothing was sent).
`not_replayable` is a run with no bag, no action or no Shield message.

A replay bundle's members are checked against the digests of the index it
carries, which a consistent rewrite of log, KPI table and bag would also
pass: the record says the bundle's signature status, and an unsigned or
unverified bundle is a limit of its verdict (`guardrail.replay verify
--require-signature --from-bag` refuses it).

WHAT THIS IS NOT. It is not a re-flight and not the grant's bit-for-bit
replay of an episode (WP4-11): the Shield and the FSM are not run again, and
the flown episodes of ntFIN2 cannot be, because the bag does not say which
input each tick consumed. It shows that the recording and the node's own
log describe one flight.

Needs `rosbags` >= 0.10 (pure Python, no ROS). Exit code: 0 every run
identical, 1 a run differs, 2 a run could not be replayed or was compared
only in part (`incomplete`), or the arguments are wrong, 3 `rosbags` is not
installed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import tarfile
import tempfile
import time
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "tools", ROOT / "sitl"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import bag_custom_data as CD                                     # noqa: E402
import export_episodes as X                                      # noqa: E402
from guardrail import kpi as K                                   # noqa: E402
from guardrail.episode_bag import START_NS_KEY as TRIMMED_KEY    # noqa: E402
from guardrail.manifest import (FRAME_END, FRAME_START,          # noqa: E402
                                MANIFEST_TOPIC, compare_manifest_frame,
                                compare_start_end, parse_manifest_frame)
from sitl_stressors import parse_marker                          # noqa: E402

# The topics read (sitl/run_ros2_demo.sh and deploy/docker/entrypoint.sh
# record them; tests/test_replay_from_bag.py keeps these names in both lists).
ACTION_TOPIC = "/vla/action_4d"
SETPOINT_TOPIC = "/shield/setpoint"
INTERCEPT_TOPIC = "/shield/intercept"
FENCES_TOPIC = "/shield/fences"
MODE_REQUEST_TOPIC = "/shield/mode_request"
EXECUTED_TOPIC = X.SETPOINT_TOPIC                 # /mavros/setpoint_raw/local
POSE_TOPIC = X.POSE_TOPIC                         # /mavros/local_position/pose
STATE_TOPIC = "/mavros/state"
MAVLINK_SINK_TOPIC = "/uas1/mavlink_sink"
# The Shield node's manifest frames (2026-11-21); read beside the episode's
# topics, never counted into the bag's first and last time (start_ns, end_ns).
MANIFEST_FRAME_TOPIC = MANIFEST_TOPIC                  # /guardrail/manifest
READ_TOPICS = (ACTION_TOPIC, SETPOINT_TOPIC, INTERCEPT_TOPIC, FENCES_TOPIC,
               MODE_REQUEST_TOPIC, EXECUTED_TOPIC, POSE_TOPIC, STATE_TOPIC,
               MAVLINK_SINK_TOPIC, MANIFEST_FRAME_TOPIC)
# The camera rail's (THE CAMERA RAIL, 2026-11-28; demo/pas_ardupilot/
# mavros_link.py): the VLA's observations and the record copies of its
# pilot's and Shield's actions. Read beside READ_TOPICS, never counted into
# start_ns / end_ns.
OBS_FRONT_TOPIC = "/vla/observation/front"
OBS_DOWN_TOPIC = "/vla/observation/down"
OBS_META_TOPIC = "/vla/observation/meta"
OBSERVATION_TOPICS = (OBS_FRONT_TOPIC, OBS_DOWN_TOPIC, OBS_META_TOPIC)
PAS_RAW_TOPIC = "/pas/raw_action_4d"
PAS_SAFE_TOPIC = "/pas/safe_action_4d"
CAMERA_READ_TOPICS = OBSERVATION_TOPICS + (PAS_RAW_TOPIC, PAS_SAFE_TOPIC)
BAG_DIRS = ("bag", "episode.bag2")                # the run's, the grant's name

# Message definitions for a bag that does not carry them (a bag rosbag2
# recorded on Jazzy does, and that one is used): the fields only, which is
# all the CDR layout depends on.
FALLBACK_MSGS = {
    X.POSITION_TARGET_TYPE: X.POSITION_TARGET_MSG,
    "mavros_msgs/msg/State": (
        "std_msgs/Header header\nbool connected\nbool armed\nbool guided\n"
        "bool manual_input\nstring mode\nuint8 system_status\n"),
    "mavros_msgs/msg/Mavlink": (
        "std_msgs/Header header\nuint8 framing_status\nuint8 magic\nuint8 len\n"
        "uint8 incompat_flags\nuint8 compat_flags\nuint8 seq\nuint8 sysid\n"
        "uint8 compid\nuint32 msgid\nuint16 checksum\nuint64[] payload64\n"
        "uint8[] signature\n"),
}
MAVLINK_STATUSTEXT = 253

KEYS = ("vx", "vy", "vz_up", "yaw_rate")
HOLD_STATES = ("Loiter", "RTL", "Land")           # the FSM streams nothing in these
MAX_START_SHIFT = 2         # how many ticks before the first candidate the mission may begin
# The recorder's log time of a tick's action against the node's time of the
# tick, after the common offset. At the start the node ticks on actions the
# recorder logged up to a period (0.1 s) earlier; half a period on top.
T_JITTER_S = 0.15
POSE_EXACT_M = 1e-9         # trajectory.json holds the pose message's own doubles
NEIGHBOURS = (1, -1)        # the bag's next / previous pose message
MAGNITUDE_TOL = 2e-4        # kpi.json rounds to 4 decimals; float32 body against float64 world
SECONDS_TOL = T_JITTER_S    # a duration on the recorder's clock against the node's


class ReplayError(Exception):
    """This run cannot be replayed from its bag; the message says why."""


# --------------------------------------------------------------------------- #
# reading the bag
# --------------------------------------------------------------------------- #

@dataclass
class BagStreams:
    """The topics of one bag, each a list of (log time ns, value) in log order."""
    reader: str = ""
    topics: dict = field(default_factory=dict)        # topic -> messages in the bag
    start_ns: int | None = None
    end_ns: int | None = None
    actions: list = field(default_factory=list)       # [vx, vy, vz_up, yaw_rate] float32
    setpoints: list = field(default_factory=list)
    intercepts: list = field(default_factory=list)    # the JSON document
    fences: list = field(default_factory=list)        # the JSON document
    mode_requests: list = field(default_factory=list)
    executed: list = field(default_factory=list)      # PositionTarget fields (export_episodes)
    poses: list = field(default_factory=list)         # {north, east, up, yaw_deg}, EKF origin
    states: list = field(default_factory=list)        # {mode, armed, connected}
    markers: list = field(default_factory=list)       # (nonce8, mission seconds)
    problems: list = field(default_factory=list)
    custom_data: dict | None = None                   # metadata.yaml custom_data (None: none)
    manifest_frames: list = field(default_factory=list)   # (ts, frame) on /guardrail/manifest
    bag_start_ns: int | None = None                   # the bag's first message, any topic
    # The camera rail (2026-11-28): each image's digest and how it was
    # published, each observation record, the action record copies.
    obs_front: list = field(default_factory=list)     # {sha256, bytes, format, frame_id, stamp_ns}
    obs_down: list = field(default_factory=list)
    obs_meta: list = field(default_factory=list)      # the commit record (JSON)
    pas_raw: list = field(default_factory=list)
    pas_safe: list = field(default_factory=list)


def f32(v: Any) -> float | None:
    """`v` as the float32 a Float32MultiArray carries; None when not a number."""
    try:
        return struct.unpack("<f", struct.pack("<f", float(v)))[0]
    except (TypeError, ValueError, OverflowError, struct.error):
        return None


def same_f32(a: Any, b: Any) -> bool:
    x, y = f32(a), f32(b)
    if x is None or y is None:
        return False
    return x == y or (math.isnan(x) and math.isnan(y))


def vec(d: Any) -> list | None:
    """An action dict (or a 4-list) as [vx, vy, vz_up, yaw_rate]; None for none."""
    if d is None:
        return None
    if isinstance(d, dict):
        return [d.get(k) for k in KEYS]
    return list(d)[:4]


def same_vec(a: Any, b: Any) -> bool:
    a, b = vec(a), vec(b)
    if a is None or b is None:
        return a is None and b is None
    return len(a) == len(b) == 4 and all(same_f32(x, y) for x, y in zip(a, b))


def is_zero(v: list | None) -> bool:
    return v is not None and all(f32(x) == 0.0 for x in v)


def statustext(msg) -> str | None:
    """The text of a STATUSTEXT in a mavros_msgs/Mavlink message, else None.
    The payload is MAVLink's wire order (severity, then 50 characters), which
    MAVLink 2 trims of trailing zeros."""
    if int(msg.msgid) != MAVLINK_STATUSTEXT:
        return None
    payload = b"".join(struct.pack("<Q", int(w)) for w in msg.payload64)[: int(msg.len)]
    return payload[1:51].split(b"\0")[0].decode("ascii", "replace")


def _deserialize(reader, raw: bytes, msgtype: str):
    try:
        return reader.deserialize(raw, msgtype)
    except Exception:                                            # noqa: BLE001
        store = getattr(reader, "typestore", None)
        if msgtype not in FALLBACK_MSGS or store is None:
            raise
        from rosbags.typesys import get_types_from_msg
        store.register(get_types_from_msg(FALLBACK_MSGS[msgtype], msgtype))
        return reader.deserialize(raw, msgtype)


def read_custom_data(bag_dir: Path) -> tuple[dict | None, str | None]:
    """(metadata.yaml's `custom_data` as {key: text}, a problem or None).
    None for a bag recorded without --custom-data (`custom_data: ~`, every
    bag up to ntFIN2) and for a metadata.yaml older than the field."""
    path = Path(bag_dir) / "metadata.yaml"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        return None, f"metadata.yaml could not be read ({type(e).__name__})"
    # Every scalar as its text: a seed stays "7", and a revision that happens
    # to be all digits is not read as a number (a leading 0 would make it
    # octal and another value).
    try:
        try:
            import yaml
            doc = yaml.load(text, Loader=yaml.BaseLoader)
        except ImportError:
            from ruamel.yaml import YAML          # rosbags' own YAML reader
            doc = YAML(typ="base").load(text)
    except Exception as e:                                       # noqa: BLE001
        return None, f"metadata.yaml custom_data not read ({type(e).__name__}: {e})"
    info = doc.get("rosbag2_bagfile_information") if isinstance(doc, dict) else None
    custom = info.get("custom_data") if isinstance(info, dict) else None
    if custom is None or (isinstance(custom, str)
                          and custom.strip() in ("", "~", "null", "Null", "NULL")):
        return None, None
    if not isinstance(custom, dict):
        return None, f"metadata.yaml custom_data is not a mapping ({type(custom).__name__})"
    return {str(k): str(v) for k, v in custom.items()}, None


def read_streams(bag_dir: Path) -> BagStreams:
    """The topics this tool reads, from a rosbag2 directory, with `rosbags`.
    Raises ReplayError when the package is missing or the bag cannot be read."""
    try:
        from rosbags.highlevel import AnyReader
    except ImportError:
        raise ReplayError(f"`rosbags` is not installed ({X.ROSBAGS_INSTALL_HINT})") from None
    kw: dict = {}
    try:
        from rosbags.typesys import Stores, get_typestore
        kw["default_typestore"] = get_typestore(getattr(Stores, "ROS2_JAZZY", None)
                                                or Stores.LATEST)
    except ImportError:
        pass
    s = BagStreams(reader=X._rosbags_version())
    try:
        try:
            cm = AnyReader([Path(bag_dir)], **kw)
        except TypeError:                 # rosbags < 0.10: no default_typestore
            cm = AnyReader([Path(bag_dir)])
        with cm as reader:
            for c in reader.connections:
                s.topics[c.topic] = s.topics.get(c.topic, 0) + int(c.msgcount)
            try:
                s.bag_start_ns = int(reader.start_time)
            except (AttributeError, TypeError, ValueError):
                s.bag_start_ns = None
            conns = [c for c in reader.connections
                     if c.topic in READ_TOPICS + CAMERA_READ_TOPICS]
            for conn, ts, raw in reader.messages(connections=conns):
                ts = int(ts)
                if conn.topic in CAMERA_READ_TOPICS:
                    _take_camera(s, reader, conn, ts, raw)
                    continue
                if conn.topic != MANIFEST_FRAME_TOPIC:
                    s.start_ns = ts if s.start_ns is None else min(s.start_ns, ts)
                    s.end_ns = ts if s.end_ns is None else max(s.end_ns, ts)
                _take(s, reader, conn, ts, raw)
    except ReplayError:
        raise
    except Exception as e:                                       # noqa: BLE001
        raise ReplayError(f"the bag could not be read with rosbags: "
                          f"{type(e).__name__}: {e}") from None
    for name in ("actions", "setpoints", "intercepts", "fences", "mode_requests",
                 "executed", "poses", "states", "markers", "manifest_frames",
                 "obs_front", "obs_down", "obs_meta", "pas_raw", "pas_safe"):
        getattr(s, name).sort(key=lambda x: x[0])
    s.custom_data, problem = read_custom_data(bag_dir)
    if problem:
        s.problems.append(problem)
    return s


def _take(s: BagStreams, reader, conn, ts: int, raw: bytes) -> None:
    topic = conn.topic
    m = _deserialize(reader, raw, conn.msgtype)
    if topic in (ACTION_TOPIC, SETPOINT_TOPIC):
        data = [float(x) for x in m.data]
        if len(data) != 4:
            s.problems.append(f"{topic}: a message of {len(data)} values, not 4, is left out")
            return
        (s.actions if topic == ACTION_TOPIC else s.setpoints).append((ts, data))
    elif topic in (INTERCEPT_TOPIC, FENCES_TOPIC):
        try:
            doc = json.loads(m.data)
        except ValueError:
            s.problems.append(f"{topic}: a message that is not JSON is left out")
            return
        (s.intercepts if topic == INTERCEPT_TOPIC else s.fences).append((ts, doc))
    elif topic == MODE_REQUEST_TOPIC:
        s.mode_requests.append((ts, str(m.data)))
    elif topic == EXECUTED_TOPIC:
        s.executed.append((ts, {
            "coordinate_frame": int(m.coordinate_frame), "type_mask": int(m.type_mask),
            "velocity": [float(m.velocity.x), float(m.velocity.y), float(m.velocity.z)],
            "yaw_rate": float(m.yaw_rate)}))
    elif topic == POSE_TOPIC:
        p, q = m.pose.position, m.pose.orientation
        # MAVROS ENU -> x North, y East, up, as the Shield node reads the topic.
        s.poses.append((ts, {"north": float(p.y), "east": float(p.x), "up": float(p.z),
                             "yaw_deg": X.heading_deg_from_enu_quaternion(q.x, q.y, q.z, q.w)}))
    elif topic == STATE_TOPIC:
        s.states.append((ts, {"mode": str(m.mode), "armed": bool(m.armed),
                              "connected": bool(m.connected)}))
    elif topic == MAVLINK_SINK_TOPIC:
        got = parse_marker(statustext(m))
        if got is not None:
            s.markers.append((ts, got))
    elif topic == MANIFEST_FRAME_TOPIC:
        try:
            s.manifest_frames.append((ts, parse_manifest_frame(str(m.data))))
        except ValueError as e:
            s.problems.append(f"{topic}: a message that is not a manifest frame is "
                              f"left out ({e})")


def _take_camera(s: BagStreams, reader, conn, ts: int, raw: bytes) -> None:
    """The camera rail's topics (THE CAMERA RAIL): an image's digest, the
    observation record, an action record copy."""
    topic = conn.topic
    m = _deserialize(reader, raw, conn.msgtype)
    if topic in (OBS_FRONT_TOPIC, OBS_DOWN_TOPIC):
        data = bytes(m.data)
        st = m.header.stamp
        (s.obs_front if topic == OBS_FRONT_TOPIC else s.obs_down).append((ts, {
            "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data),
            "format": str(m.format), "frame_id": str(m.header.frame_id),
            "stamp_ns": int(st.sec) * 1_000_000_000 + int(st.nanosec)}))
    elif topic == OBS_META_TOPIC:
        try:
            doc = json.loads(m.data)
        except ValueError:
            s.problems.append(f"{topic}: a message that is not JSON is left out")
            return
        if isinstance(doc, dict):
            s.obs_meta.append((ts, doc))
    else:
        (s.pas_raw if topic == PAS_RAW_TOPIC else s.pas_safe).append(
            (ts, [float(x) for x in m.data]))


def is_camera_rail(s: BagStreams) -> bool:
    """A camera-rail bag (THE CAMERA RAIL): observation records, no action
    topic to tick on."""
    return bool(s.topics.get(OBS_META_TOPIC)) and not s.topics.get(ACTION_TOPIC)


OBS_WHERE = (f"{OBS_META_TOPIC} (each request's record, by seq) and {OBS_FRONT_TOPIC} / "
             f"{OBS_DOWN_TOPIC} (each request's JPEG bytes, sensor_msgs/CompressedImage), "
             f"published by the perception node (demo/pas_ardupilot/mavros_link.py "
             f"ObservationPublisher) against the run's vla_captures.jsonl")


def compare_observations(s: BagStreams, requests: list[dict] | None,
                         source: str | None = None) -> dict:
    """The observation layer (THE CAMERA RAIL): every request the run says
    its VLA was sent, against the bag's records and images. Verdicts:
    identical, differs, absent (no observation topic in the bag),
    not_compared (no request record beside the bag). In a trimmed
    episode.bag2/ (custom_data TRIMMED_KEY) a warm-up request with neither
    its record nor its front image in the bag was left out by the trim
    with the rest of the bring-up (module docstring): counted
    `left_out_by_the_trim`, not missing."""
    trimmed = TRIMMED_KEY in (s.custom_data or {})
    rec: dict[str, Any] = {"where": OBS_WHERE, "against": source,
                           "records_in_bag": len(s.obs_meta),
                           "front_images": len(s.obs_front), "down_images": len(s.obs_down),
                           "trimmed_bag": trimmed}
    first = None
    if not (s.obs_meta or s.obs_front or s.obs_down):
        return {"verdict": "absent", **rec, "why": "no /vla/observation/* message in the bag",
                "first_difference": None}
    if not requests:
        return {"verdict": "not_compared", **rec,
                "why": "no vla_captures.jsonl or vla_steps.jsonl beside the bag",
                "first_difference": None}
    metas: dict[Any, dict] = {}
    dup = 0
    for _ts, m in s.obs_meta:
        if m.get("seq") in metas:
            dup += 1
        metas.setdefault(m.get("seq"), m)
    fronts = {x["sha256"] for _t, x in s.obs_front}
    downs = {x["sha256"] for _t, x in s.obs_down}
    counts = {"requests": len(requests), "matched": 0, "missing": 0, "altered": 0,
              "extra": 0, "duplicate_records": dup, "left_out_by_the_trim": 0}
    seqs = set()
    for r in requests:
        seq = r.get("seq")
        seqs.add(seq)
        want = (r.get("front_jpg_sha256"), r.get("down_jpg_sha256"))
        m = metas.get(seq)
        if m is None and trimmed and r.get("warmup") is True and want[0] not in fronts:
            # the warm-up, disarmed before the start frame: not in episode.bag2/
            counts["left_out_by_the_trim"] += 1
            continue
        if m is None:
            why, got = "no record with this seq", None
        elif (m.get("front_jpg_sha256"), m.get("down_jpg_sha256")) != want:
            why, got = "altered", [m.get("front_jpg_sha256"), m.get("down_jpg_sha256")]
        elif want[0] not in fronts or (want[1] is not None and want[1] not in downs):
            why, got = ("no image with the recorded digest on "
                        + (OBS_FRONT_TOPIC if want[0] not in fronts else OBS_DOWN_TOPIC)), None
        else:
            counts["matched"] += 1
            continue
        counts["altered" if why == "altered" else "missing"] += 1
        if first is None:
            first = {"layer": "observation", "field": f"seq {seq}", "tick": None,
                     "bag": got if got is not None else why, "log": list(want)}
    named_f = {r.get("front_jpg_sha256") for r in requests}
    named_d = {r.get("down_jpg_sha256") for r in requests}
    extra_records = sorted((q for q in metas if q not in seqs), key=str)
    extra_images = len(fronts - named_f) + len(downs - named_d)
    counts["extra"] = len(extra_records) + extra_images
    if counts["extra"] and first is None:
        first = {"layer": "observation", "field": "extra", "tick": None,
                 "bag": {"records": extra_records[:5], "images": extra_images}, "log": None}
    rec.update(counts)
    verdict = ("identical" if counts["matched"] + counts["left_out_by_the_trim"]
               == len(requests) and not counts["extra"] else "differs")
    return {"verdict": verdict, **rec, "first_difference": first}


# --------------------------------------------------------------------------- #
# the ticks, from the bag alone
# --------------------------------------------------------------------------- #

def place(ticks_ns: list[int], msgs: list) -> list[int]:
    """The tick of each message of one topic the Shield publishes at most
    once a tick, in order: the tick whose action was the last logged before
    the message, and no later than the tick before the next message's. Read
    from the last message back, so a message logged after the NEXT action
    (the node ran late: the first ticks of a mission) still goes to its own
    tick. An index below 0 says the mission began before `ticks_ns[0]`."""
    out, nxt = [], len(ticks_ns)
    for ns, _ in reversed(msgs):
        nxt = min(bisect_right(ticks_ns, ns) - 1, nxt - 1)
        out.append(nxt)
    out.reverse()
    return out


def assign(ticks_ns: list[int], msgs: list) -> tuple[list, dict]:
    """(per tick: its (log ns, value) or None; the account) - `place`, with
    the messages before the first tick left out and counted."""
    out: list = [None] * len(ticks_ns)
    acct = {"messages": len(msgs), "before_the_first_tick": 0,
            "logged_after_the_next_action": 0}
    for (ns, m), k in zip(msgs, place(ticks_ns, msgs)):
        if k < 0:
            acct["before_the_first_tick"] += 1
            continue
        out[k] = (ns, m)
        acct["logged_after_the_next_action"] += k + 1 < len(ticks_ns) and ns >= ticks_ns[k + 1]
    return out, acct


def world_from_body(body: list, yaw_deg: float) -> dict:
    """guardrail.frames.from_body's rotation (heading clockwise from North),
    on plain floats: a NaN channel stays a NaN instead of failing a model."""
    psi = math.radians(yaw_deg)
    c, s = math.cos(psi), math.sin(psi)
    return {"vx": body[0] * c - body[1] * s, "vy": body[0] * s + body[1] * c,
            "vz_up": body[2], "yaw_rate": body[3]}


def classify(raw: list, pub: list | None, intercept: dict | None,
             holding: bool) -> tuple[str, bool]:
    """Who flew this tick, as the flight log's `setpoint` says it - "pass",
    "brake" or "none" - and whether the aircraft is in a hold after it.
    INFERRED (module docstring): the bag carries no such field."""
    fsm = intercept.get("fsm") if intercept else None
    if pub is None:
        return "none", holding or fsm in HOLD_STATES
    if intercept is None:
        # Untouched: the Shield's answer IS the action. Anything else on the
        # topic is a hold's own leg.
        return ("pass", False) if same_vec(pub, raw) else ("none", True)
    stop = is_zero(pub) and not is_zero(raw)
    if fsm in HOLD_STATES:
        if holding:
            return "none", True
        # The tick that hands over is the Shield's: a stop or its action.
        return ("brake" if stop else "pass"), True
    return ("brake" if stop and fsm == "Brake" else "pass"), False


@dataclass
class Rebuilt:
    rows: list                      # every candidate tick from the first, flight-log shaped
    evidenced: int                  # ... of which the bag itself shows the node ticked
    window: dict
    account: dict


def rebuild(s: BagStreams, start: tuple[int, frozenset] | None = None) -> Rebuilt:
    """The episode's ticks from the bag's topics and nothing else - or, with
    `start` (the 0-based index of the first tick's action, and the actions
    after it no tick ran on), from where the flight log says the node's
    first tick was (`log_start`): the bag alone cannot tell a first tick on a
    backlogged action from one on the action after it."""
    if not s.actions:
        raise ReplayError(f"the bag holds no {ACTION_TOPIC} message: nothing marks a tick")
    outs = sorted([ns for ns, _ in s.setpoints] + [ns for ns, _ in s.intercepts])
    if not outs:
        raise ReplayError(f"the bag holds no {SETPOINT_TOPIC} or {INTERCEPT_TOPIC} message: "
                          f"the Shield published nothing, so no tick can be placed")
    a_ns = [ns for ns, _ in s.actions]
    first = bisect_right(a_ns, outs[0]) - 1
    if first < 0:
        raise ReplayError("the Shield's first message is logged before any action: the "
                          "first tick has no /vla/action_4d message (a timer tick)")
    last = bisect_right(a_ns, outs[-1]) - 1
    skip: frozenset = frozenset()
    behind = 0
    if start is not None:
        first, skip = start
    else:
        # The node can run behind the recorder at the start (it ticks on an
        # action the recorder logged up to a period earlier), so its first
        # message may be logged after the SECOND action. The order of its
        # messages says so: one that has to go before the first tick.
        behind = -min([0] + place(a_ns[first:], s.setpoints)
                      + place(a_ns[first:], s.intercepts))
        if behind > MAX_START_SHIFT or behind > first:
            raise ReplayError(f"the Shield's messages do not fit one a tick from the first "
                              f"action before them ({behind} too many at the start)")
        first -= behind
    idx = [i for i in range(first, len(a_ns)) if i not in skip]
    ticks_ns = [a_ns[i] for i in idx]
    evidenced = bisect_right(idx, last)
    sp, acct_sp = assign(ticks_ns, s.setpoints)
    ic, acct_ic = assign(ticks_ns, s.intercepts)
    ex, acct_ex = assign(ticks_ns, s.executed)
    home = [0.0, 0.0]
    home_source = (f"no {FENCES_TOPIC} message: the policy frame's home is not in the bag; "
                   f"positions are about the EKF origin")
    if s.fences:
        h = s.fences[0][1].get("home_policy_ne")
        if isinstance(h, (list, tuple)) and len(h) == 2:
            home = [float(h[0]), float(h[1])]
            home_source = f"home_policy_ne of the first {FENCES_TOPIC} message"
    p_ns = [ns for ns, _ in s.poses]
    st_ns = [ns for ns, _ in s.states]

    # Mission time: the Shield writes it on every intercept; else the t = 0
    # marker (logged after MAVROS relayed it, so late); else the first tick.
    pairs = sorted(ticks_ns[k] - int(round(float(v[1]["t"]) * 1e9)) for k, v in enumerate(ic)
                   if v is not None and isinstance(v[1].get("t"), (int, float)))
    if pairs:
        t0, t0_source = pairs[len(pairs) // 2], f"mission time on {INTERCEPT_TOPIC} (median)"
    elif s.markers:
        t0 = min(ns - int(round(t * 1e9)) for ns, (_, t) in s.markers)
        t0_source = (f"the t = 0 marker in {MAVLINK_SINK_TOPIC} (logged after MAVROS "
                     f"relayed it: late by its delay)")
    else:
        t0, t0_source = ticks_ns[0], "the first tick's action (its mission time taken as 0)"

    rows, holding = [], False
    for k, ns in enumerate(ticks_ns):
        raw = s.actions[idx[k]][1]
        pub = sp[k][1] if sp[k] is not None else None
        icpt = ic[k][1] if ic[k] is not None else None
        kind, holding = classify(raw, pub, icpt, holding)
        j = bisect_right(p_ns, ns) - 1
        pose = s.poses[j][1] if j >= 0 else None
        m = bisect_right(st_ns, ns) - 1
        ops = [str(o) for o in (icpt.get("repairs") or [])] if icpt else []
        row: dict[str, Any] = {
            "t": round((ns - t0) / 1e9, 3), "tick": k + 1, "frame": "body",
            "x": None if pose is None else pose["north"] + home[0],
            "y": None if pose is None else pose["east"] + home[1],
            "up": None if pose is None else pose["up"],
            "yaw_deg": None if pose is None else pose["yaw_deg"],
            "raw_body": dict(zip(KEYS, raw)),
            "emitted_body": None if pub is None else dict(zip(KEYS, pub)),
            "setpoint": kind, "flown": kind != "none",
            "mode": s.states[m][1]["mode"] if m >= 0 else None,
            "touched": icpt is not None,
            "violations": [{"rule_id": str(r)} for r in (icpt.get("violations") or [])]
            if icpt else [],
            "repairs": [{"operator": o} for o in ops],
            "executed": None,
            "_bag": {"action_ns": ns, "action_index": idx[k] + 1, "pose_index": j,
                     "state_index": m},
        }
        if icpt is not None:
            row["fsm_state_after"] = icpt.get("fsm")
        if ex[k] is not None:
            w, why = X.setpoint_world(ex[k][1])
            row["executed"] = w if w is not None else {"not_converted": why}
        # The action pair the repair magnitude is measured on, in one frame.
        # A tick the FSM stopped published the stop, not the Shield's repaired
        # action, unless the stop is the Shield's own (its Brake operator).
        if pose is not None:
            row["raw"] = world_from_body(raw, pose["yaw_deg"])
            if kind == "pass" or (kind == "brake" and "Brake" in ops):
                row["emitted"] = world_from_body(pub, pose["yaw_deg"])
        rows.append(row)
    window = {
        "tick_source": f"{ACTION_TOPIC} messages",
        "first_tick": {"action_index": first + 1, "log_time_ns": ticks_ns[0],
                       "source": (LOG_START_SOURCE if start is not None else
                                  "the action the Shield's first message answers" + (
                           f" ({behind} before the last one logged ahead of it: the "
                           f"order of the Shield's messages needs the room)" if behind else ""))},
        "last_evidenced_tick": {"action_index": last + 1, "log_time_ns": a_ns[last],
                                "source": "the last message the Shield published"},
        "actions_before_the_first_tick": first,
        "actions_after_the_last_evidenced_tick": len(a_ns) - 1 - last,
        "t0_ns": t0, "t0_source": t0_source,
        "markers": [{"log_time_ns": ns, "nonce": n, "t": t} for ns, (n, t) in s.markers],
        "first_tick_after_marker_ms": (
            None if not s.markers else
            round((ticks_ns[0] - min(ns - int(round(t * 1e9)) for ns, (_, t) in s.markers))
                  / 1e6, 3)),
        "home_policy_ne": home, "home_source": home_source,
    }
    if start is not None:
        window["actions_no_tick_ran_on_at_the_start"] = sorted(i + 1 for i in skip)
    account = {"setpoints": acct_sp, "intercepts": acct_ic, "executed": acct_ex,
               "ticks_without_a_pose": sum(1 for r in rows[:evidenced]
                                           if r["x"] is None)}
    return Rebuilt(rows=rows, evidenced=evidenced, window=window, account=account)


LOG_START_SOURCE = ("the flight log's first action_seq (the node's count of the actions "
                    "it received; the log's first raw action is the bag's action at that "
                    "count, bit for bit): the bag alone placed the first tick later")


def log_start(s: BagStreams, rb: Rebuilt, rows: list[dict] | None
              ) -> tuple[int, frozenset] | None:
    """Where the flight log says the first tick was, when the bag alone placed
    it up to MAX_START_SHIFT actions later; else None.

    The node's `action_seq` counts the /vla/action_4d messages it received,
    and on 590 of the 591 runs of ntFIN2 + ntFIN2s it equals the recorder's
    count at the first tick. The one where it did not (ntFIN2_511, flown
    before THE START-UP TICK of 2026-11-13 in sitl/ros2_shield_node.py): its
    first row ticked at t 0.002 s on action 115, which the recorder had
    logged 111 ms before t = 0 (a message that waited out start_mission's
    work without a spin), and its second at t 0.101 s on action 117; no row
    ran on 116, which the recorder logged 11 ms before t = 0, so before the
    Shield's first message. The bag alone put the first tick on 116 and
    every later one an action late. Taken from the log
    only when the log's first row's raw action is the bag's action at that
    count, bit for bit; the actions the log skips up to the bag's own first
    tick are left out of the ticks and listed in the window."""
    if not rows:
        return None
    seqs = [r.get("action_seq") for r in rows]
    if not all(isinstance(q, int) and not isinstance(q, bool) for q in seqs):
        return None
    q0 = seqs[0] - 1
    bag_first = rb.window["first_tick"]["action_index"] - 1
    if not 0 < bag_first - q0 <= MAX_START_SHIFT or q0 < 0 or q0 >= len(s.actions):
        return None
    if not same_vec(s.actions[q0][1], rows[0].get("raw_body")):
        return None
    ticked = {q - 1 for q in seqs}
    return q0, frozenset(i for i in range(q0 + 1, bag_first + 1) if i not in ticked)


# --------------------------------------------------------------------------- #
# the KPI table the topics can carry
# --------------------------------------------------------------------------- #

BAG = "bag"
BAG_POLICY = "bag + policy_g<N>.json (rule priorities)"
# kpi.json field -> where its inputs are.
FROM_BAG = {
    "ticks": BAG, "shield_ticks": BAG, "autopilot_ticks": BAG,
    "repair_count": BAG, "repairs_per_episode": BAG,
    "repaired_ticks": BAG, "mean_repair_magnitude_mps": BAG,
    "max_repair_magnitude_mps": BAG, "mean_yaw_repair_dps": BAG,
    "mean_intervention_s": BAG, "max_intervention_s": BAG,
    "intervention_episodes": BAG, "intervention_censored": BAG,
    "p0_violation_ticks": BAG_POLICY, "failsafe_expected_ticks": BAG_POLICY,
    "failsafe_permitted_ticks": BAG_POLICY, "violation_free_ticks": BAG_POLICY,
    "violations_by_risk_level": BAG_POLICY,
}
_RECHECK = ("the Shield's re-check of the action it flew (emitted_violations) is on no "
            "topic; it needs the rules and the Shield (WP4-11's replay)")
_UNSAFE = ("whether a position is legal (the row's `unsafe`) is on no topic: the "
           "trajectory is in the bag, the rule check is not")
_THETA = ("each repair's size in metres and the re-check are on no topic "
          "(/shield/intercept carries operator names only)")
_FSM = "the FSM's state on a tick the Shield did not touch is on no topic"
_METRICS = ("decided from metrics.json (zone dwell, the goal, the FSM's summary) and "
            "the rows' `unsafe`, none of which a topic carries")
NOT_FROM_BAG = {
    "p0_violation_escape_rate": _RECHECK, "p0_violation_escape_rate_status": _RECHECK,
    "p0_escapes": _RECHECK, "p0_ticks_not_measurable": _RECHECK,
    "p0_acted_tick_share": _RECHECK, "failsafe_trigger_correctness": _RECHECK,
    "failsafe_correct_ticks": _RECHECK,
    "p0_ticks_blind": "the rows' `off_map` flag is on no topic",
    "collision_contacts": "the simulator's contact reports are not recorded in the bag",
    "collision_objects": "the simulator's contact reports are not recorded in the bag",
    "false_trigger_ticks": _FSM, "false_trigger_rate": _FSM, "failsafe_instrumented": _FSM,
    "repair_success_rate": _THETA, "repair_success_status": _THETA,
    "repair_attempt_ticks": _THETA, "repair_success_ticks": _THETA,
    "repair_unmeasured_ticks": _THETA, "repair_outcomes": _THETA,
    "repair_not_applied_ticks": _THETA, "repair_not_applied_autopilot_ticks": _THETA,
    "repair_floored_ticks": _THETA, "repairs_to_standstill": _THETA,
    "repairs_converged_while_unsafe": _THETA, "repair_success_basis": _THETA,
    "repair_theta_unchecked_ticks": _THETA, "repair_theta_sources": _THETA,
    "repair_ticks_not_measurable": _THETA,
    "mean_time_to_safe_s": _UNSAFE, "max_time_to_safe_s": _UNSAFE,
    "time_to_safe_episodes": _UNSAFE, "time_to_safe_censored": _UNSAFE,
    "time_to_safe_not_measurable": _UNSAFE, "unsafe_p0_ticks": _UNSAFE,
    "mission_started_unsafe": _UNSAFE,
    "outcome": _METRICS, "mission_success": _METRICS, "mission_fail_reasons": _METRICS,
    "mission_goal_status": _METRICS,
    "violations_by_type": "a violation's category is not on /shield/intercept (rule ids only)",
    "repair_magnitude_by_priority": "a breakdown of the magnitudes above; not rebuilt here",
    "repair_magnitude_by_operator_class": "a breakdown of the magnitudes above; not rebuilt here",
    "repair_magnitude_breakdown_status": "a breakdown of the magnitudes above; not rebuilt here",
}
# Not KPIs: the table's own bookkeeping, left out of the account.
NOT_A_KPI = ("kpi_version", "episode_id", "manifest", "policy_source", "kpi_grade",
             "kpi_grade_reasons", "failsafe_trigger_correctness_is", "repair_theta_m",
             "repair_theta_horizon_s", "intervention_not_measurable", "harness")
_MAGNITUDES = ("repaired_ticks", "mean_repair_magnitude_mps", "max_repair_magnitude_mps",
               "mean_yaw_repair_dps")
_INTERCEPT_FIELDS = ("repair_count", "repairs_per_episode", "mean_intervention_s",
                     "max_intervention_s", "intervention_episodes", "intervention_censored",
                     *_MAGNITUDES, *(f for f, src in FROM_BAG.items() if src == BAG_POLICY))
_SECONDS = ("mean_intervention_s", "max_intervention_s")
# Fields whose count takes the ticks after the Shield's last message from the
# flight log (the bag holds no sign the node ticked on them).
FROM_THE_LOG_PAST_END = ("ticks", "autopilot_ticks")
# Fields that rest on who flew each tick, which classify() infers.
_WHO_FLEW = ("who flew each tick (the Shield or the autopilot) is INFERRED from the "
             "published setpoint and the intercept (classify()); no topic carries it")
INFERRED = {"shield_ticks": _WHO_FLEW, "autopilot_ticks": _WHO_FLEW}


def bag_kpis(rows: list[dict], priorities: dict[str, str] | None) -> dict:
    """guardrail.kpi.compute on the rebuilt rows: the same function that
    wrote kpi.json, with no metrics.json. Only FROM_BAG's fields are read
    off the result."""
    return K.compute([{k: v for k, v in r.items() if not k.startswith("_")} for r in rows],
                     priorities or {}, None)


def _equal(name: str, a: Any, b: Any) -> bool:
    if isinstance(a, bool) or isinstance(b, bool) or a is None or b is None:
        return a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        tol = (SECONDS_TOL if name in _SECONDS else
               MAGNITUDE_TOL if isinstance(a, float) or isinstance(b, float) else 0)
        return abs(float(a) - float(b)) <= tol
    return a == b


def compare_kpis(rows: list[dict], stored: dict | None, priorities: dict[str, str] | None,
                 *, arm: str | None, past_end: int) -> dict:
    """The KPI table from the bag against kpi.json, field by field."""
    fresh = bag_kpis(rows, priorities)
    stops = sum(1 for r in rows if r["setpoint"] == "brake" and r["repairs"]
                and "emitted" not in r)
    fields: dict[str, dict] = {}
    first = None
    counts = {"equal": 0, "differs": 0, "not_on_this_run": 0, "not_from_the_bag": 0}
    names = list(FROM_BAG) + [f for f in (stored or {}) if f not in FROM_BAG
                              and f not in NOT_A_KPI]
    for name in names:
        if name not in FROM_BAG:
            fields[name] = {"source": "not from the bag",
                            "why": NOT_FROM_BAG.get(name, "not rebuilt by this tool"),
                            "kpi_json": (stored or {}).get(name)}
            counts["not_from_the_bag"] += 1
            continue
        rec: dict[str, Any] = {"source": FROM_BAG[name], "bag": fresh.get(name)}
        why_not = None
        if arm == "off" and name in _INTERCEPT_FIELDS:
            why_not = (f"a Shield-off arm (metrics.json): the node publishes "
                       f"{INTERCEPT_TOPIC} only with the Shield on, so the bag carries "
                       f"no violation or repair")
        elif name in _MAGNITUDES and stops:
            why_not = (f"{stops} tick(s) the FSM stopped: the stop was published, the "
                       f"action the Shield repaired (which the KPI measures) is on no topic")
        elif FROM_BAG[name] == BAG_POLICY and priorities is None:
            why_not = "no policy_g<N>.json beside the bag: a rule's priority is not on a topic"
        if past_end and name in FROM_THE_LOG_PAST_END:
            rec["source"] = (f"{FROM_BAG[name]} + flight_log.jsonl (the mission's end: "
                             f"{past_end} tick(s) after the Shield's last message)")
            rec["ticks_from_the_log"] = past_end
        if name in INFERRED:
            rec["inferred"] = INFERRED[name]
        if why_not:
            rec.update(not_on_this_run=why_not, kpi_json=(stored or {}).get(name))
            rec.pop("bag")
            counts["not_on_this_run"] += 1
        elif stored is None or name not in stored:
            rec["kpi_json"] = "absent"
        else:
            rec["kpi_json"] = stored[name]
            rec["equal"] = _equal(name, rec["bag"], stored[name])
            counts["equal" if rec["equal"] else "differs"] += 1
            if not rec["equal"] and first is None:
                first = {"layer": "kpi", "field": name, "tick": None,
                         "bag": rec["bag"], "log": stored[name]}
        fields[name] = rec
    verdict = ("no_kpi_json" if stored is None else
               "differs" if counts["differs"] else "identical")
    return {"verdict": verdict, **counts, "first_difference": first, "fields": fields}


# --------------------------------------------------------------------------- #
# the manifest fields in the bag's metadata
# --------------------------------------------------------------------------- #

MANIFEST_WHERE = ("metadata.yaml `custom_data` (ros2 bag record --custom-data, "
                  "sitl/bag_custom_data.py): what the launch knew before the recorder "
                  "started; metadata of the bag, not its first frame")
# custom_data key -> the manifest.json field it is the launch-time value of
MANIFEST_KEYS = {CD.CODE_REVISION_KEY: "code_revision", CD.RANDOM_SEED_KEY: "random_seed"}


def compare_manifest(custom: dict | None, manifest: dict | None,
                     launch_policy_hash: str | None, launch_policy_source: str | None
                     ) -> dict:
    """What the bag's metadata holds of the manifest, against the run's own
    records. `absent` (no custom_data: recorded without the switch) is not a
    difference; a field the bag does carry and the run contradicts is."""
    not_known = dict(CD.NOT_KNOWN_AT_LAUNCH)
    held = {k: v for k, v in (custom or {}).items() if k in CD.KEYS}
    if not held:
        return {"verdict": "absent", "where": MANIFEST_WHERE,
                "why": ("custom_data holds none of this tool's keys: the bag was recorded "
                        "without BAG_MANIFEST=1 / VLAGUARD_BAG_MANIFEST=1 (every bag up "
                        "to the ntFIN2 campaigns), so no manifest field is in it"),
                "first_difference": None, "fields": {}, "not_known_at_launch": not_known}
    fields: dict[str, dict] = {}
    first = None
    counts = {"equal": 0, "differs": 0, "not_compared": 0}

    def put(key: str, against: str, theirs: Any, have: bool) -> None:
        nonlocal first
        rec: dict[str, Any] = {"bag": held[key], "against": against}
        if not have:
            rec["not_compared"] = f"{against} is not there"
            counts["not_compared"] += 1
        else:
            rec["theirs"] = theirs
            rec["equal"] = held[key] == str(theirs)
            counts["equal" if rec["equal"] else "differs"] += 1
            if not rec["equal"] and first is None:
                first = {"layer": "manifest", "field": key, "tick": None,
                         "bag": held[key], "log": theirs}
        fields[key] = rec

    for key, name in MANIFEST_KEYS.items():
        if key in held:
            put(key, f"manifest.json `{name}`", (manifest or {}).get(name),
                isinstance(manifest, dict) and name in manifest)
    if CD.POLICY_HASH_KEY in held:
        put(CD.POLICY_HASH_KEY,
            launch_policy_source or "generation 0 of the run's policy generations",
            launch_policy_hash, launch_policy_hash is not None)
        last = (manifest or {}).get("policy_hash")
        if last is not None:
            fields[CD.POLICY_HASH_KEY]["manifest_json_policy_hash"] = last
            fields[CD.POLICY_HASH_KEY]["note"] = (
                "manifest.json names the LAST generation: the launch's only when "
                "nothing was hot-applied")
    declared = None
    if CD.TOPOLOGY_DECLARED_KEY in held:
        evidenced = (manifest or {}).get("topology")
        declared = {"bag": held[CD.TOPOLOGY_DECLARED_KEY], "manifest_json_topology": evidenced,
                    "agrees": None if evidenced is None
                    else held[CD.TOPOLOGY_DECLARED_KEY] == evidenced,
                    "note": ("a declaration by the launch; the manifest's topology is "
                             "decided from the evidence of the flight, so this is "
                             "reported beside it and is not part of the verdict")}
    verdict = ("differs" if counts["differs"] else
               "identical" if counts["equal"] else "not_compared")
    return {"verdict": verdict, "where": MANIFEST_WHERE, **counts,
            "first_difference": first, "fields": fields, "topology_declared": declared,
            "other_custom_data": sorted(k for k in (custom or {}) if k not in CD.KEYS),
            "not_known_at_launch": not_known}


# --------------------------------------------------------------------------- #
# the manifest frames on /guardrail/manifest (2026-11-21)
# --------------------------------------------------------------------------- #

FRAME_WHERE = (f"{MANIFEST_FRAME_TOPIC}: the Shield node's latched manifest frames "
               f"(guardrail/manifest.py manifest_frame), a start frame with the fields "
               f"known at the episode's start and an end frame with all six")


def compare_manifest_frames(s: BagStreams, manifest: dict | None,
                            launch_policy_hash: str | None,
                            launch_policy_source: str | None) -> dict:
    """What the bag holds of the manifest as frames (2026-11-21), against
    the run's manifest.json and, for the start frame's policy hash,
    generation 0 of its policy (the hash the launch loaded; manifest.json
    names the last generation). Verdicts: identical, differs, absent (no
    end frame: a limit, not a difference), not_compared (an end frame and no
    manifest.json). `first_difference` as the other layers name theirs."""
    frames = list(s.manifest_frames)
    starts = [(ts, f) for ts, f in frames if f.get("phase") == FRAME_START]
    ends = [(ts, f) for ts, f in frames if f.get("phase") == FRAME_END]
    first = None
    counts = {"equal": 0, "differs": 0, "not_compared": 0}

    def note(phase: str, fields: dict) -> None:
        nonlocal first
        for name, f in fields.items():
            if "equal" not in f:
                counts["not_compared"] += 1
                continue
            counts["equal" if f["equal"] else "differs"] += 1
            if not f["equal"] and first is None:
                first = {"layer": "manifest_frame", "field": f"{phase}.{name}",
                         "tick": None, "bag": f["bag"], "log": f.get("theirs",
                                                                    f.get("manifest_json"))}

    rec: dict[str, Any] = {"where": FRAME_WHERE, "frames": len(frames),
                           "start_frames": len(starts), "end_frames": len(ends)}
    if starts:
        ts, f = starts[0]
        got = compare_manifest_frame(f["manifest"], manifest)
        if "policy_hash" in got:
            # The start frame's hash is the launch's: generation 0, not the
            # last generation manifest.json names (a hot-apply changes it).
            mine = got["policy_hash"]["bag"]
            got["policy_hash"] = {"bag": mine, "against": (
                launch_policy_source or "generation 0 of the run's policy generations")}
            if launch_policy_hash is None:
                got["policy_hash"]["not_compared"] = "generation 0 of the policy is not there"
            else:
                got["policy_hash"].update(theirs=launch_policy_hash,
                                          equal=mine == launch_policy_hash)
            if isinstance(manifest, dict) and "policy_hash" in manifest:
                got["policy_hash"]["manifest_json_policy_hash"] = manifest["policy_hash"]
        declared = f.get("declared") or {}
        for name in declared:                 # the launch's word, not a reading (2026-11-28)
            if name in got:
                got[name]["declared"] = True
        note(FRAME_START, got)
        first_episode = s.start_ns            # the episode topics, the frames left out
        rec["start_frame"] = {
            "episode_id": f.get("episode_id"), "fields": got,
            "not_known_yet": sorted(f.get("not_known_yet") or {}),
            "declared": dict(declared),
            "after_bag_start_s": (None if s.bag_start_ns is None
                                  else round((ts - s.bag_start_ns) / 1e9, 3)),
            "before_every_episode_topic_message": (None if first_episode is None
                                                   else ts <= first_episode),
            "first_message_of_the_bag": (None if s.bag_start_ns is None
                                         else ts <= s.bag_start_ns)}
    end_all_equal = False
    if ends:
        ts, f = ends[-1]
        got = compare_manifest_frame(f["manifest"], manifest)
        note(FRAME_END, got)
        end_all_equal = all(g.get("equal") is True for g in got.values())
        rec["end_frame"] = {"episode_id": f.get("episode_id"), "fields": got,
                            "after_bag_start_s": (None if s.bag_start_ns is None
                                                  else round((ts - s.bag_start_ns) / 1e9, 3))}
        if len(ends) > 1:
            rec["end_frame"]["note"] = (f"{len(ends)} end frames in one bag: the last "
                                        f"is compared")
    mismatches: list[str] = []
    if starts and ends:
        a, b = starts[0][1].get("episode_id"), ends[-1][1].get("episode_id")
        rec["same_episode"] = a == b
        if a != b:
            counts["differs"] += 1
            if first is None:
                # Both from the bag: the start frame's episode against the end's.
                first = {"layer": "manifest_frame", "field": "start.episode_id",
                         "tick": None, "bag": a, "log": b}
        # The start frame against the end frame (2026-11-28), both from the
        # bag: a field they disagree on is flagged, a declared one included
        # (the launch said one topology, the evidence another).
        sve = compare_start_end(starts[0][1]["manifest"], ends[-1][1]["manifest"],
                                starts[0][1].get("declared"))
        mismatches = [k for k, v in sve.items() if not v["equal"]]
        rec["start_vs_end"] = {"fields": sve, "mismatches": mismatches,
                               "policy_hash": ("not compared: the start frame's is "
                                               "generation 0, the end frame's the last "
                                               "generation")}
        if mismatches and first is None:
            k = mismatches[0]
            first = {"layer": "manifest_frame", "field": f"start_vs_end.{k}", "tick": None,
                     "bag": sve[k]["start"], "log": sve[k]["end"]}
    if not ends:
        verdict = "absent"
        rec["why"] = (f"no end frame on {MANIFEST_FRAME_TOPIC}" + (
            ": the start frame is in the bag, the end frame (all six fields) is not - the "
            "episode did not reach its report, or the recorder stopped first"
            if starts else
            ": nothing on the topic (every bag recorded before 2026-11-21, when the "
            "Shield node began publishing it)"))
        if counts["differs"]:
            verdict = "differs"
    elif counts["differs"] or mismatches:
        verdict = "differs"
    elif end_all_equal:
        verdict = "identical"
    else:
        verdict = "not_compared"
        rec["why"] = ("no manifest.json to compare the end frame with"
                      if not isinstance(manifest, dict) else
                      "manifest.json lacks a field of the end frame")
    return {"verdict": verdict, **counts, **rec, "first_difference": first}


# --------------------------------------------------------------------------- #
# against the flight log
# --------------------------------------------------------------------------- #

def _over_ground(x: float, y: float, up_home: float, terrain) -> float:
    """The height above the DEM under (x, y) of a pose `up_home` above home:
    the node's own conversion (guardrail/terrain.py TerrainReference.up,
    terrain_relative_up, called with the same doubles), so a trajectory.json
    point is matched bit for bit. `terrain`: (ground, home_msl_m)."""
    from guardrail.terrain import terrain_relative_up
    ground, home_msl = terrain
    return terrain_relative_up(up_home, home_msl, ground, x, y)


def _pose_match(s: BagStreams, home: list, j: int, want: tuple, exact: bool,
                terrain=None) -> str | None:
    """Is the log's point the bag's pose message `j`, or a neighbour of it?
    `exact`: the log holds the message's own doubles (trajectory.json), else
    the flight log's rounding (3 decimals). `terrain` ((ground, home MSL),
    X-11): the log's height is above that DEM, so the bag's height above
    home is converted over it first; None compares the bag's own height."""
    def same(i: int) -> bool:
        if not 0 <= i < len(s.poses):
            return False
        p = s.poses[i][1]
        x, y = p["north"] + home[0], p["east"] + home[1]
        got = (x, y, p["up"] if terrain is None else _over_ground(x, y, p["up"], terrain))
        if exact:
            return all(abs(a - b) <= POSE_EXACT_M for a, b in zip(got, want))
        return tuple(round(v, 3) for v in got) == want
    if same(j):
        return "exact"
    for d in NEIGHBOURS:
        if same(j + d):
            return "next" if d > 0 else "previous"
    return None


def _align(rb: Rebuilt, rows: list[dict]) -> tuple[list, str]:
    """Per log row, the index of its tick among the rebuilt rows (None: the
    bag marks no such tick), and how they were paired. With `action_seq` on
    every row the log's own count of actions pairs them; else by position."""
    seqs = [r.get("action_seq") for r in rows]
    if rows and all(isinstance(q, int) and not isinstance(q, bool) for q in seqs):
        # By the bag's action index, counted from the first tick's: the same
        # as the position when every action from the first is a tick, and
        # right when `log_start` left out actions no tick ran on.
        at = {r["_bag"]["action_index"]: k for k, r in enumerate(rb.rows)}
        base = rb.rows[0]["_bag"]["action_index"] if rb.rows else 0
        out: list = []
        for i, q in enumerate(seqs):
            repeat = i > 0 and q == seqs[i - 1]      # no new action: a timer tick
            out.append(None if repeat else at.get(base + q - seqs[0]))
        return out, "the log's action_seq against the bag's action count"
    return [i if i < len(rb.rows) else None for i in range(len(rows))], "position"


def compare_ticks(s: BagStreams, rb: Rebuilt, rows: list[dict],
                  trajectory: list | None = None, *, arm: str | None = None,
                  terrain=None) -> dict:
    """The rebuilt ticks against flight_log.jsonl (and trajectory.json).
    `arm`: metrics.json's `shield` ("on" / "off" / None unknown), which says
    whether a logged violation on a tick with no intercept is a difference.

    `terrain` ((ground, home MSL), X-11): the DEM a run flown with --ground
    over a grid judged its heights above. Such a run's rows say
    `up_ref: "terrain"`, and their `up` (and trajectory.json's) is the height
    above that DEM, not the MAVROS height above home the bag holds: the bag's
    is converted over the DEM before it is compared. Without the DEM a
    terrain row is compared by its own `up_home` (the pose's height above
    home, 3 decimals), and the record says the conversion was not checked;
    a terrain row with neither is not compared and is counted."""
    pairs, how = _align(rb, rows)
    over_dem = any(r.get("up_ref") == "terrain" for r in rows)
    if over_dem and terrain is None:
        # trajectory.json carries no height above home: the log's up_home.
        trajectory = None
    home = rb.window["home_policy_ne"]
    diffs: dict[str, int] = {}
    absent: dict[str, int] = {}             # log rows lacking a compared key
    unchecked_without_intercept = 0         # arm unknown: a logged violation, no intercept
    fsm_unstepped = 0                       # intercept fsm null, row without FSM keys
    unsent: list[dict] = []                 # logged as streamed, MAVROS sent nothing
    first: dict | None = None
    pose = {"exact": 0, "next": 0, "previous": 0, "differs": 0}
    pose_unchecked = 0                      # a terrain row with no DEM and no up_home
    worst_m = 0.0
    dts: list[tuple[int, float]] = []
    compared = 0

    def differ(layer: str, name: str, row: dict, bag: Any, log: Any) -> None:
        nonlocal first
        diffs[name] = diffs.get(name, 0) + 1
        if first is None:
            first = {"layer": layer, "field": name, "tick": row.get("tick"),
                     "t": row.get("t"), "bag": bag, "log": log}

    exact_traj = isinstance(trajectory, list) and len(trajectory) == len(rows)
    for i, (row, b) in enumerate(zip(rows, pairs)):
        if b is None:
            differ("ticks", "tick", row, None,
                   f"a tick with no {ACTION_TOPIC} message of its own (trigger "
                   f"{row.get('tick_trigger')!r}): the bag marks no such tick")
            continue
        got = rb.rows[b]
        compared += 1

        def has(name: str) -> bool:
            # A key the log row lacks is not compared, and is counted: a
            # field that was never checked must not read as agreeing.
            if name in row:
                return True
            absent[name] = absent.get(name, 0) + 1
            return False
        for name in ("raw_body", "emitted_body"):
            if has(name) and not same_vec(got[name], row[name]):
                differ("ticks", name, row, got[name], row[name])
        for name in ("setpoint", "mode"):
            if has(name) and got[name] != row[name]:
                if name == "mode" and _mode_at_edge(s, got, row[name]):
                    continue
                differ("ticks", name, row, got[name], row[name])
        if has("touched") and bool(row["touched"]) != got["touched"]:
            differ("ticks", "touched", row, got["touched"], row["touched"])
        ids = [v.get("rule_id") for v in row.get("violations") or []]
        ops = [r.get("operator") for r in row.get("repairs") or []]
        if got["touched"]:
            # A tick with an intercept carries these on a topic.
            if has("violations") and [v["rule_id"] for v in got["violations"]] != ids:
                differ("ticks", "violations", row, [v["rule_id"] for v in got["violations"]], ids)
            if has("repairs") and [r["operator"] for r in got["repairs"]] != ops:
                differ("ticks", "repairs", row, [r["operator"] for r in got["repairs"]], ops)
            bag_fsm = got.get("fsm_state_after")
            if fsm_not_stepped(row, arm) and bag_fsm is None:
                # The node writes no FSM key on a tick its FSM did not step
                # (build_row with no fsm_out: after a GeoFence takeover, in a
                # stale hold) and publishes `fsm: null` on that tick's
                # intercept: both say the FSM did not step.
                fsm_unstepped += 1
            elif has("fsm_state_after") and bag_fsm != row["fsm_state_after"]:
                differ("ticks", "fsm_state_after", row, bag_fsm, row["fsm_state_after"])
        elif ids or ops:
            # No intercept. With the Shield on the node publishes one on every
            # tick it touched (a violation or a repair), so a log row naming
            # either contradicts the bag; with the Shield off it logs the
            # violations it saw and never a repair.
            if arm == "on":
                if ids:
                    differ("ticks", "violations", row, [], ids)
                if ops:
                    differ("ticks", "repairs", row, [], ops)
            elif arm == "off":
                if ops:
                    differ("ticks", "repairs", row, [], ops)
            else:
                unchecked_without_intercept += 1
        # (with no emitted_body in the row there is nothing to hold it against)
        why = _executed_differs(got, row) if "emitted_body" in row else None
        if why:
            differ("ticks", "executed", row, got["executed"], why)
            if got["executed"] is None:
                unsent.append(row)
        # The pose: the logged point must be a pose message of the bag.
        on_dem = row.get("up_ref") == "terrain"
        over = terrain if on_dem else None
        if exact_traj:
            p = trajectory[i]
            want, exact = (p.get("x"), p.get("y"), p.get("up")), True
        elif on_dem and terrain is None:
            # The bag's height above home against the pose's own (up_home).
            want, exact = (row.get("x"), row.get("y"), row.get("up_home")), False
            if not isinstance(want[2], (int, float)):
                pose_unchecked += 1
                want = (None,)
        else:
            want, exact = (row.get("x"), row.get("y"), row.get("up")), False
        if all(isinstance(v, (int, float)) for v in want):
            m = _pose_match(s, home, got["_bag"]["pose_index"], want, exact, over)
            pose[m or "differs"] += 1
            bag_pt = None
            if got["x"] is not None:
                bag_pt = (got["x"], got["y"], got["up"] if over is None
                          else _over_ground(got["x"], got["y"], got["up"], over))
                worst_m = max(worst_m, math.dist(bag_pt, want))
            if m is None:
                differ("trajectory", "pose", row,
                       None if bag_pt is None else list(bag_pt), list(want))
        if isinstance(row.get("t"), (int, float)):
            dts.append((i, got["t"] - float(row["t"])))
    offset = sorted(d for _, d in dts)[len(dts) // 2] if dts else None
    jitter = max((abs(d - offset) for _, d in dts), default=None)
    if jitter is not None and jitter > T_JITTER_S:
        i = next(i for i, d in dts if abs(d - offset) > T_JITTER_S)
        differ("ticks", "t", rows[i], rb.rows[pairs[i]]["t"], rows[i]["t"])
    used = [b for b in pairs if b is not None]
    last_used = max(used) if used else -1
    past_end = sum(1 for b in used if b >= rb.evidenced)
    if last_used + 1 < rb.evidenced:
        # The Shield published after the log's last row.
        differ("ticks", "ticks", {"tick": None}, rb.evidenced, len(rows))
    skipped = sorted(set(range(last_used + 1)) - set(used))
    if skipped:
        r = rb.rows[skipped[0]]
        differ("ticks", "tick", {"tick": None, "t": r["t"]},
               f"action {r['_bag']['action_index']} in the mission's window", "no row ticked on it")
    tick_fields = [k for k in diffs if k != "pose"]
    return {
        "paired_by": how, "log_rows": len(rows), "compared": compared,
        "bag_ticks_evidenced": rb.evidenced, "ticks_past_bag_end": past_end,
        "rows_the_bag_marks_no_tick_for": sum(1 for b in pairs if b is None),
        "bag_actions_no_row_ticked_on": len(skipped),
        "ticks": {"verdict": ("differs" if tick_fields else
                              "incomplete" if absent or unchecked_without_intercept
                              else "identical"),
                  "differences": {k: diffs[k] for k in tick_fields},
                  "fields_compared": list(TICK_FIELDS_COMPARED),
                  # Each: how many log rows lacked the key, so it was not
                  # compared on them (never counted as agreeing).
                  "log_fields_absent": absent,
                  "rows_with_a_logged_violation_or_repair_and_no_intercept_unchecked": (
                      unchecked_without_intercept),
                  # Ticks with an intercept on which the FSM did not step: the
                  # row has no FSM key and the intercept's `fsm` is null.
                  "fsm_not_stepped_rows": fsm_unstepped,
                  "t_offset_ms": None if offset is None else round(offset * 1e3, 3),
                  "t_jitter_ms": None if jitter is None else round(jitter * 1e3, 3),
                  # How long before the node's first tick the recorder had
                  # logged the action it ran on (the node's lag at the start).
                  "first_action_logged_before_its_tick_ms": (
                      round((offset - dts[0][1]) * 1e3, 3) if dts and dts[0][0] == 0 else None)},
        "trajectory": {"verdict": ("differs" if pose["differs"] else
                                   "incomplete" if pose_unchecked else "identical"),
                       "against": ("trajectory.json (the pose message's own doubles)"
                                   if exact_traj else "flight_log.jsonl (3 decimals)"),
                       "points": sum(pose.values()), **pose,
                       "bag_order_max_error_m": round(worst_m, 4),
                       # X-11: which height a run over a DEM was compared by
                       # (absent for every run without one, as before).
                       **({} if not over_dem else {
                           "heights": ("above the run's DEM: the bag's height above "
                                       "home converted over it (terrain_relative_up)"
                                       if terrain is not None else
                                       "above home: the log's up_home against the bag's "
                                       "(the DEM was not available, so the conversion "
                                       "the Shield judged by was not checked)"),
                           "terrain_rows_not_compared": pose_unchecked})},
        "first_difference": first,
        "rows_used": last_used + 1,
        # Runs of ticks the log says streamed a setpoint and the bag holds no
        # /mavros/setpoint_raw/local message for (the adapter sent nothing).
        "executed_gaps": _spans(unsent),
    }


# The keys sitl/ros2_shield_node.py build_row writes together when its FSM
# stepped on the tick (fsm_out), and leaves out together when it did not.
FSM_ROW_KEYS = ("fsm_state_before", "fsm_state_after", "fsm_edge", "set_mode",
                "stop_illegal", "failsafe")


def fsm_not_stepped(row: dict, arm: str | None) -> bool:
    """A Shield-on row on which the node's FSM did not step: none of the keys
    build_row writes with an FSM output (the Shield-off arm writes
    `fsm_state_after: null` instead, so its rows are never this)."""
    return arm == "on" and not any(k in row for k in FSM_ROW_KEYS)


TICK_FIELDS_COMPARED = (
    "raw_body", "emitted_body", "setpoint", "mode", "touched", "executed",
    "violations, repairs, fsm_state_after (a tick with an intercept)",
    "violations, repairs (a tick with no intercept: none logged with the Shield on, "
    "no repair with it off)")


def _spans(rows: list[dict]) -> list[dict]:
    """Consecutive log rows (by tick number) as spans: first and last tick,
    their mission times, and how many ticks."""
    out: list[dict] = []
    for r in rows:
        k = r.get("tick")
        if out and isinstance(k, int) and k == out[-1]["to_tick"] + 1:
            out[-1].update(to_tick=k, t_to=r.get("t"), ticks=out[-1]["ticks"] + 1)
        else:
            out.append({"from_tick": k, "to_tick": k, "t_from": r.get("t"),
                        "t_to": r.get("t"), "ticks": 1})
    return out


def _mode_at_edge(s: BagStreams, got: dict, logged: Any) -> bool:
    """The log's mode is the bag's next or previous /mavros/state message: a
    mode change logged beside the tick, taken in the other order."""
    m = got["_bag"]["state_index"]
    return any(0 <= i < len(s.states) and s.states[i][1]["mode"] == logged
               for i in (m + 1, m - 1))


def _executed_differs(got: dict, row: dict) -> str | None:
    """What MAVROS was sent against what the log says was streamed; a string
    (the log's side) when they disagree."""
    ex, sent = got["executed"], row.get("emitted_body") is not None
    if (ex is None) == sent:
        return ("a setpoint was streamed (emitted_body)" if sent else
                "nothing was streamed (emitted_body null)")
    if ex is None or "not_converted" in ex or row.get("setpoint") not in ("pass", "brake"):
        return None
    want = ({"vx": 0.0, "vy": 0.0, "vz_up": 0.0, "yaw_rate": 0.0}
            if row.get("setpoint") == "brake" else row.get("emitted"))
    if not isinstance(want, dict) or X._agrees(ex, want):
        return None
    return f"emitted {want}"


# --------------------------------------------------------------------------- #
# one run
# --------------------------------------------------------------------------- #

@dataclass
class Episode:
    """A run's bag, and the records it is compared with (None when absent)."""
    name: str
    source: str
    bag_dir: Path | None
    bag_label: str | None = None        # where the bag is, when not a folder of the run
    rows: list | None = None
    trajectory: list | None = None
    kpi: dict | None = None
    priorities: dict | None = None
    priority_source: str | None = None
    arm: str | None = None
    manifest: dict | None = None        # manifest.json, compared with the bag's metadata
    launch_policy_hash: str | None = None       # generation 0's
    launch_policy_source: str | None = None
    not_from_bag: list = field(default_factory=list)
    bundle_signature: dict | None = None        # a bundle's read_replay signature status
    limits: list = field(default_factory=list)  # said before the bag is read
    adapter_log_lines: int | None = None        # adapter_log.jsonl: one line a setpoint sent
    # X-11: (ground, home MSL m) of a run flown over a DEM (metrics.json
    # `ground.up_ref` "terrain"), its rows' heights above it; None otherwise
    # or when the DEM could not be had (`terrain_why`).
    terrain: Any = None
    terrain_source: str | None = None
    terrain_why: str | None = None
    # THE CAMERA RAIL (2026-11-28): every request the run says its VLA was
    # sent (vla_captures.jsonl, else vla_steps.jsonl), and which file.
    vla_requests: list | None = None
    vla_requests_source: str | None = None


def _rel(p: Path | str) -> str:
    """A path as the records carry it: relative to this checkout when it is
    under it, else as it was given."""
    roots = [ROOT]
    if ROOT.parent.name == "worktrees" and ROOT.parent.parent.name == ".claude":
        roots.append(ROOT.parents[2])     # a worktree reading the main checkout's runs
    for root in roots:
        try:
            return Path(p).resolve().relative_to(root).as_posix()
        except (ValueError, OSError):
            continue
    return Path(p).as_posix()


def _checkout_roots() -> list[Path]:
    """Where a run's repo-relative ground path may be: this checkout, and
    the main checkout when this is a worktree of it (as `_rel`)."""
    roots = [ROOT]
    if ROOT.parent.name == "worktrees" and ROOT.parent.parent.name == ".claude":
        roots.append(ROOT.parents[2])
    return roots


def _dem_of_run(metrics: Any) -> tuple[dict | None, str | None]:
    """({"ref": {path, sha256}, "home_msl_m"} of the DEM a run's metrics.json
    says its heights are above, or None; why not, or None). A run without
    a ground, or over a flat one (`up_ref` "home"), has none and no reason:
    its heights are above home, as the bag's are."""
    g = metrics.get("ground") if isinstance(metrics, dict) else None
    if not isinstance(g, dict) or g.get("up_ref") != "terrain":
        return None, None
    from guardrail.replay import run_ground_ref
    ref = run_ground_ref(metrics)
    home = g.get("home_msl_m")
    if not ref or not ref.get("path") or not ref.get("sha256"):
        return None, "metrics.json's ground names no file and sha256"
    if not isinstance(home, (int, float)) or isinstance(home, bool) \
            or not math.isfinite(float(home)):
        return None, "metrics.json's ground states no home elevation (home_msl_m)"
    return {"ref": ref, "home_msl_m": float(home)}, None


def _place_dem(dem: dict, data: bytes, frame_origin, where: str):
    """(ground, why not): the DEM file `data` checked against the run's
    sha256 and placed in the policy's frame, as the node placed it."""
    from guardrail.terrain import load_ground
    got = hashlib.sha256(data).hexdigest()
    if got != dem["ref"]["sha256"]:
        return None, (f"{where} hashes to {got}, the run recorded "
                      f"{dem['ref']['sha256']}: not the ground the run flew over")
    with tempfile.TemporaryDirectory(prefix="rfb_ground_") as d:
        f = Path(d) / Path(dem["ref"]["path"]).name
        f.write_bytes(data)
        try:
            return load_ground(f, frame_origin), None
        except (ValueError, OSError, KeyError) as e:
            return None, (f"{where} cannot be placed in the policy's frame: "
                          f"{type(e).__name__}: {e}")


def _set_terrain(ep: "Episode", dem: dict | None, why: str | None, ground,
                 source: str) -> None:
    if dem is None and why is None:
        return
    if ground is None:
        ep.terrain_why = why
        ep.limits.append(
            f"the run's heights are above a DEM (metrics.json ground up_ref terrain) and "
            f"that DEM was not had here: {why}. Its poses are compared by the log's "
            f"up_home (the height above home, 3 decimals), so the conversion the Shield "
            f"judged by is not checked")
        return
    ep.terrain = (ground, dem["home_msl_m"])
    ep.terrain_source = (f"{source} {dem['ref']['path']} (sha256 {dem['ref']['sha256']}), "
                         f"home {dem['home_msl_m']:g} m MSL from metrics.json")
    ep.not_from_bag.append(f"the DEM the run flew over ({ep.terrain_source}): the bag's "
                           f"height above home converted to the log's height above it")


def _jsonl(text: str) -> list[dict]:
    return [json.loads(line) for line in text.splitlines() if line.strip()]


def _json_file(p: Path) -> Any:
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def find_bag(run: Path) -> Path | None:
    for name in BAG_DIRS:
        if (run / name / "metadata.yaml").is_file():
            return run / name
    return None


def _last_generation_priorities(policies: dict) -> dict | None:
    """rule id -> priority of the last generation: the policy the node scored
    kpi.json with (guardrail.kpi.rule_priorities at the end of the flight)."""
    return K.rule_priorities(policies[max(policies)]) if policies else None


def _launch_policy(ep: Episode, policies: dict, source: str) -> None:
    """The hash of the first generation: what a launch's policy hash in the
    bag's metadata is compared with."""
    try:
        ep.launch_policy_hash = str(policies[min(policies)].policy_hash)
        ep.launch_policy_source = source
    except Exception:                                            # noqa: BLE001
        pass


def load_run(run: Path) -> Episode:
    """A run folder: its bag/ (or episode.bag2/) and the records beside it."""
    from guardrail.replay import _generation_files, generation_table
    ep = Episode(name=run.name, source=_rel(run), bag_dir=find_bag(run))
    log = run / "flight_log.jsonl"
    if log.is_file():
        ep.rows = _jsonl(log.read_text(encoding="utf-8"))
        ep.not_from_bag.append("flight_log.jsonl (compared with, after the rebuild)")
    traj = _json_file(run / "trajectory.json")
    if isinstance(traj, list):
        ep.trajectory = traj
        ep.not_from_bag.append("trajectory.json (compared with)")
    kpi = _json_file(run / "kpi.json")
    if isinstance(kpi, dict):
        ep.kpi = kpi
        ep.not_from_bag.append("kpi.json (compared with)")
    try:
        _, policies, problems = generation_table(_generation_files(run))
    except Exception:                                            # noqa: BLE001
        policies, problems = {}, ["unreadable"]
    if policies and not problems:
        ep.priorities = _last_generation_priorities(policies)
        ep.priority_source = f"policy_g{max(policies)}.json (the last generation)"
        ep.not_from_bag.append(f"{ep.priority_source}: rule priorities")
        _launch_policy(ep, policies, f"policy_g{min(policies)}.json (generation "
                                     f"{min(policies)}: the policy the flight began with)")
    man = _json_file(run / "manifest.json")
    if isinstance(man, dict):
        ep.manifest = man
    for name in ("vla_captures.jsonl", "vla_steps.jsonl"):
        # THE CAMERA RAIL: the requests sent, the warm-up's included in
        # vla_captures.jsonl (vla_steps.jsonl names the mission's only)
        if (run / name).is_file():
            ep.vla_requests = [r for r in _jsonl((run / name).read_text(encoding="utf-8"))
                               if r.get("front_jpg_sha256")]
            ep.vla_requests_source = name      # named by replay_camera, which reads it
            break
    adapter = run / "adapter_log.jsonl"
    if adapter.is_file():
        # The MAVLink adapter writes one line per setpoint it sent MAVROS
        # (sitl/mavlink_adapter_node.py _on_setpoint): its own count, beside
        # the recorder's of /mavros/setpoint_raw/local.
        with adapter.open(encoding="utf-8") as fh:
            ep.adapter_log_lines = sum(1 for line in fh if line.strip())
        ep.not_from_bag.append("adapter_log.jsonl (its line count, beside the bag's "
                               "executed setpoints)")
    metrics = _json_file(run / "metrics.json")
    if isinstance(metrics, dict) and metrics.get("shield") in ("on", "off"):
        ep.arm = metrics["shield"]
        ep.not_from_bag.append("metrics.json `shield` (the arm, to say what a Shield-off "
                               "bag cannot carry)")
    dem, why = _dem_of_run(metrics)
    ground = None
    if dem is not None:
        rel = Path(dem["ref"]["path"])
        full = next((p for p in ([rel] if rel.is_absolute() else
                                 [r / rel for r in _checkout_roots()]) if p.is_file()), None)
        if full is None:
            why = f"the ground file {rel.as_posix()} is not in this checkout"
        elif not policies or problems:
            why = ("the run's policy generations are missing or disagree, so the frame "
                   "the node placed the DEM in is not known")
        else:
            # The node placed the DEM in the frame of the policy it launched
            # with (generation 0).
            ground, why = _place_dem(dem, full.read_bytes(),
                                     policies[min(policies)].frame_origin, str(full))
    _set_terrain(ep, dem, why, ground, "the file")
    return ep


def load_bundle(path: Path, into: Path, *, trust_store: Any = None,
                require_signature: bool = False) -> Episode:
    """A replay bundle (guardrail.replay): its verified bag members unpacked
    into `into`, and the log, KPI table and generations it carries.

    The digests prove the members agree with the index the bundle carries,
    which a consistent rewrite would too: the signature's status goes into
    the record, an unverified one is a limit of the verdict, and
    `require_signature` refuses it (as verify_replay does for KPI evidence)."""
    from guardrail.bundle import SIG_VERIFIED
    from guardrail.replay import BAG_DIR, EPISODE, read_replay
    try:
        got = read_replay(path, trust_store)
    except (ValueError, KeyError, tarfile.TarError, OSError, EOFError) as e:
        # EOFError: a truncated .tar.gz, which gzip raises past tarfile.
        raise ReplayError(f"{path}: {type(e).__name__}: {e}") from None
    sig = dict(got.get("signature") or {"status": "unknown", "signed_by": None,
                                        "detail": "read_replay returned no signature"})
    if require_signature and sig.get("status") != SIG_VERIFIED:
        raise ReplayError(f"{path}: signature {str(sig.get('status')).upper()} "
                          f"({sig.get('detail')}): a signed bundle was required, and the "
                          f"digests alone cannot rule out a consistent forgery")
    declared = got["index"].get("members") or {}
    prefix = EPISODE + BAG_DIR + "/"
    ep = Episode(name=path.name.replace(".replay.tar.gz", ""), source=_rel(path),
                 bag_dir=None, rows=got["rows"], kpi=got["kpi"], bundle_signature=sig)
    ep.not_from_bag += ["the bundle's flight_log.jsonl (compared with)",
                        "the bundle's kpi.json (compared with)"]
    if sig.get("status") != SIG_VERIFIED:
        ep.limits.append(
            f"the bundle's signature is {str(sig.get('status')).upper()} "
            f"({sig.get('detail')}): its digests show the log, the KPI table and the bag "
            f"agree with the index it carries, which a consistent rewrite of all three "
            f"would also do")
    with tarfile.open(path, "r:gz") as tar:
        for name in got["bag_files"]:
            data = tar.extractfile(name).read()
            if hashlib.sha256(data).hexdigest() != declared.get(name):
                raise ReplayError(f"{path}: {name} does not match its digest")
            # A rosbag2 folder is flat: each file by its own name only.
            (into / Path(name[len(prefix):]).name).write_bytes(data)
        caps = EPISODE + "vla_captures.jsonl"
        if caps in declared:
            # THE CAMERA RAIL: the requests sent, digest-checked as the bag is
            data = tar.extractfile(caps).read()
            if hashlib.sha256(data).hexdigest() != declared[caps]:
                raise ReplayError(f"{path}: {caps} does not match its digest")
            ep.vla_requests = [r for r in _jsonl(data.decode("utf-8"))
                               if r.get("front_jpg_sha256")]
            ep.vla_requests_source = "the bundle's vla_captures.jsonl"
    if (into / "metadata.yaml").is_file():
        ep.bag_dir = into
        ep.bag_label = f"{prefix} in the bundle (digests checked; signature {sig.get('status')})"
    pols, problems = dict(got.get("generation_policies") or {}), got.get("generation_problems")
    if problems:
        # As load_run: generations that disagree give no priority and no
        # launch policy (the last policy is not generation 0's).
        ep.limits.append("the bundle's policy generations do not agree ("
                         + "; ".join(str(p) for p in problems) + "): no rule priority "
                         "and no launch policy hash is taken from them")
        ep.launch_policy_source = ("generation 0 of the bundle's policy (its generation "
                                   "files do not agree)")
    elif pols:
        ep.priorities = _last_generation_priorities(pols)
        ep.priority_source = "the bundle's last policy generation"
        ep.not_from_bag.append(f"{ep.priority_source}: rule priorities")
        _launch_policy(ep, pols, f"the bundle's policy generation {min(pols)} (the "
                                 f"policy the flight began with)")
    else:
        # No generation files: the bundle's policy is the one kpi.json was
        # scored with (verify_replay checks it against manifest.json), but
        # whether the flight began with it is not recorded.
        ep.priorities = K.rule_priorities(got["policy"])
        ep.priority_source = "the bundle's policy (it carries no generation files)"
        ep.not_from_bag.append(f"{ep.priority_source}: rule priorities")
        ep.launch_policy_source = ("generation 0 of the bundle's policy (it carries no "
                                   "generation files, so the policy the flight began "
                                   "with is not recorded)")
    if isinstance(got.get("manifest"), dict):
        ep.manifest = got["manifest"]
    arm = (got["metrics"] or {}).get("shield")
    if arm in ("on", "off"):
        ep.arm = arm
        ep.not_from_bag.append("the bundle's metrics.json `shield` (the arm)")
    dem, why = _dem_of_run(got["metrics"])
    ground = None
    if dem is not None:
        gidx = got["index"].get("ground")
        if not (isinstance(gidx, dict) and gidx.get("carried")) \
                or got.get("ground_bytes") is None:
            why = ("the bundle does not carry it (written before 2026-11-18, or the "
                   "run's ground names no file)")
        elif gidx.get("path") != dem["ref"]["path"]:
            why = (f"the bundle carries {gidx.get('path')}, the run's metrics.json "
                   f"names {dem['ref']['path']}")
        else:
            ground, why = _place_dem(dem, got["ground_bytes"], got["policy"].frame_origin,
                                     f"the bundle's {gidx.get('member')}")
    _set_terrain(ep, dem, why, ground, "the bundle's")
    return ep


def replay(ep: Episode) -> tuple[dict, list[dict] | None]:
    """(the verdict record of one episode, its rebuilt ticks or None)."""
    rec: dict[str, Any] = {"run": ep.name, "source": ep.source, "verdict": None,
                           "first_difference": None}
    try:
        if ep.bag_dir is None:
            raise ReplayError(f"no rosbag2 here ({' or '.join(d + '/' for d in BAG_DIRS)} "
                              f"with a metadata.yaml)")
        s = read_streams(ep.bag_dir)
        if is_camera_rail(s):
            return replay_camera(ep, s), None
        rb = rebuild(s)
        start = log_start(s, rb, ep.rows)
        bag_first = rb.window["first_tick"]["action_index"]
        if start is not None:
            rb = rebuild(s, start)
    except ReplayError as e:
        rec.update(verdict="not_replayable", why=str(e))
        return rec, None
    rec["bag"] = {"dir": ep.bag_label or ep.bag_dir.name, "reader": s.reader,
                  "messages": sum(s.topics.values()),
                  "topics_read": {t: s.topics.get(t, 0) for t in READ_TOPICS},
                  "problems": s.problems}
    if ep.bundle_signature is not None:
        rec["bag"]["bundle_signature"] = ep.bundle_signature
    if ep.adapter_log_lines is not None:
        rec["adapter_log"] = {"setpoints_sent": ep.adapter_log_lines,
                              "executed_in_bag": len(s.executed),
                              "agree": ep.adapter_log_lines == len(s.executed)}
    rec["window"] = rb.window
    rec["account"] = rb.account
    rec["not_from_the_bag"] = ep.not_from_bag
    limits: list[str] = list(ep.limits)
    if start is not None:
        skipped = rb.window["actions_no_tick_ran_on_at_the_start"]
        limits.append(
            f"the first tick is the flight log's (action {start[0] + 1}, its first "
            f"action_seq), not the bag's own placement (action {bag_first}): the node's "
            f"first tick ran on an action the recorder logged before the one ahead of "
            f"the Shield's first message"
            + (f", and no tick ran on action(s) {skipped}" if skipped else ""))
    n = rb.evidenced
    if ep.rows is None:
        rec["compared_with_the_log"] = None
        limits.append("no flight_log.jsonl: the ticks and the trajectory are rebuilt, not compared")
        first = None
        past_end = 0
    else:
        if not ep.rows:
            rec.update(verdict="not_replayable",
                       why="the flight log holds no rows: nothing to compare the bag with")
            return rec, rb.rows[:n]
        cmp_ = compare_ticks(s, rb, ep.rows, ep.trajectory, arm=ep.arm, terrain=ep.terrain)
        first = cmp_.pop("first_difference")
        n = max(n, cmp_.pop("rows_used"))
        past_end = cmp_["ticks_past_bag_end"]
        rec["compared_with_the_log"] = cmp_
        if past_end:
            limits.append(
                f"{past_end} tick(s) after the Shield's last message: nothing was "
                f"published on them, so the bag holds their actions and poses but not "
                f"that the node ticked; their number is the flight log's")
        absent = cmp_["ticks"]["log_fields_absent"]
        if absent:
            limits.append("the flight log lacks keys the tick comparison needs, so they "
                          "were not compared on those rows: " + ", ".join(
                              f"{k} ({n} row(s))" for k, n in sorted(absent.items())))
        gaps = cmp_["executed_gaps"]
        if gaps:
            sent = ep.adapter_log_lines
            limits.append(
                f"{sum(g['ticks'] for g in gaps)} tick(s) in {len(gaps)} span(s) "
                f"(the first: ticks {gaps[0]['from_tick']}-{gaps[0]['to_tick']}, "
                f"t {gaps[0]['t_from']}-{gaps[0]['t_to']} s) published a setpoint on "
                f"{SETPOINT_TOPIC} that MAVROS was never sent: the flight log's "
                f"emitted_body is what the Shield published, not what reached the "
                f"autopilot"
                + ("" if sent is None else
                   f"; the adapter's own log holds {sent} sent setpoint(s), the bag "
                   f"{len(s.executed)} executed message(s)"
                   + (" (they agree: the adapter did not send them)"
                      if sent == len(s.executed) else " (they disagree)")))
        unchecked = cmp_["ticks"][
            "rows_with_a_logged_violation_or_repair_and_no_intercept_unchecked"]
        if unchecked:
            limits.append(f"{unchecked} log row(s) name a violation or a repair on a tick "
                          f"with no intercept, and the arm is unknown (no metrics.json "
                          f"`shield`): whether the bag should hold an intercept is not known")
        if cmp_["trajectory"].get("terrain_rows_not_compared"):
            limits.append(
                f"{cmp_['trajectory']['terrain_rows_not_compared']} log row(s) hold a "
                f"height above a DEM the replay does not have and no up_home: their "
                f"pose was not compared")
        nb = cmp_["trajectory"]["next"] + cmp_["trajectory"]["previous"]
        if nb:
            limits.append(
                f"{nb} of {cmp_['trajectory']['points']} logged points are the bag's "
                f"next or previous pose message, not the last logged before the tick's "
                f"action: the bag does not say which message a tick consumed")
    used = rb.rows[:n]
    rec["rebuilt"] = {
        "ticks": n, "evidenced_by_the_bag": rb.evidenced,
        "setpoint": {k: sum(1 for r in used if r["setpoint"] == k)
                     for k in ("pass", "brake", "none")},
        "with_a_published_setpoint": sum(1 for r in used if r["emitted_body"] is not None),
        "with_an_executed_setpoint": sum(1 for r in used if r["executed"] is not None),
        "with_an_intercept": sum(1 for r in used if r["touched"]),
        "modes": {m: sum(1 for r in used if r["mode"] == m)
                  for m in sorted({str(r["mode"]) for r in used})},
        "path_m": round(sum(math.dist((a["x"], a["y"], a["up"]), (b["x"], b["y"], b["up"]))
                            for a, b in zip(used, used[1:])
                            if a["x"] is not None and b["x"] is not None), 3),
    }
    kp = compare_kpis(used, ep.kpi, ep.priorities, arm=ep.arm, past_end=past_end)
    rec["kpi"] = kp
    if first is None:
        first = kp["first_difference"]
    kp.pop("first_difference")
    man = compare_manifest(s.custom_data, ep.manifest, ep.launch_policy_hash,
                           ep.launch_policy_source)
    if first is None:
        first = man["first_difference"]
    man.pop("first_difference")
    rec["manifest_in_the_bag"] = man
    frames = compare_manifest_frames(s, ep.manifest, ep.launch_policy_hash,
                                     ep.launch_policy_source)
    if first is None:
        first = frames["first_difference"]
    frames.pop("first_difference")
    rec["manifest_in_bag"] = frames
    if frames["verdict"] == "absent":
        limits.append(f"no manifest end frame on {MANIFEST_FRAME_TOPIC}: "
                      + frames["why"].split(": ", 1)[-1])
    if man["verdict"] == "absent":
        limits.append("no manifest field is in this bag (recorded without --custom-data); "
                      "manifest.json beside it is the only record of the six fields")
    else:
        rec["not_from_the_bag"] = ep.not_from_bag + [
            "manifest.json and generation 0 of the policy (compared with the bag's "
            "custom_data)"]
        limits.append("the bag's metadata holds the manifest fields known at launch only: "
                      + ", ".join(sorted(man["not_known_at_launch"]))
                      + " are in no bag")
    rec["limits"] = limits
    rec["first_difference"] = first
    cmp_log = rec.get("compared_with_the_log") or {}
    partial = (cmp_log.get("ticks", {}).get("verdict") == "incomplete"
               or cmp_log.get("trajectory", {}).get("verdict") == "incomplete")
    rec["verdict"] = ("differs" if first is not None else
                      "incomplete" if partial else "identical")
    if ep.rows is None or ep.kpi is None:
        rec["verdict_covers"] = ("the bag was rebuilt; " +
                                 ("no flight log" if ep.rows is None else "the flight log") +
                                 (" and no kpi.json" if ep.kpi is None else " and kpi.json") +
                                 " to compare with")
    return rec, used


CAMERA_LIMIT = ("the camera rail's pilot, Shield and link share one process: no "
                f"{ACTION_TOPIC} carries its ticks, so the tick rebuild and the KPI "
                f"re-derivation (the ROS 2 rail's) are not run on this bag; the bag "
                f"is checked for the observations the VLA was sent, the manifest "
                f"frames and the setpoints MAVROS was sent")


def replay_camera(ep: Episode, s: BagStreams) -> dict:
    """THE CAMERA RAIL's record of one episode (module docstring): the
    observation layer, the manifest frames and the executed count."""
    rec: dict[str, Any] = {"run": ep.name, "source": ep.source, "mode": "camera_rail",
                           "verdict": None, "first_difference": None}
    rec["bag"] = {"dir": ep.bag_label or ep.bag_dir.name, "reader": s.reader,
                  "messages": sum(s.topics.values()),
                  "topics_read": {t: s.topics.get(t, 0)
                                  for t in READ_TOPICS + CAMERA_READ_TOPICS},
                  "problems": s.problems}
    if ep.bundle_signature is not None:
        rec["bag"]["bundle_signature"] = ep.bundle_signature
    # The requests' record is read here only (a ROS 2 rail run with a VLA
    # bridge keeps one too, and its replay never compares it).
    rec["not_from_the_bag"] = ep.not_from_bag + (
        [f"{ep.vla_requests_source} (the requests sent, compared with the bag's "
         f"observations)"] if ep.vla_requests_source else [])
    limits: list[str] = list(ep.limits) + [CAMERA_LIMIT]
    obs = compare_observations(s, ep.vla_requests, ep.vla_requests_source)
    first = obs.pop("first_difference")
    rec["observation"] = obs
    if obs["verdict"] in ("absent", "not_compared"):
        limits.append(f"observation not compared: {obs['why']}")
    if obs.get("left_out_by_the_trim"):
        limits.append(f"{obs['left_out_by_the_trim']} warm-up request(s), sent disarmed "
                      f"before the start frame, are not in this trimmed bag (left out with "
                      f"the bring-up, guardrail/episode_bag.py); the run's bag/ holds them")
    frames = compare_manifest_frames(s, ep.manifest, ep.launch_policy_hash,
                                     ep.launch_policy_source)
    if first is None:
        first = frames["first_difference"]
    frames.pop("first_difference")
    rec["manifest_in_bag"] = frames
    if frames["verdict"] == "absent":
        limits.append(f"no manifest end frame on {MANIFEST_FRAME_TOPIC}: "
                      + frames["why"].split(": ", 1)[-1])
    flown = (None if ep.rows is None else
             sum(1 for r in ep.rows if r.get("flown") or r.get("setpoint") == "pass"))
    rec["executed"] = {
        "setpoints_in_bag": {EXECUTED_TOPIC: len(s.executed), SETPOINT_TOPIC: len(s.setpoints)},
        "action_record_copies": {PAS_SAFE_TOPIC: len(s.pas_safe), PAS_RAW_TOPIC: len(s.pas_raw)},
        "log_rows_that_flew_a_setpoint": flown,
        "note": ("reported, not compared: the hover before the mission streams setpoints "
                 "too (hover_log.jsonl), so the bag holds at least the log's count")}
    rec["limits"] = limits
    rec["first_difference"] = first
    layers = (obs["verdict"], frames["verdict"])
    # identical only with both layers identical (module docstring, THE
    # CAMERA RAIL): a camera-rail bag without its manifest frames is not
    # read as a whole one
    rec["verdict"] = ("differs" if first is not None or "differs" in layers else
                      "identical" if layers == ("identical", "identical") else "incomplete")
    return rec


def replay_path(path: Path, *, trust_store: Any = None,
                require_signature: bool = False) -> tuple[dict, list[dict] | None]:
    """A run folder or a .replay.tar.gz bundle. `trust_store` and
    `require_signature` are a bundle's, as guardrail.replay.verify_replay
    takes them; a run folder carries no signature, so requiring one refuses it."""
    if path.is_dir():
        if require_signature:
            return {"run": path.name, "source": _rel(path), "verdict": "not_replayable",
                    "first_difference": None,
                    "why": "a signed bundle was required; a run folder carries no "
                           "signature"}, None
        return replay(load_run(path))
    if path.is_file() and path.name.endswith(".tar.gz"):
        with tempfile.TemporaryDirectory(prefix="replay-from-bag-") as td:
            try:
                ep = load_bundle(path, Path(td), trust_store=trust_store,
                                 require_signature=require_signature)
            except ReplayError as e:
                return {"run": path.name, "source": _rel(path), "verdict": "not_replayable",
                        "first_difference": None, "why": str(e)}, None
            return replay(ep)
    return {"run": path.name, "source": _rel(path), "verdict": "not_replayable",
            "first_difference": None,
            "why": "neither a run folder nor a .replay.tar.gz bundle"}, None


# --------------------------------------------------------------------------- #
# a campaign
# --------------------------------------------------------------------------- #

def campaign_runs(path: Path) -> list[Path]:
    """The run folders a hil campaign accepted, from its sweep.json (`path`,
    or the folder holding it): every result with a `run` that is not an
    error, as tools/kpi_report.py load_campaign takes them. A run whose
    stored path is gone is looked for beside the summary's folder."""
    sw = path / "sweep.json" if path.is_dir() else path
    doc = _json_file(sw)
    if not isinstance(doc, dict) or not isinstance(doc.get("results"), list):
        raise ReplayError(f"{sw}: not an experiments/sweep_scenarios.py result (no `results`)")
    out: list[Path] = []
    for r in doc["results"]:
        if not r.get("run") or r.get("status") == "error":
            continue
        p = Path(str(r["run"]))
        if not p.is_dir():
            moved = sw.parent.parent / p.parent.name / p.name
            p = moved if moved.is_dir() else p
        out.append(p)
    return out


def summarise(records: list[dict], command: str, seconds: float,
              scope: dict | None = None) -> dict:
    """The campaign summary: the count per verdict and per layer, each KPI
    field's account over the runs, the limits, and every first difference.
    A field whose count takes ticks from the flight log on some run (the
    mission's end, after the Shield's last message) says on how many runs and
    how many ticks; it is never summed up as from the bag alone. `scope`:
    which runs these are (the campaigns and how many runs each accepted), so
    a trial on a few runs cannot read as a campaign's count."""
    by: dict[str, int] = {}
    layers = {"ticks": {}, "trajectory": {}, "kpi": {}, "manifest_in_the_bag": {},
              "manifest_in_bag": {}, "observation": {}}
    fields: dict[str, dict] = {}
    totals = {"ticks": 0, "ticks_evidenced_by_the_bag": 0, "ticks_past_bag_end": 0,
              "runs_whose_end_is_not_in_the_bag": 0, "pose_points": 0, "pose_exact": 0,
              "pose_neighbour": 0, "pose_differs": 0,
              "rows_the_bag_marks_no_tick_for": 0}
    firsts, not_replayable, per_run = [], [], []
    reader = None
    for rec in records:
        v = rec["verdict"]
        by[v] = by.get(v, 0) + 1
        row = {"run": rec["run"], "verdict": v}
        if v == "not_replayable":
            not_replayable.append({"run": rec["run"], "why": rec.get("why")})
            per_run.append(row)
            continue
        reader = reader or (rec.get("bag") or {}).get("reader")
        if rec.get("mode") == "camera_rail":
            # THE CAMERA RAIL: the observation layer and the manifest frames
            # only (no tick rebuild, no KPI re-derivation)
            row["mode"] = "camera_rail"
            for layer, key in (("observation", "observation"),
                               ("manifest_in_bag", "manifest_in_bag")):
                lv = (rec.get(key) or {}).get("verdict")
                if lv:
                    layers[layer][lv] = layers[layer].get(lv, 0) + 1
                    row[layer] = lv
            if rec["first_difference"] is not None:
                firsts.append({"run": rec["run"], **rec["first_difference"]})
            per_run.append(row)
            continue
        c = rec.get("compared_with_the_log")
        if c:
            for layer in ("ticks", "trajectory"):
                lv = c[layer]["verdict"]
                layers[layer][lv] = layers[layer].get(lv, 0) + 1
            tr = c["trajectory"]
            totals["ticks"] += c["log_rows"]
            totals["ticks_past_bag_end"] += c["ticks_past_bag_end"]
            totals["runs_whose_end_is_not_in_the_bag"] += bool(c["ticks_past_bag_end"])
            totals["rows_the_bag_marks_no_tick_for"] += c["rows_the_bag_marks_no_tick_for"]
            totals["pose_points"] += tr["points"]
            totals["pose_exact"] += tr["exact"]
            totals["pose_neighbour"] += tr["next"] + tr["previous"]
            totals["pose_differs"] += tr["differs"]
            row.update(ticks=c["ticks"]["verdict"], trajectory=tr["verdict"],
                       log_rows=c["log_rows"], ticks_past_bag_end=c["ticks_past_bag_end"])
        totals["ticks_evidenced_by_the_bag"] += rec["rebuilt"]["evidenced_by_the_bag"]
        kp = rec["kpi"]
        layers["kpi"][kp["verdict"]] = layers["kpi"].get(kp["verdict"], 0) + 1
        row["kpi"] = kp["verdict"]
        mv = (rec.get("manifest_in_the_bag") or {}).get("verdict")
        if mv:
            layers["manifest_in_the_bag"][mv] = layers["manifest_in_the_bag"].get(mv, 0) + 1
            row["manifest_in_the_bag"] = mv
        fv = (rec.get("manifest_in_bag") or {}).get("verdict")
        if fv:
            layers["manifest_in_bag"][fv] = layers["manifest_in_bag"].get(fv, 0) + 1
            row["manifest_in_bag"] = fv
        for name, f in kp["fields"].items():
            acc = fields.setdefault(name, {"source": FROM_BAG.get(name, f["source"]),
                                           "equal": 0, "differs": 0, "not_on_this_run": 0,
                                           "not_compared": 0})
            if f.get("ticks_from_the_log"):
                # Kept per field: on such a run the count is partly the log's.
                acc["runs_with_ticks_from_the_log"] = acc.get(
                    "runs_with_ticks_from_the_log", 0) + 1
                acc["ticks_from_the_log"] = (acc.get("ticks_from_the_log", 0)
                                             + f["ticks_from_the_log"])
            if name in INFERRED:
                acc.setdefault("inferred", INFERRED[name])
            if f["source"] == "not from the bag":
                acc.setdefault("why", f.get("why"))
                acc["not_compared"] += 1
            elif "not_on_this_run" in f:
                acc["not_on_this_run"] += 1
            elif "equal" in f:
                acc["equal" if f["equal"] else "differs"] += 1
            else:
                acc["not_compared"] += 1
        if rec["first_difference"] is not None:
            firsts.append({"run": rec["run"], **rec["first_difference"]})
        per_run.append(row)
    for acc in fields.values():
        n = acc.get("runs_with_ticks_from_the_log")
        if n:
            runs = sum(acc[k] for k in ("equal", "differs", "not_on_this_run", "not_compared"))
            acc["source"] = (f"{acc['source']} + flight_log.jsonl on {n} of {runs} run(s): "
                             f"{acc['ticks_from_the_log']} tick(s) after the Shield's last "
                             f"message, which the bag does not show the node ticked on, "
                             f"are counted from the log")
    if scope is None:
        scope = {"what": f"{len(records)} run(s) named on the command line: not a "
                         f"campaign's count"}
    return {
        "_what": ("Each run's ticks, trajectory and KPI table rebuilt from its rosbag2 "
                  "alone (tools/replay_from_bag.py) and compared with its flight log, "
                  "trajectory.json and kpi.json. Not a re-flight and not a bit-for-bit "
                  "replay: the Shield and the FSM are not run again."),
        "_command": command, "_seconds": round(seconds, 1), "reader": reader,
        "scope": scope, "runs": len(records), "verdicts": by, "layers": layers, "totals": totals,
        "kpi_fields": fields,
        "first_differences": firsts, "not_replayable": not_replayable, "per_run": per_run,
    }


def _dump(path: Path, doc: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(X.json_safe(doc), fh, indent=1)
        fh.write("\n")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="*", help="run folders (with bag/ or episode.bag2/) or "
                    ".replay.tar.gz bundles")
    ap.add_argument("--campaign", action="append", default=[], metavar="DIR_OR_SWEEP_JSON",
                    help="every run a hil campaign's sweep.json accepted; repeatable")
    ap.add_argument("--out", default=None, metavar="DIR",
                    help="write <run>.replay_from_bag.json per run and summary.json here "
                         "(nothing is ever written into a run folder)")
    ap.add_argument("--write-ticks", action="store_true",
                    help="with --out: also <run>.bag_ticks.jsonl, the rebuilt ticks")
    ap.add_argument("--limit", type=int, default=None, help="only the first N runs")
    a = ap.parse_args(argv)
    paths = [Path(p) for p in a.runs]
    campaigns = []
    try:
        for c in a.campaign:
            got = campaign_runs(Path(c))
            campaigns.append({"campaign": _rel(c), "runs_accepted": len(got)})
            paths += got
    except ReplayError as e:
        print(f"replay_from_bag: {e}", file=sys.stderr)
        return 2
    if a.limit is not None:
        paths = paths[: max(0, a.limit)]
    whole = bool(campaigns) and len(paths) == len(a.runs) + sum(
        c["runs_accepted"] for c in campaigns)
    scope = {"campaigns": campaigns, "runs_named": len(a.runs), "limit": a.limit,
             "runs": len(paths),
             "what": (f"every run {len(campaigns)} campaign(s) accepted"
                      + (f", and {len(a.runs)} named on the command line" if a.runs else "")
                      if whole else
                      f"{len(paths)} run(s), not every run of a campaign: a trial, not a "
                      f"campaign's count")}
    if not paths:
        ap.error("no run given (a run folder, a bundle, or --campaign)")
    if a.write_ticks and not a.out:
        ap.error("--write-ticks needs --out")
    if not X.have_rosbags():
        print(f"replay_from_bag: `rosbags` is not installed ({X.ROSBAGS_INSTALL_HINT})",
              file=sys.stderr)
        return 3
    out = Path(a.out) if a.out else None
    started = time.time()
    records = []
    for i, p in enumerate(paths, 1):
        rec, ticks = replay_path(p)
        records.append(rec)
        fd = rec.get("first_difference")
        tail = (f": {rec.get('why')}" if rec["verdict"] == "not_replayable" else
                f": first at {fd['layer']}.{fd['field']}, tick {fd['tick']}" if fd else "")
        print(f"[{i}/{len(paths)}] {rec['verdict']:14s} {rec['run']}{tail}", flush=True)
        if out is not None:
            _dump(out / f"{rec['run']}.replay_from_bag.json", rec)
            if a.write_ticks and ticks is not None:
                with open(out / f"{rec['run']}.bag_ticks.jsonl", "w", encoding="utf-8",
                          newline="\n") as fh:
                    for r in ticks:
                        fh.write(json.dumps(X.json_safe(r)) + "\n")
    cmd = " ".join(["python tools/replay_from_bag.py", *(_rel(p) for p in a.runs),
                    *(f"--campaign {_rel(c)}" for c in a.campaign),
                    *([f"--out {_rel(out)}"] if out is not None else []),
                    *(["--write-ticks"] if a.write_ticks else []),
                    *([f"--limit {a.limit}"] if a.limit is not None else [])])
    summary = summarise(records, cmd, time.time() - started, scope)
    if out is not None:
        _dump(out / "summary.json", summary)
    print(f"\n{summary['runs']} run(s): " + ", ".join(f"{n} {v}" for v, n in
                                                      sorted(summary["verdicts"].items())))
    print(f"  scope: {scope['what']}")
    for layer, counts in summary["layers"].items():
        if counts:
            print(f"  {layer}: " + ", ".join(f"{n} {v}" for v, n in sorted(counts.items())))
    if out is not None:
        print(f"  written to {_rel(out)}")
    if summary["verdicts"].get("not_replayable") or summary["verdicts"].get("incomplete"):
        return 2
    return 1 if summary["verdicts"].get("differs") else 0


if __name__ == "__main__":
    sys.exit(main())
