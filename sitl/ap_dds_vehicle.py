"""
The Shield node's vehicle I/O on ArduPilot's own DDS interface (ARCH-08,
AP_DDS migration stage 2): the names and the pure conversions, no ROS.

    sitl/ros2_shield_node.py --vehicle-io ap_dds      (default: mavros)

Stage 1 (docs/data/ap_dds_20261126/) moved the Shield's OUTPUT onto AP_DDS:
/shield/setpoint -> sitl/ap_dds_adapter_node.py -> /ap/cmd_vel. The Shield
node still read its state (pose, mode, armed, landed, home, parameters) and
sent arming, take-off and mode changes through MAVROS 2, because ArduCopter
4.5.7's DDS client publishes no mode, armed or landed state and serves no
parameter service. Copter-4.7.1 (the bench flight controller's firmware tag,
built here as a SEPARATE SITL binary by sitl/ap_dds/setup_ap_dds.sh) does:

  /ap/status            ardupilot_msgs/Status: armed, mode (ArduCopter's
                        number), flying, failsafe codes; reliable,
                        transient_local, on every change and every 500 ms
  /ap/pose/filtered     PoseStamped, ENU metres about HOME
                        (get_relative_position_NED_home), not about the EKF
                        origin as MAVROS's local position
  /ap/twist/filtered    TwistStamped, earth-frame ENU (its frame_id says
                        base_link; the linear velocity is not rotated)
  /ap/navsat            NavSatFix, published only while the GPS has a 2D+ fix
  /ap/geopose/filtered  the vehicle's WGS84 position
  /ap/gps_global_origin/filtered  the EKF origin (0, 0 until it is set)
  /ap/battery           voltage, current, percentage; no charge state
  /ap/mode_switch, /ap/arm_motors, /ap/prearm_check,
  /ap/experimental/takeoff, /ap/get_parameters, /ap/set_parameters

The grant: "For Year 1, MAVROS 2 is the canonical bridge. AP_DDS ... is
treated as a Q3 optional migration, not a blocker" and "AP_DDS coverage is
improving but uneven across topics needed by the Shield" (Architecture
constraints, "Safety path: MAVROS 2 first"). MAVROS 2 stays the default and
the KPI bridge; this mode is opt-in and flown on SITL only
(sitl/ap_dds/run_ap_dds_stage2.sh, docs/RUNBOOK-ap-dds.md).

WHAT MEANS SOMETHING ELSE ON AP_DDS (each recorded in metrics.json
`vehicle_io`, never papered over):

  * connected: a /ap/status message within STATUS_FRESH_S (there is no
    MAVROS `connected` flag).
  * landed: not Status.flying - ArduCopter's set_likely_flying(!land_complete),
    the same land-complete state behind EXTENDED_SYS_STATE.
  * the GPS fix: /ap/navsat goes SILENT while the GPS has no fix (it never
    reports NO_FIX), so a fix is lost when the topic, seen in this run, has
    been quiet longer than the stale bound while the pose still streams
    (navsat_fix_ok). A 2D fix counts as a fix here (MAVROS: 3D only).
  * the estimator: Status.failsafe carrying FS_EKF (ArduCopter's own EKF
    failsafe) is False; otherwise None - no failsafe does not certify the
    horizontal position as EKF_STATUS_REPORT's flags did, so the Shield
    falls back on the fix (ApStatusEstimator).
  * the battery: no charge state, so the RTL watch's battery reason stays
    None on this I/O; FS_BATTERY spells and the voltage are recorded.
  * home: no home topic; derived from the vehicle's WGS84 position less its
    home-relative pose (home_from_ap_dds). The pose frame IS home here.
    AP_DDS fills its WGS84 fields as float32 (about 0.4 m north and 1.4 m
    east per step at SITL's default home), so the derived home is checked
    against the GCS's HOME_POSITION (home_vs_gcs).
  * parameters: at most PARAM_CHUNK names per request (more and ArduPilot
    sends no reply at all, AP_DDS_Client.cpp); 4.7 renamed RTL_ALT to
    RTL_ALT_M (metres) and SYSID_THISMAV to MAV_SYSID (PARAM_RENAMES).
  * no AUTOPILOT_VERSION (the binary's banner names the autopilot, labelled),
    no stream-rate or message-interval service (fixed rates), no statustext,
    no parameter-change broadcast, no fence or mission upload (the GCS sets
    the GeoFence over MAVLink: sitl/gcs_backstop.py).
"""
from __future__ import annotations

import math
import os
from typing import Any, Callable, Iterable

from guardrail.projection import LocalProjection

# The firmware this I/O is written against (sitl/ap_dds/setup_ap_dds.sh
# STAGE2_REF / STAGE2_SHA; tests/test_ap_dds_vehicle_io.py pins them equal).
AP_DDS_FIRMWARE_REF = "Copter-4.7.1"
AP_DDS_FIRMWARE_SHA = "dbe792162d06cab66c3475fd5556bf7a120f119e"

# libraries/AP_DDS/AP_DDS_Topic_Table.h and AP_DDS_Service_Table.h at
# Copter-4.7.1 (and `ros2 topic list -t` / `ros2 service list -t` on its SITL).
TOPIC_POSE = "/ap/pose/filtered"
TOPIC_TWIST = "/ap/twist/filtered"
TOPIC_STATUS = "/ap/status"
TOPIC_NAVSAT = "/ap/navsat"
TOPIC_GEOPOSE = "/ap/geopose/filtered"
TOPIC_ORIGIN = "/ap/gps_global_origin/filtered"
TOPIC_BATTERY = "/ap/battery"
SRV_MODE_SWITCH = "/ap/mode_switch"
SRV_ARM = "/ap/arm_motors"
SRV_PREARM = "/ap/prearm_check"
SRV_TAKEOFF = "/ap/experimental/takeoff"
SRV_GET_PARAMS = "/ap/get_parameters"
SRV_SET_PARAMS = "/ap/set_parameters"
# The AP_DDS adapter (sitl/ap_dds_adapter_node.py ADAPTER_NODE_NAME,
# TOPIC_STATUS): with --forward-modes it carries the Shield's mode requests
# to /ap/mode_switch, as the MAVLink adapter carries them to MAVROS.
ADAPTER_NODE_NAME = "ap_dds_adapter"
TOPIC_ADAPTER_STATUS = "/ap_dds_adapter/status"

# Every interface this I/O opens, for metrics.json `vehicle_io` and the test
# that no /mavros name is among them.
AP_TOPICS = (TOPIC_POSE, TOPIC_TWIST, TOPIC_STATUS, TOPIC_NAVSAT, TOPIC_GEOPOSE,
             TOPIC_ORIGIN, TOPIC_BATTERY)
AP_SERVICES = (SRV_MODE_SWITCH, SRV_ARM, SRV_PREARM, SRV_TAKEOFF, SRV_GET_PARAMS,
               SRV_SET_PARAMS)
# The MAVROS interfaces with no AP_DDS counterpart: not opened, and why.
NOT_ON_AP_DDS = {
    "/mavros/set_stream_rate": "fixed rates on AP_DDS (AP_DDS_config.h)",
    "/mavros/set_message_interval": "landed is Status.flying; no EXTENDED_SYS_STATE to ask for",
    "/mavros/vehicle_info_get": "no AUTOPILOT_VERSION on AP_DDS: the binary's banner, labelled",
    "/mavros/home_position/home": "no home topic: derived (home_from_ap_dds)",
    "/mavros/home_position/req_update": "no home topic to request",
    "/mavros/get_parameters (fcu_url)": "no MAVLink link: the DDS link is recorded instead",
    "/uas1/mavlink_source": "no raw MAVLink: FS_EKF from Status; no battery charge state",
    "/mavros/param/event": "no parameter-change broadcast (stressor cells refused)",
    "/mavros/statustext/recv": "no statustext: the SITL dataflash log is copied instead",
    "/mavros/statustext/send": "no statustext: run-nonce markers refused",
}

# ardupilot_msgs/msg/Status (Tools/ros2/ardupilot_msgs/msg/Status.msg).
VEHICLE_TYPE_COPTER = 2
FS_RADIO, FS_BATTERY, FS_GCS, FS_EKF = 21, 22, 23, 24
FAILSAFE_NAMES = {FS_RADIO: "FS_RADIO", FS_BATTERY: "FS_BATTERY", FS_GCS: "FS_GCS",
                  FS_EKF: "FS_EKF"}
# Status is published on every change and at least every 500 ms
# (AP_DDS_Client.cpp, DELAY_STATUS_TOPIC_MS); three periods without one is
# a lost link, not a slow one.
STATUS_FRESH_S = 1.5

# ArduCopter/mode.h Mode::Number at Copter-4.7.1, in the names MAVROS gives
# them (so the node's mode strings read alike on both I/Os).
COPTER_MODE_NAMES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
    6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 14: "FLIP",
    15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE", 18: "THROW", 19: "AVOID_ADSB",
    20: "GUIDED_NOGPS", 21: "SMART_RTL", 22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG",
    25: "SYSTEMID", 26: "AUTOROTATE", 27: "AUTO_RTL", 28: "TURTLE",
}
COPTER_MODE_NUMBERS = {v: k for k, v in COPTER_MODE_NAMES.items()}
GUIDED = COPTER_MODE_NUMBERS["GUIDED"]

# AP_DDS's parameter services take and answer at most this many names: with
# more, the GET handler `break`s and sends no reply (the client times out)
# and the SET handler likewise (AP_DDS_Client.cpp at Copter-4.7.1).
PARAM_CHUNK = 8
# Parameters 4.7 renamed (ArduCopter/mode_rtl.cpp, Parameters.cpp conversion
# tables): the name this node reads -> (the 4.7 name, factor to the old unit).
PARAM_RENAMES = {"RTL_ALT": ("RTL_ALT_M", 100.0), "SYSID_THISMAV": ("MAV_SYSID", 1.0)}

# sensor_msgs/NavSatStatus.STATUS_FIX.
NAVSAT_STATUS_FIX = 0
# rcl_interfaces/ParameterType.
PARAMETER_NOT_SET, PARAMETER_BOOL, PARAMETER_INTEGER, PARAMETER_DOUBLE, PARAMETER_STRING = (
    0, 1, 2, 3, 4)


def ap_dds_param_value(v):
    """One rcl_interfaces/ParameterValue from /ap/get_parameters as Python:
    the field its `type` names and no other - INTEGER its integer_value,
    DOUBLE its double_value, NOT_SET None.

    AP_DDS reuses one response struct for every GetParameters reply and
    writes only the named field of each entry (AP_DDS_Client.cpp, GET
    handler), so the other fields hold whatever an earlier reply put at that
    index. mavros_evidence.param_value takes `double_value or integer_value`
    (MAVROS can carry an INTEGER's value in double_value), which on AP_DDS
    read a stale double: MAV_SYSID came back 3.0, RTL_CONE_SLOPE's value from
    the request before (shakedown S2-02, 28 Nov)."""
    t = int(getattr(v, "type", PARAMETER_NOT_SET))
    if t == PARAMETER_INTEGER:
        return float(v.integer_value)
    if t == PARAMETER_DOUBLE:
        return float(v.double_value)
    if t == PARAMETER_BOOL:
        return float(bool(v.bool_value))
    if t == PARAMETER_STRING:
        return str(v.string_value)
    return None


def mode_name(number) -> str:
    """ArduCopter's mode name for a Status.mode number; MODE_<n> for one
    mode.h does not list."""
    try:
        n = int(number)
    except (TypeError, ValueError):
        return f"MODE_{number}"
    return COPTER_MODE_NAMES.get(n, f"MODE_{n}")


def mode_number(name: str) -> int:
    """The number /ap/mode_switch takes for an ArduCopter mode name. Raises
    KeyError for a name mode.h does not list."""
    return COPTER_MODE_NUMBERS[str(name).strip().upper()]


def status_fields(msg) -> dict:
    """One ardupilot_msgs/Status as the node reads it: armed, mode (name and
    number), flying and landed (not flying), external_control and the
    failsafe codes with their names."""
    try:
        fs = sorted({int(x) for x in (getattr(msg, "failsafe", None) or [])})
    except (TypeError, ValueError):
        fs = []
    num = int(msg.mode)
    flying = bool(msg.flying)
    return {"vehicle_type": int(getattr(msg, "vehicle_type", 0)),
            "armed": bool(msg.armed), "mode_number": num, "mode": mode_name(num),
            "flying": flying, "landed": not flying,
            "external_control": bool(getattr(msg, "external_control", False)),
            "failsafe": fs,
            "failsafe_names": [FAILSAFE_NAMES.get(c, f"FS_{c}") for c in fs]}


def status_connected(last_rx: float | None, now: float,
                     fresh_s: float = STATUS_FRESH_S) -> bool:
    """MAVROS's `connected` on AP_DDS: a /ap/status message received within
    `fresh_s` on the node's monotonic clock."""
    if last_rx is None:
        return False
    age = float(now) - float(last_rx)
    return math.isfinite(age) and 0.0 <= age <= float(fresh_s)


class ApStatusEstimator:
    """State.estimator_ok on AP_DDS: False while the latest fresh Status
    carries FS_EKF (ArduCopter's own EKF failsafe, AP_Notify
    flags.failsafe_ekf), otherwise None. Never True: the absence of the
    failsafe does not certify the horizontal position the way
    EKF_STATUS_REPORT's EKF_POS_HORIZ_ABS did on MAVROS, so the Shield
    decides X8 on the fix (guardrail.shield, estimator_ok None). A Status
    older than `stale_s` says nothing about this tick."""

    def __init__(self, stale_s: float = STATUS_FRESH_S) -> None:
        self.stale_s = float(stale_s)
        self.n = 0
        self.n_fs_ekf = 0
        self.rx: float | None = None
        self.fs_ekf = False
        self.spells: list[dict] = []

    def report(self, now: float, failsafe: Iterable[int]) -> None:
        self.n += 1
        self.rx = float(now)
        on = FS_EKF in set(int(c) for c in failsafe)
        if on:
            self.n_fs_ekf += 1
        if on and not self.fs_ekf:
            self.spells.append({"start": float(now), "end": None})
        elif not on and self.fs_ekf and self.spells:
            self.spells[-1]["end"] = float(now)
        self.fs_ekf = on

    def verdict(self, now: float) -> bool | None:
        if self.rx is None:
            return None
        age = float(now) - self.rx
        if not (math.isfinite(age) and 0.0 <= age <= self.stale_s):
            return None
        return False if self.fs_ekf else None

    def summary(self, to_mission_t: Callable[[float], float] = lambda v: v) -> dict:
        return {"statuses": self.n, "statuses_with_fs_ekf": self.n_fs_ekf,
                "fs_ekf_spells": [{"start": round(to_mission_t(s["start"]), 3),
                                   "end": (None if s["end"] is None
                                           else round(to_mission_t(s["end"]), 3))}
                                  for s in self.spells],
                "stale_after_s": self.stale_s,
                "verdicts": "False while FS_EKF, else None (never True)"}


class FailsafeLog:
    """Every Status failsafe code's spells (FS_RADIO, FS_BATTERY, FS_GCS,
    FS_EKF) on the node's clock: for events.jsonl and metrics.json."""

    def __init__(self) -> None:
        self.active: set[int] = set()
        self.spells: list[dict] = []

    def update(self, now: float, failsafe: Iterable[int]) -> tuple[list[int], list[int]]:
        """(codes that came on, codes that went off) with this Status."""
        cur = {int(c) for c in failsafe}
        on = sorted(cur - self.active)
        off = sorted(self.active - cur)
        for c in on:
            self.spells.append({"code": c, "name": FAILSAFE_NAMES.get(c, f"FS_{c}"),
                                "start": float(now), "end": None})
        for c in off:
            for s in reversed(self.spells):
                if s["code"] == c and s["end"] is None:
                    s["end"] = float(now)
                    break
        self.active = cur
        return on, off

    def summary(self, to_mission_t: Callable[[float], float] = lambda v: v) -> list[dict]:
        return [{"code": s["code"], "name": s["name"],
                 "start": round(to_mission_t(s["start"]), 3),
                 "end": None if s["end"] is None else round(to_mission_t(s["end"]), 3)}
                for s in self.spells]


def navsat_fix_ok(status, last_rx: float | None, pose_fresh: bool, now: float,
                  stale_s: float) -> tuple[bool | None, str]:
    """(State.fix_ok, why) from /ap/navsat: its NavSatStatus `status`, its
    receipt `last_rx` on the node's monotonic clock, and whether the pose
    still streams.

    AP_DDS publishes the NavSatFix only while the GPS is healthy with a 2D+
    fix (AP_DDS_Client.cpp update_topic(NavSatFix)): during a GPS loss the
    topic falls SILENT, it does not report NO_FIX. So:
      * never seen in this run: None (not reported, as a rail without it);
      * fresh: its status (>= STATUS_FIX is a fix);
      * seen, now quiet past `stale_s`, the pose still fresh: False - the
        silence is the autopilot's lost fix, not a lost link;
      * quiet with the pose stale too: None (the link, not the GPS)."""
    if last_rx is None or status is None:
        return None, "no /ap/navsat message in this run"
    age = float(now) - float(last_rx)
    if math.isfinite(age) and 0.0 <= age <= float(stale_s):
        return int(status) >= NAVSAT_STATUS_FIX, "fresh /ap/navsat status"
    if pose_fresh:
        return False, (f"/ap/navsat silent for {age:.2f} s while the pose streams "
                       f"(AP_DDS publishes it only with a fix)")
    return None, "/ap/navsat and the pose both stale"


def origin_set(lat, lon) -> bool:
    """/ap/gps_global_origin/filtered reads (0, 0) until the EKF has an
    origin."""
    try:
        la, lo = float(lat), float(lon)
    except (TypeError, ValueError):
        return False
    return (math.isfinite(la) and math.isfinite(lo) and -90.0 <= la <= 90.0
            and -180.0 <= lo <= 180.0 and not (la == 0.0 and lo == 0.0))


def home_from_ap_dds(geo: tuple[float, float], pose_ne: tuple[float, float],
                     origin: tuple[float, float] | None = None) -> dict:
    """Home as the AP_DDS topics give it (there is no home topic):

      * `geo` (lat, lon): the vehicle, /ap/geopose/filtered;
      * `pose_ne` (north, east) m: the vehicle from HOME, /ap/pose/filtered
        (ENU: north = y, east = x);
      * `origin` (lat, lon): the EKF origin, /ap/gps_global_origin/filtered,
        or None / (0, 0) while unset.

    Returns {"lat", "lon"} of home (the vehicle shifted by -pose about its
    own position), "from_ekf_origin_ne" (home from the EKF origin, None
    while the origin is unset) and "home_geo": the node's home_geo tuple for
    home_check - (lat, lon, (0, 0)), because on AP_DDS the pose frame IS
    home, so --start is home itself (on MAVROS the pose is about the EKF
    origin and home_check adds home's offset from it)."""
    lat, lon = float(geo[0]), float(geo[1])
    n, e = float(pose_ne[0]), float(pose_ne[1])
    hlat, hlon = LocalProjection(lat, lon).to_latlon(-n, -e)
    off = None
    if origin is not None and origin_set(origin[0], origin[1]):
        on, oe = LocalProjection(float(origin[0]), float(origin[1])).to_local(hlat, hlon)
        off = (round(on, 3), round(oe, 3))
    return {"lat": hlat, "lon": hlon, "from_ekf_origin_ne": off,
            "home_geo": (hlat, hlon, (0.0, 0.0))}


def float32_step_deg(x: float) -> float:
    """The spacing of float32 values at `x` (degrees): AP_DDS fills its WGS84
    fields as `loc.lat * 1E-7`, a float under ArduPilot's
    -fsingle-precision-constant (AP_DDS_Client.cpp at Copter-4.7.1), so
    /ap/geopose/filtered and /ap/gps_global_origin/filtered resolve no finer
    than this."""
    x = abs(float(x))
    if x == 0.0 or not math.isfinite(x):
        return 0.0
    _m, e = math.frexp(x)
    return 2.0 ** (e - 24)


def latlon_step_m(lat: float, lon: float) -> tuple[float, float]:
    """(north, east) metres of one float32 step in latitude and longitude at
    (lat, lon): about 0.42 m north and 1.38 m east at SITL's default home
    (-35.36, 149.17)."""
    p = LocalProjection(float(lat), float(lon))
    n, _ = p.to_local(float(lat) + float32_step_deg(lat), float(lon))
    _, e = p.to_local(float(lat), float(lon) + float32_step_deg(lon))
    return (round(abs(n), 3), round(abs(e), 3))


def home_vs_gcs(derived: dict | None, gcs_home: dict | None) -> dict | None:
    """The home derived on AP_DDS (home_from_ap_dds, metrics.json
    vehicle_io.home) against the autopilot's HOME_POSITION as the GCS read
    it over MAVLink (sitl/gcs_backstop.py, gcs_backstop.json `home`, 1e-7
    degree integers): the miss in metres and the float32 step AP_DDS's WGS84
    fields carry there (float32_step_deg), which bounds how closely the two
    can agree. `within_one_float32_step`: each axis of the miss within one
    step. None when either side is missing."""
    try:
        dla, dlo = float(derived["lat"]), float(derived["lon"])
        gla, glo = float(gcs_home["lat"]), float(gcs_home["lon"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (origin_set(dla, dlo) and origin_set(gla, glo)):
        return None
    n, e = LocalProjection(gla, glo).to_local(dla, dlo)
    sn, se = latlon_step_m(gla, glo)
    return {"gcs_home": [gla, glo], "derived_home": [dla, dlo],
            "miss_ne_m": [round(n, 3), round(e, 3)], "miss_m": round(math.hypot(n, e), 3),
            "float32_step_ne_m": [sn, se],
            "within_one_float32_step": abs(n) <= sn + 1e-3 and abs(e) <= se + 1e-3,
            "source": "gcs_backstop.json home (HOME_POSITION over MAVLink)"}


def chunk_names(names: Iterable[str], n: int = PARAM_CHUNK) -> list[list[str]]:
    """`names` in requests of at most `n` (AP_DDS answers no request with
    more than PARAM_CHUNK names), duplicates dropped, order kept."""
    if int(n) < 1:
        raise ValueError(f"chunk size must be >= 1, got {n!r}")
    out: list[list[str]] = []
    seen: set[str] = set()
    for name in names:
        if name in seen:
            continue
        seen.add(name)
        if not out or len(out[-1]) >= n:
            out.append([])
        out[-1].append(name)
    return out


def with_renames(names: Iterable[str]) -> list[str]:
    """The names to ask AP_DDS for: each requested name, and the 4.7 name
    of one PARAM_RENAMES lists."""
    out: list[str] = []
    for name in names:
        out.append(name)
        if name in PARAM_RENAMES:
            out.append(PARAM_RENAMES[name][0])
    return out


def apply_renames(vals: dict, requested: Iterable[str]) -> tuple[dict, dict]:
    """(values for `requested`, renames used): a requested name the firmware
    no longer has (None) takes its 4.7 name's value, converted to the old
    unit (RTL_ALT cm = RTL_ALT_M x 100). The 4.7 names themselves are left
    out unless requested."""
    req = list(requested)
    out = {k: vals.get(k) for k in req}
    used: dict = {}
    for k in req:
        if k in PARAM_RENAMES and out.get(k) is None:
            new, factor = PARAM_RENAMES[k]
            v = vals.get(new)
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                out[k] = float(v) * factor
                used[k] = {"from": new, "factor": factor, "value": v}
    return out, used


def get_params_chunked(get_chunk: Callable[[list[str]], dict],
                       names: Iterable[str]) -> tuple[dict, dict]:
    """(values, renames used) for `names` through AP_DDS's GetParameters:
    `get_chunk(names)` answers one request of at most PARAM_CHUNK names
    ({name: value}, {} when the call failed). A name the autopilot does not
    have reads None, as on MAVROS."""
    req = list(names)
    vals: dict = {}
    for chunk in chunk_names(with_renames(req)):
        vals.update(get_chunk(chunk) or {})
    return apply_renames(vals, req)


def dds_link_evidence(environ=None) -> dict:
    """The DDS link this I/O flies over (there is no MAVLink fcu_url): the
    micro-ROS agent's transport and port, the ROS domain and discovery range
    every process of the run shares, and the agent's pid when the launcher
    exported it (sitl/ap_dds/start_ap_dds_sitl.sh writes agent.pid)."""
    env = os.environ if environ is None else environ

    def num(v):
        try:
            return int(v)
        except (TypeError, ValueError):
            return None
    return {"kind": "AP_DDS (XRCE-DDS client in the autopilot, micro-ROS agent)",
            "transport": "udp4",
            "agent_port": num(env.get("DDS_UDP_PORT", "2019")),
            "ros_domain_id": num(env.get("ROS_DOMAIN_ID")),
            "discovery_range": env.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
            "agent_pid": num(env.get("AP_DDS_AGENT_PID")),
            "firmware_ref": AP_DDS_FIRMWARE_REF}


def autopilot_banner(environ=None) -> tuple[str | None, str | None]:
    """(ardupilot_version, its source) for an AP_DDS run: the SITL binary's
    banner (ARDUPILOT_VERSION, exported by sitl/ap_dds/start_ap_dds_sitl.sh
    and the stage-2 launcher), labelled as such; (None, None) without it.
    AP_DDS carries no AUTOPILOT_VERSION."""
    env = os.environ if environ is None else environ
    banner = (env.get("ARDUPILOT_VERSION") or "").strip()
    if not banner:
        return None, None
    return banner, ("the AP_DDS SITL binary's banner (sitl/ap_dds/start_ap_dds_sitl.sh; "
                    "AP_DDS has no AUTOPILOT_VERSION)")


def wrap_deg(d: float) -> float:
    """An angle difference in (-180, 180]."""
    r = (float(d) + 180.0) % 360.0 - 180.0
    return 180.0 if r == -180.0 else r


def summarise_abs(values: list[float]) -> dict | None:
    """{n, median, p95, max} of |values|, None for none."""
    xs = sorted(abs(float(v)) for v in values if v is not None and math.isfinite(float(v)))
    if not xs:
        return None

    def pct(p):
        k = (len(xs) - 1) * p / 100.0
        lo, hi = math.floor(k), math.ceil(k)
        return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)
    return {"n": len(xs), "median": round(pct(50), 4), "p95": round(pct(95), 4),
            "max": round(xs[-1], 4)}


def change_points(series: list[tuple[float, Any]]) -> list[tuple[float, Any]]:
    """(t, value) at the first sample and at every change of value, None
    values skipped: a discrete signal's transitions."""
    out: list[tuple[float, Any]] = []
    for t, v in series:
        if v is None:
            continue
        if not out or out[-1][1] != v:
            out.append((float(t), v))
    return out


def sequence_verdict(ap: list[tuple[float, Any]], mr: list[tuple[float, Any]],
                     max_lag_s: float, t_end: float | None = None) -> dict:
    """Do two discrete signals (AP_DDS's and MAVROS's view of one autopilot
    state) pass through the same values in the same order, each transition
    within `max_lag_s` of the other's? MAVROS's mode and armed ride the 1 Hz
    HEARTBEAT and its landed state the 2 Hz EXTENDED_SYS_STATE, AP_DDS's
    Status every change, so a sample-by-sample comparison would count the
    heartbeat's lag as a disagreement; the transitions are compared.

    `t_end`, the last sample's time: a last transition one side shows
    within `max_lag_s` of it and the other does not yet is `pending_at_end`
    (the record stopped before the slower side could report it), not a
    disagreement (S2-00 shakedown, 28 Nov: the disarm at the last sample)."""
    a, m = change_points(ap), change_points(mr)
    rec = {"ap_dds": [[round(t, 3), v] for t, v in a],
           "mavros": [[round(t, 3), v] for t, v in m], "max_lag_s": max_lag_s}
    va, vm = [v for _, v in a], [v for _, v in m]
    pending = None
    if va != vm and t_end is not None:
        longer, shorter, side = (a, m, "ap_dds") if len(a) > len(m) else (m, a, "mavros")
        if (len(longer) == len(shorter) + 1
                and [v for _, v in longer[:-1]] == [v for _, v in shorter]
                and longer[-1][0] >= float(t_end) - max_lag_s):
            pending = {"side": side, "t": round(longer[-1][0], 3), "value": longer[-1][1]}
            a, m = (a[:-1], m) if side == "ap_dds" else (a, m[:-1])
            va, vm = [v for _, v in a], [v for _, v in m]
    same = va == vm
    lags = [abs(ta - tm) for (ta, _), (tm, _) in zip(a[1:], m[1:])] if same else []
    rec.update(same_sequence=same, transitions=max(0, len(a) - 1),
               lag_s_max=(round(max(lags), 3) if lags else None),
               pending_at_end=pending,
               ok=bool(a) and same and all(x <= max_lag_s for x in lags))
    return rec


def crosscheck_verdict(pairs: list[dict], *, heading_tol_deg: float = 2.0,
                       pos_tol_m: float = 0.5, vel_tol_mps: float = 0.3,
                       max_lag_s: float = 2.0) -> dict:
    """The S2-00 cross-check (sitl/ap_dds/crosscheck_ap_dds.py): one dict per
    sample with the AP_DDS side and the MAVROS side, keys t (s), ap_heading
    / mr_heading (deg), ap_ne / mr_ne (north, east m: AP_DDS about home,
    MAVROS about the EKF origin; each extrapolated to the sample time with
    its own velocity), ap_v / mr_v (east, north, up m/s), ap_mode /
    mr_mode, ap_armed / mr_armed, ap_landed / mr_landed (None where a side
    had nothing fresh).

    The position offset between the two frames is home's offset from the
    EKF origin: it is estimated as the median difference, returned
    (`frame_offset_ne`), and the residual judged. Heading, position and
    velocity pass on their p95; mode, armed and landed on their transitions
    (sequence_verdict). ok only when every part had samples and passed."""
    def both(a, b):
        return [p for p in pairs if p.get(a) is not None and p.get(b) is not None]

    head = [wrap_deg(p["ap_heading"] - p["mr_heading"]) for p in both("ap_heading", "mr_heading")]
    pos = both("ap_ne", "mr_ne")
    dn = sorted(p["mr_ne"][0] - p["ap_ne"][0] for p in pos)
    de = sorted(p["mr_ne"][1] - p["ap_ne"][1] for p in pos)
    off = None
    res: list[float] = []
    if pos:
        off = (dn[len(dn) // 2], de[len(de) // 2])
        res = [math.hypot(p["mr_ne"][0] - p["ap_ne"][0] - off[0],
                          p["mr_ne"][1] - p["ap_ne"][1] - off[1]) for p in pos]
    vel = [math.dist(p["ap_v"], p["mr_v"]) for p in both("ap_v", "mr_v")]
    out: dict = {"samples": len(pairs),
                 "heading_diff_deg": summarise_abs(head),
                 "position_residual_m": summarise_abs(res),
                 "frame_offset_ne": (None if off is None
                                     else [round(off[0], 3), round(off[1], 3)]),
                 "velocity_diff_mps": summarise_abs(vel),
                 "tolerances": {"heading_deg": heading_tol_deg, "position_m": pos_tol_m,
                                "velocity_mps": vel_tol_mps}}
    ok = True
    for key, stat, tol in (("heading", out["heading_diff_deg"], heading_tol_deg),
                           ("position", out["position_residual_m"], pos_tol_m),
                           ("velocity", out["velocity_diff_mps"], vel_tol_mps)):
        good = stat is not None and stat["p95"] <= tol
        out[f"{key}_ok"] = good
        ok = ok and good
    for key in ("mode", "armed", "landed"):
        # From the first sample where both sides report, so a side that
        # connected later is not a disagreement.
        pp = both(f"ap_{key}", f"mr_{key}")
        t_from = pp[0].get("t", 0.0) if pp else None
        sel = [p for p in pairs if t_from is not None and p.get("t", 0.0) >= t_from]
        rec = sequence_verdict([(p.get("t", 0.0), p.get(f"ap_{key}")) for p in sel],
                               [(p.get("t", 0.0), p.get(f"mr_{key}")) for p in sel],
                               max_lag_s, t_end=(sel[-1].get("t", 0.0) if sel else None))
        rec["samples_both"] = len(pp)
        out[key] = rec
        out[f"{key}_ok"] = rec["ok"]
        ok = ok and rec["ok"]
    out["ok"] = ok
    return out
