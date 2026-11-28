"""The Shield node's vehicle I/O on ArduPilot's own DDS interface (ARCH-08,
AP_DDS migration stage 2), checked without ROS or a simulator.

    python tests/test_ap_dds_vehicle_io.py      (no pytest needed)

sitl/ros2_shield_node.py --vehicle-io ap_dds reads the vehicle from /ap/*
(Copter-4.7.1: /ap/status, /ap/pose/filtered, /ap/twist/filtered,
/ap/navsat, ...) and commands it over /ap/mode_switch, /ap/arm_motors,
/ap/experimental/takeoff and /ap/get_parameters; the default, mavros, is the
KPI bridge and must not change. What is checked here:

  * THE KPI GUARD: in the default mode the node opens exactly the topics,
    services and QoS it opened at be8f562, in the same order (a pinned
    snapshot); --vehicle-io mavros is the same; ap_dds opens no /mavros or
    /uas1 name and every /ap/* one;
  * the pure conversions (sitl/ap_dds_vehicle.py): ArduCopter's mode table
    against the adapter's, Status -> armed / mode / landed / connected, the
    FS_EKF estimator (False or None, never True), the failsafe spells, the
    navsat silence rule, home derived from geopose and the home-relative
    pose (round trip, home_check) and checked against the GCS's
    HOME_POSITION at AP_DDS's float32 resolution, parameter chunks of at
    most 8 and 4.7's renamed parameters, param_value on AP_DDS's INTEGER /
    DOUBLE / NOT_SET;
  * the node on a stand-in ROS stack in ap_dds mode: bring-up calls
    ModeSwitch(4), ArmMotors(True), Takeoff(alt) in that order and no MAVROS
    service; a refused arm asks /ap/prearm_check and records why; an
    unrequested Status mode change is a takeover exactly as on MAVROS; mode
    requests go to ap_dds_adapter by name (and the MAVROS mode never takes a
    stray ap_dds_adapter); parameter reads are chunked; the report's Path row
    names ap_dds_adapter, a Vehicle I/O row follows, the fix and estimator
    rows name the AP_DDS inputs, metrics.json has the vehicle_io block and
    the topology falls back with the reason; the navsat silence in the tick;
  * the refusals (--literal-loiter on, a run-nonce scenario, no 4.7.1
    ardupilot_msgs), the stub's --pose-topic, verify_ap_dds.py's /ap/status
    rule, the S2-00 cross-check verdict, the run summary, the script pins
    (the 4.7.1 SHA, -r only with the profile, the generator tag) and the
    stage-2 launcher kept off the KPI rail.
"""
from __future__ import annotations

import importlib.util
import json
import math
import sys
import tempfile
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "sitl", ROOT / "sitl" / "ap_dds", ROOT / "tests"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import ap_dds_vehicle as APV                                           # noqa: E402
import ap_dds_adapter_node as D                                        # noqa: E402
import test_railinputs_node as RN                                      # noqa: E402
from guardrail.models import State                                     # noqa: E402
from guardrail.projection import LocalProjection                       # noqa: E402

POLICY = ROOT / "policies" / "sim_demo_policy.yaml"

# --------------------------------------------------------------------------- #
# THE KPI GUARD: what the default (mavros) I/O opens, in order, as at be8f562
# (generated from `git show be8f562:sitl/ros2_shield_node.py` on this
# stand-in; QoS: sensor_data = qos_profile_sensor_data, depth=N an int,
# else the QoSProfile's fields).
# --------------------------------------------------------------------------- #

LATCHED_Q = "depth=10,durability=1,reliability=1"
MAVROS_IO_SNAPSHOT = [
    ("sub", "/mavros/local_position/pose", "PoseStamped", "sensor_data"),
    ("sub", "/mavros/local_position/velocity_local", "TwistStamped", "sensor_data"),
    ("sub", "/mavros/state", "State", "depth=10"),
    ("sub", "/mavros/extended_state", "ExtendedState", "sensor_data"),
    ("sub", "/mavros/statustext/recv", "StatusText", "sensor_data"),
    ("sub", "/vla/action_4d", "Float32MultiArray", "depth=10"),
    ("sub", "/vla/identity", "String", LATCHED_Q),
    ("sub", "/mavlink_adapter/status", "String", LATCHED_Q),
    ("sub", "/mavlink_adapter/sent", "String", "depth=100"),
    ("pub", "/shield/setpoint", "Float32MultiArray", "depth=10"),
    ("pub", "/shield/mode_request", "String", "depth=10"),
    ("pub", "/shield/fences", "String", LATCHED_Q),
    ("pub", "/shield/intercept", "String", "depth=10"),
    ("pub", "/guardrail/manifest", "String", "depth=1,durability=1,reliability=1"),
    ("cli", "/mavros/set_mode", "SetMode", None),
    ("cli", "/mavros/cmd/arming", "CommandBool", None),
    ("cli", "/mavros/cmd/takeoff", "CommandTOL", None),
    ("cli", "/mavros/set_stream_rate", "StreamRate", None),
    ("cli", "/mavros/set_message_interval", "MessageInterval", None),
    ("cli", "/mavros/param/get_parameters", "GetParameters", None),
    ("cli", "/mavros/get_parameters", "GetParameters", None),
    ("cli", "/mavros/vehicle_info_get", "VehicleInfoGet", None),
    ("cli", "/mavros/param/set_parameters", "SetParameters", None),
    ("sub", "/mavros/home_position/home", "HomePosition", "sensor_data"),
    ("cli", "/mavros/home_position/req_update", "Trigger", None),
    ("sub", "/mavros/global_position/raw/fix", "NavSatFix", "sensor_data"),
    ("sub", "/uas1/mavlink_source", "Mavlink", "depth=100,reliability=2"),
    ("sub", "/mavros/param/event", "ParamEvent", "sensor_data"),
]


# --------------------------------------------------------------------------- #
# A recording stand-in ROS stack (tests/test_railinputs_node.py's, extended
# with the message packages the AP_DDS I/O and the MAVROS I/O's optional
# inputs import)
# --------------------------------------------------------------------------- #

def _qos(q) -> str | None:
    if q is None:
        return "sensor_data"
    if isinstance(q, int):
        return f"depth={q}"
    return ",".join(f"{k}={v}" for k, v in sorted(vars(q).items()))


class _RecClient:
    def __init__(self, node, name):
        self.node, self.name, self.ready = node, name, False

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, timeout_sec=None):
        return self.ready

    def call_async(self, req):
        self.node.async_calls.append((self.name, req))
        return None


class _RecNode(RN._Node):
    def __init__(self, name):
        super().__init__(name)
        self.io: list[tuple] = []
        self.cbs: dict = {}
        self.clients: dict = {}
        self.async_calls: list = []

    def create_subscription(self, typ, topic, cb, qos):
        self.io.append(("sub", topic, getattr(typ, "__name__", str(typ)), _qos(qos)))
        self.cbs[topic] = cb

    def create_publisher(self, typ, topic, qos):
        self.io.append(("pub", topic, getattr(typ, "__name__", str(typ)), _qos(qos)))
        return super().create_publisher(typ, topic, qos)

    def create_client(self, typ, name, *a, **kw):
        self.io.append(("cli", name, getattr(typ, "__name__", str(typ)), None))
        c = _RecClient(self, name)
        self.clients[name] = c
        return c


def _fakes() -> dict:
    m = RN._fake_ros()
    m["rclpy.node"].Node = _RecNode
    for n in ("sensor_msgs", "sensor_msgs.msg", "std_srvs", "std_srvs.srv",
              "ardupilot_msgs", "ardupilot_msgs.msg", "ardupilot_msgs.srv",
              "geographic_msgs", "geographic_msgs.msg"):
        m[n] = types.ModuleType(n)
    for mod, names in (("sensor_msgs.msg", ("NavSatFix", "BatteryState")),
                       ("mavros_msgs.msg", ("Mavlink", "ParamEvent")),
                       ("geometry_msgs.msg", ("TwistStamped",)),
                       ("ardupilot_msgs.msg", ("Status",)),
                       ("geographic_msgs.msg", ("GeoPoseStamped", "GeoPointStamped"))):
        for n in names:
            setattr(m[mod], n, type(n, (RN._Msg,), {}))
    for mod, names in (("mavros_msgs.srv", ("MessageInterval",)),
                       ("std_srvs.srv", ("Trigger",)),
                       ("ardupilot_msgs.srv", ("ArmMotors", "ModeSwitch", "Takeoff"))):
        for n in names:
            setattr(m[mod], n, type(n, (RN._Srv,), {}))
    m["rclpy.qos"].ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)
    return m


def _node_module(path: Path = ROOT / "sitl" / "ros2_shield_node.py"):
    fakes = _fakes()
    saved = {k: sys.modules.get(k) for k in fakes}
    sys.modules.update(fakes)
    try:
        spec = importlib.util.spec_from_file_location("ros2_shield_node_vio", path)
        N = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(N)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    assert N.HAVE_ROS and N.ap_dds_msgs_available(), "the stand-in ROS stack did not import"
    return N


def _build(argv: list[str]):
    """(module, node, clock, out): the node from its own parser on the
    recording stand-in, on the pad at 15 m (RN._build's shape)."""
    N = _node_module()
    clk = RN._Clock()
    N.time = clk
    args, _ = N.make_parser().parse_known_args(
        ["--policy", str(POLICY), "--dev-yaml"] + RN.HAND_TICKED + argv)
    out = Path(tempfile.mkdtemp(prefix="vio_"))
    node = N.ShieldNode(args, out)
    node.state = State(x=0.0, y=0.0, up=15.0, yaw_deg=0.0)
    tick = node._tick

    def tick_after_pose():
        node._on_pose(RN._pose_msg(N, node.state))
        tick()
    node._tick = tick_after_pose
    return N, node, clk, out


def _status(N, node, mode: int, armed=True, flying=True, failsafe=()):
    node._on_ap_status(N.ApStatus(vehicle_type=2, armed=armed, mode=mode, flying=flying,
                                  external_control=True, failsafe=list(failsafe)))


# --------------------------------------------------------------------------- #
# THE KPI GUARD
# --------------------------------------------------------------------------- #

def test_the_default_mavros_io_opens_exactly_what_it_opened_before():
    """The KPI rail: --vehicle-io absent (mavros) and --vehicle-io mavros open
    the pinned list - every topic, service and QoS, in creation order (the
    order decides which ready callback the executor takes first)."""
    for argv in ([], ["--vehicle-io", "mavros"]):
        N, node, clk, out = _build(argv)
        assert node.vehicle_io == "mavros" and node.dds is None
        assert node.io == MAVROS_IO_SNAPSHOT, (argv, node.io)
        assert isinstance(node.cli_rate, _RecClient), "the MAVROS stream-rate client changed"
    assert N.adapter_listening(["mavlink_adapter"]) is True
    assert N.adapter_listening(["ap_dds_adapter"]) is False


def test_ap_dds_io_opens_no_mavros_name_and_every_ap_one():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    names = [x[1] for x in node.io]
    assert not [n for n in names if n.startswith(("/mavros", "/uas1"))], names
    subs = {x[1] for x in node.io if x[0] == "sub"}
    clis = {x[1] for x in node.io if x[0] == "cli"}
    assert set(APV.AP_TOPICS) <= subs, subs
    assert clis == set(APV.AP_SERVICES), clis
    assert APV.TOPIC_ADAPTER_STATUS in subs
    # The pose first, before the pilot's action (the MAVROS I/O's order).
    assert names.index(APV.TOPIC_POSE) < names.index("/vla/action_4d")
    status = [x for x in node.io if x[1] == APV.TOPIC_STATUS][0]
    assert status[3] == LATCHED_Q, status            # reliable, transient_local
    # The MAVROS-only clients: none, or the never-ready stream-rate stand-in.
    assert node.cli_mode is node.cli_arm is node.cli_tol is node.cli_info is None
    assert isinstance(node.cli_rate, N.NoService) and not node.cli_rate.service_is_ready()
    # The shared, non-MAVROS interfaces are still there.
    for t in ("/vla/action_4d", "/shield/setpoint", "/shield/mode_request",
              "/mavlink_adapter/sent", "/guardrail/manifest"):
        assert t in names, t


# --------------------------------------------------------------------------- #
# The pure conversions
# --------------------------------------------------------------------------- #

def test_the_mode_table_is_arducopters_and_the_adapters():
    for name, num in D.COPTER_MODE_NUMBER.items():
        assert APV.COPTER_MODE_NAMES[num] == name and APV.mode_number(name) == num
    assert (APV.mode_name(0), APV.mode_name(4), APV.mode_name(6), APV.mode_name(9),
            APV.mode_name(17), APV.mode_name(21)) == (
        "STABILIZE", "GUIDED", "RTL", "LAND", "BRAKE", "SMART_RTL")
    assert APV.mode_name(99) == "MODE_99" and APV.GUIDED == 4
    try:
        APV.mode_number("NOT_A_MODE")
    except KeyError:
        pass
    else:
        raise AssertionError("an unknown mode name was given a number")


def test_status_reads_as_armed_mode_landed_and_connected():
    msg = RN._Msg(vehicle_type=2, armed=True, mode=6, flying=False,
                  external_control=True, failsafe=[24, 22, 24])
    f = APV.status_fields(msg)
    assert (f["armed"], f["mode"], f["mode_number"], f["flying"], f["landed"]) == (
        True, "RTL", 6, False, True), f
    assert f["failsafe"] == [22, 24] and f["failsafe_names"] == ["FS_BATTERY", "FS_EKF"]
    assert APV.status_connected(None, 10.0) is False
    assert APV.status_connected(9.0, 10.0) is True
    assert APV.status_connected(8.0, 10.0) is False          # 2 s > 1.5 s


def test_the_estimator_is_false_on_fs_ekf_and_otherwise_none():
    e = APV.ApStatusEstimator()
    assert e.verdict(0.0) is None
    e.report(1.0, [])
    assert e.verdict(1.2) is None                             # never True
    e.report(2.0, [APV.FS_EKF])
    assert e.verdict(2.5) is False
    assert e.verdict(2.0 + APV.STATUS_FRESH_S + 0.1) is None  # stale: says nothing
    e.report(4.0, [APV.FS_BATTERY])
    assert e.verdict(4.1) is None
    s = e.summary(lambda v: v - 1.0)
    assert s["statuses"] == 3 and s["statuses_with_fs_ekf"] == 1
    assert s["fs_ekf_spells"] == [{"start": 1.0, "end": 3.0}], s


def test_failsafe_spells_are_kept_per_code():
    log = APV.FailsafeLog()
    assert log.update(1.0, [22]) == ([22], [])
    assert log.update(2.0, [22, 24]) == ([24], [])
    assert log.update(3.0, [24]) == ([], [22])
    spells = log.summary()
    assert [(s["name"], s["start"], s["end"]) for s in spells] == [
        ("FS_BATTERY", 1.0, 3.0), ("FS_EKF", 2.0, None)], spells


def test_a_silent_navsat_is_a_lost_fix_while_the_pose_streams():
    assert APV.navsat_fix_ok(None, None, True, 5.0, 1.0)[0] is None   # never seen
    assert APV.navsat_fix_ok(2, 4.5, True, 5.0, 1.0)[0] is True       # fresh, GBAS
    assert APV.navsat_fix_ok(0, 4.5, True, 5.0, 1.0)[0] is True       # fresh, a fix
    assert APV.navsat_fix_ok(-1, 4.5, True, 5.0, 1.0)[0] is False     # fresh NO_FIX
    ok, why = APV.navsat_fix_ok(2, 3.0, True, 5.0, 1.0)
    assert ok is False and "silent" in why, why                       # the silence
    assert APV.navsat_fix_ok(2, 3.0, False, 5.0, 1.0)[0] is None      # the link


def test_home_is_the_vehicle_less_its_home_relative_pose():
    """Round trip: a vehicle (3, -4) m from home is placed at home + (3, -4)
    by LocalProjection; home_from_ap_dds gives home back, its offset from an
    EKF origin, and a home_geo whose pose frame is home (offset 0, 0), which
    home_check passes at --start and refuses 30 m off."""
    import ros2_shield_node as S
    home = (-35.363261, 149.165230)
    veh = LocalProjection(*home).to_latlon(3.0, -4.0)
    origin = LocalProjection(*home).to_latlon(-1.0, 2.0)       # home is (1, -2) from it
    h = APV.home_from_ap_dds(veh, (3.0, -4.0), origin)
    n, e = LocalProjection(*home).to_local(h["lat"], h["lon"])
    assert abs(n) < 0.01 and abs(e) < 0.01, (n, e)
    on, oe = h["from_ekf_origin_ne"]
    assert abs(on - 1.0) < 0.01 and abs(oe + 2.0) < 0.01, h
    assert h["home_geo"][2] == (0.0, 0.0)
    assert APV.home_from_ap_dds(veh, (3.0, -4.0), (0.0, 0.0))["from_ekf_origin_ne"] is None
    # --start (10, 20) with the frame origin 10 m S / 20 m W of home: passes.
    frame = LocalProjection(*home).to_latlon(-10.0, -20.0)
    ok = S.home_check(h["home_geo"], frame, (10.0, 20.0))
    assert ok["checked"] and ok["ok"] and ok["miss_m"] < 0.05, ok
    bad = S.home_check(h["home_geo"], frame, (40.0, 20.0))
    assert bad["checked"] and not bad["ok"], bad


def test_parameter_requests_hold_at_most_eight_names_and_read_renames():
    names = [f"P{i}" for i in range(19)]
    chunks = APV.chunk_names(names + ["P0"])
    assert [len(c) for c in chunks] == [8, 8, 3] and sum(chunks, []) == names
    asked: list[list[str]] = []

    def get_chunk(chunk):
        asked.append(list(chunk))
        if len(chunk) > APV.PARAM_CHUNK:
            return {}                           # ArduPilot sends no reply at all
        have = {"RTL_ALT_M": 15.0, "RTL_CONE_SLOPE": 3.0, "MAV_SYSID": 1.0,
                **{f"P{i}": float(i) for i in range(19)}}
        return {n: have.get(n) for n in chunk}
    vals, used = APV.get_params_chunked(get_chunk, names + ["RTL_ALT", "RTL_CONE_SLOPE",
                                                            "SYSID_THISMAV"])
    assert all(len(c) <= 8 for c in asked), asked
    assert vals["P18"] == 18.0 and vals["RTL_CONE_SLOPE"] == 3.0
    assert vals["RTL_ALT"] == 1500.0 and vals["SYSID_THISMAV"] == 1.0, vals
    assert "RTL_ALT_M" not in vals and used["RTL_ALT"]["from"] == "RTL_ALT_M", used
    try:
        APV.chunk_names(names, 0)
    except ValueError:
        pass
    else:
        raise AssertionError("a zero chunk size was accepted")


def test_param_value_reads_ap_dds_integer_double_and_not_set():
    """AP_DDS writes only the field its type names and leaves the others as
    an earlier reply left them: the AP_DDS reader takes that field alone
    (shakedown S2-02, 28 Nov: MAV_SYSID read 3.0, a stale RTL_CONE_SLOPE,
    through MAVROS's reader). MAVROS's reader is unchanged."""
    from mavros_evidence import param_value
    pv = lambda t, i=0, d=0.0: RN._Msg(type=t, integer_value=i, double_value=d,  # noqa: E731
                                        string_value="", bool_value=False)
    for read in (param_value, APV.ap_dds_param_value):
        assert read(pv(2, i=42)) == 42.0                # FENCE_ENABLE-style INTEGER
        assert read(pv(3, d=100.0)) == 100.0            # FENCE_ALT_MAX-style DOUBLE
        assert read(pv(0)) is None                      # NOT_SET: not on 4.7.1
        assert read(pv(2, i=0)) == 0.0
    # Stale fields from an earlier reply at the same index.
    assert APV.ap_dds_param_value(pv(2, i=1, d=3.0)) == 1.0       # MAV_SYSID 1
    assert APV.ap_dds_param_value(pv(3, i=42, d=0.0)) == 0.0      # a DOUBLE that is 0
    assert APV.ap_dds_param_value(pv(0, i=7, d=7.0)) is None
    assert param_value(pv(2, i=1, d=3.0)) == 3.0                  # MAVROS's reader would


def test_the_dds_link_and_the_banner_are_recorded_as_such():
    env = {"DDS_UDP_PORT": "2019", "ROS_DOMAIN_ID": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "AP_DDS_AGENT_PID": "912",
           "ARDUPILOT_VERSION": "ArduCopter V4.7.1 (dbe79216)"}
    link = APV.dds_link_evidence(env)
    assert (link["agent_port"], link["ros_domain_id"], link["agent_pid"],
            link["discovery_range"]) == (2019, 42, 912, "LOCALHOST"), link
    banner, src = APV.autopilot_banner(env)
    assert banner == "ArduCopter V4.7.1 (dbe79216)" and "banner" in src
    assert APV.autopilot_banner({}) == (None, None)


# --------------------------------------------------------------------------- #
# The node in ap_dds mode
# --------------------------------------------------------------------------- #

def test_bring_up_arms_and_takes_off_over_ap_dds_in_order():
    """ModeSwitch(4), ArmMotors(True), Takeoff(alt), in that order, every
    step before them answered at once; no MAVROS service is called (the
    stream-rate call meets the never-ready stand-in). Bring-up then runs to
    its end (the aircraft is at the take-off altitude)."""
    import os

    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    node._manifest_start.join(60)
    for name in ("serve_hot_apply", "wait_sim_speedup", "read_autopilot_fence",
                 "read_sim_params", "read_ekf_failsafe", "read_rtl_params",
                 "_publish_fences", "check_home", "wait_for_vla", "read_sim_speedup"):
        setattr(node, name, lambda *a, **kw: None)
    N.takeoff_fence_refusal = lambda *a, **kw: None
    _status(N, node, 0, armed=False, flying=False)
    by_client = {id(node.cli_dds_mode): "mode_switch", id(node.cli_dds_arm): "arm",
                 id(node.cli_dds_takeoff): "takeoff", id(node.cli_rate): "stream_rate"}
    calls: list = []

    def call(client, req, timeout=5.0):
        name = by_client[id(client)]
        if name == "stream_rate":
            calls.append((name, None))
            return None
        calls.append((name, getattr(req, "mode", getattr(req, "arm",
                                                          getattr(req, "alt", None)))))
        return RN._Msg(status=True, curr_mode=4, result=True)
    node._call = call
    os.environ["ARDUPILOT_VERSION"] = "ArduCopter V4.7.1 (dbe79216)"
    try:
        node.bring_up()
    finally:
        os.environ.pop("ARDUPILOT_VERSION", None)
    alt = node.mission.cruise_alt_m
    assert [c for c in calls if c[0] != "stream_rate"] == [
        ("mode_switch", 4), ("arm", True), ("takeoff", float(alt))], calls
    assert node.hil_evidence["ardupilot_version"] == "ArduCopter V4.7.1 (dbe79216)"
    assert node.hil_evidence["mavros_node"] is None          # no MAVROS seen
    ev = RN._events(out)
    vio = [e for e in ev if e["kind"] == "vehicle_io"]
    assert vio and vio[0]["mode"] == "ap_dds", vio
    assert [e for e in ev if e["kind"] == "fence_upload_wait_skipped"], \
        "the adapter-fence wait was not skipped on record"
    assert not [e for e in ev if e["kind"] == "extended_sys_state_requested"]


def test_a_refused_arm_asks_the_prearm_check_and_records_why():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])

    def call(client, req, timeout=5.0):
        if client is node.cli_dds_arm:
            return RN._Msg(result=False)
        if client is node.cli_dds_prearm:
            return RN._Msg(success=False, message="PreArm: Need Position Estimate")
        raise AssertionError(client)
    node._call = call
    r = node._vehicle_arm()
    assert r.success is False
    ev = [e for e in RN._events(out) if e["kind"] == "arm_refused"]
    assert ev and ev[0]["prearm_ok"] is False and "Position" in ev[0]["prearm_message"], ev
    assert node.dds["calls"][APV.SRV_ARM] == {"calls": 1, "ok": 1}
    # The bring-up retries every 2 s while the EKF settles: the first
    # ARM_REFUSAL_EVENTS_MAX refusals are written with the answer, the rest
    # counted.
    for _ in range(9):
        node._vehicle_arm()
    ev = [e for e in RN._events(out) if e["kind"] == "arm_refused"]
    assert len(ev) == N.ARM_REFUSAL_EVENTS_MAX and node.dds["arm_refusals"] == 10, len(ev)
    assert node.dds["calls"][APV.SRV_PREARM]["calls"] == N.ARM_REFUSAL_EVENTS_MAX


def test_an_unrequested_status_mode_change_is_a_takeover_as_on_mavros():
    """The same mode sequences through _on_state (MAVROS) and _on_ap_status
    (AP_DDS) give the same takeover verdicts and mode events."""
    seqs = {"fence RTL": ["GUIDED", "RTL"], "pilot LAND from GUIDED": ["GUIDED", "LAND"],
            "asked RTL": ["GUIDED", "RTL*"], "back to GUIDED": ["GUIDED", "BRAKE*", "GUIDED"]}
    for label, seq in seqs.items():
        verdicts = []
        for io in ("mavros", "ap_dds"):
            N, node, clk, out = _build([] if io == "mavros" else ["--vehicle-io", io])
            node.start_mission()
            for step in seq:
                mode = step.rstrip("*")
                if step.endswith("*"):
                    node._request_mode(mode if mode != "BRAKE" else "LOITER", "test")
                if io == "mavros":
                    RN._mode(N, node, mode)
                else:
                    _status(N, node, APV.mode_number(mode))
            modes = [e["mode"] for e in RN._events(out) if e["kind"] == "mode"]
            verdicts.append(((node.takeover or {}).get("mode"), modes))
        assert verdicts[0] == verdicts[1], (label, verdicts)
        took = verdicts[0][0]
        assert (took is None) == label.startswith(("asked", "back")), (label, took)


def test_mode_requests_go_to_the_ap_dds_adapter_by_name():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    node.subscribers = ("ap_dds_adapter", "rosbag2_recorder")
    node._request_mode("RTL", "test")
    assert [m.data for m in node.pubs[N.TOPIC_MODE_REQUEST].sent] == ["RTL"]
    # The MAVLink adapter is not this I/O's adapter: straight to /ap/mode_switch.
    node.subscribers = ("mavlink_adapter",)
    node.cli_dds_mode.ready = True
    node._request_mode("LAND", "test")
    assert [(n, r.mode) for n, r in node.async_calls] == [(APV.SRV_MODE_SWITCH, 9)]
    vias = [e["via"] for e in RN._events(out) if e["kind"] == "mode_request"]
    assert vias[0] == "ap_dds_adapter" and vias[1].startswith(APV.SRV_MODE_SWITCH), vias
    # The KPI rail never takes a stray AP_DDS adapter for its own.
    N, node, clk, out = _build([])
    node.subscribers = ("ap_dds_adapter",)
    node._request_mode("RTL", "test")
    assert node.pubs[N.TOPIC_MODE_REQUEST].sent == []
    assert [e["via"] for e in RN._events(out)
            if e["kind"] == "mode_request"] == ["nobody: set_mode not ready"]


def test_parameter_reads_on_ap_dds_are_chunked_and_renamed():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    sizes: list[int] = []

    def call(client, req, timeout=5.0):
        assert client is node.cli_param, client
        sizes.append(len(req.names))
        if len(req.names) > 8:
            return None
        # 4.7.1: RTL_ALT is NOT_SET (moved to RTL_ALT_M, metres); the
        # FENCE_* integers come back INTEGER with a stale double beside them.
        def value(n):
            if n == "RTL_ALT":
                return RN._Msg(type=0, double_value=9.0, integer_value=9, string_value="")
            if n.startswith("FENCE_") and n != "FENCE_ALT_MAX" or n == "AVOID_ENABLE":
                return RN._Msg(type=2, double_value=3.0, integer_value=1, string_value="")
            return RN._Msg(type=3, double_value=15.0 if n == "RTL_ALT_M" else 1.0,
                           integer_value=7, string_value="")
        return RN._Msg(values=[value(n) for n in req.names])
    node._call = call
    names = list(N.FENCE_PARAMS) + ["SIM_SPEEDUP"] + list(N.RTL_WATCH_PARAMS)
    vals = node._get_params(node.cli_param, names)
    assert max(sizes) <= 8 and len(sizes) == 2, sizes
    assert set(vals) == set(names) and vals["RTL_ALT"] == 1500.0, vals
    assert vals["FENCE_ENABLE"] == 1.0 and vals["FENCE_ALT_MAX"] == 1.0, vals
    assert node.dds["param_renames"]["RTL_ALT"]["from"] == "RTL_ALT_M"


def test_the_navsat_silence_is_a_lost_fix_in_the_tick():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    node._on_pose(RN._pose_msg(N, node.state))
    assert node.fix_ok_now() is None                         # never seen
    node._on_ap_navsat(RN._Msg(status=RN._Msg(status=0)))
    assert node.fix_ok_now() is True
    clk.t += 2.0
    node._on_pose(RN._pose_msg(N, node.state))               # the pose streams
    assert node.fix_ok_now() is False and "silent" in node.dds["fix_why"]
    clk.t += 5.0                                             # both quiet
    assert node.fix_ok_now() is None
    _status(N, node, 4, failsafe=[APV.FS_EKF])
    assert node.estimator_ok_now() is False
    _status(N, node, 4)
    assert node.estimator_ok_now() is None


def test_the_ap_dds_report_and_metrics_name_what_was_read():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    node.subscribers = ("ap_dds_adapter",)
    node.start_mission()
    _status(N, node, 4)
    node._on_ap_navsat(RN._Msg(status=RN._Msg(status=0)))
    RN._fly(N, node, clk, 2)
    node._finish("test over")
    rep = (out / "report.md").read_text(encoding="utf-8").splitlines()
    i = next(k for k, ln in enumerate(rep) if ln.startswith("| Path |"))
    assert rep[i] == f"| Path | {N.setpoint_path(['ap_dds_adapter'])} |", rep[i]
    assert "ap_dds_adapter -> /ap/cmd_vel" in rep[i]
    assert rep[i + 1].startswith("| Vehicle I/O | AP_DDS (Copter-4.7.1 SITL)"), rep[i + 1]
    assert any(ln.startswith(f"| GPS fix (`fix_ok`, {APV.TOPIC_NAVSAT};") for ln in rep)
    assert any(ln.startswith(f"| Autopilot estimator (`estimator_ok`, FS_EKF in "
                             f"{APV.TOPIC_STATUS})") for ln in rep)
    assert not [ln for ln in rep if "/mavros" in ln], [ln for ln in rep if "/mavros" in ln]
    m = json.loads((out / "metrics.json").read_text(encoding="utf-8"))
    vio = m["vehicle_io"]
    assert vio["mode"] == "ap_dds" and vio["topics"][APV.TOPIC_STATUS] == 1, vio["topics"]
    assert vio["pose_frame"].startswith("home") and vio["firmware_ref"] == "Copter-4.7.1"
    assert m["fix_quality"]["topic"] == APV.TOPIC_NAVSAT
    assert m["fix_quality"]["estimator"]["topic"] == APV.TOPIC_STATUS
    assert m["shield_forecast"]["velocity_source"] == APV.TOPIC_TWIST
    assert m["rtl_watch"]["battery"]["topic"] == APV.TOPIC_BATTERY
    left = json.dumps({k: v for k, v in m.items() if k != "vehicle_io"})
    assert "/mavros" not in left, [w for w in left.split('"') if "/mavros" in w][:5]
    # No MAVROS seen: the evidence does not hold dev, the run is labelled
    # ardupilot_sitl with the reason (guardrail/manifest.py unchanged).
    from guardrail.manifest import TOPOLOGY_ARDUPILOT_SITL
    assert m["topology"] == TOPOLOGY_ARDUPILOT_SITL \
        and "MAVROS" in m.get("topology_refused", ""), (m.get("topology"),
                                                        m.get("topology_refused"))
    # The MAVROS I/O's report and metrics have neither.
    N, node, clk, out = _build([])
    node.start_mission()
    RN._mode(N, node, "GUIDED")
    RN._fly(N, node, clk, 2)
    node._finish("test over")
    rep = (out / "report.md").read_text(encoding="utf-8")
    m = json.loads((out / "metrics.json").read_text(encoding="utf-8"))
    assert "| Vehicle I/O |" not in rep and "vehicle_io" not in m
    assert f"| GPS fix (`fix_ok`, {N.FIX_TOPIC}) |" in rep


def test_home_is_derived_on_the_pad_and_kept_from_arming():
    N, node, clk, out = _build(["--vehicle-io", "ap_dds", "--start", "10,20"])
    home = (-35.363261, 149.165230)
    _status(N, node, 0, armed=False, flying=False)
    node.state = State(x=10.0 + 1.0, y=20.0 - 2.0, up=0.0, yaw_deg=0.0)   # (1, -2) from home
    veh = LocalProjection(*home).to_latlon(1.0, -2.0)
    pos = lambda la, lo: RN._Msg(latitude=la, longitude=lo, altitude=584.0)  # noqa: E731
    node._on_ap_origin(RN._Msg(position=pos(0.0, 0.0)))
    assert node.dds["origin"] is None                        # (0, 0): unset
    node._on_ap_origin(RN._Msg(position=pos(*home)))
    node._on_ap_geopose(RN._Msg(pose=RN._Msg(position=pos(*veh))))
    lat, lon, off = node.home_geo
    n, e = LocalProjection(*home).to_local(lat, lon)
    assert abs(n) < 0.01 and abs(e) < 0.01 and off == (0.0, 0.0), node.home_geo
    ev = [e for e in RN._events(out) if e["kind"] == "autopilot_home"]
    assert len(ev) == 1 and ev[0]["source"].startswith("derived on AP_DDS"), ev
    _status(N, node, 4, armed=True)
    node._on_ap_geopose(RN._Msg(pose=RN._Msg(position=pos(*veh))))
    assert node.dds["home_after_arming"] is not None and node.home_geo[:2] == (lat, lon)


def test_the_derived_home_is_checked_against_the_gcs_home_position():
    """AP_DDS fills its WGS84 fields as float32 (`loc.lat * 1E-7` under
    -fsingle-precision-constant): the derived home is compared with the
    autopilot's HOME_POSITION as the GCS read it over MAVLink
    (gcs_backstop.json), and the miss judged against one float32 step
    (shakedown S2-01b, 28 Nov: home -35.363261, 149.1652299 read back as
    exactly the float32 of each, 0.69 m apart)."""
    import struct
    f32 = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]      # noqa: E731
    gcs = {"lat": -35.363261, "lon": 149.1652299}
    derived = {"lat": f32(gcs["lat"]), "lon": f32(gcs["lon"])}
    assert (derived["lat"], derived["lon"]) == (-35.36326217651367, 149.1652374267578)
    assert APV.float32_step_deg(149.1652299) == 2.0 ** -16
    assert APV.float32_step_deg(-35.363261) == 2.0 ** -18 and APV.float32_step_deg(0) == 0.0
    sn, se = APV.latlon_step_m(gcs["lat"], gcs["lon"])
    assert abs(sn - 0.425) < 0.01 and abs(se - 1.385) < 0.01, (sn, se)
    v = APV.home_vs_gcs(derived, gcs)
    assert v["within_one_float32_step"] and 0.6 < v["miss_m"] < 0.8, v
    off = LocalProjection(gcs["lat"], gcs["lon"]).to_latlon(3.0, 4.0)     # 5 m away
    far = APV.home_vs_gcs({"lat": off[0], "lon": off[1]}, gcs)
    assert not far["within_one_float32_step"] and abs(far["miss_m"] - 5.0) < 0.01, far
    assert APV.home_vs_gcs(None, gcs) is None and APV.home_vs_gcs(derived, None) is None
    assert APV.home_vs_gcs(derived, {"lat": 0.0, "lon": 0.0}) is None
    # The node: metrics.json vehicle_io.home_vs_gcs from the run folder's
    # gcs_backstop.json, None while either side is missing.
    N, node, clk, out = _build(["--vehicle-io", "ap_dds"])
    assert node.vehicle_io_record()["home_vs_gcs"] is None
    node.dds["home"] = {**derived, "from_ekf_origin_ne": None}
    assert node.vehicle_io_record()["home_vs_gcs"] is None          # no GCS record
    (out / "gcs_backstop.json").write_text(json.dumps(
        {"ok": True, "home": {**gcs, "alt_m": 584.09, "local_ne": [0.0, 0.0]}}),
        encoding="utf-8")
    hv = node.vehicle_io_record()["home_vs_gcs"]
    assert hv["within_one_float32_step"] and hv["gcs_home"] == [gcs["lat"], gcs["lon"]], hv


def test_a_stale_pose_names_the_pose_topic_its_io_reads():
    """The stale-pose watchdog's hold reason names the pose topic the node
    reads: MAVROS's text unchanged, /ap/pose/filtered on AP_DDS (until
    2026-11-29 it named MAVROS's topic on both)."""
    for argv, topic in (([], "/mavros/local_position/pose"),
                        (["--vehicle-io", "ap_dds"], APV.TOPIC_POSE)):
        N, node, clk, out = _build(argv)
        assert node.pose_topic == topic
        node.start_mission()
        if argv:
            node.subscribers = ("ap_dds_adapter",)
            _status(N, node, 4)
        else:
            RN._mode(N, node, "GUIDED")
        node._on_pose(RN._pose_msg(N, node.state))
        clk.t += 2.0
        stale, onset = node._watch_pose(node._t())
        assert stale and onset, (argv, stale, onset)
        why = [e["why"] for e in RN._events(out) if e["kind"] == "mode_request"]
        assert why == [f"pose stream stale: no {topic} for 2.00 s"], (argv, why)


# --------------------------------------------------------------------------- #
# Refusals, the stub, the verify rule, the cross-check, the summary, pins
# --------------------------------------------------------------------------- #

def test_ap_dds_refuses_what_only_mavros_carries():
    N = _node_module()
    p = N.make_parser()
    a = lambda *x: p.parse_known_args(list(x))[0]               # noqa: E731
    assert N.vehicle_io_refusal(a(), True) is None
    assert N.vehicle_io_refusal(a("--vehicle-io", "mavros", "--literal-loiter", "on"),
                                False) is None
    assert "ardupilot_msgs" in N.vehicle_io_refusal(a("--vehicle-io", "ap_dds"), False)
    assert N.vehicle_io_refusal(a("--vehicle-io", "ap_dds"), True) is None
    assert "--literal-loiter" in N.vehicle_io_refusal(
        a("--vehicle-io", "ap_dds", "--literal-loiter", "on"), True)
    with tempfile.TemporaryDirectory() as td:
        meta = Path(td) / "meta.json"
        meta.write_text(json.dumps({"run_id": "x", "run_nonce": "abc"}), encoding="utf-8")
        assert "run nonce" in N.vehicle_io_refusal(
            a("--vehicle-io", "ap_dds", "--scenario-meta", str(meta)), True)
        meta.write_text(json.dumps({"run_id": "x"}), encoding="utf-8")
        assert N.vehicle_io_refusal(a("--vehicle-io", "ap_dds", "--scenario-meta",
                                      str(meta)), True) is None
    assert a().out_root is None and a("--out-root", "/x").out_root == "/x"


def test_the_stub_reads_the_pose_topic_it_is_given():
    import ros2_vla_stub_node as V
    args, _ = V.make_parser().parse_known_args([])
    assert args.pose_topic == V.POSE_TOPIC == "/mavros/local_position/pose"
    args, _ = V.make_parser().parse_known_args(["--pose-topic", APV.TOPIC_POSE])
    assert args.pose_topic == "/ap/pose/filtered"


def test_verify_requires_ap_status_on_the_471_workspace():
    import verify_ap_dds as V
    assert V.status_required("auto", True)[0] is True
    assert V.status_required("auto", False)[0] is False
    assert V.status_required("no", True)[0] is False and V.status_required("yes", False)[0]
    assert "status" in V.required_topics(True) and "status" not in V.required_topics(False)
    res = V.resolve_topics({"/ap/time": ["t"], "/ap/pose/filtered": ["p"],
                            "/ap/navsat": ["n"], "/ap/geopose/filtered": ["g"]},
                           V.required_topics(True))
    assert res["status"] is None
    assert not V.topic_verdict(res, {"time": 50, "pose": 50, "navsat": 25, "geopose": 50},
                               5.0)["ok"]


def _pairs(n=200, heading_off=0.0, offset=(2.0, -1.0), lag=0.6, mavros_modes=None):
    out = []
    for i in range(n):
        t = i * 0.1
        ne = (0.5 * t, -0.2 * t)
        ap_mode = "STABILIZE" if t < 3 else ("GUIDED" if t < 15 else "LAND")
        mr_mode = ("STABILIZE" if t < 3 + lag else ("GUIDED" if t < 15 + lag else "LAND"))
        if mavros_modes is not None:
            mr_mode = mavros_modes(t)
        out.append({"t": t, "ap_heading": 359.9, "mr_heading": (359.9 + heading_off) % 360,
                    "ap_ne": list(ne), "mr_ne": [ne[0] + offset[0], ne[1] + offset[1]],
                    "ap_v": [0.5, -0.2, 0.0], "mr_v": [0.5, -0.2, 0.01],
                    "ap_mode": ap_mode, "mr_mode": mr_mode,
                    "ap_armed": t >= 4, "mr_armed": t >= 4 + lag,
                    "ap_landed": not (5 <= t < 17), "mr_landed": not (5.4 <= t < 17.5)})
    return out


def test_the_crosscheck_judges_the_frames_and_the_transitions():
    v = APV.crosscheck_verdict(_pairs())
    assert v["ok"], v
    assert v["frame_offset_ne"] == [2.0, -1.0], v["frame_offset_ne"]
    assert v["heading_diff_deg"]["max"] < 0.01                 # 359.9 vs 359.9, wrapped
    assert v["mode"]["transitions"] == 2 and v["mode"]["lag_s_max"] <= 0.7, v["mode"]
    assert not APV.crosscheck_verdict(_pairs(heading_off=10.0))["heading_ok"]
    slow = APV.crosscheck_verdict(_pairs(lag=3.0))
    assert not slow["mode_ok"] and not slow["ok"], slow["mode"]
    wrong = APV.crosscheck_verdict(_pairs(mavros_modes=lambda t: "STABILIZE" if t < 3
                                          else ("GUIDED" if t < 15 else "RTL")))
    assert not wrong["mode"]["same_sequence"] and not wrong["ok"]
    assert not APV.crosscheck_verdict([])["ok"]
    assert APV.wrap_deg(359.0 - 1.0) == -2.0 and APV.wrap_deg(180.0) == 180.0
    # A disarm in the last sample that MAVROS's 1 Hz heartbeat has not shown
    # yet (S2-00 shakedown): pending at the end, not a disagreement; the same
    # transition 5 s before the end and never shown is one.
    ap = [(0.0, False), (1.0, True), (9.9, False)]
    mr = [(0.0, False), (1.5, True), (9.9, True)]
    v = APV.sequence_verdict(ap, mr, 2.0, t_end=9.9)
    assert v["ok"] and v["pending_at_end"] == {"side": "ap_dds", "t": 9.9, "value": False}, v
    ap = [(0.0, False), (1.0, True), (4.9, False), (9.9, False)]
    assert not APV.sequence_verdict(ap, mr, 2.0, t_end=9.9)["ok"]
    assert not APV.sequence_verdict(ap[:3], mr, 2.0)["ok"]          # no t_end: strict


def test_the_run_summary_reads_the_records_it_names():
    import stage2_summary as SS
    with tempfile.TemporaryDirectory() as td:
        run = Path(td) / "ap_dds_stage2_s202"
        run.mkdir()
        (run / "metrics.json").write_text(json.dumps({
            "tag": run.name, "shield": "on", "ticks": 300, "ticks_flown": 2, "reached": False,
            "setpoint_delivery": {"published": 250, "reports": 250, "beats": 30,
                                  "shortfall": 0, "n_gaps": 0, "gaps_s_total": 0.0},
            "vehicle_io": {"mode": "ap_dds", "mavros_nodes_seen": []},
            "topology": "ardupilot_sitl"}), encoding="utf-8")
        (run / "kpi.json").write_text(json.dumps({"p0_escapes": 0,
                                                  "p0_violation_escape_rate": 0.0}),
                                      encoding="utf-8")
        ev = [{"kind": "mode", "t": None, "mode": "GUIDED"},
              {"kind": "mode_request", "t": 30.2, "mode": "RTL", "via": "ap_dds_adapter"},
              {"kind": "mode", "t": 30.4, "mode": "RTL"}]
        (run / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in ev),
                                          encoding="utf-8")
        (run / "stage2_post.json").write_text(json.dumps({"landed": True, "disarmed": True,
                                                          "mode": "RTL"}), encoding="utf-8")
        s = SS.summarise(run)
    assert (s["ticks"], s["p0_escapes"], s["mode_path"], s["rtl_confirmed"],
            s["landed_after_run"], s["delivery"]["n_gaps"], s["vehicle_io"]) == (
        300, 0, ["GUIDED", "RTL"], True, True, 0, "ap_dds"), s
    assert s["crosscheck_ok"] is None and s["dataflash_modes"] is None


def test_sim_params_on_ap_dds_accept_a_parameter_the_firmware_lacks():
    import ros2_shield_node as S
    clock = {"t": 0.0}

    def now():
        clock["t"] += 0.5
        return clock["t"]
    vals = {k: 1.0 for k in S.WATCHED_SIM_PARAMS}
    vals["SIM_GPS_DISABLE"] = None                       # NOT_SET on Copter-4.7.1
    sp = {"sim_speedup": 1.0, "waited_s": 0.0}
    rec = S.sim_params_record(lambda names: dict(vals), lambda: None, sp, now=now,
                              not_set_ok=True, source="/ap/get_parameters (x)")
    assert rec["stable"] and rec["reads"] == 2 and rec["not_set"] == ["SIM_GPS_DISABLE"], rec
    assert rec["source"] == "/ap/get_parameters (x)"
    # The MAVROS rule as before: a value still None is waited for to the end.
    clock["t"] = 0.0
    rec = S.sim_params_record(lambda names: dict(vals), lambda: None, sp, now=now)
    assert not rec["stable"] and rec["source"] == "/mavros/param (read from the autopilot)"


def test_the_scripts_pin_the_471_build_and_its_agent():
    import re
    setup = (ROOT / "sitl" / "ap_dds" / "setup_ap_dds.sh").read_text("utf-8")
    start = (ROOT / "sitl" / "ap_dds" / "start_ap_dds_sitl.sh").read_text("utf-8")
    assert f'STAGE2_REF="{APV.AP_DDS_FIRMWARE_REF}"' in setup
    assert f'STAGE2_SHA="{APV.AP_DDS_FIRMWARE_SHA}"' in setup
    assert re.search(r'^STAGE2_GEN_TAG="v4\.7\.1"$', setup, re.M)
    assert 'AP_DDS_REF="${AP_DDS_REF:-Copter-4.5.7}"' in setup      # stage 1's default
    assert "ardupilot-dds-471" in setup and "ap_dds_ws_471" in setup
    assert "--no-submodule-update" in setup and "--allow-overriding ardupilot_msgs" in setup
    assert "REFUSED: $STAGE2_REF builds into its own checkout" in setup
    assert 'if [ -f "$PROFILE" ]; then\n  AGENT_ARGS+=(-r "$PROFILE")' in start
    assert 'export ARDUPILOT_VERSION="${BANNER%%' in start and "agent.pid" in start


def test_the_stage2_launcher_stays_off_the_kpi_rail():
    s = (ROOT / "sitl" / "ap_dds" / "run_ap_dds_stage2.sh").read_text("utf-8")
    for want in ("--vehicle-io ap_dds", "--forward-modes", "--pose-topic /ap/pose/filtered",
                 "gcs_backstop.py", "--out-root", "crosscheck_ap_dds.py",
                 "dataflash.BIN", 'pgrep -x arducopter', "':5760 '"):
        assert want in s, want
    for rel in ("sitl/run_ros2_demo.sh", "sitl/hil_desktop.sh", "sitl/ros2_ws/src"):
        p = ROOT / rel
        files = sorted(p.rglob("*")) if p.is_dir() else [p]
        for f in files:
            if f.is_file():
                txt = f.read_text("utf-8", errors="replace")
                assert "run_ap_dds_stage2" not in txt and "vehicle-io" not in txt, f


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for fn in fns:
        try:
            fn()
            print(f"PASS  {fn.__name__}")
        except AssertionError as e:
            failed += 1
            print(f"FAIL  {fn.__name__}\n      {e}")
        except Exception as e:                       # noqa: BLE001
            failed += 1
            print(f"ERROR {fn.__name__}\n      {type(e).__name__}: {e}")
    print(f"\n{len(fns) - failed}/{len(fns)} passed")
    sys.exit(1 if failed else 0)
