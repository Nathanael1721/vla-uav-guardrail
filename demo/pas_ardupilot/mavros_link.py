"""ArduPilot over MAVROS 2 - the grant's safety path - and a ROS 2 camera source.

The grant's interface table (Architecture constraints, p3):

    VLA -> Shield        ROS 2 topic, std_msgs/Float32MultiArray (4-D action), 10 Hz
    Shield -> MAVROS 2   ROS 2 topic, mavros_msgs/PositionTarget, 10-50 Hz
    MAVROS 2 -> ArduPilot  MAVLink SET_POSITION_TARGET_LOCAL_NED

So the Shield's output goes out on /mavros/setpoint_raw/local as a
PositionTarget (not the geometry_msgs/Twist that sitl/ros2_shield_node.py
publishes).

THE VLA -> SHIELD HOP IS IN-PROCESS ON THIS NODE. The pilot, the Shield and
this link share one process, so the table's first row is a function call here,
not a topic. Record copies of the raw and the filtered 4-D actions are
published as Float32MultiArray on /pas/raw_action_4d and /pas/safe_action_4d -
deliberately NOT on /vla/action_4d, which is sitl/ros2_shield_node.py's input:
if that node (and sitl/mavlink_adapter_node.py, which also writes
/mavros/setpoint_raw/local) were up on the same ROS graph, a raw action
published there would be filtered by a second Shield and two Shields would
command one aircraft. A rosbag2 of /pas/* shows what this node's pilot asked
for and what its Shield let through; it is not the grant's topic chain.

ONE NODE, THREE TOPOLOGIES, NO CODE CHANGE

    dev     this node in WSL, MAVROS in WSL, fcu_url udp://:14555@
    hil     this node and MAVROS on the Jetson Orin, fcu_url
            udp://:14555@<desktop-ip>:14555, fed by mavlink-router's UDP output
            on the desktop. This is the reference repository's layout, the one
            docs/DESIGN-topologies.md chose, and the one guardrail.manifest's
            hil evidence check accepts (it requires a non-loopback fcu_url
            remote). The grant's table words it "Desktop runs sims + MAVROS +
            GCS"; that variant needs MAVROS in WSL with mirrored networking and
            Cyclone DDS peers across the cable, and a manifest.py change -
            docs/DESIGN-projectairsim-ardupilot.md records the difference.
    flight  this node on the Orin, MAVROS on the Orin with fcu_url pointing at
            the flight controller's serial port, camera from a ROS 2 image topic

Only MAVROS's launch arguments and --camera change between them.

WHAT THE AUTOPILOT DOES ON ITS OWN is recorded too: /mavros/state (mode, arm),
/mavros/extended_state (landed), /mavros/statustext/recv (ArduPilot's
messages) and /mavros/time_reference (the FCU clock, from SYSTEM_TIME, which
gives the real-time factor). MAVROS 2 publishes no FENCE_STATUS, so on this
link a fence breach shows only as the autopilot leaving GUIDED on its own (the
node records that as a takeover) and the fence breach count stays None, never 0.

WHAT THE PYMAVLINK LINK DOES, THIS ONE DOES TOO (2026-10-12): the body pitch
and roll from /mavros/local_position/pose (the depth rules read the pitch; it
was always None here, so they judged every box at level), the GeoFence zones
through /mavros/geofence/push and a read-back through /mavros/geofence/pull,
the throttle override for the literal LOITER hold on /mavros/rc/override
(with /mavros/rc/in to see it took), the fcu_url from the node MAVROS 2
declares it on (/mavros_node; then /mavros, then the router's fcu_urls array -
the manifest's dev label beside this rail's scene needs it, and every stored
ROS 2 run found none on /mavros), else the launch script's MAVROS_FCU_URL,
the fence list held before the upload (`read_fence`), and the hil evidence
sitl/ros2_shield_node.py
records beside it (which processes run on this host, and so where MAVROS
runs), without which an Orin node's run behind mavlink-router
(`udp://:14555@`) could never show the autopilot runs elsewhere. MAVROS
sends an RC override as its own system id (its `system_id` parameter), and
ArduPilot takes one only from SYSID_MYGCS: the plan reads both and says
whether they match.

THE EPISODE IN THE BAG (ARCH-22, 2026-11-28; --bag-observations on). The
grant's episode bundle holds "episode.bag2/ # rosbag2 capture: sensors,
actions, MAVLink, mode changes", and its data record's observation is
"rosbag2 image + state topics". On this rail the camera frames reach the
node over Project AirSim's own client, not ROS 2, so until this date no bag
held an image. Two publishers on this link's node give the recorder
(deploy/docker/entrypoint.sh, role record) what it needs:

  * ObservationPublisher: the exact JPEG bytes each VLA request carried
    (vla_mission.VLAFrames.commit, the bytes vla_frames/<sha256>.jpg keeps)
    as sensor_msgs/CompressedImage on /vla/observation/front and
    /vla/observation/down, and the commit record as std_msgs/String JSON on
    /vla/observation/meta - published off the 10 Hz loop, on its own thread
    behind a bounded queue (reliable, volatile, keep_last 30), counted
    (published, dropped, errors), never raising into the loop;
  * ManifestFramePublisher: the episode's manifest as a latched frame on
    /guardrail/manifest (guardrail.manifest manifest_frame), the start frame
    from bring_up's `on_arm_request` - on the pad, before the first arm
    request, waiting a bounded time for the recorder and its
    acknowledgement - and the end frame with manifest.json's six fields.

This node must not share a ROS graph with sitl/ros2_shield_node.py: both
publish /guardrail/manifest.

rclpy and the message classes are injectable (`rclpy=`, `msgs=`) so the tests
can drive this module with stand-ins; nothing here is exercised against a live
MAVROS by the test suite.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
import sys
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for _p in (ROOT, HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from guardrail.manifest import (ARMING_FIELDS, FRAME_END,           # noqa: E402
                                FRAME_START, MANIFEST_TOPIC, UNRESOLVED,
                                arming_manifest_fields,
                                collect_host_evidence,
                                decode_custom_version,
                                describe_autopilot_version, manifest_frame,
                                mavros_location, network_link_evidence,
                                scan_local_processes, start_manifest_fields)
from guardrail.models import Action4D, State                         # noqa: E402

from autopilot import (COPTER_MODES, FENCE_PARAMS, RC_OVERRIDE_IGNORE,  # noqa: E402
                       RC_OVERRIDE_RELEASE, FrameAnchor, Snapshot,
                       enu_position_target, snapshot_velocity)

TOPIC_SETPOINT = "/mavros/setpoint_raw/local"
# The aircraft's measured velocity (geometry_msgs/TwistStamped, ENU).
TOPIC_VELOCITY = "/mavros/local_position/velocity_local"
# Record copies only; see the module docstring for why these are not the
# grant's /vla/action_4d.
TOPIC_RAW_ACTION = "/pas/raw_action_4d"
TOPIC_SAFE_ACTION = "/pas/safe_action_4d"
# The literal LOITER hold's throttle (created on first use, so a BRAKE run
# publishes nothing there).
TOPIC_RC_OVERRIDE = "/mavros/rc/override"
LANDED_STATE_ON_GROUND = 1

# THE SETPOINT THROUGH THE MAVLINK ADAPTER (2026-11-15, WP3-09; opt-in).
#
#   mavros   (default) this node publishes the Shield's emitted action itself,
#            a PositionTarget on /mavros/setpoint_raw/local (enu_position_
#            target), as every perception-rail flight has.
#   adapter  this node publishes the emitted action in the BODY frame on the
#            adapter's input, /shield/setpoint (std_msgs/Float32MultiArray
#            [vx_fwd, vy_right, vz_up, yaw_rate]: guardrail.frames.to_body at
#            the heading the tick rotated with), and sitl/mavlink_adapter_
#            node.py - the grant's single body -> local-NED boundary, as on the
#            ROS 2 rail - turns it into the PositionTarget. No PositionTarget
#            publisher is created here, so the adapter is the only writer of
#            /mavros/setpoint_raw/local. The adapter rotates with its own
#            heading from /mavros/local_position/pose, the topic this link
#            reads the heading from, so the two rotations differ by at most
#            one pose message, as on the ROS 2 rail.
#
# With `adapter`, bring_up refuses to arm unless an adapter subscribes
# /shield/setpoint and this node is that topic's only publisher (the adapter
# stops forwarding with two: sitl/mavlink_adapter_node.py, ONLY THE SHIELD
# FLIES), waiting ADAPTER_WAIT_S. The mode requests, the mission-end LAND and
# the GeoFence upload stay this link's own MAVROS service calls: the FSM's
# requests here are ArduCopter's mode names (the hold already mapped) and
# LAND's result is read back at once, which the adapter's fire-and-report
# status topic does not give. If the adapter dies in flight, setpoints stop
# reaching ArduPilot, which stops in GUIDED after its GUID_TIMEOUT; the FSM's
# mode requests still go straight to MAVROS.
SETPOINT_VIA = ("mavros", "adapter")
DEFAULT_SETPOINT_VIA = "mavros"
# The adapter's input topic (sitl/mavlink_adapter_node.py TOPIC_SETPOINT).
TOPIC_ADAPTER_SETPOINT = "/shield/setpoint"
ADAPTER_WAIT_S = 10.0

# THE EPISODE IN THE BAG (module docstring; 2026-11-28). The topics the
# recorder's PAS_BAG_TOPICS name (deploy/docker/entrypoint.sh) and
# guardrail/episode_bag.py's OBSERVATION_TOPICS.
TOPIC_OBS_FRONT = "/vla/observation/front"
TOPIC_OBS_DOWN = "/vla/observation/down"
TOPIC_OBS_META = "/vla/observation/meta"
OBSERVATION_TOPICS = (TOPIC_OBS_FRONT, TOPIC_OBS_DOWN, TOPIC_OBS_META)
# The observations' publishers: reliable, volatile, keep_last OBS_QOS_DEPTH
# (a recorder that falls behind for 30 requests, about 2.5 s at the 13 Hz
# the feed asks at, loses the oldest; reliable retransmits the rest). The
# queue between the loop and the publishing thread holds OBS_QUEUE requests;
# one more is dropped and counted, never waited for.
OBS_QOS_DEPTH = 30
OBS_QUEUE = 64
# The start frame's waits, on the pad before the first arm request (as the
# ROS 2 Shield node's: sitl/ros2_shield_node.py MANIFEST_REVISION_WAIT_S,
# MANIFEST_SUBSCRIBER_WAIT_S, MANIFEST_ACK_WAIT_S).
MANIFEST_REVISION_WAIT_S = 5.0
MANIFEST_SUBSCRIBER_WAIT_S = 10.0
MANIFEST_ACK_WAIT_S = 2.0
BAG_ENV = ("VLAGUARD_BAG", "BAG")


def bag_recording(environ=None) -> bool:
    """Does the launch record a bag? VLAGUARD_BAG (deploy/orin/
    run_pas_perception.sh exports it from its BAG), else BAG, equal to "1"."""
    env = os.environ if environ is None else environ
    for key in BAG_ENV:
        value = env.get(key)
        if value is not None:
            return str(value).strip() == "1"
    return False


def load_msgs() -> SimpleNamespace:
    """The ROS 2 message and service types this module uses."""
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import (ExtendedState, OverrideRCIn, PositionTarget, RCIn,
                                 RCOut, StatusText, Waypoint)
    from mavros_msgs.msg import State as MavState
    from mavros_msgs.srv import (CommandBool, CommandTOL, SetMode, StreamRate,
                                 VehicleInfoGet, WaypointPull, WaypointPush)
    from rcl_interfaces.srv import GetParameters
    from rclpy.duration import Duration
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from sensor_msgs.msg import CompressedImage, Image, NavSatFix, TimeReference
    from std_msgs.msg import Float32MultiArray, Float64, String
    return SimpleNamespace(
        PoseStamped=PoseStamped, TwistStamped=TwistStamped,
        PositionTarget=PositionTarget, RCOut=RCOut,
        RCIn=RCIn, OverrideRCIn=OverrideRCIn, Waypoint=Waypoint,
        WaypointPush=WaypointPush, WaypointPull=WaypointPull,
        MavState=MavState, CommandBool=CommandBool, CommandTOL=CommandTOL,
        SetMode=SetMode, StreamRate=StreamRate, GetParameters=GetParameters,
        VehicleInfoGet=VehicleInfoGet, qos_sensor=qos_profile_sensor_data,
        Image=Image, NavSatFix=NavSatFix, Float32MultiArray=Float32MultiArray,
        Float64=Float64, ExtendedState=ExtendedState, StatusText=StatusText,
        TimeReference=TimeReference, CompressedImage=CompressedImage, String=String,
        # THE EPISODE IN THE BAG: the observations' QoS and the manifest's
        # (latched, as sitl/ros2_shield_node.py MANIFEST_QOS)
        qos_observation=QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=OBS_QOS_DEPTH,
                                   reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.VOLATILE),
        qos_latched=QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL),
        duration=lambda s: Duration(seconds=float(s)))


def enu_quat_to_ned_yaw(q) -> float:
    """MAVROS pose orientation (ENU, base_link FLU) -> NED heading, rad.

    ENU yaw is measured from East, counter-clockwise; NED heading from North,
    clockwise. heading = pi/2 - yaw_enu, wrapped to (-pi, pi].
    """
    yaw_enu = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    h = math.pi / 2.0 - yaw_enu
    return math.atan2(math.sin(h), math.cos(h))


def enu_quat_to_ned_pitch_roll(q) -> tuple[float, float]:
    """MAVROS pose orientation (ENU, base_link FLU) -> (pitch, roll) in the
    NED / FRD convention MAVLink's ATTITUDE uses, rad: nose up and right
    wing down positive. The ZYX angles of the FLU body in ENU have the same
    roll and the opposite pitch (FLU's y axis points left, so a nose-up
    rotation is negative about it)."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    s = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    return -math.asin(s), roll


class MavrosLink:
    name = "mavros"

    def __init__(self, node=None, rclpy=None, msgs=None, clock=time.time,
                 node_name: str = "pas_perception_node",
                 setpoint_via: str = DEFAULT_SETPOINT_VIA):
        if setpoint_via not in SETPOINT_VIA:
            raise ValueError(f"setpoint_via {setpoint_via!r} is not one of {SETPOINT_VIA}")
        self.setpoint_via = setpoint_via
        # What bring_up found on the adapter route (None on the default one).
        self.adapter_check: dict | None = None
        if rclpy is None:
            import rclpy as _rclpy                  # deferred: only on a ROS host
            rclpy = _rclpy
        self.rclpy = rclpy
        self.msgs = msgs or load_msgs()
        self.clock = clock
        # What this link owns, for close(): the node it created, and rclpy
        # when it was the one to initialise it. A node handed in is its
        # owner's, as is an rclpy someone else initialised.
        self._own_node = node is None
        self._own_rclpy = False
        self._closed = False
        if node is None:
            if not rclpy.ok():
                rclpy.init()
                self._own_rclpy = True
            node = rclpy.create_node(node_name)
        self.node = node
        self.snap = Snapshot()
        self.events: list[dict] = []
        self.connected = None
        # Whether /mavros/state EVER said connected: a run whose FCU dropped
        # before the end had a flight controller in the loop, and its evidence
        # says so. ever_ardupilot: whether it ever said so with an ArduCopter
        # mode name - is_ardupilot needs `connected`, so after a drop only
        # this tells an ArduPilot that dropped from a PX4 that did.
        self.ever_connected = False
        self.ever_ardupilot = False
        self.state_msgs = 0
        self.sim_speedup: float | None = None
        # The evidence check_topology_evidence() reads, in the keys
        # sitl/ros2_shield_node.py records, gathered from the live system.
        self.hil_evidence: dict = {
            "ros_distro": os.environ.get("ROS_DISTRO"), "mavros_node": None,
            "fcu_connected": None, "ardupilot_version": None,
            "ardupilot_version_source": None, "autopilot_kind": None,
            "network_link": None, **collect_host_evidence()}
        m = self.msgs
        node.create_subscription(m.MavState, "/mavros/state", self._on_state, 10)
        node.create_subscription(m.NavSatFix, "/mavros/global_position/global",
                                 self._on_global, m.qos_sensor)
        node.create_subscription(m.Float64, "/mavros/global_position/rel_alt",
                                 self._on_rel_alt, m.qos_sensor)
        node.create_subscription(m.PoseStamped, "/mavros/local_position/pose",
                                 self._on_pose, m.qos_sensor)
        # The EKF's local velocity, for the own-velocity forecast (ENU,
        # swapped to North/East/up in _on_velocity). A message set without
        # TwistStamped (a stand-in) leaves it unsubscribed: velocity() is
        # then None and the forecast starts from the command, as before.
        if getattr(m, "TwistStamped", None) is not None:
            node.create_subscription(m.TwistStamped, TOPIC_VELOCITY,
                                     self._on_velocity, m.qos_sensor)
        node.create_subscription(m.RCOut, "/mavros/rc/out", self._on_rc_out, 10)
        node.create_subscription(m.ExtendedState, "/mavros/extended_state",
                                 self._on_ext, 10)
        # Best effort, as MAVROS publishes these two: a reliable subscription
        # is "incompatible QoS" and receives nothing. On the first live MAVROS
        # run (pas_dev_mavros_01, 2026-10-28) both were, so ArduPilot's
        # real-time factor read None and no STATUSTEXT arrived; MAVROS's own
        # log said so, the node did not.
        node.create_subscription(m.StatusText, "/mavros/statustext/recv",
                                 self._on_text, m.qos_sensor)
        node.create_subscription(m.TimeReference, "/mavros/time_reference",
                                 self._on_time_ref, m.qos_sensor)
        node.create_subscription(m.RCIn, "/mavros/rc/in", self._on_rc_in, 10)
        # The setpoint's way out (SETPOINT_VIA): a PositionTarget of our own,
        # or the body action to the MAVLink adapter, never both.
        self.pub_sp = self.pub_body = None
        if setpoint_via == "adapter":
            self.pub_body = node.create_publisher(m.Float32MultiArray,
                                                  TOPIC_ADAPTER_SETPOINT, 10)
        else:
            self.pub_sp = node.create_publisher(m.PositionTarget, TOPIC_SETPOINT, 10)
        self.pub_raw = node.create_publisher(m.Float32MultiArray, TOPIC_RAW_ACTION, 10)
        self.pub_safe = node.create_publisher(m.Float32MultiArray, TOPIC_SAFE_ACTION, 10)
        self.pub_rc = None
        self.cli_fence_push = node.create_client(m.WaypointPush, "/mavros/geofence/push")
        self.cli_fence_pull = node.create_client(m.WaypointPull, "/mavros/geofence/pull")
        self.cli_mode = node.create_client(m.SetMode, "/mavros/set_mode")
        self.cli_arm = node.create_client(m.CommandBool, "/mavros/cmd/arming")
        self.cli_tol = node.create_client(m.CommandTOL, "/mavros/cmd/takeoff")
        self.cli_rate = node.create_client(m.StreamRate, "/mavros/set_stream_rate")
        self.cli_param = node.create_client(m.GetParameters,
                                            "/mavros/param/get_parameters")
        self.cli_mavros_param = node.create_client(m.GetParameters,
                                                   "/mavros/get_parameters")
        # MAVROS 2's mavros_node executable is three nodes: /mavros_node
        # declares fcu_url (what `-p fcu_url:=...` sets) and hands it to the
        # router /mavros_router as the string array fcu_urls; the UAS node
        # /mavros has none, which is why every stored ROS 2 rail run
        # (ros2fix2_*, ros2_shield_*) found none there and fell back to the
        # launch script's MAVROS_FCU_URL. Names from MAVROS 2's mavros_node.cpp
        # as recalled (review 2026-10-13), not yet read off a live MAVROS.
        self.cli_node_param = node.create_client(m.GetParameters,
                                                 "/mavros_node/get_parameters")
        self.cli_router_param = node.create_client(m.GetParameters,
                                                   "/mavros_router/get_parameters")
        self.cli_info = node.create_client(m.VehicleInfoGet, "/mavros/vehicle_info_get")

    # ---- subscriptions ---------------------------------------------------- #

    def _on_state(self, msg) -> None:
        t = self.clock()
        self.state_msgs += 1
        self.connected = bool(msg.connected)
        self.ever_connected = self.ever_connected or self.connected
        self.ever_ardupilot = self.ever_ardupilot or bool(
            self.connected and msg.mode in COPTER_MODES)
        # Receiving /mavros/state at all shows a MAVROS node on the graph;
        # msg.connected is MAVROS's own answer about the flight controller.
        self.hil_evidence["mavros_node"] = "/mavros"
        self.hil_evidence["fcu_connected"] = self.connected
        if bool(msg.armed) != self.snap.armed:
            self.events.append({"t": t, "kind": "armed" if msg.armed else "disarmed"})
        if msg.mode != self.snap.mode:
            self.events.append({"t": t, "kind": "mode", "mode": msg.mode})
        self.snap.armed, self.snap.mode, self.snap.t_heartbeat = bool(msg.armed), msg.mode, t

    def _on_global(self, msg) -> None:
        self.snap.t_pos = self.clock()
        self.snap.lat, self.snap.lon = float(msg.latitude), float(msg.longitude)
        # /global carries ellipsoid height (MAVROS converts from AMSL); kept for
        # the record only - the Shield uses rel_alt.
        self.snap.alt_msl = float(msg.altitude)

    def _on_rel_alt(self, msg) -> None:
        self.snap.rel_alt = float(msg.data)

    def _on_pose(self, msg) -> None:
        q = msg.pose.orientation
        self.snap.yaw = enu_quat_to_ned_yaw(q)
        self.snap.pitch, self.snap.roll = enu_quat_to_ned_pitch_roll(q)

    def _on_velocity(self, msg) -> None:
        """/mavros/local_position/velocity_local: MAVROS's ENU twist of the
        EKF's LOCAL_POSITION_NED (linear.x East, .y North, .z up)."""
        lin = msg.twist.linear
        s = self.snap
        s.lvn, s.lve, s.lvu = float(lin.y), float(lin.x), float(lin.z)
        s.t_lvel = self.clock()

    def velocity(self):
        """(North, East, up) m/s and its source, or (None, why): the same
        rule as PymavlinkLink.velocity (autopilot.snapshot_velocity). MAVROS
        2's /global position carries no velocity, so only velocity_local is
        read here."""
        return snapshot_velocity(self.snap, self.clock())

    def _on_rc_out(self, msg) -> None:
        self.snap.servo = list(msg.channels[:4])
        self.snap.t_servo = self.clock()

    def _on_rc_in(self, msg) -> None:
        ch = list(msg.channels)
        if len(ch) >= 3:
            self.snap.rc3, self.snap.t_rc = int(ch[2]), self.clock()

    def _on_ext(self, msg) -> None:
        self.snap.landed_state = int(msg.landed_state)

    def _on_text(self, msg) -> None:
        text = str(msg.text)
        self.snap.statustext.append(text)
        self.events.append({"t": self.clock(), "kind": "statustext", "text": text,
                            "severity": int(getattr(msg, "severity", -1))})

    def _on_time_ref(self, msg) -> None:
        """MAVROS's sys_time plugin republishes SYSTEM_TIME.time_unix_usec as
        time_ref. On SITL that clock advances with simulated time, so its
        progress against the wall clock is ArduPilot's real-time factor - the
        number that tells whether this run met the grant's sim_speedup 1.0."""
        ref = msg.time_ref
        self.snap.time_boot_ms = int(ref.sec) * 1000 + int(ref.nanosec) // 1_000_000
        self.snap.t_time_boot = self.clock()
        self.snap.fcu_clock_source = ("SYSTEM_TIME.time_unix_usec via "
                                      "/mavros/time_reference")

    # ---- spinning ------------------------------------------------------- #

    def pump(self, max_spins: int = 20) -> int:
        n = 0
        for _ in range(max_spins):
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
            n += 1
        return n

    def close(self) -> dict:
        """The end of the link, as the ROS 2 rail's nodes end
        (sitl/ros2_shield_node.py): the node this link created destroyed,
        and rclpy shut down if this link initialised it - not left to the
        interpreter's exit. Idempotent; never raises (each step's failure is
        in the answer). A node or an rclpy context handed in is left to its
        owner. Returns {"node_destroyed", "rclpy_shutdown", "errors"}."""
        out = {"node_destroyed": False, "rclpy_shutdown": False, "errors": []}
        if self._closed:
            return out
        self._closed = True
        if self._own_node:
            try:
                self.node.destroy_node()
                out["node_destroyed"] = True
            except Exception as exc:                              # noqa: BLE001
                out["errors"].append(f"destroy_node: {type(exc).__name__}: {exc}")
        if self._own_rclpy:
            # try_shutdown: no error if something else already shut it down.
            fn = getattr(self.rclpy, "try_shutdown", None) or getattr(self.rclpy, "shutdown",
                                                                     None)
            try:
                if callable(fn):
                    fn()
                    out["rclpy_shutdown"] = True
            except Exception as exc:                              # noqa: BLE001
                out["errors"].append(f"rclpy shutdown: {type(exc).__name__}: {exc}")
        return out

    def wait(self, pred, timeout: float, poll: float = 0.05) -> bool:
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=poll)
            if pred(self):
                return True
        return bool(pred(self))

    def _call(self, client, req, timeout: float = 5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()

    # ---- commands ------------------------------------------------------- #

    def _get_params(self, client, names: list[str], timeout: float = 5.0) -> dict:
        """ROS 2 parameters by name; a string, a number, a list (an array
        parameter, such as the router's fcu_urls), or None when unset. MAVROS
        reports SIM_SPEEDUP as INTEGER with the value in double_value, so a
        numeric value is taken from whichever field carries one."""
        try:
            res = self._call(client, self.msgs.GetParameters.Request(names=names),
                             timeout)
        except Exception:                                     # noqa: BLE001
            return {}
        out: dict = {}
        if res is not None:
            for n, v in zip(names, res.values):
                if v.type == 0:                       # PARAMETER_NOT_SET
                    out[n] = None
                elif v.type == 4:                     # PARAMETER_STRING
                    out[n] = v.string_value
                elif v.type == 9:                     # PARAMETER_STRING_ARRAY
                    out[n] = [str(x) for x in (getattr(v, "string_array_value",
                                                       None) or [])]
                elif v.type in (5, 6, 7, 8):          # the other arrays
                    out[n] = list(getattr(v, {5: "byte_array_value",
                                              6: "bool_array_value",
                                              7: "integer_array_value",
                                              8: "double_array_value"}[v.type],
                                          None) or [])
                else:
                    out[n] = float(v.double_value) or float(v.integer_value)
        return out

    def identify(self, timeout: float = 20.0) -> None:
        """Name the autopilot, tell SITL from hardware, and record the link -
        as sitl/ros2_shield_node.py does, so both rails' evidence is judged by
        the same check_topology_evidence()."""
        m = self.msgs
        deadline = self.clock() + timeout
        while self.clock() < deadline and not self.hil_evidence["ardupilot_version"]:
            res = self._call(self.cli_info, m.VehicleInfoGet.Request(
                sysid=0, compid=0, get_all=False), 5.0)
            if res is not None and res.success and res.vehicles:
                v = res.vehicles[0]
                if v.available_info & 2:              # HAVE_INFO_AUTOPILOT_VERSION
                    custom = decode_custom_version(v.flight_custom_version)
                    self.hil_evidence.update(
                        ardupilot_version=describe_autopilot_version(
                            v.flight_sw_version, custom, v.type, v.autopilot),
                        ardupilot_version_source="AUTOPILOT_VERSION via "
                                                 "/mavros/vehicle_info_get",
                        flight_sw_version=f"{int(v.flight_sw_version):08x}")
                    break
            self.rclpy.spin_once(self.node, timeout_sec=0.5)
        self.sim_speedup = self.read_sim_speedup(timeout=timeout)
        # The link MAVROS flies over, and which MAVLink actors run on THIS
        # host - as sitl/ros2_shield_node.py read_link() records them: where
        # SITL and MAVROS are decides dev vs hil, whatever the URL says.
        url = src = None
        for cli, name, key in ((self.cli_node_param, "/mavros_node", "fcu_url"),
                               (self.cli_mavros_param, "/mavros", "fcu_url"),
                               (self.cli_router_param, "/mavros_router", "fcu_urls")):
            got = self._get_params(cli, [key], timeout=2.0).get(key)
            if isinstance(got, list):         # the router's string array
                got = next((u for u in got if u), None)
            if isinstance(got, str) and got:
                url, src = got, f"{name} {key} parameter"
                break
        if not url:
            url, src = os.environ.get("MAVROS_FCU_URL"), "MAVROS_FCU_URL (launch script)"
        self.hil_evidence["network_link"] = {**network_link_evidence(url),
                                             "source": src if url else None}
        self.hil_evidence["mavlink_router"] = os.environ.get("MAVLINK_ROUTER")
        self.hil_evidence["local_processes"] = scan_local_processes()
        self.hil_evidence["mavros_on"] = mavros_location(self.hil_evidence)

    def autopilot_fence(self, timeout: float = 20.0) -> dict:
        """The GeoFence parameters as the autopilot holds them, through
        /mavros/param. Polled until ALL of them answer: MAVROS fills its
        parameter table while it pulls the list, and sitl/ros2_shield_node.py
        once read FENCE_ENABLE before FENCE_ALT_MAX existed. What never
        answered stays None."""
        deadline = self.clock() + timeout
        vals: dict = {}
        while self.clock() < deadline:
            vals = self._get_params(self.cli_param, list(FENCE_PARAMS))
            if all(vals.get(k) is not None for k in FENCE_PARAMS):
                break
            self.rclpy.spin_once(self.node, timeout_sec=0.5)
        return {**{n: vals.get(n) for n in FENCE_PARAMS},
                "source": "/mavros/param/get_parameters"}

    def bring_up(self, alt_m: float, timeout: float = 180.0, before_arm=None,
                 on_arm_request=None) -> None:
        """As PymavlinkLink.bring_up: `before_arm()` runs once the position is
        known and before GUIDED is asked for (the GeoFence zones).
        `on_arm_request()` (2026-11-28) runs once, after GUIDED was accepted
        and before the first arm request (CommandBool): the episode's
        manifest start frame goes out there (ManifestFramePublisher.start),
        so everything the arm causes lies after it in the bag. A failure in
        it is the caller's to record; it is not flown on."""
        m = self.msgs
        if not self.wait(lambda s: s.connected, timeout=timeout):
            raise RuntimeError("MAVROS never reported a connected FCU")
        self.identify()
        self._call(self.cli_rate, m.StreamRate.Request(stream_id=0, message_rate=10,
                                                       on_off=True))
        if not self.wait(lambda s: s.snap.lat is not None and s.snap.rel_alt is not None,
                         timeout=timeout):
            raise RuntimeError("no global position from MAVROS (EKF not ready?)")
        if self.setpoint_via == "adapter":
            # Nothing is armed for setpoints nobody turns into a PositionTarget.
            self.adapter_check = self.check_adapter()
            if not self.adapter_check["ok"]:
                raise RuntimeError(f"not arming: {self.adapter_check['why']}")
        if before_arm is not None:
            before_arm()
        for name, req, ok in (
                ("GUIDED", (self.cli_mode, m.SetMode.Request(custom_mode="GUIDED")),
                 lambda s: s.snap.mode == "GUIDED"),
                ("arm", (self.cli_arm, m.CommandBool.Request(value=True)),
                 lambda s: s.snap.armed is True)):
            if name == "arm" and on_arm_request is not None:
                on_arm_request()
            deadline = self.clock() + timeout
            while self.clock() < deadline:
                self._call(*req)
                if self.wait(ok, timeout=3.0):
                    break
            else:
                raise RuntimeError(f"{name} was not accepted")
        self._call(self.cli_tol, m.CommandTOL.Request(altitude=float(alt_m)))
        if not self.wait(lambda s: (s.snap.rel_alt or 0.0) >= alt_m - 1.0, timeout=60.0):
            raise RuntimeError(f"take-off did not reach {alt_m} m")

    def check_adapter(self, wait_s: float = ADAPTER_WAIT_S) -> dict:
        """On the adapter route: does a MAVLink adapter subscribe
        /shield/setpoint, and is this node its only publisher? Waits up to
        `wait_s` for the adapter. {"ok", "subscribers", "publishers", "why"}."""
        node = self.node
        counts = {}

        def look(_s=None) -> bool:
            counts["subscribers"] = int(node.count_subscribers(TOPIC_ADAPTER_SETPOINT))
            counts["publishers"] = int(node.count_publishers(TOPIC_ADAPTER_SETPOINT))
            return counts["subscribers"] >= 1
        found = look() or self.wait(look, timeout=wait_s)
        out = {"topic": TOPIC_ADAPTER_SETPOINT, **counts, "waited_s_max": wait_s}
        if not found:
            out.update(ok=False, why=(
                f"--setpoint-via adapter: nothing subscribes {TOPIC_ADAPTER_SETPOINT} "
                f"after {wait_s:g} s - start sitl/mavlink_adapter_node.py (with "
                f"--no-fences: this link uploads the GeoFence) on this ROS graph"))
        elif counts["publishers"] != 1:
            out.update(ok=False, why=(
                f"--setpoint-via adapter: {counts['publishers']} publishers on "
                f"{TOPIC_ADAPTER_SETPOINT}; the adapter forwards only while there is "
                f"one (a second may be an unshielded action), so this node must be it"))
        else:
            out.update(ok=True, why=None)
        return out

    def setpoint_path(self) -> str:
        if self.setpoint_via == "adapter":
            return (f"{TOPIC_ADAPTER_SETPOINT} (body) -> sitl/mavlink_adapter_node.py "
                    f"-> {TOPIC_SETPOINT}")
        return f"{TOPIC_SETPOINT} (PositionTarget, this node)"

    def send(self, a: Action4D | None = None, raw_body: tuple | None = None,
             body=None) -> dict:
        """Send one setpoint. `body` is what is sent: the action this rail
        streams in the BODY frame (forward, right, up, yaw rate rad/s) - the
        Shield's emitted body action, a stop, or the pilot's own with the
        Shield off (WP3-04 / ARCH-04). On the adapter route it is published
        as it is on /shield/setpoint, for sitl/mavlink_adapter_node.py to
        turn into local NED; on the default route this link is the adapter
        and turns it into the PositionTarget itself, at the heading it last
        read (autopilot.enu_position_target, i.e. guardrail.frames.
        body_to_local_ned) - either way after the projection, by the one
        body -> NED function. `a` (scene frame) is the record copy on
        /pas/safe_action_4d (None: the body action's local-NED reading).
        Since wf21 a world-frame action is not sent: `body` is required."""
        if body is None:
            raise ValueError("MavrosLink.send streams the BODY frame: pass body=")
        if isinstance(body, Action4D):
            body = (body.vx, body.vy, body.vz_up, body.yaw_rate)
        body = tuple(float(v) for v in body)
        f = enu_position_target(body, self.snap.yaw or 0.0)
        if a is None:
            a = Action4D(vx=f["velocity"][1], vy=f["velocity"][0],
                         vz_up=f["velocity"][2], yaw_rate=-f["yaw_rate"])
        if self.pub_body is not None:
            # SETPOINT_VIA "adapter": the body action as it is, for the
            # adapter to turn into NED with its own heading.
            out = self.msgs.Float32MultiArray()
            out.data = [float(v) for v in body]
            self.pub_body.publish(out)
            f = {**f, "via": TOPIC_ADAPTER_SETPOINT, "body": list(out.data)}
        else:
            msg = self.msgs.PositionTarget()
            msg.coordinate_frame = f["coordinate_frame"]
            msg.type_mask = f["type_mask"]
            msg.velocity.x, msg.velocity.y, msg.velocity.z = f["velocity"]
            msg.yaw_rate = f["yaw_rate"]
            self.pub_sp.publish(msg)
        safe = self.msgs.Float32MultiArray()
        safe.data = [float(a.vx), float(a.vy), float(a.vz_up), float(a.yaw_rate)]
        self.pub_safe.publish(safe)
        if raw_body is not None:
            raw = self.msgs.Float32MultiArray()
            raw.data = [float(v) for v in raw_body]
            self.pub_raw.publish(raw)
        return f

    def request_mode(self, name: str) -> bool:
        """Ask MAVROS for a mode and return at once (the escalation FSM calls
        this from inside the 10 Hz loop). False when /mavros/set_mode is not
        there to ask; whether the mode took is read from /mavros/state."""
        if name not in COPTER_MODES:
            raise ValueError(f"{name!r} is not an ArduCopter mode this rail uses")
        ready = self.cli_mode.wait_for_service(timeout_sec=0.0)
        if ready:
            self.cli_mode.call_async(self.msgs.SetMode.Request(custom_mode=name))
        self.events.append({"t": self.clock(), "kind": "mode_request", "mode": name,
                            "via": "/mavros/set_mode" if ready
                            else "nobody: /mavros/set_mode not ready"})
        return bool(ready)

    def land(self) -> bool:
        res = self._call(self.cli_mode, self.msgs.SetMode.Request(custom_mode="LAND"))
        return bool(res and getattr(res, "mode_sent", False))

    # ---- the GeoFence's zones and the throttle ---------------------------- #

    def upload_fence(self, items: list[dict], timeout: float = 10.0) -> dict:
        """Replace the autopilot's fence list with `items` (fence_items()
        dicts) through /mavros/geofence/push, then read it back through
        /mavros/geofence/pull, as sitl/mavlink_adapter_node.py does. Same
        result keys as PymavlinkLink.upload_fence; the read-back is MAVROS's
        count of what it pulled."""
        t_start = self.clock()
        m, n = self.msgs, len(items)
        out = {"via": "/mavros/geofence/push", "items": n, "transferred": 0,
               "ack": None, "read_back": None, "read_back_match": None}

        def done(ok: bool, why: str | None) -> dict:
            out.update(success=bool(ok), why=why,
                       upload_ms=round((self.clock() - t_start) * 1000.0, 1))
            return out
        wps = []
        for it in items:
            wp = m.Waypoint()
            wp.frame, wp.command = int(it["frame"]), int(it["command"])
            wp.is_current, wp.autocontinue = False, True
            wp.param1 = float(it["param1"])
            wp.param2 = wp.param3 = wp.param4 = 0.0
            wp.x_lat, wp.y_long, wp.z_alt = float(it["x_lat"]), float(it["y_long"]), 0.0
            wps.append(wp)
        res = self._call(self.cli_fence_push,
                         m.WaypointPush.Request(start_index=0, waypoints=wps), timeout)
        if res is None:
            return done(False, "/mavros/geofence/push is not available")
        out["transferred"] = int(getattr(res, "wp_transfered", 0) or 0)
        out["push_success"] = pushed_ok = bool(getattr(res, "success", False))
        if not pushed_ok and n:
            return done(False, f"MAVROS refused the push after {out['transferred']}/{n}")
        # A CLEAR (n == 0) is judged by the read-back alone: MAVROS 2 answers
        # success=False to a zero-item push that the autopilot takes. Measured
        # 15 Nov on the AGX against ArduPilot 4.5.7 SITL: the push answered
        # False in 54 ms and the list read back 0 items (pas_hil_hotapply_01's
        # generation 2 was recorded as a failed upload for that reason).
        pulled = self._call(self.cli_fence_pull, m.WaypointPull.Request(), timeout)
        if pulled is None or not getattr(pulled, "success", False):
            return done(False, "pushed, but /mavros/geofence/pull did not read it back"
                        if pushed_ok else
                        f"MAVROS answered the clear with failure after "
                        f"{out['transferred']}/0, and /mavros/geofence/pull did not "
                        f"read the list back to tell whether it took")
        out["read_back"] = got = int(pulled.wp_received)
        out["read_back_match"] = got == n
        if got != n:
            return done(False, f"read back {got} item(s), not the {n} pushed"
                        + ("" if pushed_ok else
                           " (MAVROS answered the clear with failure)"))
        return done(True, None if pushed_ok else
                    "cleared: MAVROS answered the zero-item push with failure, "
                    "and the autopilot's list read back empty")

    def read_fence(self, timeout: float = 5.0) -> dict:
        """The fence list the autopilot holds NOW, before the node replaces
        it: MAVROS's count of what /mavros/geofence/pull read (the items are
        not read here). Same keys as PymavlinkLink.read_fence."""
        out = {"via": "/mavros/geofence/pull", "count": None, "items": None,
               "why": None}
        res = self._call(self.cli_fence_pull, self.msgs.WaypointPull.Request(), timeout)
        if res is None or not getattr(res, "success", False):
            out["why"] = "/mavros/geofence/pull did not answer with success"
            return out
        out["count"] = int(res.wp_received)
        return out

    def rc_override_plan(self) -> dict:
        """Whether ArduPilot will take /mavros/rc/override: MAVROS sends it
        as its own system id (its `system_id` parameter), and ArduPilot takes
        an override only from SYSID_MYGCS. Both are read; a mismatch means the
        throttle stays where the radio has it and LOITER sinks."""
        gcs = self._get_params(self.cli_param, ["SYSID_MYGCS"]).get("SYSID_MYGCS")
        mine = self._get_params(self.cli_mavros_param, ["system_id"]).get("system_id")
        ok = None if gcs is None or mine is None else int(gcs) == int(mine)
        return {"via": TOPIC_RC_OVERRIDE, "sysid": None if mine is None else int(mine),
                "sysid_source": "/mavros system_id parameter" if mine is not None
                                else "unread",
                "SYSID_MYGCS": None if gcs is None else int(gcs),
                "accepted_expected": ok,
                "why": (None if ok else
                        "SYSID_MYGCS or MAVROS's system_id was not read" if ok is None
                        else f"ArduPilot takes overrides from SYSID_MYGCS {int(gcs)}, "
                             f"and MAVROS sends as {int(mine)}: set one to the other")}

    def override_throttle(self, pwm: int | None) -> bool:
        """Channel 3 to `pwm`, or back to the radio (None), on
        /mavros/rc/override; every other channel unchanged."""
        if self.pub_rc is None:
            self.pub_rc = self.node.create_publisher(self.msgs.OverrideRCIn,
                                                     TOPIC_RC_OVERRIDE, 10)
        msg = self.msgs.OverrideRCIn()
        ch = [RC_OVERRIDE_IGNORE] * 18
        ch[2] = RC_OVERRIDE_RELEASE if pwm is None else int(pwm)
        msg.channels = ch
        self.pub_rc.publish(msg)
        return True

    def read_sim_speedup(self, timeout: float = 20.0) -> float | None:
        """SIM_SPEEDUP through /mavros/param's ROS 2 parameters, polled until
        positive (MAVROS fills them itself after FCU connect). Sets
        autopilot_kind: "sitl" when SIM_SPEEDUP answers, "hardware" when
        SYSID_THISMAV does and SIM_SPEEDUP is unset, else None."""
        deadline = self.clock() + timeout
        vals: dict = {}
        while self.clock() < deadline:
            vals = self._get_params(self.cli_param, ["SIM_SPEEDUP", "SYSID_THISMAV"])
            sp = vals.get("SIM_SPEEDUP")
            if isinstance(sp, float) and sp > 0.0:
                self.hil_evidence["autopilot_kind"] = "sitl"
                return round(sp, 4)
            self.rclpy.spin_once(self.node, timeout_sec=0.5)
        hardware = (bool(vals.get("SYSID_THISMAV")) and "SIM_SPEEDUP" in vals
                    and vals["SIM_SPEEDUP"] is None)
        self.hil_evidence["autopilot_kind"] = "hardware" if hardware else None
        return None

    # ---- state for the Shield -------------------------------------------- #

    def state(self, anchor: FrameAnchor) -> State | None:
        s = self.snap
        if s.lat is None or s.rel_alt is None:
            return None
        x, y = anchor.to_scene(s.lat, s.lon)
        return State(x=x, y=y, up=s.rel_alt, yaw_deg=math.degrees(s.yaw or 0.0))

    def link_age(self) -> dict:
        """As PymavlinkLink.link_age: the age of the last /mavros/global_position
        fix and of the last /mavros/state (MAVROS's heartbeat-driven state, 1 Hz),
        and MAVROS's own `connected` - False once it has lost the FCU, while
        state() still answers from the last fix. A MAVROS node that died
        publishes nothing at all: the ages grow."""
        now = self.clock()
        s = self.snap
        return {"pos_age_s": None if s.t_pos is None else now - s.t_pos,
                "heartbeat_age_s": None if s.t_heartbeat is None else now - s.t_heartbeat,
                "connected": self.connected}

    def evidence(self) -> dict:
        ardupilot_mode = self.snap.mode in COPTER_MODES if self.snap.mode else False
        return {"link": self.name,
                "heartbeat": bool(self.connected),
                # Connected at some point (heartbeat: still at the end), and
                # connected with an ArduCopter mode name at some point
                # (is_ardupilot: at the end).
                "heartbeat_seen": bool(self.ever_connected),
                "ardupilot_seen": bool(self.ever_ardupilot),
                "fcu_connected_at_end": bool(self.connected),
                # /mavros/state has no autopilot field; ArduCopter's mode names
                # (GUIDED, LOITER, ...) are the evidence - PX4's are OFFBOARD,
                # POSCTL, AUTO.LOITER.
                "is_ardupilot": bool(self.connected and ardupilot_mode),
                "autopilot_kind": self.hil_evidence.get("autopilot_kind"),
                "sim_speedup": self.sim_speedup,
                "fence_status": "not available over MAVROS 2 (no FENCE_STATUS "
                                "topic); a fence action shows as a takeover",
                "fcu_clock_source": self.snap.fcu_clock_source,
                # Where the Shield's emitted action went (SETPOINT_VIA), and
                # what the pre-arm check found on the adapter route.
                "setpoint_path": self.setpoint_path(),
                "adapter_check": self.adapter_check,
                "topology_evidence": dict(self.hil_evidence)}

    # ---- the episode in the bag (module docstring) ------------------------ #

    def observation_publisher(self, **kw) -> "ObservationPublisher":
        """The VLA requests' observations on this link's node (--bag-observations on)."""
        return ObservationPublisher(self.node, self.msgs, **kw)

    def manifest_publisher(self, **kw) -> "ManifestFramePublisher":
        """The episode's manifest frames on this link's node (--bag-observations on)."""
        return ManifestFramePublisher(self.node, self.msgs, rclpy=self.rclpy,
                                      clock=self.clock, **kw)


def _ros_stamp(t: float | None) -> tuple[int, int]:
    """A wall time in seconds as builtin_interfaces/Time (sec, nanosec); 0 for None."""
    if t is None:
        return 0, 0
    sec = int(float(t) // 1)
    nsec = int(round((float(t) - sec) * 1e9))
    if nsec >= 1_000_000_000:
        sec, nsec = sec + 1, nsec - 1_000_000_000
    return sec, nsec


class ObservationPublisher:
    """THE EPISODE IN THE BAG, the observations (module docstring; ARCH-22,
    2026-11-28). vla_mission.VLAFrames hands each committed request - the
    warm-up's and the mission's, the requests the VLA server was SENT - to
    `put` (its `sink`), on the loop thread: the front and down JPEG bytes
    and the commit record (the line vla_captures.jsonl keeps: seq, both
    sha256, t_capture, stamp_ns, down_stamp_ns, pose, phrase, hint_kind,
    warmup). `put` only queues them; a thread of its own publishes

      /vla/observation/front  sensor_msgs/CompressedImage, format "jpeg",
                              data the exact bytes sent (sha256 =
                              front_jpg_sha256), header.stamp t_capture,
                              frame_id the front camera (FrontCamera with
                              --vla-front-source detector, else VLAFront)
      /vla/observation/down   the same for the lower tile (VLADown)
      /vla/observation/meta   std_msgs/String, the commit record as JSON

    reliable, volatile, keep_last OBS_QOS_DEPTH. The loop's 100 ms tick
    has a thin margin (feed_08: max tick 99.7 ms), so nothing here runs on
    it: the queue holds `max_queue` requests and one more is dropped and
    counted. Nothing raises into the loop: a failed publish is counted
    (`errors`, `last_error`), and publishers the ROS graph refused are
    recorded (`refused`) with every request counted dropped. `stats()`
    (metrics.json `observation_topics`) is what the run's checks read:
    published equal to the VLA frame store's committed count, 0 dropped."""

    def __init__(self, node, msgs, *, front_frame_id: str = "VLAFront",
                 down_frame_id: str = "VLADown", max_queue: int = OBS_QUEUE, qos=None):
        self.msgs = msgs
        self.front_frame_id, self.down_frame_id = str(front_frame_id), str(down_frame_id)
        self._max = int(max_queue)
        self._q: deque = deque()
        self._cv = threading.Condition()
        self._closed = False
        self.counts = {"put": 0, "published": 0, "dropped": 0, "errors": 0,
                       "front": 0, "down": 0, "meta": 0}
        self.last_error: str | None = None
        self.refused: str | None = None
        self.pub_front = self.pub_down = self.pub_meta = None
        qos = qos if qos is not None else getattr(msgs, "qos_observation", OBS_QOS_DEPTH)
        try:
            self.pub_front = node.create_publisher(msgs.CompressedImage, TOPIC_OBS_FRONT, qos)
            self.pub_down = node.create_publisher(msgs.CompressedImage, TOPIC_OBS_DOWN, qos)
            self.pub_meta = node.create_publisher(msgs.String, TOPIC_OBS_META, qos)
        except Exception as exc:                                  # noqa: BLE001
            self.pub_front = self.pub_down = self.pub_meta = None
            self.refused = f"{type(exc).__name__}: {exc}"
        self._t = threading.Thread(target=self._run, name="vla-observation-topics",
                                   daemon=True)
        self._t.start()

    def put(self, front: bytes | None, down: bytes | None, rec: dict | None) -> None:
        """One committed request (VLAFrames' sink), on the loop thread:
        queued, never waited for, never raising."""
        try:
            with self._cv:
                self.counts["put"] += 1
                if self._closed or self.refused is not None or len(self._q) >= self._max:
                    self.counts["dropped"] += 1
                    return
                self._q.append((front, down, dict(rec or {})))
                self._cv.notify_all()
        except Exception as exc:                                  # noqa: BLE001
            self.counts["errors"] += 1
            self.last_error = f"put: {type(exc).__name__}: {exc}"

    def _image(self, data: bytes, frame_id: str, stamp: tuple[int, int]):
        import array
        msg = self.msgs.CompressedImage()
        msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
        msg.header.frame_id = frame_id
        msg.format = "jpeg"
        msg.data = array.array("B", bytes(data))
        return msg

    def _publish(self, front: bytes | None, down: bytes | None, rec: dict) -> None:
        stamp = _ros_stamp(rec.get("t_capture"))
        if front:
            self.pub_front.publish(self._image(front, self.front_frame_id, stamp))
            self.counts["front"] += 1
        if down:
            self.pub_down.publish(self._image(down, self.down_frame_id, stamp))
            self.counts["down"] += 1
        meta = self.msgs.String()
        meta.data = json.dumps(rec, default=str, separators=(",", ":"))
        self.pub_meta.publish(meta)
        self.counts["meta"] += 1

    def _run(self) -> None:
        while True:
            with self._cv:
                while not self._q and not self._closed:
                    self._cv.wait()
                if not self._q:
                    return
                item = self._q.popleft()
            try:
                self._publish(*item)
                with self._cv:
                    self.counts["published"] += 1
            except Exception as exc:                              # noqa: BLE001
                with self._cv:
                    self.counts["errors"] += 1
                    self.last_error = f"{type(exc).__name__}: {exc}"

    def close(self, timeout_s: float = 10.0) -> dict:
        """No more requests; the queue is published out (at most
        `timeout_s`). Idempotent; returns stats()."""
        with self._cv:
            self._closed = True
            self._cv.notify_all()
        self._t.join(timeout=timeout_s)
        return self.stats()

    def stats(self) -> dict:
        with self._cv:
            return {"topics": list(OBSERVATION_TOPICS),
                    "type": "sensor_msgs/msg/CompressedImage (front, down); "
                            "std_msgs/msg/String JSON (meta)",
                    "qos": {"reliability": "reliable", "durability": "volatile",
                            "history": "keep_last", "depth": OBS_QOS_DEPTH},
                    "frame_ids": {"front": self.front_frame_id, "down": self.down_frame_id},
                    "queue": self._max, **dict(self.counts), "pending": len(self._q),
                    "last_error": self.last_error, "refused": self.refused}


class ManifestFramePublisher:
    """THE EPISODE IN THE BAG, the manifest (module docstring; ARCH-22,
    2026-11-28): the camera rail's /guardrail/manifest, as the ROS 2
    Shield node publishes it (sitl/ros2_shield_node.py, THE START FRAME
    BEFORE THE ARM REQUEST): latched (reliable, transient_local, depth 1)
    std_msgs/String JSON frames (guardrail.manifest manifest_frame).

      start(identity, sim_speedup)  from MavrosLink.bring_up's
            on_arm_request, on the pad before the first arm request: the
            launch's fields (code revision, generation 0's policy hash, the
            seed; computed on a thread of its own from construction, waited
            for at most MANIFEST_REVISION_WAIT_S), and the three read then
            (guardrail.manifest arming_manifest_fields: the VLA's hello
            identity, the autopilot's SIM_SPEEDUP, the launch's declared
            VLAGUARD_TOPOLOGY). Where the launch records a bag
            (bag_recording) it waits at most MANIFEST_SUBSCRIBER_WAIT_S for
            a subscriber, and once published at most MANIFEST_ACK_WAIT_S for
            every reliable subscriber's acknowledgement
            (Publisher.wait_for_all_acked). Once per episode.
      end(manifest)  the six fields manifest.json is written from.

    `record` (metrics.json `manifest_frames`) says what was published and
    when, in the Shield node's keys. Never raises: a frame is evidence about
    the flight, and its failure is recorded, not flown on."""

    def __init__(self, node, msgs, *, policy_hash: str | None, seed: int, episode_id=None,
                 rclpy=None, clock=time.time, bag: bool | None = None, environ=None,
                 start_fields=start_manifest_fields):
        self.node, self.msgs, self.rclpy, self.clock = node, msgs, rclpy, clock
        self.environ = environ
        self.bag = bag_recording(environ) if bag is None else bool(bag)
        self.episode_id = episode_id
        self.record: dict = {
            "topic": MANIFEST_TOPIC,
            "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1},
            "refused": None, "bag": self.bag, FRAME_START: None, FRAME_END: None}
        self.pub = None
        try:
            self.pub = node.create_publisher(msgs.String, MANIFEST_TOPIC,
                                             getattr(msgs, "qos_latched", 1))
        except Exception as exc:                                  # noqa: BLE001
            self.record["refused"] = f"{type(exc).__name__}: {exc}"
        self._lock = threading.Lock()
        self._started = self._closed = False
        self._launch = (policy_hash, seed)
        self._fields: dict | None = None
        self._fields_why: str | None = None
        self._thread = threading.Thread(target=self._compute, args=(start_fields,),
                                        name="manifest-start-fields", daemon=True)
        self._thread.start()

    def _compute(self, start_fields) -> None:
        try:
            self._fields = start_fields(*self._launch)
        except Exception as exc:                                  # noqa: BLE001
            self._fields_why = f"{type(exc).__name__}: {exc}"

    def _wait_subscriber(self) -> dict:
        out: dict = {"bag": self.bag, "wait_s": None, "waited_s": 0.0, "subscribers": None}
        try:
            count = (lambda: int(self.node.count_subscribers(MANIFEST_TOPIC)))
            out["subscribers"] = count()
            if not self.bag or self.pub is None:
                return out
            out["wait_s"] = MANIFEST_SUBSCRIBER_WAIT_S
            t0 = self.clock()
            while out["subscribers"] < 1 and self.clock() - t0 < MANIFEST_SUBSCRIBER_WAIT_S:
                if self.rclpy is not None:
                    self.rclpy.spin_once(self.node, timeout_sec=0.1)
                else:
                    time.sleep(0.1)
                out["subscribers"] = count()
            out["waited_s"] = round(self.clock() - t0, 3)
        except Exception as exc:                                  # noqa: BLE001
            out["why"] = f"{type(exc).__name__}: {exc}"
        return out

    def _wait_acked(self) -> dict:
        out: dict = {"acked": None, "ack_wait_s": MANIFEST_ACK_WAIT_S, "ack_why": None}
        wait = getattr(self.pub, "wait_for_all_acked", None)
        if not callable(wait):
            out["ack_why"] = ("this rclpy's Publisher has no wait_for_all_acked: published, "
                              "not confirmed received")
            return out
        try:
            mk = getattr(self.msgs, "duration", None)
            out["acked"] = bool(wait(mk(MANIFEST_ACK_WAIT_S) if callable(mk)
                                     else MANIFEST_ACK_WAIT_S))
            if not out["acked"]:
                out["ack_why"] = (f"not every subscriber acknowledged the frame within "
                                  f"{MANIFEST_ACK_WAIT_S:g} s; the arm was asked for all "
                                  f"the same")
        except Exception as exc:                                  # noqa: BLE001
            out["ack_why"] = f"wait_for_all_acked failed: {type(exc).__name__}: {exc}"
        return out

    def _publish(self, phase: str, fields: dict, *, declared=None, not_known=None,
                 extra: dict | None = None) -> dict:
        rec: dict = {"published": False}
        if phase == FRAME_START:
            rec.update({"at": "arm_request", **(extra or {})})
        with self._lock:
            if phase == FRAME_START and self._closed:
                rec["why"] = ("the episode ended before the start frame was asked for; not "
                              "published over the end frame")
                self.record[phase] = rec
                return rec
            try:
                frame = manifest_frame(phase, fields, episode_id=self.episode_id,
                                       declared=declared, not_known=not_known)
                rec["fields"] = list(frame["manifest"])
                if frame.get("declared"):
                    rec["declared"] = list(frame["declared"])
                if frame.get("not_known_yet"):
                    rec["not_known_yet"] = list(frame["not_known_yet"])
                if self.pub is None:
                    rec["why"] = "no publisher: " + str(self.record["refused"])
                else:
                    msg = self.msgs.String()
                    msg.data = json.dumps(frame)
                    self.pub.publish(msg)
                    rec["published"] = True
                    rec["wall_time"] = round(time.time(), 3)
                    rec["sha256"] = hashlib.sha256(msg.data.encode("utf-8")).hexdigest()
            except Exception as exc:                              # noqa: BLE001
                rec["why"] = f"{type(exc).__name__}: {exc}"
            if phase == FRAME_END:
                self._closed = True
            self.record[phase] = rec
        return rec

    def start(self, identity: tuple | None, sim_speedup=None, not_ready: str | None = None
              ) -> dict | None:
        """The start frame, once, on the pad before the first arm request
        (MavrosLink.bring_up's on_arm_request). `identity`: (model_id,
        reported digest) of the pilot that will fly (the VLA's hello), or
        None. Returns its record; never raises."""
        try:
            if self._started:
                return self.record[FRAME_START]
            self._started = True
            request_wall_time = round(time.time(), 3)
            waited = self._wait_subscriber()
            self._thread.join(timeout=MANIFEST_REVISION_WAIT_S)
            launch, why = self._fields, self._fields_why
            launch_not_known: dict = {}
            if launch is None:
                policy_hash, seed = self._launch
                launch = {"policy_hash": policy_hash or UNRESOLVED, "random_seed": int(seed)}
                launch_not_known["code_revision"] = (
                    f"the code revision could not be computed: {why}" if why else
                    f"git had not reported the code revision {MANIFEST_REVISION_WAIT_S:g} s "
                    f"before the arm request; the end frame carries it")
            try:
                late, declared, not_known = arming_manifest_fields(
                    identity, sim_speedup, self.environ, not_ready=not_ready)
            except Exception as exc:                              # noqa: BLE001
                late, declared = {}, {}
                not_known = {k: f"{type(exc).__name__}: {exc}" for k in ARMING_FIELDS}
            rec = self._publish(FRAME_START, {**launch, **late}, declared=declared,
                                not_known={**not_known, **launch_not_known},
                                extra={"arm_request_wall_time": request_wall_time,
                                       "subscribers": waited.get("subscribers"),
                                       "subscriber_wait": waited})
            if rec.get("published"):
                rec.update(self._wait_acked())
            return rec
        except Exception as exc:                                  # noqa: BLE001
            self.record[FRAME_START] = {"published": False, "at": "arm_request",
                                        "why": f"{type(exc).__name__}: {exc}"}
            return self.record[FRAME_START]

    def end(self, manifest: dict) -> dict:
        """The end frame: the six fields manifest.json is written from.
        Returns its record; never raises."""
        try:
            return self._publish(FRAME_END, dict(manifest))
        except Exception as exc:                                  # noqa: BLE001
            self.record[FRAME_END] = {"published": False, "why": f"{type(exc).__name__}: {exc}"}
            return self.record[FRAME_END]

    def summary(self) -> dict:
        """metrics.json `manifest_frames`: the record, and why there is no
        start frame where there is none."""
        out = json.loads(json.dumps(self.record, default=str))
        if out[FRAME_START] is None:
            out[FRAME_START] = {"published": False, "at": "arm_request",
                                "why": "the aircraft was never asked to arm: the start frame "
                                       "is published before the arm request"}
        return out


class Ros2ImageSource:
    """sensor_msgs/Image -> the message dict SemanticObs.put_front() takes.

    The flight topology's camera: whatever driver publishes the topic. bgr8 and
    rgb8 are accepted; anything else is refused loudly once rather than decoded
    into a wrong-coloured image, because the colour gate would then reject the
    right target in silence.
    """

    def __init__(self, node, obs, topic: str = "/camera/image_raw", msgs=None):
        self.obs = obs
        self.msgs = msgs or load_msgs()
        self.n = 0
        self.refused: str | None = None
        node.create_subscription(self.msgs.Image, topic, self._on_image,
                                 self.msgs.qos_sensor)

    @staticmethod
    def to_frame_dict(msg) -> dict:
        enc = str(msg.encoding).lower()
        data = bytes(msg.data)
        if enc == "rgb8":
            import numpy as np
            arr = np.frombuffer(data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            data = arr[:, :, ::-1].tobytes()
        elif enc != "bgr8":
            raise ValueError(f"image encoding {msg.encoding!r} is not bgr8/rgb8")
        stamp = getattr(msg.header, "stamp", None)
        ns = (int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)) if stamp else None
        return {"data": data, "encoding": "BGR", "height": int(msg.height),
                "width": int(msg.width), "time_stamp": ns}

    def _on_image(self, msg) -> None:
        if self.refused:
            return
        try:
            self.obs.put_front(self.to_frame_dict(msg))
            self.n += 1
        except ValueError as exc:
            self.refused = str(exc)
            print(f"[camera] *** {exc}; frames from this topic are ignored")
