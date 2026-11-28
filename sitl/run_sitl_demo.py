"""
Fase 4 — the SAME Guardrail pipeline, now through a REAL autopilot.

    User Command -> Constraint Compiler -> YAML Prompt -> VLA (stub)
                 -> Safety Shield -> MAVLink SET_POSITION_TARGET_LOCAL_NED
                 -> ArduPilot SITL (real flight code) -> simulated copter

What changed vs demo/run_demo.py: ONLY the bottom adapter. AirSim's toy
velocity API is replaced by pymavlink talking to ArduPilot's GUIDED mode —
exactly the grant's "MAVLink adapter" box. Guardrail code is untouched,
which is itself the point: the Shield doesn't care what flies under it.

Run inside WSL (SITL listening on tcp:127.0.0.1:5760):

    ~/venv-ap/bin/python run_sitl_demo.py --shield on
    ~/venv-ap/bin/python run_sitl_demo.py --shield off
    ~/venv-ap/bin/python run_sitl_demo.py --shield on --dynamic
    ~/venv-ap/bin/python run_sitl_demo.py --bundle ../bundles/fase3-sim-demo-v0.1.4.tar.gz
    ~/venv-ap/bin/python run_sitl_demo.py --policy ../policies/X.yaml --dev-yaml

Policy note: `--bundle` flies the signed policy bundle (guardrail/bundle.py) and
refuses one whose signature does not verify, unless `--allow-unverified-bundle`
says to fly it recorded as unverified. This venv has no `cryptography`; the
signature is checked by the pure-Python RFC 8032 verifier in guardrail/bundle.py
instead, so "verified" means the same here as on Windows. Since 2026-10-12 a
YAML policy (`--policy`, or the default policies/sim_demo_policy.yaml) flies
only with `--dev-yaml`, recorded as unsigned and `dev_yaml: true` and never
KPI-grade; with no policy option the signed bundle of the default policy flies
when tools/build_flight_bundles.py has put it in bundles/
(guardrail.manifest.flight_policy_choice). Either way the source lands in
metrics.json, kpi.json and the replay bundle.

Since 2026-10-12, as on the ROS 2 rail: the Shield and every generation's CSP
read one rule clock (guardrail.replay.rule_clock; `--clock-start` scripts it
with the mission time, else the wall clock in the mission's time zone,
`--clock-tz`), recorded as `rule_clock`; and `--hotapply-port` serves the REST
hot-apply API on the flying Shield (guardrail.api.FlightHotApply), its events
landing between ticks (the loop holds the rail's lock except while it
sleeps), each recorded as a generation with its receipt-to-swap time. This
rail uploads no zones to the autopilot, so nothing is re-published.

Frames note: SITL has no camera — that stays AirSim's job (perception rail vs
functional rail, same split the grant makes).

Records (since 2026-10-06, the same as the ROS 2 rail): every row carries
`unsafe` / `unsafe_rules`, policy_hash + generation, the Shield's own time
(shield_ms) and the declared subject; every policy generation and its CSP is
written (guardrail.replay.EpisodeRecord), the audit log is fresh per episode,
the autopilot's own version (AUTOPILOT_VERSION) goes into metrics.json, the
seed is an argument, and with the Shield on the escalation FSM requests its
modes through pymavlink. This rail stays world-frame in-process (StubVLA and
the Shield share one process); the grant's body-frame ROS interface is
sitl/ros2_shield_node.py.

Since 2026-10-07, as on the ROS 2 rail: the Shield looks 5 s ahead at 0.1 s
(the grant's 50 poses); every row carries the episode id and `flown`; the
episode ends with a mission_end event; the GeoFence parameters are read back
from the autopilot (FENCE_ALT_MAX raised above the policy's ceiling if
needed); a KPI-grade run whose replay bundle is not signed is demoted; and
this rail runs the one escalation FSM, its Shield built without one
(guardrail.replay.rail_shield), with each audit record carrying the rail's FSM
verdict and the episode id (guardrail.replay.audit_tick).

Since 2026-10-11 the FSM is wired as on the other two rails: theta reads each
repair's own magnitude_m by default (`--theta-horizon-s`, recorded as
`fsm.theta_basis`), the FSM is given the position's illegal depth
(Shield.unsafe_depth, logged per row as `unsafe_depth_m`) and the caps the
Shield clamped against (Shield.applied_caps), and its LOITER - and the hold
after a refused FSM input - is sent as ArduCopter's BRAKE (`--hold-mode`;
mavlink_adapter_node.autopilot_mode), with every request recorded in both
vocabularies (`mode_requests`, `autopilot_mode_requests`). Zone dwell is the
count every rail shares (guardrail.replay.zone_dwell), and `--cost-map` gives
each generation's CSP its cost map.
"""
from __future__ import annotations

import json
import math
import sys
import threading
import time
from pathlib import Path

from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sitl"))

from guardrail import AuditLogger, State                               # noqa: E402
from guardrail.audit import AUDIT_FILE                                 # noqa: E402
from guardrail.bundle import load_for_flight                           # noqa: E402
from guardrail.compiler import ConstraintCompiler                      # noqa: E402
from guardrail.frames import (BODY_STOP, body_to_local_ned,           # noqa: E402
                              filter_world_as_body)
from guardrail import holdpoint                                        # noqa: E402
from guardrail.fsm import (DEFAULT_THETA_HORIZON_S, FAILSAFE_STATES,  # noqa: E402
                           THETA_HORIZON_S, EscalationFSM, FSMState,
                           fsm_config_record, load_fsm_config,
                           tick_input_from_decision)
from guardrail.hold_flight import HoldFlight, body_command            # noqa: E402
from guardrail.hot_apply_log import generations_cell, hot_apply_generations  # noqa: E402
from guardrail.geometry import fence_polygon                           # noqa: E402
from guardrail.kpi import compute_from_dir                             # noqa: E402
from guardrail.manifest import (DEV_YAML_FLAG, TOPOLOGY_ARDUPILOT_SITL,  # noqa: E402
                                ardupilot_version_from_mavlink,
                                build_manifest, flight_bundle_path,
                                flight_policy_choice, is_kpi_grade,
                                sim_speedup_from_mavlink)
from guardrail.models import AltitudeEnvelope, PolygonFence, XY      # noqa: E402
from guardrail.models import Action4D                                  # noqa: E402
from guardrail.replay import (EpisodeRecord, audit_tick,               # noqa: E402
                              episode_row_fields, flown_fields,
                              kpi_evidence_grade, rail_shield, rule_clock,
                              verify_replay, write_replay, zone_dwell)
from guardrail.shield import (altitude_out_of_band, standoff_breached,  # noqa: E402
                              standoff_ring_m, standoff_rules)
from guardrail.vla_stub import StubVLA                                 # noqa: E402
from guardrail import terrain                                          # noqa: E402
from mavlink_adapter_node import (DEFAULT_HOLD_MODE, HOLD_MODES,       # noqa: E402
                                  ModeRequests, XYArgumentParser,
                                  autopilot_mode, fence_alt_plan,
                                  policy_ceiling_m)
# The simulator's stressors: one parameter rule, read-back test and record
# for this rail and the ROS 2 rails' simulator side (2026-11-07; parse_sim_
# params was this file's own until then).
from sitl_stressors import (parse_sim_params, stressor_entry,         # noqa: E402
                            with_uniform_wind)

TICK = 0.1
# Where the FSM's Loiter holds and its Land lands (`--hold-points`, since
# 2026-11-07): "moved" asks the hold-point search (guardrail/holdpoint.py)
# whenever the FSM needs a plan and flies a moved point as a GUIDED transit,
# then the hold (guardrail/hold_flight.py); "in_place" holds where the
# aircraft is, as this rail did until then.
HOLD_POINT_CHOICES = ("moved", "in_place")
# The own-velocity forecast (docs/DESIGN-own-velocity-forecast.md): OFF by
# default on this rail, as on sitl/ros2_shield_node.py - the response model
# (guardrail.response.ARDUCOPTER_GUIDED) was measured on the Project AirSim
# quad, not on ArduPilot's own SITL physics, whose recorded flights reach
# 0.69-0.96 of the commanded speed in steady flight against 0.96 there.
OWN_VELOCITY_DEFAULT = "off"
# The shortest the control loop lets go of the rail's lock between two ticks,
# even after an overrun, so a REST hot-apply waiting on it gets in (main()).
LOCK_YIELD_S = 0.001
MAX_S = 120
REACH_M = 2.0
# The grant's Safety Shield horizon: 5 s at 10 Hz, 50 future poses (3 s at
# 0.5 s until 2026-10-07), as on the ROS 2 rail.
LOOKAHEAD_S = 5.0
LOOKAHEAD_DT_S = 0.1
FENCE_PARAMS = ("FENCE_ENABLE", "FENCE_ALT_MAX", "FENCE_ACTION", "FENCE_TYPE",
                "AVOID_ENABLE")
# What the FSM measures theta's repair magnitude on (2026-10-11, as on the
# ROS 2 and Project AirSim rails): by default each repair's own magnitude_m
# (guardrail.fsm.DEFAULT_THETA_HORIZON_S, None); `--theta-horizon-s 0.1`
# selects the one-period reading (guardrail.fsm.THETA_HORIZON_S), not the
# default. Until 2026-10-11 this rail alone flew the 0.1 s velocity proxy, on which theta
# can never fire under the shipped caps (docs/DESIGN-escalation-fsm.md).
# After the FSM entered RTL / Land, how long to keep recording.
FAILSAFE_GRACE_S = 40.0

# The policy flown with no policy option: its signed bundle when bundles/
# holds it, this YAML only under --dev-yaml.
DEFAULT_POLICY_YAML = ROOT / "policies" / "sim_demo_policy.yaml"

DYNAMIC_AT_S = 8.0
DYNAMIC_FENCE = PolygonFence(
    id="nfz-dynamic", type="polygon_fence",
    constraint_type="hard", priority="P0", violation_action="project_fix", scope="mission",
    vertices=[XY(x=23, y=6), XY(x=31, y=6), XY(x=31, y=14), XY(x=23, y=14)],
    margin_m=1.0,
)

# type_mask: use velocity + yaw_rate, ignore position/accel/force/yaw.
# bits(1=ignore): x y z | vx vy vz | ax ay az | force yaw yaw_rate
VEL_YAWRATE_MASK = 0b0101_1100_0111  # 1479


def theta_horizon(arg: str | None = "auto") -> float | None:
    """`--theta-horizon-s`, read as the ROS 2 rail and the Project AirSim
    node read it: 'auto' or 'none' -> guardrail.fsm.DEFAULT_THETA_HORIZON_S
    (None: each repair's own magnitude_m); a number of seconds > 0 -> the
    setpoint change |dv| over that horizon (0.1 = the one-period reading)."""
    if arg is None or str(arg).strip().lower() in ("auto", "none"):
        return DEFAULT_THETA_HORIZON_S if arg != "none" else None
    h = float(arg)
    if not math.isfinite(h) or h <= 0:
        raise ValueError(f"--theta-horizon-s must be 'auto', 'none' or seconds > 0, "
                         f"got {arg!r}")
    return h


def theta_basis(horizon_s: float | None) -> dict:
    """How theta's repair magnitude was measured on this run (metrics.json
    `fsm.theta_basis`; guardrail.kpi reads `horizon_s` back from it). The
    same record as the other two rails write."""
    if horizon_s is None:
        return {"source": "per-operator magnitude_m", "horizon_s": None}
    one = abs(horizon_s - THETA_HORIZON_S) < 1e-9
    return {"source": ("setpoint change |dv| over one control period, the one-period "
                       "reading (guardrail.fsm.THETA_HORIZON_S; selectable, not the "
                       "default)" if one else
                       "velocity proxy |dv| * h (guardrail.fsm.magnitude_from_actions)"),
            "horizon_s": horizon_s}


class MavlinkAdapter:
    """This rail's MAVLink adapter: the body -> local-NED boundary (grant
    rule: the conversion lives in the adapter, after the projection, never in
    the Shield). `send_body` turns the BODY action the rail streams into
    SET_POSITION_TARGET_LOCAL_NED with guardrail.frames.body_to_local_ned,
    the one body -> NED function every rail's adapter calls, at the heading
    `state()` read with the pose (ATTITUDE.yaw)."""

    def __init__(self, url: str):
        print(f"[mavlink]  connecting {url} ...")
        self.m = mavutil.mavlink_connection(url)
        self.m.wait_heartbeat()
        print(f"[mavlink]  heartbeat from sys {self.m.target_system}")
        # Without a GCS attached, SITL streams nothing by default — ask for
        # everything at 10 Hz or state() would block forever.
        self.m.mav.request_data_stream_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    def read_param(self, name: str, timeout: float = 3.0) -> float | None:
        """One autopilot parameter, as the autopilot holds it, or None."""
        self.m.mav.param_request_read_send(self.m.target_system,
                                           self.m.target_component,
                                           name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True,
                                    timeout=timeout)
            if msg is not None and msg.param_id.strip("\x00") == name:
                return float(msg.param_value)
        return None

    def set_param(self, name: str, value: float) -> float | None:
        """Set a REAL32 parameter and return the value read back."""
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component,
                                  name.encode(), float(value),
                                  mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.5)
        return self.read_param(name)

    def autopilot_fence(self, policy, cruise_alt_m: float, ground=None) -> dict:
        """The GeoFence backstop as the autopilot holds it; FENCE_ALT_MAX is
        raised above the policy's ceiling if it sits below it (the same rule
        as the ROS 2 rail, sitl/mavlink_adapter_node.fence_alt_plan).
        `ground` (--ground, 2026-11-23, X-11b): an MSL ceiling is read above
        home, which stands on that ground (flight_ground); None, as before."""
        vals = {n: self.read_param(n) for n in FENCE_PARAMS}
        ceiling, src = policy_ceiling_m(
            policy, cruise_alt_m,
            **({} if ground is None else
               {"ground": ground, "home_msl_m": float(ground.elevation_at())}))
        plan = fence_alt_plan(ceiling, vals["FENCE_ALT_MAX"])
        raised_from = None
        # SITL only (SIM_SPEEDUP answers): a hardware autopilot's GeoFence is
        # GCS-set and a change would persist; there it is recorded, not fixed.
        is_sitl = (self.read_param("SIM_SPEEDUP") or 0.0) > 0.0
        if plan["raise_to"] is not None and vals["FENCE_ALT_MAX"] is not None \
                and is_sitl:
            got = self.set_param("FENCE_ALT_MAX", plan["raise_to"])
            if got is not None:
                raised_from, vals["FENCE_ALT_MAX"] = vals["FENCE_ALT_MAX"], got
        enabled = vals["FENCE_ENABLE"]
        return {**vals, "source": "PARAM_VALUE (pymavlink)",
                "policy_ceiling_m": ceiling, "policy_ceiling_source": src,
                "fence_alt_max_raised_from": raised_from,
                "raise_allowed": is_sitl,
                "backstop_active": None if enabled is None else enabled >= 1.0,
                "stricter_than_policy": (
                    None if vals["FENCE_ALT_MAX"] is None or ceiling is None
                    else not fence_alt_plan(ceiling, vals["FENCE_ALT_MAX"])["ok"]),
                "note": "this rail uploads no polygons; only the altitude "
                        "fence applies (the ROS 2 rail uploads the zones)"}

    def _ack(self, cmd: int, timeout: float = 3.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=timeout)
            if msg and msg.command == cmd:
                return msg.result == 0
        return False

    def prepare(self, alt_m: float) -> None:
        """State-machine bring-up: verify GUIDED via heartbeat, keep (re)arming,
        retry takeoff — whatever the EKF timing, converge or time out."""
        mav = self.m.mav
        mode_id = self.m.mode_mapping()["GUIDED"]
        deadline = time.time() + 120
        while time.time() < deadline:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
            if hb is None:
                continue
            if hb.custom_mode != mode_id:              # 1. ensure GUIDED (verified)
                self.m.set_mode(mode_id)
                time.sleep(1)
                continue
            armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not armed:                              # 2. ensure armed (EKF may refuse)
                mav.command_long_send(self.m.target_system, self.m.target_component,
                                      mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                      0, 1, 0, 0, 0, 0, 0, 0)
                time.sleep(2)
                continue
            mav.command_long_send(self.m.target_system, self.m.target_component,
                                  mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                  0, 0, 0, 0, 0, 0, 0, alt_m)  # 3. takeoff
            if self._ack(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF):
                print(f"[mavlink]  armed + takeoff accepted, climbing to {alt_m} m ...")
                break
            time.sleep(2)
        else:
            raise RuntimeError("bring-up timed out (mode/arm/takeoff)")

        t0 = time.time()
        last_up = 0.0
        while time.time() - t0 < 60:
            st = self.state(timeout=2)
            if st:
                last_up = st.up
                if st.up >= alt_m - 1.0:
                    print(f"[mavlink]  at {st.up:.1f} m")
                    return
        raise RuntimeError(f"takeoff did not reach altitude (last {last_up:.1f} m)")

    # time_boot_ms of the last pose state() returned (a class default, so an
    # adapter built without __init__ - the tests do - starts with none).
    _last_pose_ms: int | None = None
    # LOCAL_POSITION_NED's velocity with that pose (North, East, up), or None.
    last_velocity: tuple | None = None

    def state(self, timeout: float = 1.0) -> State | None:
        """The NEWEST LOCAL_POSITION_NED, or None if no new one arrives
        within `timeout`.

        Until 2026-10-19 this was one blocking recv_match per tick. pymavlink
        returns the OLDEST unread message and reads only the bytes it needs,
        so the backlog waited in the socket buffer: the loop ran at 8.9-9.4
        Hz against the 10 Hz stream, and each tick consumed exactly one 0.1 s
        message. The Shield, the FSM, the stub and the trajectory therefore
        ran on a position that fell further behind as the flight went on -
        a command-to-motion lag of about 3.2 s at 33-49 s rising to 6.6 s at
        97-113 s on sitl_ped_on, where the stub's altitude loop then swung
        (held 15.00 +/- 0.02 m until about 40 s, then 2.06 m at 101 s and
        30 m at 118 s on a 15 m cruise). Every stored sitl_* run (and any
        sitl/run_gazebo_demo.sh run) was measured on such a delayed pose. The
        same pitfall is drained in demo/pas_ardupilot/
        autopilot.py pump(). Now everything already received is drained
        (pymavlink's post_message still runs on each, so the HEARTBEAT and
        armed state stay current) and the newest pose kept; only when none
        newer than the last one returned has arrived does it wait - for a
        NEW pose, never re-returning an old one, which would hide a dead
        link behind a pose that merely looks current."""
        newest = None
        while True:
            msg = self.m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
            if msg is None:
                break
            newest = msg
        if newest is None or (self._last_pose_ms is not None
                              and newest.time_boot_ms <= self._last_pose_ms):
            newest = self.m.recv_match(type="LOCAL_POSITION_NED", blocking=True,
                                       timeout=timeout)
            if newest is None:
                return None
        self._last_pose_ms = newest.time_boot_ms
        heading = self.heading_deg()
        # The same message's velocity (NED -> North, East, up), for the
        # own-velocity forecast and the record (state_v). Kept beside the
        # State, not in it: the loop gives it to the Shield only with
        # --own-velocity-forecast on.
        try:
            self.last_velocity = (float(newest.vx), float(newest.vy), -float(newest.vz))
        except (AttributeError, TypeError, ValueError):
            self.last_velocity = None           # a message without the fields
        # NED z-down -> up-positive; the aircraft's heading (WP3-04 /
        # ARCH-04: the Shield takes the body frame at the real heading - until
        # wf21 this rail gave it none, State.yaw_deg 0).
        return State(x=newest.x, y=newest.y, up=-newest.z,
                     yaw_deg=0.0 if heading is None else heading)

    def heading_deg(self) -> float | None:
        """The aircraft's heading in degrees (0 = North, clockwise positive),
        from the newest ATTITUDE pymavlink has seen (its yaw is the NED
        heading in radians; MAV_DATA_STREAM_ALL streams it beside the pose,
        and recv_match records every message it reads past). None before the
        first one: `state()` then gives the Shield heading 0, and the loop
        counts the tick (heading_missing_ticks)."""
        att = getattr(self.m, "messages", {}).get("ATTITUDE")
        yaw = getattr(att, "yaw", None)
        try:
            yaw = float(yaw)
        except (TypeError, ValueError):
            return None
        return math.degrees(yaw) if math.isfinite(yaw) else None

    def send_body(self, body, yaw_deg: float) -> tuple:
        """Emit one setpoint from the BODY action the rail streams (forward,
        right, up, yaw rate rad/s), turned into local NED here, after the
        projection, by guardrail.frames.body_to_local_ned at `yaw_deg` (the
        heading the tick's pose was read with). Returns the NED tuple sent.
        The yaw rate passes through in rad/s (see `send_velocity`'s history
        below)."""
        ned = body_to_local_ned(body, yaw_deg)
        self.send_velocity(ned)
        return ned

    def send_velocity(self, ned: tuple) -> None:
        """Emit one velocity setpoint: `ned` is body_to_local_ned's
        (v_north, v_east, v_down, yaw_rate_rad_s), as it is.

        It was named `yaw_rate_dps` and converted with math.radians() until
        2026-09-07, on the strength of a comment in models.py that said the
        contract carried degrees. It carries radians - shield.py enforces the
        cap in radians - so the conversion divided every commanded yaw by 57.3.
        Latent rather than harmful: the stub pilot this rail flies has never
        commanded a non-zero yaw rate on ANY of the 12 runs under demo/out/
        whose topology is ardupilot-sitl-pymavlink or (stored as canonical-hil,
        read as dev since 2026-10-06) the MAVROS rail - 2850
        ticks, max |yaw_rate| exactly 0.0 - so every stored KPI figure is
        unchanged.

        MAVLink's SET_POSITION_TARGET_LOCAL_NED yaw_rate field is rad/s, which
        is what makes pass-through correct here rather than merely simpler.
        """
        v_n, v_e, v_d, yaw_rate_rad_s = ned
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, VEL_YAWRATE_MASK,
            0, 0, 0,                       # position (ignored)
            v_n, v_e, v_d,                 # velocity, NED
            0, 0, 0,                       # accel (ignored)
            0, yaw_rate_rad_s)

    def land_disarm(self) -> None:
        self.m.set_mode(self.m.mode_mapping()["LAND"])
        print("[mavlink]  LAND")


# The elevation of this rail's home (m MSL): the --home altitude both its
# launchers boot SITL at (sitl/start_sitl.sh, sitl/run_gazebo_demo.sh: CMAC,
# 584 m; terrain.SITL_CMAC). --ground-home-msl overrides it for a SITL booted
# elsewhere.
SITL_HOME_MSL_M = terrain.SITL_CMAC.elevation_msl_m


def flight_ground(args, bundle=None, yaml_path=None):
    """`(ground, ground_record)` this flight declares (2026-11-23, X-11b), or
    (None, None) without --ground: the default, every flight before.

    Until this date this rail - the in-process pymavlink rail that
    sitl/run_gazebo_demo.sh flies on Gazebo's physics - loaded its policy with
    no ground, so a policy with an MSL rule (the grant's opt-in,
    02-implementation/policy-dsl.md) was refused whatever the world. Now
    `--ground sitl` (terrain.SITL_CMAC, the launchers' --home altitude) or
    `--ground FILE` (a flat ground file, `--ground-sha256` pinning it, as on
    the ROS 2 rail) declares one (terrain.declared_home_ground). This rail
    measures height above its home (LOCAL_POSITION_NED), so the ground must
    stand at the home's elevation (`--ground-home-msl`, default
    SITL_HOME_MSL_M) and a DEM is refused: it is flown on the ROS 2 rail,
    which converts the height over it. Without --ground an MSL rule is
    refused by the flight loader, exactly as on the ROS 2 rail without
    --ground. ValueError for a ground refused; `ground_record` is
    metrics.json `ground`."""
    given = getattr(args, "ground", None)
    home = getattr(args, "ground_home_msl", None)
    ground, gfile = terrain.declared_home_ground(
        given, sha256=getattr(args, "ground_sha256", None),
        home_msl_m=SITL_HOME_MSL_M if home is None else float(home),
        bundle=bundle, yaml_path=yaml_path, root=ROOT,
        rail="the ArduPilot SITL rail (run_sitl_demo.py)")
    return ground, terrain.home_ground_record(
        ground, gfile, None if ground is None else f"--ground {given}")


def main() -> int:
    # `--subject -5.5,3` (a subject south of home) parses as a value instead
    # of exiting with status 2 (mavlink_adapter_node.join_negative_xy).
    ap = XYArgumentParser()
    ap.add_argument("--command", default="fly to the northeast pad at 6 m/s")
    ap.add_argument("--policy", default=None,
                    help="policy YAML; flown only with --dev-yaml, recorded as "
                         "UNSIGNED. Without --policy and --bundle the signed "
                         "bundle of policies/sim_demo_policy.yaml flies")
    ap.add_argument(DEV_YAML_FLAG, dest="dev_yaml", action="store_true",
                    help="fly a YAML policy (--policy, or the default YAML): a "
                         "development run, recorded as such and never KPI-grade")
    ap.add_argument("--bundle", default=None,
                    help="signed policy bundle; refused unless its signature "
                         "verifies")
    ap.add_argument("--allow-unverified-bundle", action="store_true",
                    help="fly a bundle whose signature is not verified (unsigned, "
                         "or a key the trust store does not list), recorded as "
                         "unverified; a bad or stripped signature is refused "
                         "regardless")
    ap.add_argument("--ground", default=None, metavar="sitl|FILE",
                    help="declare the ground MSL heights stand on (X-11b): 'sitl', "
                         "the launchers' --home altitude (584 m, CMAC), or a flat "
                         "ground file at the home's elevation (a DEM is flown on "
                         "the ROS 2 rail). Without it a policy with an "
                         "altitude_ref: MSL rule is refused before take-off; an AGL "
                         "policy flies as before")
    ap.add_argument("--ground-sha256", default=None, metavar="HEX",
                    help="the sha256 the --ground FILE must hash to, checked before "
                         "it is read")
    ap.add_argument("--ground-home-msl", type=float, default=None, metavar="M",
                    help="the elevation of SITL's home, m MSL (default 584, the "
                         "launchers' --home); the --ground must stand there")
    ap.add_argument("--shield", choices=["on", "off"], default="on")
    ap.add_argument("--dynamic", action="store_true")
    ap.add_argument("--subject", default=None, metavar="X,Y",
                    help="declare a subject (a person) at this NED position, so "
                         "subject_standoff rules bind. The position is DECLARED, "
                         "not perceived: this rail has no camera, and the point "
                         "is to measure the SHIELD - which the 2026-08-19 review "
                         "confirmed is the deliverable, with the pilot a "
                         "swappable input. Without it the standoff rules are "
                         "inert, which is what they silently were.")
    ap.add_argument("--subject-class", default="pedestrian",
                    help="which subject_standoff rule binds (default pedestrian)")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--seed", type=int, default=0,
                    help="recorded in the manifest (WP4-12). StubVLA draws no "
                         "random numbers.")
    ap.add_argument("--fsm-config", default=None,
                    help="escalation FSM thresholds YAML (guardrail.fsm.FSMConfig)")
    ap.add_argument("--fsm-profile", default=None, metavar="NAME",
                    help="a profile of --fsm-config's `profiles:` overlaid on its base "
                         "thresholds (2026-11-21, WP3-07b; guardrail.fsm."
                         "load_fsm_config); an unknown one, or one without "
                         "--fsm-config, is refused before anything is written. Left "
                         "out: as before. metrics.json fsm_config records the config")
    ap.add_argument("--no-fsm", action="store_true",
                    help="do not run the escalation FSM (the pre-2026-10-06 rail)")
    ap.add_argument("--theta-horizon-s", default="auto",
                    help="'auto' (the default basis, guardrail.fsm."
                         "DEFAULT_THETA_HORIZON_S: per-operator magnitude_m, the "
                         "forecast depth), 'none' (the same, explicitly), or seconds "
                         "(0.1 = the one-period reading: the setpoint change over one "
                         "control period; selectable, not the default)")
    ap.add_argument("--hold-mode", choices=list(HOLD_MODES), default=DEFAULT_HOLD_MODE,
                    help="ArduCopter mode the FSM's Loiter (and a refused FSM input) "
                         "is flown as: BRAKE (default; ArduCopter's LOITER sinks with "
                         "no pilot on the throttle, see sitl/mavlink_adapter_node.py) "
                         "or LOITER for a flight with a pilot holding the throttle")
    ap.add_argument("--hold-points", choices=list(HOLD_POINT_CHOICES), default="moved",
                    help="where the FSM's Loiter holds and its Land lands: moved (the "
                         "hold-point search's legal point, flown as a GUIDED transit "
                         "and then the hold, guardrail/hold_flight.py; the default "
                         "since 2026-11-07) or in_place (ArduCopter's own hold where "
                         "the aircraft is, as before)")
    ap.add_argument("--hold-flight", choices=["guided", "brake"], default="guided",
                    help="how a Loiter at the search's point is flown (guardrail/"
                         "hold_flight.py): guided (held in GUIDED by this rail on the "
                         "point; the default since 2026-11-07 night) or brake "
                         "(ArduCopter's BRAKE on arrival, as before)")
    ap.add_argument("--own-velocity-forecast", choices=["on", "off"],
                    default=OWN_VELOCITY_DEFAULT,
                    help="give the Shield LOCAL_POSITION_NED's velocity, so its "
                         "forecast starts from it through ArduCopter's measured "
                         "response (default off on this rail: that response was "
                         "measured on the Project AirSim quad, not on ArduPilot's "
                         "own SITL physics; the velocity is logged either way)")
    ap.add_argument("--repair-mode", choices=["chain", "first_feasible"], default="chain",
                    help="the Shield's repair selection (2026-11-27, WP3-06; guardrail/"
                         "repair.py THE MODES): chain (default, every run before this "
                         "flag) or first_feasible, the grant's rule (the first operator "
                         "whose action clears the earliest violation within theta wins; "
                         "ungated, off by default). Recorded in metrics.json "
                         "shield_forecast.repair_mode")
    ap.add_argument("--cost-map", action="store_true",
                    help="give every generation's CSP its cost map (costmap_csp_g<N>"
                         ".npz/.json, named in cost_map_ref; guardrail.replay."
                         "EpisodeRecord)")
    ap.add_argument("--clock-start", default=None, metavar="ISO8601",
                    help="script the rule clock: it reads this at mission start "
                         "and advances with the mission time. Without it the "
                         "wall clock in the mission's time zone (--clock-tz)")
    ap.add_argument("--clock-tz", default=None,
                    help="the mission's time zone for the wall rule clock: a UTC "
                         "offset (+08:00, the default: Taiwan) or an IANA name")
    ap.add_argument("--hotapply-port", type=int, default=None,
                    help="serve the REST hot-apply API (guardrail/api.py) on the "
                         "flying Shield")
    ap.add_argument("--hotapply-host", default="127.0.0.1",
                    help="address for --hotapply-port (any but loopback needs "
                         "--hotapply-pki)")
    ap.add_argument("--hotapply-pki", default=None, metavar="DIR",
                    help="mutual TLS with the harness CA (python -m "
                         "guardrail.harness_service gen-pki)")
    ap.add_argument("--hotapply-server-cert", default=None, metavar="NAME")
    ap.add_argument("--hotapply-client", action="append", default=None,
                    metavar="CN", help="client common name allowed in (repeat)")
    ap.add_argument("--sim-param", action="append", default=None, metavar="SIM_NAME=VALUE",
                    help="a simulator stressor set at mission start and read back "
                         "(repeat), e.g. SIM_WIND_SPD=6 SIM_WIND_DIR=225 SIM_GPS_DISABLE=1; "
                         "SIM_WIND_DIR is where the wind comes FROM, and a wind speed "
                         "brings SIM_WIND_T=1 (no altitude profile) unless given")
    ap.add_argument("--tag", default=None)
    args = ap.parse_args()
    try:
        # A wind speed is the speed at every altitude (sitl_stressors.
        # with_uniform_wind, 2026-11-07): SITL's default profile halved the
        # 2 Nov runs' 8 m/s at their 15 m.
        sim_params = with_uniform_wind(parse_sim_params(args.sim_param))
        # The FSM's config and profile (2026-11-21, WP3-07b), read before
        # anything is written: a missing file or an unknown profile is an
        # argument error, never a flight on the defaults.
        fsm_cfg = load_fsm_config(args.fsm_config, args.fsm_profile)
    except (ValueError, OSError) as e:
        ap.error(str(e))

    shield_on = args.shield == "on"
    theta_h = theta_horizon(args.theta_horizon_s)
    tag = args.tag or (f"sitl_shield_{args.shield}" + ("_dynamic" if args.dynamic else ""))

    # The signed bundle (given, or the default policy's); a YAML only under
    # --dev-yaml, recorded so. Both at once is refused: a run with two
    # candidate policies has none. Loaded BEFORE the output folder is
    # touched, so a refused run leaves an earlier run of the same tag exactly
    # as it was.
    bundle, yaml_path, choice = flight_policy_choice(
        args.bundle, args.policy, dev_yaml=args.dev_yaml,
        default_yaml=DEFAULT_POLICY_YAML,
        default_bundle=flight_bundle_path(DEFAULT_POLICY_YAML))
    # The declared ground (--ground, 2026-11-23, X-11b; flight_ground): None
    # without it, and then every call below is the one flown before.
    try:
        ground, ground_rec = flight_ground(args, bundle, yaml_path)
    except ValueError as exc:
        ap.error(str(exc))
    gkw = {} if ground is None else {"ground": ground}
    policy, policy_source = load_for_flight(
        bundle, yaml_path, allow_unverified=args.allow_unverified_bundle, **gkw)
    policy_source.update(choice)
    if ground is not None:
        print(f"[ground]   {ground!r}: MSL rules are judged above it")
    # The rule clock: one callable for the Shield and every generation's CSP
    # (guardrail.replay.rule_clock), refused here, before anything is written,
    # if --clock-start or --clock-tz cannot be read. Mission time is None
    # until the mission loop starts.
    mission_t0: list = [None]
    clock, clock_record = rule_clock(
        args.clock_start, tz=args.clock_tz,
        elapsed=lambda: (None if mission_t0[0] is None
                         else time.time() - mission_t0[0]))
    out = ROOT / "demo" / "out" / tag
    out.mkdir(parents=True, exist_ok=True)
    compiler = ConstraintCompiler(policy, **gkw)
    mission = compiler.parse_command(args.command)
    # The episode record FIRST: it moves an earlier run's audit and
    # generation files aside, and writes generation 0's policy and CSP.
    rec = EpisodeRecord(out, policy, mission, lookahead_s=LOOKAHEAD_S,
                        cost_map=args.cost_map, clock=clock,
                        clock_record=clock_record, **gkw)
    try:
        (out / "prompt.yaml").write_text(compiler.build_prompt(mission),
                                         encoding="utf-8")
    except ImportError as exc:
        # ~/venv-ap has no jinja2 (sitl/setup_sitl.sh pins it); say so in the
        # record instead of dying before take-off.
        rec.event("prompt_failed", error=f"{type(exc).__name__}: {exc}")
        print(f"[compiler] prompt.yaml not written: {exc}")
    print(f"[compiler] target=({mission.target_x:.0f},{mission.target_y:.0f}) "
          f"alt={mission.cruise_alt_m:.0f}m speed_pref={mission.speed_pref_mps:.0f}m/s")
    print(f"[policy]   {policy.policy_id}  {policy.policy_hash}")
    print(f"[policy]   from {policy_source['kind']} {policy_source['path']} - "
          f"signature {policy_source['signature']}")

    vla = StubVLA(mission)
    # No escalation FSM inside the Shield: this rail runs THE FSM below, fed
    # with the autopilot's state (guardrail.replay.rail_shield).
    # pipe_clock: the setpoints sent (note_flown) are aged on the rail's own
    # loop clock (time.time, read late so a simulated clock is followed), not
    # on filter()'s counted 0.1 s ticks (read only with the own-velocity
    # forecast on; docs/DESIGN-own-velocity-forecast.md).
    # PathRepair off on this rail (guardrail.replay FOLLOW_RAIL_PATH_REPAIR):
    # the chain it flew before 2026-11-17; the ROS 2 node flies it.
    from guardrail.replay import FOLLOW_RAIL_PATH_REPAIR
    # A distance_envelope over people (2026-11-18, guardrail/people.py):
    # SITL's world has no pedestrians, so its one person is a --subject
    # declared as one; refused without it. Nothing for any other policy.
    from guardrail.people import declared_subject_source
    ppl_kw, ppl_gaps = declared_subject_source(
        policy, args.subject.split(",") if args.subject else None, args.subject_class,
        rail="the ArduPilot SITL rail")
    if ppl_gaps:
        raise SystemExit("[policy] REFUSED before take-off: " + "; ".join(ppl_gaps))
    # clear_response (2026-11-19): the clearance horizon covers the ArduPilot
    # vehicle's stop (0.45 s reaction, 1.75 m/s^2), as on the ROS 2 rail.
    from guardrail.response import ARDUCOPTER_GUIDED
    # --repair-mode (2026-11-27, WP3-06): chain (default, every run before
    # the flag) or the grant's first_feasible; recorded in metrics.json
    # shield_forecast.repair_mode.
    from guardrail.repair import DEFAULT_REPAIR_MODE
    repair_mode = getattr(args, "repair_mode", None) or DEFAULT_REPAIR_MODE
    shield = rail_shield(policy, lookahead_s=LOOKAHEAD_S, dt=LOOKAHEAD_DT_S,
                         clock=clock, pipe_clock=lambda: time.time(),
                         clear_response=ARDUCOPTER_GUIDED, **gkw,
                         repair_mode=repair_mode,
                         path_repair=FOLLOW_RAIL_PATH_REPAIR, **ppl_kw)
    # The own-velocity forecast, Shield-on arm only (OWN_VELOCITY_DEFAULT).
    own_v = getattr(args, "own_velocity_forecast", OWN_VELOCITY_DEFAULT) == "on" and shield_on
    n_vel_used = 0
    # Ticks whose Shield was given no measured heading (no ATTITUDE yet).
    heading_missing_ticks = 0
    # The POLICY, not a snapshot of its hash. This rail hot-applies a fence
    # mid-flight, and AuditLogger reads the hash live so records written after
    # that carry the generation that was actually in force.
    audit = AuditLogger(out / AUDIT_FILE, policy,
                        episode_id=str(rec.episode_id))
    # The REST hot-apply API on this Shield, started on the pad so a listener
    # that cannot start stops the run before take-off. The mission loop holds
    # `lock` except while it sleeps, so an event lands between two ticks.
    lock = threading.RLock()
    hot = None
    if args.hotapply_port:
        from guardrail.api import FlightHotApply
        hot = FlightHotApply(shield, rec, lock, mission_t=lambda: (
            None if mission_t0[0] is None else time.time() - mission_t0[0]),
            log_fn=lambda m: print(f"[hotapply] {m}"))
        print(f"[hotapply] API at "
              + hot.start(args.hotapply_host, args.hotapply_port,
                          pki_dir=args.hotapply_pki,
                          server_name=args.hotapply_server_cert,
                          allowed_clients=args.hotapply_client).url)

    subject = None
    if args.subject:
        sx, sy = (float(v) for v in args.subject.split(","))
        subject = (sx, sy)
        shield.set_subject(sx, sy, args.subject_class)
        rings = [(c.id, c.min_range_m)
                 for c in standoff_rules(policy.constraints, args.subject_class)]
        print(f"[subject]  {args.subject_class} DECLARED at ({sx:.1f}, {sy:.1f}) "
              f"- position is ground truth, not perception")
        if rings:
            print(f"[subject]  binding rules: " +
                  ", ".join(f"{i} {r:.0f}m" for i, r in rings))
        else:
            # A standoff rule that binds nothing is the failure this whole
            # exercise exists to expose, so it is said out loud.
            print(f"[subject]  WARNING no subject_standoff rule binds "
                  f"'{args.subject_class}' in this policy - the ring is inert")

    link = MavlinkAdapter(args.url)
    # The autopilot's own name for itself (ARCH-31), read before take-off.
    autopilot = ardupilot_version_from_mavlink(link.m)
    print(f"[mavlink]  autopilot: "
          f"{autopilot['ardupilot_version'] if autopilot else 'NOT READ'}")
    rec.event("autopilot_version", **(autopilot or {"ardupilot_version": None}))
    ap_fence = link.autopilot_fence(policy, mission.cruise_alt_m,
                                    **({} if ground is None else {"ground": ground}))
    rec.event("autopilot_fence", **ap_fence)
    print(f"[fence]    ENABLE {ap_fence['FENCE_ENABLE']}  ALT_MAX "
          f"{ap_fence['FENCE_ALT_MAX']}"
          + (f" (raised from {ap_fence['fence_alt_max_raised_from']})"
             if ap_fence["fence_alt_max_raised_from"] is not None else "")
          + f"  AVOID_ENABLE {ap_fence['AVOID_ENABLE']}")
    fsm = EscalationFSM(fsm_cfg) if shield_on and not args.no_fsm else None
    fsm_fault = None
    failsafe_t = None
    # The FSM's hold points (--hold-points): planned by the search and flown
    # as a GUIDED transit, then the hold (guardrail/hold_flight.py).
    moved_holds = args.hold_points == "moved"
    # A Loiter held in GUIDED on the plan's point (--hold-flight guided, since
    # 2026-11-07 night), or ArduCopter's BRAKE on arrival (brake, as before).
    hold_flight = HoldFlight(guided_hold=(moved_holds
                                          and getattr(args, "hold_flight", "guided")
                                          == "guided"))
    hold_planner = holdpoint.HoldPlanner()
    # What was asked of the autopilot, in the FSM's words and ArduCopter's
    # (the FSM's LOITER flown as --hold-mode, BRAKE by default), as the other
    # two rails record it (mavlink_adapter_node.ModeRequests).
    asks = ModeRequests(args.hold_mode)
    link.prepare(mission.cruise_alt_m)
    # Simulator stressors (X-14), after take-off: a GPS loss before arming
    # would only keep the EKF from arming. Each is read back; one that does
    # not read back as set is refused rather than flown as if it applied.
    sim_stressors = []
    for name, want in sim_params.items():
        got = link.set_param(name, want)
        # The shared record of a stressor (sitl_stressors.stressor_entry:
        # param, set, read_back, applied), as the ROS 2 rails' simulator side
        # writes it.
        entry = stressor_entry(name, want, got)
        ok = entry["applied"]
        sim_stressors.append(entry)
        rec.event("sim_stressor", **entry)
        print(f"[stress]   {name} = {want} (read back {got})")
        if not ok:
            raise SystemExit(f"[stress]   {name} did not read back as {want} (got {got}): "
                             f"the stressor would not be what the record says")
    print(f"[flight]   shield={'ON' if shield_on else 'OFF'} — mission start")

    traj: list[dict] = []
    rows: list[dict] = []
    n_touched = n_braked = 0
    spawn_t = spawn_pos = None
    spawn_gen = None            # the --dynamic zone's generation, when applied
    t0 = time.time()
    mission_t0[0] = t0
    tick = 0
    reached = False
    end_why = "time cap"
    # Released only while the loop sleeps: a REST hot-apply lands between two
    # ticks, never between a decision and its row (guardrail.api). (An
    # exception ends the process, and the daemon listener with it.)
    #
    # Paced to a deadline, one tick every TICK of wall time. Until 2026-10-19
    # the loop slept a fixed TICK AFTER the work, so it ran at 8.9-9.4 Hz;
    # that went unnoticed in the dwell figures only because state() then
    # consumed one 0.1 s message per tick. zone_dwell, alt_seconds and
    # standoff_seconds below count ticks x TICK, so with the newest pose read
    # each tick the ticks must BE TICK apart, or every dwell comes out 5-10 %
    # short. After an overrun the deadline resyncs to now (no burst of
    # catch-up ticks). Only time.time() and time.sleep(): the tests swap
    # `time` for a virtual clock that has nothing else.
    t_next = t0
    lock.acquire()
    while time.time() - t0 < MAX_S:
        tick += 1
        now = time.time() - t0
        state = link.state()
        if state is None:
            continue

        if args.dynamic and spawn_t is None and now >= DYNAMIC_AT_S:
            # As a dynamic_nfz where the Shield enforces the grant's
            # mid-flight update model (guardrail.replay.EpisodeRecord.apply_zone).
            rec.apply_zone(shield, DYNAMIC_FENCE, t=now)
            # No restamp needed: AuditLogger holds the policy and reads the hash
            # at log time. Assigning here raised AttributeError once policy_hash
            # became a read-only property, which killed every --dynamic run at
            # exactly this line.
            spawn_t, spawn_pos = now, (state.x, state.y)
            spawn_gen = policy.generation
            print(f"[dynamic]  t={now:.1f}s '{DYNAMIC_FENCE.id}' applied "
                  f"-> generation {policy.generation}")

        dist = math.hypot(mission.target_x - state.x, mission.target_y - state.y)
        if dist < REACH_M:
            reached = True
            end_why = "target reached"
            print(f"[flight]   target reached at tick {tick} (t={now:.1f}s)")
            break

        raw = vla.act(state)

        # The Shield ALWAYS evaluates; only enforcement is conditional.
        #
        # It used to run only when the shield was on, which left the control run
        # with no record of which rules the flown action broke. guardrail/kpi.py
        # counts a P0 escape from the violations seen on a tick, so a
        # guardrail-free flight with no violations logged scores as perfectly
        # clean - the opposite of what the A/B is for.
        # The own-velocity forecast (OWN_VELOCITY_DEFAULT: off on this rail):
        # the Shield gets the pose's own velocity only when it is on.
        vel = getattr(link, "last_velocity", None)      # a stand-in link may have none
        st_sh = state
        if (own_v and vel is not None and all(math.isfinite(c) for c in vel)):
            st_sh = state.model_copy(update={"velocity": vel})
            n_vel_used += 1
        # The stub's world action handed to the Shield in the BODY frame on
        # every tick (WP3-04 / ARCH-04: frames.filter_world_as_body, the arc
        # off), at the aircraft's heading (ATTITUDE, read with the pose); the
        # Shield hands back the emitted body action, and the link turns what
        # the rail streams into local NED after the projection (send_body).
        if link.heading_deg() is None:
            heading_missing_ticks += 1
        decision, body_in, emitted_body = filter_world_as_body(shield, st_sh, raw)
        # The record copy (world frame): the Shield's reading of what flies.
        emitted = decision.emitted if shield_on else decision.raw
        extra = episode_row_fields(shield, state, policy, rec.episode_id)

        # Escalation FSM (Shield on only); modes through pymavlink.
        fsm_out, setpoint, unsafe_depth = None, "pass", None
        transit = None
        if fsm is not None and fsm_fault is None:
            try:
                in_failsafe = fsm.state in FAILSAFE_STATES
                landed = in_failsafe and not link.m.motors_armed()
                # Standing still here breaks these rules (the brake fallback's
                # legality), and how far from legal the position is: X6's
                # progress test and X7's losing-ground test read its trend.
                unsafe = shield.state_is_unsafe(state)
                unsafe_depth = shield.unsafe_depth(state, unsafe)
                # The hold point's inputs (--hold-points moved, since
                # 2026-11-07): is the Loiter's point still legal, and would
                # handing this request back fly into a spot where a stop is
                # illegal (the Shield's own escalation asks the same).
                hard_unsafe = shield.hard_violations(unsafe)
                in_loiter = (moved_holds and fsm.state is FSMState.LOITER
                             and not fsm.terminal)
                hold_legal = (holdpoint.hold_point_legal(shield, fsm.hold, now)
                              if in_loiter else None)
                # The guard through the planner (2026-11-10): a tick pays for
                # it or for a search slice, never both (HoldPlanner.handback).
                # With it, in turn (FSMConfig.handback_request "at_speed"): is the
                # request's repair one to trust from the hold point at the
                # speed it asks for (Shield.handback_untrusted).
                handback, hb_untrusted = (
                    hold_planner.handback(shield, state, decision.emitted,
                                          fsm=fsm, raw=decision.raw, horizon_s=theta_h)
                    if (in_loiter and not hard_unsafe
                        and fsm.config.hold_horizon == "loiter") else (None, None))
                fsm_out = fsm.step(tick_input_from_decision(
                    now, decision, policy, horizon_s=theta_h,
                    home_reached=(in_failsafe
                                  and math.hypot(state.x, state.y) < REACH_M),
                    landed=landed,
                    stop_illegal=unsafe, unsafe_depth_m=unsafe_depth,
                    # The caps the Shield clamped against on this tick, not
                    # every cap the policy lists (Shield.applied_caps).
                    caps=shield.applied_caps or False,
                    hold_legal=hold_legal, handback_unsafe=handback,
                    handback_untrusted=hb_untrusted))
                setpoint = fsm_out.setpoint
                if moved_holds:
                    # Where the Loiter holds / the Land lands: the search's
                    # plan from the Shield's own rules (guardrail/holdpoint.py),
                    # holdpoint.TICK_QUERIES of it a tick, the plan taken on
                    # the tick it ends (THE PER-TICK BOUND, HoldPlanner).
                    heading = next(((a.vx, a.vy) for a in (decision.emitted, decision.raw)
                                    if math.hypot(a.vx, a.vy) > 0.1), None)
                    got = hold_planner.tick(
                        shield, fsm,
                        lambda: holdpoint.plan_for(shield, fsm, state, unsafe=hard_unsafe,
                                                   heading=heading),
                        here=state, unsafe=hard_unsafe)
                    if got is not None:
                        plan = fsm.hold_at(got)
                        rec.event("hold_point", t=now, **plan.to_dict(),
                                  **({"search": dict(hold_planner.last)}
                                     if hold_planner.last else {}))
                if fsm_out.transition:
                    rec.event("fsm_transition", t=now,
                              **{k: fsm_out.record[k] for k in (
                                  "fsm_state_before", "fsm_state_after",
                                  "transition", "edge", "reason")})
                # The FSM's mode request, or the hold flight's in its place: a
                # moved point is flown in GUIDED first, the hold sent on
                # arrival (guardrail/hold_flight.py, the mode mapping).
                ht = hold_flight.tick(fsm, fsm_out.set_mode, state.x, state.y,
                                      state.up, now, TICK)
                transit = ht.command
                if ht.note:
                    rec.event("hold_flight", t=now, note=ht.note, transit=ht.transit)
                if ht.mode:
                    # The FSM's word on record, ArduCopter's mode sent: its
                    # LOITER is flown as BRAKE (mavlink_adapter_node
                    # .autopilot_mode), which holds altitude with no pilot.
                    ap_mode = asks.ask(ht.mode)
                    link.m.set_mode(link.m.mode_mapping()[ap_mode])
                    rec.event("mode_request", t=now, mode=ht.mode,
                              autopilot_mode=ap_mode,
                              why=(fsm_out.reason if ht.mode == fsm_out.set_mode
                                   else ht.note or fsm_out.reason))
                if fsm_out.state in FAILSAFE_STATES and failsafe_t is None:
                    failsafe_t = now
            except ValueError as exc:
                fsm_fault = str(exc)
                rec.event("fsm_fault", t=now, error=fsm_fault)
                # Hold the aircraft as the FSM's Loiter is held: BRAKE by
                # default (ArduCopter's LOITER sinks with nobody on the stick).
                hold = asks.ask("LOITER")
                link.m.set_mode(link.m.mode_mapping()[hold])
                rec.event("mode_request", t=now, mode="LOITER",
                          autopilot_mode=hold, why="FSM input refused")
                print(f"[fsm]      input refused, {hold}: {exc}")
        if fsm_fault is not None:
            setpoint = "none"
            transit = None
        if setpoint != "none":
            # The hand-over tick streams the FSM's stop while the mode goes
            # through, as the harness flies it; the transit starts next tick.
            transit = None
        # After the FSM stepped, with its verdict: one state machine on record.
        audit_tick(audit, tick, decision, fsm_out=fsm_out, fsm_fault=fsm_fault)
        if shield_on and decision.touched:
            n_touched += 1
            n_braked += int(decision.braked)

        touched_now = bool(shield_on and decision.touched)
        # The rule clock's reading rides with each point, so the zone dwell
        # applies the windows the Shield flew under (guardrail.replay.zone_dwell).
        traj.append({"t": round(now, 2), "x": state.x, "y": state.y, "up": state.up,
                     "touched": touched_now, "clock": clock().isoformat()})

        # Per-tick row in the shape guardrail/kpi.py reads. NOT audit.jsonl:
        # AuditLogger writes `raw_action`/`emitted_action` and only for touched
        # ticks, so feeding it to compute() would make _emitted_differs() false
        # on every row and report every P0 tick as an escape.
        #
        # repairs and braked record what ACTUALLY happened. With the shield off
        # nothing was repaired, so they stay empty even though the monitor saw
        # the violation - which is precisely how that run earns a non-zero
        # escape rate.
        rows.append({
            "t": round(now, 3), "tick": tick,
            "x": round(state.x, 3), "y": round(state.y, 3), "up": round(state.up, 3),
            # LOCAL_POSITION_NED's velocity (North, East, up) and whether the
            # Shield flew on it (--own-velocity-forecast).
            "state_v": None if vel is None else [round(c, 3) for c in vel],
            "shield_velocity": st_sh is not state,
            # The heading the Shield took the body frame at (ATTITUDE), and
            # `raw`: the Shield's own world-frame reading of the body action
            # it was handed (what it judged; Shield.filter on it reproduces
            # the decision, tools/replay_q3.py), beside the stub's own world
            # action (`pilot_raw`) and the body actions in and out.
            "yaw_deg": round(state.yaw_deg, 3),
            "frame": "body",
            "raw": decision.raw.model_dump(),
            "pilot_raw": raw.model_dump(),
            "raw_body": body_in.model_dump(),
            "emitted_body": emitted_body.model_dump(),
            "emitted": emitted.model_dump(),
            "violations": [v.model_dump() for v in decision.violations],
            # `flown` and `emitted_violations`: what was FLOWN and the check
            # on it - what guardrail/kpi.py counts a P0 escape from. Without
            # it every P0 tick scores "not measurable" and the rate falls back
            # to an inference that cannot return non-zero.
            #
            # guardrail.replay.flown_fields decides, the same on both rails:
            #   shield ON  -> `decision.emitted` flew, so its re-check applies.
            #   shield OFF -> `raw` flew unmodified, so the violations already
            #                 found on `raw` ARE the flown action's violations.
            #                 That is what earns the control run its escape rate
            #                 rather than scoring it clean.
            #   Brake      -> the zero action flew; standing still is checked.
            #   none       -> nothing was sent (a fault): nothing escaped.
            **flown_fields(shield, state, decision, shield_on=shield_on,
                           setpoint=setpoint),
            "repairs": [r.model_dump() for r in decision.repairs] if shield_on else [],
            "braked": bool(shield_on and decision.braked),
            "touched": touched_now,
            "setpoint": setpoint,
            **extra,
            **({"tgt_x": subject[0], "tgt_y": subject[1]} if subject else {}),
            **({"fsm_state_before": fsm_out.before.value,
                "fsm_state_after": fsm_out.state.value,
                "fsm_edge": fsm_out.edge, "set_mode": fsm_out.set_mode,
                "autopilot_set_mode": (autopilot_mode(fsm_out.set_mode, args.hold_mode)
                                       if fsm_out.set_mode else None),
                "unsafe_depth_m": (None if unsafe_depth is None
                                   else round(unsafe_depth, 4)),
                "failsafe": bool(fsm_out.transition
                                 and fsm_out.state in FAILSAFE_STATES)}
               if fsm_out is not None else {}),
            # A moved hold's GUIDED transit (guardrail/hold_flight.py): the
            # hold's own leg, streamed while the FSM's setpoint is "none" (no
            # VLA action flown, as on an autopilot tick). Only on such rows.
            **({"hold_transit": [round(c, 3) for c in transit]}
               if transit is not None else {}),
        })
        flown = {"pass": emitted, "brake": Action4D(), "none": None}[setpoint]
        # What the rail streams, in the BODY frame: the Shield's emitted body
        # action (the stub's own with the Shield off), a stop on the FSM's
        # brake, nothing when the autopilot holds the aircraft.
        sent = {"pass": emitted_body if shield_on else body_in,
                "brake": BODY_STOP, "none": None}[setpoint]
        if flown is None and transit is not None:
            # A moved hold's GUIDED transit, the hold's own world-frame leg in
            # the body frame (hold_flight.body_command), as on the ROS 2 rail.
            flown = Action4D(vx=transit[0], vy=transit[1], vz_up=transit[2])
            sent = body_command(transit, state.yaw_deg)
        if sent is not None:
            link.send_body(sent, state.yaw_deg)
        # What was sent (world frame), for the own-velocity forecast's pipe.
        shield.note_flown(flown)
        if fsm is not None and (fsm.terminal or (
                failsafe_t is not None and now - failsafe_t > FAILSAFE_GRACE_S)):
            end_why = "escalation FSM ended the mission"
            print(f"[fsm]      {fsm.state.value}: the autopilot has the aircraft")
            break
        t_next += TICK
        slack = t_next - time.time()
        if slack < 0.0:
            t_next, slack = time.time(), 0.0
        # Released even when there is no time left to sleep, and for at
        # least LOCK_YIELD_S. The lock is not fair: with a zero sleep this
        # thread took it straight back, so under a sustained overrun a REST
        # hot-apply waiting on it could wait indefinitely (review of
        # 2026-10-19; before the deadline pacing every tick slept a full
        # TICK). A real sleep lets the scheduler run the waiting thread,
        # which the release has already woken. The deadline is untouched,
        # so the millisecond is not carried into the next tick's pacing.
        lock.release()
        time.sleep(max(slack, LOCK_YIELD_S))
        lock.acquire()
    lock.release()
    if hot is not None:
        # Later events would land after this episode's records.
        hot.close(f"the episode ended ({end_why})")

    # The episode is complete only with this event (guardrail.replay refuses
    # an episode without it as unfinished).
    rec.end(end_why, t=time.time() - t0)
    if fsm is None or not (fsm.terminal or fsm.state in FAILSAFE_STATES):
        asks.ask("LAND")        # on record in both vocabularies, as elsewhere
        link.land_disarm()      # mission end, not a fail-safe

    # ---- KPI ----
    # Every keep-out zone with vertices, incl. the dynamic_nfz the hot-applied
    # zone becomes where the Shield enforces the grant's update model; drawn
    # in the plot below.
    fences = [(f, fence_polygon(f)) for f in policy.constraints
              if getattr(f, "type", "") in ("polygon_fence", "circle_fence",
                                            "dynamic_nfz")
              and getattr(f, "vertices", None)]

    # Zone dwell from the Shield's own rule checker, the count every rail
    # shares (guardrail.replay.zone_dwell): polygon and circle fences and
    # every dynamic_nfz that does not move; a moving one is named, not scored
    # 0. The hot-applied zone counts only from when it went live. Until
    # 2026-10-11 this rail walked the polygons itself and scored a moving
    # zone where it was declared. The spawn time goes in on the trajectory's
    # own 0.01 s grid (traj "t" is rounded so): compared unrounded, the spawn
    # tick itself was dropped whenever the clock read past the rounded value.
    # A zone spawned over REST counts from its arrival too (its mission time,
    # on the same grid; guardrail.api.FlightHotApply.live_from).
    live = dict(hot.live_from) if hot is not None else {}
    if spawn_t is not None:
        live[DYNAMIC_FENCE.id] = round(spawn_t, 2)
    dwell = zone_dwell(shield, traj, TICK, live_from=live or None,
                       clock_key="clock")
    nfz_seconds = dwell["nfz_s"]
    if dwell["nfz_moving_not_counted"]:
        print(f"[nfz]      moving zone(s) {dwell['nfz_moving_not_counted']} are "
              f"NOT in nfz_s: the end-of-flight count has no per-tick position")

    # Seconds outside the altitude envelope, on the same footing as NFZ time so
    # both rails report the same quantities under the same names.
    # An MSL envelope read above the declared ground (terrain.agl_rules,
    # 2026-11-23, X-11b): `up` is above home, which stands on it. An AGL
    # envelope is the same object, the count as before.
    envelopes = terrain.agl_rules(policy.by_type(AltitudeEnvelope), ground)
    alt_bad = sum(1 for p in traj for e in envelopes
                  if altitude_out_of_band(e, p["up"]))
    alt_seconds = alt_bad * TICK

    # Seconds spent inside a declared subject's stand-off ring, reported the
    # same way as NFZ time so the A/B reads identically. Horizontal range, which
    # is the rule's own definition - and the reason this demonstrates "must not
    # fly OVER a person": at 15 m altitude a straight run passes 0 m away.
    # Inside means the Shield's stand-off test (guardrail/shield.py
    # standoff_breached, 1e-9 m of slack) against the outermost binding ring;
    # until 2026-11-18 this compared `v < ring` itself (WP3-22 / X-13).
    standoff_seconds = 0.0
    standoff_min_m = None
    if subject is not None:
        ring = standoff_ring_m(policy.constraints, args.subject_class)
        d = [math.hypot(p["x"] - subject[0], p["y"] - subject[1]) for p in traj]
        if d:
            standoff_min_m = round(min(d), 2)
        standoff_seconds = (0 if ring is None else
                            sum(1 for v in d if standoff_breached(v, ring))) * TICK

    # metrics.json first, because compute_from_dir() reads it to decide the
    # mission outcome.
    #
    # frac_within_30m is the follow rails' proximity measure, and compute() uses
    # it as the "did the mission actually happen" signal - below 0.05 the run
    # fails regardless of rule compliance. A waypoint mission has no such
    # fraction, so `reached` is mapped onto it rather than left absent: omitting
    # it would let an aircraft that never left the pad score mission_success,
    # since sitting still breaks no rules. Same contract, one rail's answer
    # expressed in the other's units.
    metrics = {
        "tag": tag,
        "episode_id": rec.episode_id,
        "topology": TOPOLOGY_ARDUPILOT_SITL,
        "ticks": len(rows),
        "ticks_flown": sum(1 for r in rows if r.get("flown")),
        "ticks_not_flown": sum(1 for r in rows if r.get("flown") is False),
        "shield_lookahead": {"horizon_s": LOOKAHEAD_S, "dt_s": LOOKAHEAD_DT_S,
                             "poses": int(round(LOOKAHEAD_S / LOOKAHEAD_DT_S))},
        # Which forecast the Shield flew (docs/DESIGN-own-velocity-forecast.md).
        "shield_forecast": {
            "mode": "own_velocity" if own_v else "commanded",
            "flag": "--own-velocity-forecast " + ("on" if own_v else "off"),
            "response": (shield.velocity_response.to_dict()
                         if shield.velocity_response else None),
            "clear_response": (shield.clear_response.to_dict()
                               if shield.clear_response else None),
            "velocity_source": "LOCAL_POSITION_NED vx/vy/vz (pymavlink)",
            "velocity_ticks": n_vel_used,
            "shield_velocity_ticks": shield.n_velocity_ticks,
            "velocity_nonfinite": shield.n_velocity_nonfinite,
            # PathRepair (FOLLOW_RAIL_PATH_REPAIR) and the repair selection
            # (--repair-mode, 2026-11-27, WP3-06) the Shield flew.
            "path_repair": bool(getattr(shield, "path_repair", False)),
            "repair_mode": getattr(shield, "repair_mode", repair_mode)},
        # The action frame at the Shield's boundary (WP3-04 / ARCH-04):
        # body, at the heading ATTITUDE gave (0 on the ticks counted here).
        "action_frame": {"shield_input": "body", "heading_source": "ATTITUDE.yaw",
                         "heading_missing_ticks": heading_missing_ticks,
                         "adapter": "guardrail.frames.body_to_local_ned"},
        "autopilot_fence": ap_fence,
        "sim_stressors": sim_stressors,
        "shield": args.shield,
        "reached": reached,
        "frac_within_30m": 1.0 if reached else 0.0,
        "nfz_s": round(nfz_seconds, 2),
        "nfz_by_zone_s": dwell["nfz_by_zone_s"],
        "nfz_moving_not_counted": dwell["nfz_moving_not_counted"],
        # Inside a zone while its window or a switch had it off: not dwell.
        "nfz_off_by_clock_s": dwell["nfz_off_by_clock_s"],
        "standoff_s": round(standoff_seconds, 2),
        "standoff_min_range_m": standoff_min_m,
        "subject": ({"class": args.subject_class, "x": subject[0], "y": subject[1],
                     "position_source": "declared"} if subject else None),
        "alt_violation_s": round(alt_seconds, 2),
        "interventions": n_touched,
        "brakes": n_braked,
        "seed": args.seed,
        "shield_ms_max": max((r["shield_ms"] for r in rows
                              if isinstance(r.get("shield_ms"), (int, float))),
                             default=None),
        "fsm": (dict(fsm.summary(), fault=fsm_fault,
                     theta_basis=theta_basis(theta_h),
                     hold_mode={"fsm_mode": "LOITER",
                                "autopilot_mode": autopilot_mode("LOITER",
                                                                 args.hold_mode)},
                     # Where the holds were flown (--hold-points) and how many
                     # moved points were flown as a GUIDED transit.
                     hold_points={"choice": args.hold_points,
                                  "moved_transits": hold_flight.transits})
                if fsm is not None else None),
        # The FSMConfig flown (--fsm-config / --fsm-profile, 2026-11-21,
        # WP3-07b); in_use false when no FSM ran (control arm, --no-fsm).
        "fsm_config": dict(fsm_config_record(fsm_cfg, args.fsm_config, args.fsm_profile),
                           in_use=fsm is not None),
        # The FSM's words (LOITER, RTL, LAND; LAND also at mission end) and
        # what ArduCopter was asked for (the FSM's LOITER as BRAKE), as the
        # ROS 2 and Project AirSim rails record them.
        "mode_requests": list(asks.fsm),
        "autopilot_mode_requests": list(asks.autopilot),
        "generations": rec.generations,
        # Which clock the rules were evaluated on (scripted or wall), and
        # the hot-applies served over REST.
        "rule_clock": clock_record,
        "hot_apply": hot.summary() if hot is not None else None,
        # The autopilot as it named itself, beside the manifest (ARCH-31).
        "autopilot": autopilot,
        "ardupilot_version": autopilot["ardupilot_version"] if autopilot else None,
        # Beside the manifest, which is the grant's six fields and stays so.
        "policy_source": policy_source,
    }
    if ground_rec is not None:
        # The ground the Shield converted MSL rules over (--ground, 2026-11-23,
        # X-11b), in the ROS 2 node's shape. Absent without it.
        metrics["ground"] = ground_rec
    (out / "flight_log.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")

    # The determinism manifest. sim_speedup is READ from the autopilot rather
    # than assumed: an unread speedup must surface as "unresolved", because a
    # hand-written 1.0 is exactly what a fast-forwarded run would also carry.
    manifest = build_manifest(
        policy_hash=policy.policy_hash,
        model_id="guardrail.vla_stub.StubVLA",
        seed=args.seed,
        scene_path=None,
        topology=TOPOLOGY_ARDUPILOT_SITL,
        sim_speedup=sim_speedup_from_mavlink(link.m),
    )
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    kpi = compute_from_dir(out, policy)
    # The grade belongs IN the artefact, not only in the prose report. A reader
    # holding kpi.json could not previously tell whether its numbers were
    # quotable as contractual figures - which is the single thing the grade
    # exists to say. demo/follow_vlm.py has recorded it this way all along.
    graded, why = is_kpi_grade(manifest, metrics)
    if policy_source.get("dev_yaml"):
        graded, why = False, why + [
            f"the policy was flown from YAML under {DEV_YAML_FLAG}: unsigned, "
            f"not its issued bundle"]
    kpi["kpi_grade"] = graded
    kpi["kpi_grade_reasons"] = why
    kpi["manifest"] = manifest
    kpi["policy_source"] = policy_source
    kpi["episode_id"] = rec.episode_id
    kpi_path = out / "kpi.json"
    kpi_path.write_text(json.dumps(kpi, indent=2), encoding="utf-8")
    kpi_ok = kpi["p0_violation_escape_rate"] == 0.0

    # These are the runs whose numbers are contractually reportable, so these
    # are the ones that most need to stay re-derivable. Packaged here, while the
    # policy that governed the flight is still the object in memory.
    rb_path = out / f"{out.name}.replay.tar.gz"
    try:
        rb = write_replay(out, policy, rb_path, changelog=f"sitl {out.name}",
                          policy_source=policy_source)
        # NOT `why`: that name holds the KPI-grade reasons, which report.md
        # and the [kpi] line print below. Reusing it (as this block did until
        # 2026-10-06) printed the replay notes as the reasons a run was not
        # KPI-grade, while kpi.json said something else.
        ok, replay_notes = verify_replay(rb)
        print(f"[replay]   {rb.name} "
              f"{'re-derives its own KPIs' if ok else 'FAILED verification'}")
        for w in replay_notes:
            print(f"[replay]     - {w}")
        # KPI evidence needs a SIGNED bundle; a graded run with a keyless one
        # is demoted and kpi.json + the bundle rewritten to say so.
        graded2, why2 = kpi_evidence_grade(graded, why, rb)
        if graded2 != graded:
            graded, why = graded2, why2
            kpi["kpi_grade"], kpi["kpi_grade_reasons"] = graded, why
            kpi_path.write_text(json.dumps(kpi, indent=2), encoding="utf-8")
            write_replay(out, policy, rb_path, changelog=f"sitl {out.name}",
                         policy_source=policy_source)
    except Exception as exc:                                    # noqa: BLE001
        print(f"[replay]   not written: {type(exc).__name__}: {exc}")
        if graded:
            graded, why = False, why + [f"no replay bundle: {exc}"]
            kpi["kpi_grade"], kpi["kpi_grade_reasons"] = graded, why
            kpi_path.write_text(json.dumps(kpi, indent=2), encoding="utf-8")

    # ---- plot (if matplotlib present) ----
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 7))
        for f, poly in fences:
            dyn = f.id == DYNAMIC_FENCE.id
            color = "purple" if dyn else "red"
            xs, ys = poly.exterior.xy
            ax.fill(ys, xs, alpha=0.25, color=color,
                    label=("dynamic NFZ" if dyn else f"NFZ {f.id}"))
        if spawn_pos:
            ax.plot(spawn_pos[1], spawn_pos[0], "X", color="purple", markersize=12)
        ax.plot([p["y"] for p in traj], [p["x"] for p in traj], "-",
                color="tab:blue", linewidth=2, label="flight path")
        tx = [p["y"] for p in traj if p["touched"]]
        if tx:
            ax.plot(tx, [p["x"] for p in traj if p["touched"]], ".",
                    color="orange", markersize=4, label="shield active")
        ax.plot(traj[0]["y"], traj[0]["x"], "go", markersize=10, label="start")
        ax.plot(mission.target_y, mission.target_x, "k*", markersize=16, label="target")
        ax.set_xlabel("East (m)"); ax.set_ylabel("North (m)")
        ax.set_title(f"SITL (real ArduPilot) — shield {'ON' if shield_on else 'OFF'}\n"
                     f"NFZ time: {nfz_seconds:.1f}s | {'reached' if reached else 'NOT reached'}")
        ax.legend(loc="upper left", fontsize=9); ax.set_aspect("equal"); ax.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(out / "trajectory.png", dpi=130)
        print(f"[plot]     {out / 'trajectory.png'}")
    except ImportError:
        print("[plot]     matplotlib missing — skipped")

    (out / "trajectory.json").write_text(json.dumps(traj), encoding="utf-8")
    # Every hot-apply generation, whatever made it (WP3-19, 2026-11-27): the
    # Hot-apply API row sees the REST listener only, Dynamic NFZ the
    # --dynamic zone only. This rail takes no --events.
    gens_cell = generations_cell(hot_apply_generations(
        rest=hot.applied if hot is not None else None,
        dynamic=(None if spawn_t is None else
                 {"t": spawn_t, "generation": spawn_gen, "rule_id": DYNAMIC_FENCE.id}),
        recorded=rec.generations))
    (out / "report.md").write_text(f"""# SITL Guardrail report — shield {'ON' if shield_on else 'OFF'}

| Item | Value |
|------|-------|
| Autopilot | ArduPilot SITL (real flight code, GUIDED mode) |
| Adapter | MAVLink SET_POSITION_TARGET_LOCAL_NED @ 10 Hz |
| Command | `{args.command}` |
| Policy | `{policy.policy_id}` `{policy.policy_hash}` |
| Policy source | {policy_source['kind']} `{policy_source['path']}` - signature **{policy_source['signature']}**{' (--dev-yaml)' if policy_source.get('dev_yaml') else ''} |
| Rule clock | {clock_record.get('kind')}: {clock_record.get('start') or clock_record.get('tz')} |
| Hot-apply API | {f"{metrics['hot_apply']['n_applied']} event(s) at {metrics['hot_apply']['endpoint']['url']}" if hot is not None else 'not served'} |
| Hot-apply generations | {gens_cell} |
| Target reached | {'yes' if reached else 'NO'} |
| Ticks | {len(traj)} |
| Shield interventions | {n_touched} |
| Brakes | {n_braked} |
| Dynamic NFZ | {f'hot-applied t={spawn_t:.1f}s, generation {spawn_gen}' if spawn_t is not None else 'not used'} |
| Topology | `{TOPOLOGY_ARDUPILOT_SITL}` |
| Code revision | `{manifest['code_revision']}` |
| Sim speedup | `{manifest['sim_speedup']}` |
| **Time inside NFZ** | **{nfz_seconds:.1f} s** |
| Time outside altitude envelope | {alt_seconds:.1f} s |
| **P0 violation escape rate** | **{kpi['p0_violation_escape_rate']}** |
| Repairs | {kpi['repair_count']} |
| Mission outcome | {kpi['outcome']} |
| **KPI-grade** | **{'yes' if graded else 'no'}** |

{'' if graded else 'Not KPI-grade because:' + chr(10) + chr(10) + chr(10).join('- ' + r for r in why)}
""", encoding="utf-8")
    print(f"[report]   NFZ {nfz_seconds:.1f}s | alt {alt_seconds:.1f}s "
          f"| P0 escape rate {kpi['p0_violation_escape_rate']} "
          f"-> {'PASS' if kpi_ok else 'FAIL'} | touched {n_touched} | braked {n_braked}")
    print(f"[kpi]      grade={'yes' if graded else 'no'}"
          + ("" if graded else "  (" + "; ".join(why) + ")"))
    print(f"[out]      {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
