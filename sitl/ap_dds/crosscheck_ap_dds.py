"""
The AP_DDS stage-2 cross-check (ARCH-08, S2-00): what ArduPilot's own DDS
interface says about the vehicle against what MAVROS 2 says about the same
autopilot at the same time.

    ~/venv-ros/bin/python sitl/ap_dds/crosscheck_ap_dds.py --out <run dir> [--max-s 300]

WHY. verify_ap_dds.py --via-adapter takes its expected bearing from the same
/ap/pose heading it then checks (sitl/ap_dds/verify_ap_dds.py, step 5), so a
wrong heading would pass it; and the Shield node's --vehicle-io ap_dds reads
mode, armed and landed from /ap/status, which nothing else checks. Here MAVROS
runs as a PASSIVE observer on the SITL's second serial port (through
mavlink-router; sitl/ap_dds/run_ap_dds_stage2.sh S2-00) and this node samples
both sides at 10 Hz while the stage-2 Shield flies a route:

  heading   /ap/pose/filtered      vs /mavros/local_position/pose (quaternion)
  position  /ap/pose/filtered      vs /mavros/local_position/pose; AP_DDS is
            about home, MAVROS about the EKF origin, so their median
            difference is home's offset from the origin and the residual is
            judged; each side is extrapolated to the sample time with its
            own velocity
  velocity  /ap/twist/filtered     vs /mavros/local_position/velocity_local
  mode      /ap/status.mode        vs /mavros/state.mode (ArduCopter names)
  armed     /ap/status.armed       vs /mavros/state.armed
  landed    not /ap/status.flying  vs /mavros/extended_state ON_GROUND

The only requests this node makes go to MAVROS's own link (a 10 Hz stream
rate, EXTENDED_SYS_STATE at 2 Hz): none to the vehicle's state or modes.
On SIGINT / SIGTERM or --max-s it writes <out>/crosscheck.json (the verdict,
ap_dds_vehicle.crosscheck_verdict) and <out>/crosscheck_samples.jsonl.
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SITL = ROOT / "sitl"
for _p in (ROOT, SITL):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import ap_dds_vehicle as APV                                             # noqa: E402
from mavlink_adapter_node import heading_deg_from_enu_quaternion        # noqa: E402

MAVROS_POSE = "/mavros/local_position/pose"
MAVROS_VEL = "/mavros/local_position/velocity_local"
MAVROS_STATE = "/mavros/state"
MAVROS_EXT = "/mavros/extended_state"
LANDED_STATE_ON_GROUND = 1
MSG_EXTENDED_SYS_STATE = 245
# A side whose last message is older than this has nothing fresh to compare.
FRESH_S = {"pose": 0.5, "twist": 0.5, "state": 2.5, "ext": 2.5}


def side_sample(now: float, pose, pose_rx, twist, twist_rx) -> dict:
    """(heading, ne extrapolated to `now`, v) of one side, None where stale.
    `pose` (x east, y north, z up, quaternion), `twist` (east, north, up)."""
    out = {"heading": None, "ne": None, "v": None}
    v_fresh = twist is not None and twist_rx is not None and now - twist_rx <= FRESH_S["twist"]
    if v_fresh:
        out["v"] = [round(float(c), 4) for c in twist]
    if pose is not None and pose_rx is not None and now - pose_rx <= FRESH_S["pose"]:
        x, y, _z, q = pose
        out["heading"] = round(heading_deg_from_enu_quaternion(*q), 3)
        dt = now - pose_rx
        ve, vn = (twist[0], twist[1]) if v_fresh else (0.0, 0.0)
        out["ne"] = [round(y + vn * dt, 4), round(x + ve * dt, 4)]
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="AP_DDS vs MAVROS cross-check (ARCH-08 S2-00)")
    ap.add_argument("--out", required=True, help="run folder: crosscheck.json")
    ap.add_argument("--max-s", type=float, default=600.0)
    ap.add_argument("--rate-hz", type=float, default=10.0)
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    import rclpy
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from ardupilot_msgs.msg import Status
    from mavros_msgs.msg import ExtendedState, State
    from mavros_msgs.srv import MessageInterval, StreamRate

    rclpy.init()
    node = rclpy.create_node("ap_dds_crosscheck")
    latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    last: dict = {}

    def keep(key, fn):
        def cb(msg):
            last[key] = (fn(msg), time.monotonic())
        return cb

    def pose_of(m):
        p, q = m.pose.position, m.pose.orientation
        return (p.x, p.y, p.z, (q.x, q.y, q.z, q.w))

    def twist_of(m):
        v = m.twist.linear
        return (v.x, v.y, v.z)

    node.create_subscription(PoseStamped, APV.TOPIC_POSE, keep("ap_pose", pose_of),
                             qos_profile_sensor_data)
    node.create_subscription(TwistStamped, APV.TOPIC_TWIST, keep("ap_twist", twist_of),
                             qos_profile_sensor_data)
    node.create_subscription(Status, APV.TOPIC_STATUS,
                             keep("ap_status", APV.status_fields), latched)
    node.create_subscription(PoseStamped, MAVROS_POSE, keep("mr_pose", pose_of),
                             qos_profile_sensor_data)
    node.create_subscription(TwistStamped, MAVROS_VEL, keep("mr_twist", twist_of),
                             qos_profile_sensor_data)
    node.create_subscription(State, MAVROS_STATE,
                             keep("mr_state", lambda m: (bool(m.connected), str(m.mode),
                                                         bool(m.armed))), 10)
    node.create_subscription(ExtendedState, MAVROS_EXT,
                             keep("mr_ext", lambda m: int(m.landed_state)),
                             qos_profile_sensor_data)
    cli_rate = node.create_client(StreamRate, "/mavros/set_stream_rate")
    cli_int = node.create_client(MessageInterval, "/mavros/set_message_interval")
    requests: list[dict] = []
    stop = {"why": None}

    def on_signal(signum, _frame):
        stop["why"] = f"signal {signum}"
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    t0 = time.monotonic()
    pairs: list[dict] = []
    samples_fh = open(out / "crosscheck_samples.jsonl", "w", encoding="utf-8", newline="\n")
    next_t = t0
    last_req = None
    try:
        while stop["why"] is None:
            now = time.monotonic()
            if now - t0 > args.max_s:
                stop["why"] = f"--max-s {args.max_s:g}"
                break
            # MAVROS's link only: the stream rates and EXTENDED_SYS_STATE it
            # needs to publish at all, re-asked every 5 s.
            st = last.get("mr_state")
            if (st is not None and st[0][0]
                    and (last_req is None or now - last_req > 5.0)):
                last_req = now
                if cli_rate.service_is_ready():
                    cli_rate.call_async(StreamRate.Request(stream_id=0, message_rate=10,
                                                           on_off=True))
                if cli_int.service_is_ready():
                    cli_int.call_async(MessageInterval.Request(
                        message_id=MSG_EXTENDED_SYS_STATE, message_rate=2.0))
                requests.append({"t": round(now - t0, 3), "stream_rate_hz": 10,
                                 "extended_sys_state_hz": 2.0})
            rclpy.spin_once(node, timeout_sec=0.01)
            if now < next_t:
                continue
            next_t += 1.0 / args.rate_hz
            ap = side_sample(now, *(last.get("ap_pose") or (None, None)),
                             *(last.get("ap_twist") or (None, None)))
            mr = side_sample(now, *(last.get("mr_pose") or (None, None)),
                             *(last.get("mr_twist") or (None, None)))
            s = last.get("ap_status")
            s_ok = s is not None and now - s[1] <= FRESH_S["state"]
            m = last.get("mr_state")
            m_ok = m is not None and m[0][0] and now - m[1] <= FRESH_S["state"]
            e = last.get("mr_ext")
            e_ok = e is not None and now - e[1] <= FRESH_S["ext"] and e[0] != 0
            pair = {"t": round(now - t0, 3),
                    "ap_heading": ap["heading"], "mr_heading": mr["heading"],
                    "ap_ne": ap["ne"], "mr_ne": mr["ne"], "ap_v": ap["v"], "mr_v": mr["v"],
                    "ap_mode": s[0]["mode"] if s_ok else None,
                    "mr_mode": m[0][1] if m_ok else None,
                    "ap_armed": s[0]["armed"] if s_ok else None,
                    "mr_armed": m[0][2] if m_ok else None,
                    "ap_landed": s[0]["landed"] if s_ok else None,
                    "mr_landed": (e[0] == LANDED_STATE_ON_GROUND) if e_ok else None}
            pairs.append(pair)
            samples_fh.write(json.dumps(pair) + "\n")
    finally:
        samples_fh.close()
        verdict = APV.crosscheck_verdict(pairs)
        rec = {"what": "AP_DDS vs MAVROS 2 on one ArduCopter SITL (ARCH-08 S2-00)",
               "ap_dds": {"pose": APV.TOPIC_POSE, "twist": APV.TOPIC_TWIST,
                          "status": APV.TOPIC_STATUS},
               "mavros": {"pose": MAVROS_POSE, "twist": MAVROS_VEL, "state": MAVROS_STATE,
                          "extended_state": MAVROS_EXT},
               "mavros_role": "passive observer on the SITL's SERIAL2 through mavlink-router",
               "requests_to_mavros_link": requests[:20],
               "n_requests": len(requests),
               "stopped": stop["why"], "duration_s": round(time.monotonic() - t0, 2),
               "rate_hz": args.rate_hz, **verdict}
        with open(out / "crosscheck.json", "w", encoding="utf-8", newline="\n") as fh:
            json.dump(rec, fh, indent=2)
        print(json.dumps({k: rec[k] for k in ("ok", "samples", "heading_diff_deg",
                                               "position_residual_m", "velocity_diff_mps",
                                               "frame_offset_ne")}, indent=2))
        print(f"{'PASS' if rec['ok'] else 'FAIL'}  -> {out / 'crosscheck.json'}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if verdict["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
