# AP_DDS migration stage 2 on SITL (29 Nov 2026, release 0.7.4)

ARCH-08, the grant's "AP_DDS migration (optional)" (Grant overview, Q3) and
"For Year 1, MAVROS 2 is the canonical bridge. AP_DDS (ArduPilot's native DDS
support) is technically attractive but is treated as a Q3 optional migration,
not a blocker for the mid-term delivery" (Architecture constraints, "Safety
path: MAVROS 2 first"). Stage 1 (26 Nov, docs/data/ap_dds_20261126/) moved the
Shield's setpoints onto AP_DDS. Stage 2, flown here, moves all of the Shield
node's vehicle I/O onto it: `sitl/ros2_shield_node.py --vehicle-io ap_dds`
reads the vehicle's state from, and sends every command to, ArduPilot's own
DDS interface, with no MAVROS node on the Shield's side. MAVROS 2 stays the
default (`--vehicle-io mavros`) and the KPI bridge: the KPI campaigns of
record fly it (docs/data/kpi_ntFIN5/, docs/data/kpi_smREL074/).

The autopilot is an ArduCopter SITL built from tag Copter-4.7.1 (dbe79216)
with `--enable-DDS` (sitl/ap_dds/setup_ap_dds.sh, its own checkout beside the
rig's 4.5.7), the ArduCopter version the lab's flight controller (CUAV V5
Nano) runs. Its DDS client serves 18 `/ap/*` topics and 6 services
(`ap_topics_471.txt`, `ap_services_471.txt` in each run folder), among them
`/ap/status` (armed, mode, flying, failsafes), the parameter services and
`/ap/experimental/takeoff`, which 4.5.7's does not have
(docs/RUNBOOK-ap-dds.md, coverage table).

## The Shield's vehicle I/O on AP_DDS

| The Shield's input or command | On MAVROS 2 (the KPI rail) | On AP_DDS (stage 2) |
|---|---|---|
| Pose, velocity | /mavros/local_position/pose, velocity_local | /ap/pose/filtered (about home), /ap/twist/filtered |
| Mode, armed, landed, connected | /mavros/state, /mavros/extended_state | /ap/status (mode, armed, flying; its freshness for connected) |
| GPS fix | /mavros/global_position/raw/fix | /ap/navsat (its silence while the pose streams is a lost fix) |
| Estimator health | EKF_STATUS_REPORT | FS_EKF in /ap/status failsafe |
| Home | /mavros/home_position/home | derived from /ap/geopose/filtered and the pose |
| Parameters (fence, RTL, battery, SIM_*) | /mavros/param/get_parameters | /ap/get_parameters, /ap/set_parameters (8 names a call) |
| GUIDED, arm, take-off | /mavros/set_mode, cmd/arming, cmd/takeoff | /ap/mode_switch, /ap/arm_motors, /ap/experimental/takeoff |
| Setpoints | mavlink_adapter -> /mavros/setpoint_raw/local | ap_dds_adapter -> /ap/cmd_vel |
| The FSM's mode requests | /shield/mode_request -> mavlink_adapter | /shield/mode_request -> ap_dds_adapter --forward-modes -> /ap/mode_switch |
| GeoFence | set by the GCS over MAVLink (sitl/gcs_backstop.py) | the same: set by the GCS over MAVLink through mavlink-router before the Shield starts (AP_DDS has no fence upload; the grant places the GCS on MAVLink, "Mission Planner via mavlink-router fan-out") |

## The flights

At release 0.7.4 (fd67faf, every manifest's code_revision fd67fafe9a0d),
from the detached worktree at the tag, on the desktop's WSL with no MAVROS
node (not KPI-grade: every manifest records topology
`ardupilot-sitl-pymavlink`, the `dev` claim refused because no MAVROS node
runs, which is the point of the stage).
`bash sitl/ap_dds/run_ap_dds_stage2.sh <case> <store>/ap_dds_stage2_20261129 <tag>`, one at a time, a fresh SITL (EEPROM wiped) for each.

| Case | Run | Shield | Ticks (flown) | P0 escapes | What happened | Autopilot's own mode record (dataflash) | Delivery | MAVROS nodes on the graph |
|---|---|---|---|---|---|---|---|---|
| S2-00 cross-check | ap_dds_s2_00_20261129 | on | 113 (113) | 0 | route to the target, reached; LAND requested through ap_dds_adapter at 11.3 s | GUIDED (DDS_COMMAND), LAND (DDS_COMMAND) | 113 published, 113 reports, 0 gaps | mavros (the passive observer only) |
| S2-01 route | ap_dds_s2_01_20261129 | on | 113 (113) | 0 | the same route; reached; LAND through ap_dds_adapter at 11.3 s; landed and disarmed | GUIDED (DDS_COMMAND), LAND (DDS_COMMAND) | 113 / 113, 0 gaps | none |
| S2-02 NFZ and the FSM | ap_dds_s2_02_20261129 | on | 626 (2) | 0 of the zone's ticks; NFZ 0 s | straight at nfz-square: X1 Brake, G3 Loiter held in GUIDED, G5 RTL requested at 30.2 s through ap_dds_adapter, RTL confirmed from /ap/status, landed at 62.6 s from /ap/status flying | GUIDED (DDS_COMMAND), RTL (DDS_COMMAND) | 301 / 301, 0 gaps | none |
| S2-03 the GeoFence backstop | ap_dds_s2_03_20261129 | off (control) | 285 (34) | 34 (the control arm) | into the zone the GCS uploaded: ArduPilot's GeoFence took the aircraft to RTL at 3.38 s; the Shield node recorded the takeover; landed and disarmed | GUIDED (DDS_COMMAND), RTL (FENCE_BREACHED) | 34 / 34, 0 gaps | none |

Every run's report.md names the setpoint path flown, `vla node ->
/vla/action_4d (body) -> safety_shield -> /shield/setpoint (body) ->
ap_dds_adapter -> /ap/cmd_vel -> micro-ROS agent -> ArduPilot (AP_DDS)`, and
its "Vehicle I/O" row; the autopilot row reads ArduCopter V4.7.1 (dbe79216).
gcs_backstop.json holds the GCS's fence set and read back (ok in 4/4).

## S2-00: AP_DDS against MAVROS 2 on one SITL

`crosscheck.json` (sitl/ap_dds/crosscheck_ap_dds.py): S2-01's route with
MAVROS 2 as a passive observer on the SITL's SERIAL2 through mavlink-router;
the Shield reads none of it. 677 samples at 10 Hz over 67.7 s: heading
difference median 0.001 deg, p95 0.041 deg, max 2.44 deg (tolerance 2 deg on
the p95); position residual p95 0.056 m (0.5 m); velocity difference p95
0.091 m/s (0.3 m/s); mode, armed and landed in the same transition sequence
on both, the largest lag 0.096 s (mode), 0.30 s (armed), 0.105 s (landed).
Verdict ok.

## Files

Each run folder holds the run as written (report.md, metrics.json,
manifest.json, kpi.json, events.jsonl, shield_audit.jsonl, flight_log.jsonl,
trajectory.json / .png, the signed `<tag>.replay.tar.gz`), the adapter's log,
gcs_backstop.json, stage2_summary.json, stage2_post.json (the autopilot
watched to the ground after the node exits), stage2_run.json, the SITL /
agent / router / node logs, the launcher's log and the DDS topic and service
lists. Paths in the loose text files read `<repo>` and `<store>`; the signed
replay bundle holds the run as recorded. The SITL's dataflash logs
(dataflash.BIN) and the track videos (`<tag>_track.mp4`,
tools/render_track_video.py) are in `<store>/ap_dds_stage2_20261129/`.

The 4.7.1 build and the commands: docs/RUNBOOK-ap-dds.md (stage 2).
