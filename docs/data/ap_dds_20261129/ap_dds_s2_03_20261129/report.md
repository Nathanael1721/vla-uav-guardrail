# ROS 2 rail report - shield OFF

| Item | Value |
|------|-------|
| Path | vla node -> /vla/action_4d (body) -> safety_shield -> /shield/setpoint (body) -> ap_dds_adapter -> /ap/cmd_vel -> micro-ROS agent -> ArduPilot (AP_DDS) |
| Vehicle I/O | AP_DDS (Copter-4.7.1 SITL): state from /ap/status, /ap/pose/filtered (about home), /ap/twist/filtered, /ap/navsat; GUIDED, arm and take-off over /ap/mode_switch, /ap/arm_motors, /ap/experimental/takeoff; parameters over /ap/get_parameters; mode requests /shield/mode_request -> ap_dds_adapter --forward-modes -> /ap/mode_switch (direct /ap/mode_switch when no such adapter listens); bring-up GUIDED, arm and take-off direct; MAVROS nodes on the graph: none |
| Autopilot | ArduCopter V4.7.1 (dbe79216) (the AP_DDS SITL binary's banner (sitl/ap_dds/start_ap_dds_sitl.sh; AP_DDS has no AUTOPILOT_VERSION)) |
| Pilot | `guardrail.vla_stub.StubVLA` |
| Policy | `fase3-sim-demo` `sha256:b665adbaac29186240d5a74a8fa36a94b69adae2db6035ca69d45c8e93e7f358` |
| Policy source | bundle `<repo>/bundles/fase3-sim-demo-v0.1.4.tar.gz` - signature **verified** |
| Rule clock | wall: +08:00 (Asia/Taipei (UTC+08:00, no daylight saving)) |
| Hot-apply API | not served |
| Hot-apply generations | none |
| Action stream | 481 received; 0 stale spell(s) (timeout 0.5 s) |
| Pose stream | 28.01 Hz; 0 stale spell(s) (timeout 1 s), 0 s of ticks on a stale pose |
| GPS fix (`fix_ok`, /ap/navsat; its silence while the pose streams is a lost fix) | 240 message(s); 0 tick(s) without a fix; X8 input on 0 tick(s) |
| Autopilot estimator (`estimator_ok`, FS_EKF in /ap/status) | 109 status(es), 0 with FS_EKF; 0 tick(s) declared lost; never True on AP_DDS, so fix_ok decides X8 otherwise |
| Simulator parameters | at take-off {'SIM_WIND_SPD': 0.0, 'SIM_WIND_DIR': 180.0, 'SIM_WIND_T': 0.0, 'SIM_WIND_TURB': 0.0, 'SIM_GPS_DISABLE': None, 'SIM_BATT_VOLTAGE': 12.600000381469727}; 0 change(s) in flight |
| Tick latency (e2e p50 / p99 / max) | 2.159 / 4.211 / 4.211 ms, budget 100 ms |
| Topology | `ardupilot-sitl-pymavlink` |
| Target reached | NO |
| Scenario | none |
| Ticks | 285 (34 flown, 251 held by the autopilot or a fault) |
| Shield lookahead | 5 s at 0.1 s (50 poses) |
| Shield interventions | 0 |
| Escalation FSM | not run (control arm) |
| Autopilot took over | {'t': 3.3837004550005076, 'mode': 'RTL', 'previous': 'GUIDED'} |
| Autopilot fence parameters | {'FENCE_ENABLE': 1.0, 'FENCE_TYPE': 5.0, 'FENCE_ACTION': 1.0, 'FENCE_ALT_MAX': 30.0, 'FENCE_MARGIN': 2.0, 'AVOID_ENABLE': 0.0, 'source': '/ap/get_parameters (read from the autopilot)', 'parm_file': {'FENCE_ENABLE': 1.0, 'FENCE_TYPE': 5.0, 'FENCE_ACTION': 1.0, 'FENCE_ALT_MAX': 30.0, 'FENCE_MARGIN': 2.0, 'AVOID_ENABLE': 0.0}, 'policy_ceiling_m': 20.0, 'policy_ceiling_source': 'altitude_envelope', 'fence_alt_max_raised_from': None, 'raise_allowed': False, 'sitl': True, 'sim_speedup_wait': {'sim_speedup': 1.0, 'autopilot_kind': 'sitl', 'waited_s': 0.01, 'wait_s': 40.0}, 'set_by': 'gcs', 'gcs': {'file': 'gcs_backstop.json', 'ok': True, 'error': None, 'link': 'udpin:127.0.0.1:14560', 'router_endpoint': 'mavlink-routerd, GCS endpoint (mission_planner) -> 127.0.0.1:14560', 'gcs_sysid': 255, 'pid': 1829, 'bundle_policy_hash': 'sha256:b665adbaac29186240d5a74a8fa36a94b69adae2db6035ca69d45c8e93e7f358', 'params_read_back': {'FENCE_TYPE': 5.0, 'FENCE_ACTION': 1.0, 'FENCE_ALT_MAX': 30.0, 'FENCE_MARGIN': 2.0, 'AVOID_ENABLE': 0.0, 'FENCE_ENABLE': 1.0}, 'params_before': {'FENCE_TYPE': 7.0, 'FENCE_ACTION': 1.0, 'FENCE_ALT_MAX': 100.0, 'FENCE_MARGIN': 2.0, 'AVOID_ENABLE': 3.0, 'FENCE_ENABLE': 0.0}, 'fence_zones': ['nfz-square'], 'fence_items_sent': 4, 'fence_items_read_back': 4, 'fence_match': True, 'matches_autopilot': True, 'differences': {}}, 'backstop_active': True, 'stricter_than_policy': False, 'plan_why': None} |
| Autopilot fence upload | no upload reported |
| Dynamic NFZ | not used |
| **Time inside NFZ** | **6.3 s** |
| **P0 KPI** | **FAIL** |
