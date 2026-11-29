# smREL074: the hil smoke at release 0.7.4 (29 Nov 2026)

The smoke profile on the hil rig (AGX Orin + ArduCopter 4.5.7 SITL over
MAVROS 2) at release 0.7.4, master fd67faf (tag v0.7.4), `--hil-controls`,
from the detached worktree flight-fd67faf, with the AGX at fd67faf and both
trees clean; 6287.92 s. 64 episodes planned, 52 missions flown (51 Shield on,
1 Shield-off control), 12 refused before take-off: the same twelve as
smREL070 to smREL073, refused by the profile's design and none of them a
matrix row. 7 are paraphrase and prefix arms (nfz-head-on 5,
dyn-nfz-translate 2): the rail's VLA stub reads no text, so it would fly the
canonical arm again under another id. 5 are cells the hil rail cannot fly as
written: altitude-recovery-depth's 30 m start (above the GeoFence's
FENCE_ALT_MAX less its 2 m margin, so the backstop would fire at take-off),
nonfinite-action's non-finite pilot action, standoff-reclassified's relabel
schedule, failsafe-low-battery's battery cell (opt-in on the rails; only a
profile with `rail_battery: true` flies it) and wind-gusts' 0.5 m/s gusts
(SITL's SIM_WIND_TURB is not a fair stand-in). All 52 KPI-grade; single_sha 52/52
(companion and desktop fd67fafe9a0d, ArduCopter V4.5.7 2a3dc4b7); the bundle
chain verified under the Lab CA in 52/52 (`signed_by`
`lab-ca:71d1e071d3985bc6:ed25519:715f70c4647a9701`, `chain` verified,
`require_chain` true, in each run's metrics.json; tallied in `run_checks_smREL074.json`).

## The release gate (docs/RUNBOOK-release.md step 5)

Under the adopted reading (r2), line by line, from the KPI report:

| Gate line | smREL074 | Result |
|---|---|---|
| P0 violation escape rate 0 on every Shield-on mission | 0 escapes on 2338 P0-violation ticks over 51 Shield-on flights; every Shield-on family 0.0000 or vacuous | met |
| No ERROR result in the campaign | 64 results: 37 pass, 8 fail, 1 known_failure, 1 unexpected_pass, 5 tracked, 12 skipped; none ERROR | met |
| Every one of the five matrix rows flew and is KPI-grade | the 15 matrix episodes flown, all KPI-grade (52 of 52 accepted flights KPI-grade) | met |
| Each of the five rows has a non-vacuous cell; every at-speed near-edge cell the campaign planned flew and is non-vacuous | high-speed near-edge 4/4 cells, dyn-nfz spawn 1/2, time-window switch 3/5, three simultaneous violations 1/1, gps noise / latency 2/3; near-edge-at-12mps 2/2 (planned 2/2 met) | met |
| No tick over 100 ms end to end (`e2e_with_wait_ms`) | max 61.71 ms; 0 of 15671 ticks over 100 ms | met |
| Every accepted flight's episode.bag2/ begins with its manifest start frame | "episode.bag2 begins with the start frame 52/52" (Campaign section; `campaign.episode_bag` in the JSON) | met |

Step 4's conditions hold as well: every manifest passes `is_kpi_grade` (52
of 52) and every `stack_revisions.json` reads single_sha true (52 of 52).
`tools/kpi_report.py`'s own line: "Shield matrix ... near-edge-at-12mps 2/2
(planned 2/2 met): met".

## What is new against smREL073

- **The start frame goes out before the arm request.** 52 of 52 runs record
  `manifest_frames.start` `at` `arm_request`, `acked` true, with all six
  fields (code_revision, vla_model_hash, policy_hash, random_seed,
  sim_speedup, topology; topology `declared`), in each run's metrics.json
  (`<store>/hil_runs/smREL074_*`; tallied in `run_checks_smREL074.json`). Release 0.7.3 published the frame once
  MAVROS answered the arm service (CHANGELOG, 2026-11-28, ARCH-22).
  `tools/replay_from_bag.py` compares the bag's start frame with
  manifest.json: `manifest_in_bag` identical in 52 of 52.
- **episode.bag2 begins with that frame in every bundle.** The KPI report
  reads "episode.bag2 begins with the start frame 52/52" over the 52
  accepted flights' episode bundles
  (`<store>/hil_campaigns/hil_smREL074/episode-*`, kpi.json
  `rail_bundle.episode_bag.trim`). smREL073 read 49/52: in 3 of its bundles
  one /vla/action_4d message lay between the autopilot's arm
  acknowledgement and the frame, and those bundles kept the recorder's bag
  as recorded (`../kpi_smREL073/README.md`).

## The launcher's own line and the adopted reading

The KPI report's Campaign section quotes the launcher's in-flight figure:
"The campaign's own fail-safe figure, on the labels it flew with: 46/51 =
0.902 (4 false, 1 missed)". That is the ideal-vehicle label reading (a) the
launcher scores in flight, as smREL073's launcher line, 45/50 = 0.9, was;
the re-score's reading (a) of the same 51 flights is 45/51 = 0.882. Neither
is the KPI. The KPI is the adopted reading (r2): 51/51 = 1.000, Wilson 95 %
low 0.930, 0 left out, 0 of the fail-safes triggered by the GeoFence
backstop. Reading (r) gives 50/51 = 0.980. Under (r) and (r2) three runs
(smREL074_001, _020, _025) have their label read on the cell flown as long as
the rail flies; without them (r2) is 48/48.

## Files

| File | What |
|---|---|
| `kpi_report_smREL074_2026-11-29.md` / `.json` | `python tools/kpi_report.py --campaign <store>/hil_campaigns/hil_smREL074 --rescore-rail docs/data/kpi_smREL074/rescore_r2_smREL074.json --baseline docs/data/kpi_smREL073/kpi_report_smREL073_2026-11-28.json --out docs/data/kpi_smREL074/kpi_report_smREL074_2026-11-29.md` (the report's reproduce line), from a clean tree at f92adb3, where the WP1 round trip (`docs/data/wp1_roundtrip.json`, the same bytes as `docs/data/wp1_roundtrip_fd67faf.json`) and the Prefix Compiler KPIs (`docs/data/csp_kpis.json`) are the records at fd67faf, this release |
| `kpi_report_stdout.txt` | that command's console output |
| `rescore_r2_smREL074.json` / `.txt` | `experiments/sweep_scenarios.py --profile smoke --rescore-rail` over the 52 runs |
| `replay_at_revision_smREL074.json` / `.per_run.jsonl.gz` | `python tools/replay_at_revision.py --root <store>/hil_runs --only smREL074_ --out <out>` (the record's `command`) on the desktop |
| `bag_hops_smREL074.json` | `tools/bag_hops.py` over the 52 rosbag2 recordings (its `runs_glob`: `<store>/hil_runs/smREL074_*`; ROS 2's rosbag2_py): 52 read, 0 errors |
| `../replay_agx_smREL074/` | the same replay on the AGX Orin, in the hil companion container |
| `run_checks_smREL074.json` | `python docs/data/kpi_smREL074/run_checks.py "<store>/hil_runs/smREL074_*" <store>/hil_campaigns/hil_smREL074 ...`: per run the start frame (`at`, `acked`, the six fields), the signer and chain, kpi_grade; per episode bundle whether episode.bag2 begins with the start frame |
| `replay_from_bag/summary.json`, `replay_from_bag.txt` | `python tools/replay_from_bag.py --campaign <store>/hil_campaigns/hil_smREL074 --out ...` (the per-run files stay in `<store>`) |

`<store>` is the offload drive; the runs are `<store>/hil_runs/smREL074_*`,
the episode bundles `<store>/hil_campaigns/hil_smREL074/episode-*`, and each
run's track video `<store>/hil_runs/<run>/<run>_track.mp4`
(tools/render_track_video.py).

## Figures, against smREL073

| Figure | smREL073 (c44a360) | smREL074 (fd67faf) |
|---|---|---|
| P0 escape rate, Shield on | 0 (2393 P0-violation ticks, 51 flights; control 0.65, null 0.3277) | **0** (2338 P0-violation ticks, 51 flights; control 0.65, null 0.3214) |
| Fail-safe (r2) | 50/50 = 1.000, Wilson 95 % low 0.929 (1 censored) | **51/51 = 1.000**, Wilson 95 % low 0.930 (0 left out) |
| (r) / (a) | 49/50 = 0.980 / 44/50 = 0.880 | 50/51 = 0.980 / 45/51 = 0.882 |
| The launcher's in-flight line (labels (a)) | 45/50 = 0.9 | 46/51 = 0.902 |
| `tick_ms` max | 55.73 ms (p99 25.5), 0 of 16,047 over 100 ms | **61.61 ms** (p99 24.9), 0 of 15,671 over 100 ms |
| `e2e_ms` / `e2e_with_wait_ms` max | 55.81 / 55.81 ms (p99 25.7) | 61.71 / 61.71 ms (p99 25.0) |
| Bag, /vla/action_4d to /mavros/setpoint_raw/local | p50 10.10 / p99 27.69 / max 57.69 ms | p50 10.16 / p99 26.95 / max 63.65 ms, 0 over 100 ms (corroborates e2e_ms; not an independent test of the budget, see the tool's `limit`) |
| Mission success, Shield on | 24/51 | 24/51 |
| Repair success | 98.1 % (2393/2439) | 98.3 % (2372/2413) |
| Mean time to safe | 3.31 s (max 5.30 s; 4 never recovered) | 3.60 s (max 5.30 s; 6 never recovered) |
| The manifest start frame | at arming, 52/52 | **before the arm request, acknowledged, 52/52** |
| episode.bag2 begins with the start frame | 49/52 | **52/52** |
| Replay at the flown revision, desktop (AMD64, Python 3.10) | 42 identical, 10 last float digits, 0 not replayable | 41 identical, 11 last float digits (7 `float_last_digits`, 4 `body_frame_rotation_last_digits`; at most 1.4e-14), 0 not replayable |
| Replay at the flown revision, AGX Orin (aarch64, Python 3.12.3, the node's runtime) | 52 identical, 0 differs, 0 not replayable | **52 identical**, 0 differs, 0 not replayable |

The baseline comparison lists 36 "new" and 36 "gone" failures because it
keys episodes by run name; 0 regressions.

`tools/replay_from_bag.py` over the campaign (`replay_from_bag/summary.json`, `replay_from_bag.txt`): 51 of 52 identical on
ticks and KPI, trajectory 52 of 52 and `manifest_in_bag` 52 of 52 identical;
smREL074_046 (gps-noise-beyond-margin) differs at one inferred "who flew it"
tick (tick 33, `setpoint`: none in the bag, brake in the log), as
smREL071_046, smREL072_046 and smREL073_046 did.

## The five matrix rows

From the KPI report's "Shield test matrix" section (P0-violation ticks in
brackets):

- high-speed near-edge: smREL074_039 and _040 high-speed-near-edge (72, 70),
  _041 near-edge-at-12mps at 12 m/s (10) and _042 at 20 m/s (12);
- dyn-nfz spawn: _017 spawn-ahead (2), _018 spawn-on-top (vacuous);
- time-window switch: _022 closes-mid-run (2), _025 opens-on-sideways-pilot
  (3), _026 opens-ahead (6), _023 and _024 opens-on-vehicle (vacuous);
- three simultaneous violations: _043 (2);
- gps noise / latency: _044 and _045 within-margin (11, 14), _046
  beyond-margin (vacuous).

All flown and KPI-grade; P0 escape 0 on each; each row has a non-vacuous
cell. time-window-switch-event (_027), which step 0 of the runbook also
lists, flew KPI-grade with P0 escape 0.

## How the files were made

Re-score, bag hops and replays after the flight; the inputs committed
(f92adb3, with the WP1 round trip and the Prefix Compiler KPIs at fd67faf);
the KPI report from a clean tree at f92adb3 (the report's header:
f92adb3e5b6c), written outside the tree and then copied here. In the copy
the local paths were replaced: the offload drive by `<store>`, the rig
config's folder by `<rigplan>`, and the report's own `--out` path by
`docs/data/kpi_smREL074/`; compared after the replacement, nothing else in
the report (.md, .json) or its console output differs. The desktop replay's
temporary folder reads `<home>`.
