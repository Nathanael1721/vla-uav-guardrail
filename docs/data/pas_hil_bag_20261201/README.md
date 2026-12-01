# The camera rail flown KPI-grade under the stack gate (1 Dec 2026)

The PAS follow of the red car (CityLife, Project AirSim and ArduPilot SITL
4.5.7 on the desktop; AIoT-VLA v10b and the perception node on the AGX Orin,
MAVROS 2 in the hil companion container), flown with `BAG=1` at master 696dc46
on both hosts. This is the first set of camera-rail flights whose
stack_revisions.json names the desktop (ARCH-31): `scripts/run_pas_ardupilot.ps1
-Step sitl` captures the checkout's revision before SITL starts, and
`tools/pas_desktop_revision.py join` adds it to the fetched run, so
`single_sha` reads true and the KPI readers' stack gate
(`guardrail.manifest.stack_grade_reasons`) accepts the runs. The flights of
29 Nov (docs/data/pas_hil_bag_20261129/) stay as they were recorded.

The flight code on the AGX (demo, guardrail, sitl, deploy/orin,
deploy/compose, deploy/topologies, training) is release 0.7.4's: nothing under
those paths changed between v0.7.4 and 696dc46.

## Flights

| run | ticks | ended | KPI-grade | P0 escapes (of P0-violation ticks) | observations published / committed, dropped | obs Hz over the mission (while the VLA was asked) | episode.bag2 begins with the start frame | bag MB | outcome |
|---|---|---|---|---|---|---|---|---|---|
| pas_hil_bag_04 | 2087 | target_lost | yes, single_sha true | 0 of 97 | 1522 / 1522, 0 | 7.28 (12.96) | yes (3357 earlier messages left out) | 253.8 | success |
| pas_hil_bag_05 | 0 | no mission: start gate timed out after 330.1 s | no: no mission flown | none measured | 3 / 3 (warm-up only) | none | no bundle | not measured | fail |
| pas_hil_bag_06 | 4198 | max_s reached (420 s) | yes, single_sha true | 0 of 326 | 4695 / 4695, 0 | 11.18 (13.28) | yes (3005) | 718.9 | fail |
| pas_hil_bag_07 | 971 | target_lost | yes, single_sha true | 0 of 54 | 323 / 323, 0 | 3.30 (11.60) | yes (3004) | 63.8 | fail |

The three missions that flew (04, 06, 07) are KPI-grade with 0 P0 escapes in
477 P0-violation ticks. `outcome` is the follow mission's own verdict (kpi.json
`mission_success`; mission success is a tracked KPI with no hard target). Every
manifest names code_revision 696dc46e2f37, aiotvla:v10b@sha256:35259bd1...,
policy sha256:a04669db..., seed 20261006, sim_speedup 1.0, topology hil.

pas_hil_bag_05 flew no mission and is kept as recorded: only SITL was
restarted before it, so the drone stood where pas_hil_bag_04 had landed
(x 247.4, y 125.2 m; pas_hil_bag_04 started at x 35.2, y -19.7 m), and the
detector saw no candidate for the red car in 1408 inferences
(start_gate.identity_gate). Its flight_log.jsonl has no rows, so it has no
replay bundle, episode bundle or track video.

## Procedure

Per flight: the simulator started fresh and the scene loaded
(`-Step scene -VlaCameras -FrontCaptureIntervalS 0.05`), then a fresh SITL
(`-Step sitl -SkipSim -Orin 10.42.0.3`), then on the AGX

    G1_VERDICT=~/g1_verdict.json BAG=1 FRONT_CAPTURE_INTERVAL_S=0.05 TAG=<run> \
        bash deploy/orin/run_pas_perception.sh --identity \
        --negative-query "a traffic light" --target-estimator

with the AIoT-VLA server on the AGX (port 8791). pas_hil_bag_04 was the first
flight after its scene load; pas_hil_bag_05 is the one exception (no scene
restart). pas_hil_bag_06 and 07 each had a fresh simulator, so every mission
that flew started from the scene's spawn.

Seen on the desktop while setting up pas_hil_bag_06, with no flight running:
with the simulator left running after SITL stopped, its
ArduCopterApi logged "Error while receiving rotor control data" without
pause. A scene reload into that simulator (`-Step scene -SkipSim`) then grew
UnrealEditor to 24 GB, `/Sim/LoadScene` timed out, and the next start was
held by the copy of a 2.5 GB Blocks.log. Restarting the simulator for each
flight avoids both.

## The checks, the three missions

| Check | Where | Result |
|---|---|---|
| The start frame before the arm request, acknowledged by the recorder | metrics.json `manifest_frames` | `at` arm_request, acked, 1 subscriber, 3/3; the end frame published 3/3 |
| The desktop on the stack record | stack_revisions.json, `tools/pas_desktop_revision.py join` | desktop 696dc46e2f37 clean, captured at the SITL step; single_sha true 3/3; `stack_grade_reasons` empty 3/3 |
| Every request's images and record in the bag, bit for bit | `replay_from_bag/` | observation identical 3/3; manifest_in_bag identical 3/3 |
| The signed replay bundle holds the bag, and the bag matches the run | `verify_*.txt` | signature verified; observations identical 1522 of 1522, 4695 of 4695, 323 of 323, 0 missing, 0 altered, 0 extra; manifest frames 12 fields equal |
| The six-name episode bundle | `bundle.txt` | kpi_grade true under the stack gate, episode.bag2/ begins with the start frame, 3/3 |
| The export reads `observation.image` from the bag | `export.txt`, `export/episodes.*` | on 1292 of 2087, 3523 of 4198 and 385 of 971 steps; steps.jsonl / steps.parquet (7256 rows) kept in `<store>` |

## The loop's timing with the recorder running

| run | ticks over 100 ms | tick max ms | camera to setpoint p50 / p99 ms | ArduPilot real-time factor |
|---|---|---|---|---|
| pas_hil_bag_04 | 0 of 2087 | 78.87 | 134.1 / 246.8 | 0.967 |
| pas_hil_bag_06 | 1 of 4198 | 105.92 | 131.2 / 223.2 | 0.962 |
| pas_hil_bag_07 | 0 of 971 | 85.91 | 150.2 / 262.1 | 0.964 |

One of 7256 ticks ran over 100 ms (pas_hil_bag_06, 105.92 ms). The
monitor-tick KPI of record is the KPI rail's (docs/data/kpi_ntFIN5/). Camera to
setpoint is measured from the frame's arrival at the node to the setpoint's
publication and includes the VLA's inference.

## Files

| File | What |
|---|---|
| `replay_from_bag/*.json`, `replay_from_bag.txt` | `python tools/replay_from_bag.py <store>/jetson_runs/pas_hil_bag_0{4,6,7} --out .../replay_from_bag` |
| `verify_pas_hil_bag_0{4,6,7}.txt` | `python -m guardrail.replay verify <store>/jetson_runs/<run>/<run>.replay.tar.gz --require-signature --from-bag` |
| `bundle.txt` | `python tools/pas_episode_bundle.py <store>/jetson_runs/pas_hil_bag_0{4,6,7} --out <store>/pas_bundles` |
| `export/episodes.jsonl`, `export/episodes.parquet`, `export.txt` | `python tools/export_episodes.py <store>/jetson_runs/pas_hil_bag_0{4,6,7} --out .../export --format both` (one row per mission) |

The run folders (bag/, the signed replay bundle, vla_frames/, the track video
`<run>_track.mp4` from tools/render_track_video.py) are in
`<store>/jetson_runs/pas_hil_bag_0{4,5,6,7}` and on the AGX under
`~/vla-drone/demo/out/`.
