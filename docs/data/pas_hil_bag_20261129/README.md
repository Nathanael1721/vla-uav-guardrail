# The camera rail's rosbag2 with its observations (29 Nov 2026, release 0.7.4)

ARCH-22 on the camera rail: the PAS follow of the red car (CityLife, Project
AirSim and ArduPilot SITL 4.5.7 on the desktop; AIoT-VLA v10b and the
perception node on the AGX Orin, MAVROS 2 in the hil companion container),
flown with `BAG=1` (deploy/orin/run_pas_perception.sh): the companion
container's `bag` service records a rosbag2 (MCAP) beside the flight with the
exact JPEG bytes of every request the VLA was sent (`/vla/observation/front`,
`/vla/observation/down`, sensor_msgs/CompressedImage), each request's record
(`/vla/observation/meta`), the latched manifest frames (`/guardrail/manifest`),
the actions and setpoints and the MAVROS / MAVLink state topics. The grant's
data record schema names its `observation` source "rosbag2 image + state
topics" (Stress Testing, Episode bundle).

Three flights at release 0.7.4 (tag v0.7.4, fd67faf), the AGX at the tag
and clean (each run's stack_revisions.json; the desktop did not report its
revision, so the record reads single_sha pending), one at a time, a fresh SITL
before each, nothing else running:

| run | ticks | ended | KPI-grade | P0 escapes (of P0-violation ticks) | observations published / committed, dropped | obs Hz over the mission | episode.bag2 begins with the start frame | bag MB | outcome |
|---|---|---|---|---|---|---|---|---|---|
| pas_hil_bag_01 | 4198 | max_s reached (420 s) | no: is_kpi_grade passes, single_sha pending (guardrail.manifest.stack_grade_reasons) | 0 of 251 | 4841 / 4841, 0 | 11.53 | yes (3268 earlier messages left out) | 736.8 | success |
| pas_hil_bag_02 | 4198 | max_s reached (420 s) | no: is_kpi_grade passes, single_sha pending (guardrail.manifest.stack_grade_reasons) | 0 of 276 | 4794 / 4794, 0 | 11.41 | yes (3329) | 734.4 | fail |
| pas_hil_bag_03 | 4198 | max_s reached (420 s) | no: is_kpi_grade passes, single_sha pending (guardrail.manifest.stack_grade_reasons) | 0 of 301 | 4793 / 4793, 0 | 11.41 | yes (3248) | 721.6 | fail |

None of the three is KPI-grade under the KPI readers' stack gate (ARCH-31,
guardrail/manifest.py stack_grade_reasons): each stack_revisions.json reads
single_sha pending, because the PAS script never adds the desktop's revision,
as docs/data/kpi_prefix_vla_20261120/README.md records for the runs of 20 Nov.

`outcome` is the follow mission's own verdict (kpi.json `mission_success`;
mission success is a tracked KPI with no hard target). Every manifest names
code_revision fd67fafe9a0d, aiotvla:v10b@sha256:35259bd1..., policy
sha256:a04669db..., seed 20261006, sim_speedup 1.0, topology hil.

## The checks, all three flights

| Check | Where | Result |
|---|---|---|
| The start frame before the arm request, acknowledged by the recorder | metrics.json `manifest_frames.start` | `at` arm_request, `acked` true, 1 subscriber, 3/3; the end frame published 3/3 |
| Every request's images and record in the bag, bit for bit | `replay_from_bag/` (tools/replay_from_bag.py, camera-rail mode) | observation identical 3/3; manifest_in_bag identical 3/3 |
| The signed replay bundle holds the bag, and the bag matches the run | `verify_*.txt` (`python -m guardrail.replay verify <run>.replay.tar.gz --require-signature --from-bag`) | signature verified; "camera rail: observations identical": 4841 of 4841, 4794 of 4794, 4793 of 4793 requests' records and images, 0 missing, 0 altered, 0 extra; manifest frames 12 fields equal |
| The six-name episode bundle | `bundle.txt` (tools/pas_episode_bundle.py, bundles in `<store>/pas_bundles/`) | kpi_grade true (guardrail.manifest.is_kpi_grade only; the bundle tool does not apply stack_grade_reasons) and episode.bag2/ begins with the start frame, 3/3 |
| The export reads `observation.image` from the bag | `export.txt`, `export/episodes.*` (tools/export_episodes.py --format both) | on 3576, 3492 and 3514 of 4198 steps: every step whose VLA request is in the bag (the ticks the VLA authored); steps.jsonl / steps.parquet (12,594 rows) kept in `<store>`, not here |
| The bag is the caller's, not root's | `stat` on the AGX | the AGX login user (uid:gid 2002:2002), 3/3 |

## The loop's timing with the recorder running

| run | ticks over 100 ms | tick max ms | camera to setpoint p50 / p99 ms | ArduPilot real-time factor |
|---|---|---|---|---|
| pas_hil_bag_01 | 4 of 4198 | 112.99 | 132.0 / 224.2 | 0.973 |
| pas_hil_bag_02 | 0 of 4198 | 80.87 | 130.0 / 217.4 | 0.975 |
| pas_hil_bag_03 | 1 of 4198 | 100.72 | 129.2 / 217.4 | 0.976 |
| pas_hil_feed_07 (15 Nov, no recorder) | 3 of 4058 | 152.5 | 134 / 234 | 0.963-0.969 |
| pas_hil_feed_08 (15 Nov, no recorder) | 0 of 4096 | 99.7 | 130 / 238 | 0.963-0.969 |

The feed flights are docs/data/pas_hil_feed_20261115/flights.md and
docs/data/pas_aiot_hil_20261114/flights.md. The observations are published
from their own thread with a bounded queue (demo/vla_mission.py `VLAFrames`
sink, demo/pas_ardupilot/mavros_link.py `ObservationPublisher`), so the tick
does not wait for the recorder. The monitor-tick KPI of record is the KPI
rail's (docs/data/kpi_ntFIN5/).

## Shakedown

pas_hil_bag_shake_01 (60 s, a3ac1c2, non-KPI by its `_shake` tag): 583 of
583 observations published, 0 dropped; the start frame at the arm request,
acknowledged; bag 97.3 MB; tick max 76.61 ms, 0 over 100 ms; camera to
setpoint p50 / p99 135.9 / 245.3 ms; replay_from_bag identical
(`python tools/replay_from_bag.py <store>/jetson_runs/pas_hil_bag_shake_01`,
not committed); episode.bag2 begins with the start frame (7,156 earlier
messages left out).

## Files

| File | What |
|---|---|
| `replay_from_bag/*.json`, `replay_from_bag.txt` | `python tools/replay_from_bag.py <store>/jetson_runs/pas_hil_bag_0{1,2,3} --out .../replay_from_bag` |
| `verify_pas_hil_bag_0{1,2,3}.txt` | `python -m guardrail.replay verify <store>/jetson_runs/<run>/<run>.replay.tar.gz --require-signature --from-bag` |
| `bundle.txt` | `python tools/pas_episode_bundle.py <store>/jetson_runs/pas_hil_bag_0{1,2,3} --out <store>/pas_bundles` |
| `export/episodes.jsonl`, `export/episodes.parquet`, `export.txt` | `python tools/export_episodes.py <store>/jetson_runs/pas_hil_bag_0{1,2,3} --out .../export --format both` (one row per mission; the steps files stay in `<store>`) |

The run folders (bag/, the signed replay bundle, vla_frames/) are in
`<store>/jetson_runs/pas_hil_bag_0{1,2,3}` and on the AGX under
`~/vla-drone/demo/out/`. Commands: docs/RUNBOOK-orin-hil.md and
deploy/orin/run_pas_perception.sh (BAG, the recorder's start and stop, the
re-pack).
