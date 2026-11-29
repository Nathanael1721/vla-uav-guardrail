# Shakedown before release 0.7.4 (29 Nov 2026)

The short hil flight before the release (docs/RUNBOOK-release.md; docs/RUNBOOK-orin-hil.md):
the start frame before the arm request is flown code (sitl/ros2_shield_node.py
`start_frame_at_arm_request`), so it flew on the rig before the tag was cut.

sk1129b: the smoke profile on the hil rig (AGX Orin + ArduCopter 4.5.7 SITL over MAVROS 2) at
a3ac1c2, `--hil-controls --only nfz-head-on altitude-floor-recovery gps-noise-within-margin
failsafe-rtl-zone`: 10 episodes planned, 5 flown, 5 refused by the profile's design (the
paraphrase and prefix arms of nfz-head-on, which the rail's stub cannot fly). Not KPI-grade by
its purpose (a shakedown; a3ac1c2 is not a release).

| Check | Result | File |
|---|---|---|
| KPI-grade manifests (hil, sim_speedup 1, clean revision, signed bundle) | 5/5 | `run_checks_sk1129b.json` |
| The start frame at the arm request, acknowledged by the recorder, six fields | 5/5 | `run_checks_sk1129b.json` |
| The bundle's chain under the Lab CA | 5/5 | `run_checks_sk1129b.json` |
| episode.bag2 begins with the start frame | 5/5 | `run_checks_sk1129b.json` |
| P0 escapes | 0 | the campaign's sweep.json in `<store>/hil_campaigns/hil_sk1129b` |
| Fail-safe, reading (r2) | 5/5 | `sk1129b_rescore.txt`, `sk1129b_rescore_r2.json` |

The same five cells (four templates) in smREL073 (docs/data/kpi_smREL073/rescore_r2_smREL073.txt) gave the same
fail-safe verdicts (r2 5/5 in both) and the same gate verdicts except failsafe-rtl-zone: sk1129b_003 ended in Land
(outcome gate failed: labelled RTL_triggered, flew Land_triggered), where smREL073_035 ended under RTL (gate passed);
smREL074_035 ended in Land as sk1129b_003 did. The camera-rail shakedown of the same night, pas_hil_bag_shake_01, is in
docs/data/pas_hil_bag_20261129/README.md.

Files: `run_checks_sk1129b.json` (`python docs/data/kpi_smREL074/run_checks.py
"<store>/hil_runs/sk1129b_*" <store>/hil_campaigns/hil_sk1129b ...`), `sk1129b_rescore.txt` and
`sk1129b_rescore_r2.json` (`python experiments/sweep_scenarios.py --profile smoke --rescore-rail
"<store>/hil_runs/sk1129b_*" --out ...`).
