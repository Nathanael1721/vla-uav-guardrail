# ntFIN5: the KPI-grade nightly at release 0.7.0 (23-24 Nov 2026)

The nightly profile on the hil rig (AGX Orin + ArduCopter 4.5.7 SITL over
MAVROS 2) at release 0.7.0, master 21c2771: 59e19a5 (ntFIN4) plus the changes
of CHANGELOG "2026-11-23 (code)", among them the hot-apply tick fix (7e6aae2,
review fixes a0eb767) that answers ntFIN4's one tick over 100 ms.
`--hil-controls`, from the detached worktree flight-21c2771, launched 23 Nov
20:12 after its gate, the smoke smREL070 (`docs/data/kpi_smREL070/`);
77,356.0 s (21.5 h). 744 episodes planned, 654 missions flown (651 Shield on,
3 Shield-off controls), 90 refused before take-off (as in ntFIN4: paraphrase
and prefix arms the stub pilot cannot read, and the stressors the hil rail
cannot realise).

All 654 KPI-grade; single_sha 654/654 (companion and desktop 21c277170001,
ArduCopter V4.5.7 2a3dc4b7).

## Files

| File | What |
|---|---|
| `kpi_report_ntFIN5_2026-11-24.md` / `.json` | `tools/kpi_report.py --campaign demo/out/hil_ntFIN5 --rescore-rail docs/data/kpi_ntFIN5/rescore_r2_ntFIN5.json --baseline docs/data/kpi_ntFIN4/kpi_report_ntFIN4_2026-11-23.json`, made from a clean tree at b171c57 |
| `kpi_report_stdout.txt` | that command's console output |
| `kpi_report_ntFIN5_2026-11-27_wp1_21c2771.md` / `.json`, `kpi_report_stdout_2026-11-27_wp1_21c2771.txt` | the same command with `--out docs/data/kpi_ntFIN5/kpi_report_ntFIN5_2026-11-27_wp1_21c2771`, from a clean tree at d75ddc9, where `docs/data/wp1_roundtrip.json` is the 21c2771 record (below, "Re-rendered 27 Nov") |
| `kpi_report_ntFIN5_2026-11-28_offline_c44a360.md` / `.json`, `kpi_report_stdout_ntFIN5_2026-11-28_offline_c44a360.txt` | the same command with `--out docs/data/kpi_ntFIN5/kpi_report_ntFIN5_2026-11-28_offline_c44a360.md`, from a clean tree at f9cab68, where the WP1 round trip and the Prefix Compiler KPIs are the records at c44a360, release 0.7.3 (below, "Re-rendered 28 Nov"): the previous render |
| `kpi_report_ntFIN5_2026-11-29_offline_fd67faf.md` / `.json`, `kpi_report_stdout_ntFIN5_2026-11-29_offline_fd67faf.txt` | the same command with `--out docs/data/kpi_ntFIN5/kpi_report_ntFIN5_2026-11-29_offline_fd67faf.md`, from a clean tree at f92adb3, where the WP1 round trip and the Prefix Compiler KPIs are the records at fd67faf, release 0.7.4, the delivered release (below, "Re-rendered 29 Nov"): **the KPI report of record** |
| `rescore_r2_ntFIN5.json` / `.txt` | `experiments/sweep_scenarios.py --profile nightly --rescore-rail` over the 654 runs |
| `replay_at_revision_ntFIN5.json` / `.per_run.jsonl.gz` | `tools/replay_at_revision.py --root demo/out/hil_smoke --only ntFIN5_` |

## Figures, against ntFIN4

| Figure | ntFIN4 (59e19a5) | ntFIN5 (21c2771) |
|---|---|---|
| KPI-grade missions | 653 (650 Shield on, 3 controls) | **654** (651 Shield on, 3 controls) |
| P0 violation escape rate, Shield on | 0 on 17,078 P0-violation ticks | **0** on 17,194 P0-violation ticks |
| Shield-off control / passthrough null | 0.6500 / 0.1935 | 0.6500 / 0.1938 |
| Fail-safe trigger correctness, (r2) adopted | 648/648 = 1.000, Wilson 95 % low 0.994 | **649/649 = 1.000, Wilson 95 % low 0.994** |
| Same, as before the GeoFence backstop rule | 630/630 | 631/631 |
| Same, backstop runs counted as not triggered | 630/648 = 0.972 | 631/649 = 0.972 |
| (r) / (a) | 636/648 = 0.981 / 573/648 = 0.884 | 637/649 = 0.982 / 574/649 = 0.884 |
| Triggered by the GeoFence backstop | 18 (all expected, all correct) | 18 |
| Left out of (r2) | 2 (censored in Loiter) | 2 (censored in Loiter: ntFIN5_373, ntFIN5_374 corridor-swap-shifted) |
| `tick_ms` (hil) | p99 28.4 / max 105.50 ms, 1 of 183,909 over 100 ms | p99 28.3 / **max 62.08 ms, 0 of 183,961 over 100 ms** |
| `e2e_ms` (hil) | p99 28.5 / max 105.60 ms, 1 over | p99 28.4 / max 62.18 ms, 0 over |
| `e2e_with_wait_ms` (hil, the wait behind post-setpoint work counted) | - | p99 28.4 / max 62.18 ms, 0 over |
| Mission success, Shield on | 287/650 | 288/651 |
| Repair success | 98.1 % (27,097/27,615) | 98.2 % (27,206/27,716) |
| Mean time to safe | 3.39 s (max 9.70 s; 95 never recovered) | 3.49 s (max 9.90 s; 94 never recovered) |
| Repairs per Shield-on mission | 50.2 | 50.2 |
| single_sha | 653/653 | 654/654 |

Verdicts: P0 escape rate 0 (meets); fail-safe trigger correctness 1.000
(meets 99 % as the point estimate and at 95 % confidence); the monitor tick
budget of 100 ms end to end is met on every tick, with the wait behind the
deferred post-setpoint work counted (`e2e_with_wait_ms`, an upper bound).

The report's "against the baseline" section matches episodes by run name, so
it lists every run as new or gone; its per-family table is the comparison.

## Re-rendered 27 Nov: the WP1 round trip at the release's own revision

The report of 24 Nov printed the WP1 round trip of 6 Nov (4edd5d1, 32
policies), because `tools/kpi_report.py` reads `docs/data/wp1_roundtrip.json`
and that file still held the 6 Nov run. Since d75ddc9 it holds the run at
21c2771 (25 Nov, 33 policies; the 6 Nov one is
`docs/data/wp1_roundtrip_4edd5d1.json`), and the report was made again from
the same inputs. The 24 Nov files are kept as they were.

What changed, `kpi_report_ntFIN5_2026-11-24` against
`kpi_report_ntFIN5_2026-11-27_wp1_21c2771` (md and JSON compared):

- The WP1 section (md lines 1777-1796): generated 2026-11-25T13:08:08Z at
  `21c277170001`, was 2026-11-06T14:25:21Z at `4edd5d137573`. Round trip,
  tamper refusal, grant-form round trip, both hashes recorded and verified,
  forged reference hash refused: 33/33 (were 32/32); their nulls 0/33;
  `reference_hash_representable` 0/33 (was 0/32); negative corpus 39/39 and
  the reference figures (3/3, 1/1) unchanged; cold start p95 483 ms (was
  581 ms), whole process p95 594 ms (was 692 ms), with the certified
  signer's chain check.
- The tick-budget table has one more stored profile,
  `deploy/evidence/hil/shield_tick_profile_20261125.json` (committed in
  f2217d7, after b171c57), read by the default glob.
- The header: date 2026-11-27, revision d75ddc95e4ad, the new `--out`.
- Nothing else: the episodes, the KPI summary, the per-family tables, the
  baseline comparison and the WP2 section are the same values. The WP2
  section still reads `docs/data/csp_kpis.json` of 2026-11-06 (52ac56c, 32
  policies); it is not at 21c2771 and was not regenerated here.

The campaign was read from the lab checkout's `demo/out/hil_ntFIN5` (the
report was rendered in a worktree); the local prefix was then removed from
the stored paths, as "How the files were made" below describes, so they
read as in the 24 Nov files.

## Re-rendered 28 Nov: the policy-artefact KPIs at release 0.7.3

The policy-artefact KPIs (DSL acceptance and load round trip, WP1; P0
coverage and token budget, WP2) are measured by the offline tools at the
delivered revision. On 28 Nov `docs/data/wp1_roundtrip.json` (a copy of
`docs/data/wp1_roundtrip_c44a360.json`) and `docs/data/csp_kpis.json` were
regenerated at c44a360 (release 0.7.3), and the report was made again from
the same flight inputs. The 24 and 27 Nov files are kept as they were.

What changed, `kpi_report_ntFIN5_2026-11-27_wp1_21c2771` against
`kpi_report_ntFIN5_2026-11-28_offline_c44a360` (md compared):

- The WP1 section: generated 2026-11-28T00:52:53Z at `c44a360618e1`; every
  ratio as before (33/33, 39/39, 3/3, 1/1, 0/33 representable); cold start
  p95 477 ms (was 483 ms), whole process p95 601 ms (was 594 ms), with the
  certified signer's chain check.
- The WP2 section: generated 2026-11-28 at `c44a360618e1`, 33 policies (was
  32 at 52ac56c): P0 coverage 124/124 at every budget from 256 down to 144
  tokens, the naive cut 122/124 at 144; largest CSP 149 tokens.
- The tick-budget table has one more stored profile,
  `deploy/evidence/hil/shield_tick_profile_20261128.json` (the AGX Orin at
  c44a360: `_check` p99 1.05 ms, filter p99 27.98 ms).
- A section the 0.7.3 report adds: the Shield test matrix over the 651
  KPI-grade Shield-on episodes. Every row has a non-vacuous cell (high-speed
  near-edge 30/30 cells, dyn-nfz spawn 36/42, time-window switch 7/13, three
  simultaneous violations 18/18, gps noise / latency 16/20), and the 12
  planned near-edge-at-12mps cells all flew non-vacuous: gate met.
- The header: date 2026-11-28, revision f9cab68c5ad2, the new `--out`; the
  stack-revisions note now says the gate of 27 Nov.
- Nothing else: the episodes, the KPI summary, the per-family tables and the
  baseline comparison are the same values.

## Re-rendered 29 Nov: the policy-artefact KPIs at release 0.7.4

On 29 Nov `docs/data/wp1_roundtrip.json` (the same bytes as
`docs/data/wp1_roundtrip_fd67faf.json`) and `docs/data/csp_kpis.json` were
regenerated at fd67faf (release 0.7.4, the delivered release), and the
report was made again from the same flight inputs, from a clean tree at
f92adb3. This render, `kpi_report_ntFIN5_2026-11-29_offline_fd67faf`, is the
KPI report of record from now on; the 24, 27 and 28 Nov files are kept as
they were. Its KPI figures are unchanged: 654 KPI-grade, single_sha 654/654,
P0 escape 0 (0 escapes on 17,194 P0-violation ticks, 651 Shield-on flights),
fail-safe (r2) 649/649 = 1.000 (Wilson 95 % low 0.994), `tick_ms` max
62.08 ms, 0 of 183,961 ticks over 100 ms.

What changed, `kpi_report_ntFIN5_2026-11-28_offline_c44a360` against
`kpi_report_ntFIN5_2026-11-29_offline_fd67faf` (md and JSON compared):

- The WP1 section: generated 2026-11-28T22:49:36Z at `fd67fafe9a0d`; every
  ratio as before (33/33, 39/39, 3/3, 1/1, 0/33 representable); cold start
  p95 466 ms (was 477 ms), whole process p95 575 ms (was 601 ms), with the
  certified signer's chain check.
- The WP2 section: generated 2026-11-29 at `fd67fafe9a0d`, with the same
  figures: P0 coverage 124/124 over 33 policies at every budget from 256
  down to 144 tokens, the naive cut 122/124 at 144; largest CSP 149 tokens.
- The tick-budget table has one more stored profile,
  `deploy/evidence/hil/shield_tick_profile_20261129.json` (the AGX Orin at
  fd67faf: `_check` p99 1.04 ms, filter p99 27.80 ms).
- A line the 0.7.4 report adds to the Campaign section (`campaign.episode_bag`
  in the JSON): "episode.bag2 begins with the start frame 0/654", with each
  of the 654 bundles listed as "not trimmed: no trim record (a bundle
  written before 2026-11-28)". ntFIN5's episode bundles were written by
  release 0.7.0 on 23-24 Nov, before the trim existed: episode.bag2/ is
  trimmed to begin with the manifest start frame (guardrail/episode_bag.py)
  from release 0.7.3, whose smoke read 49/52, and every bundle of release
  0.7.4's smoke begins with it (smREL074, 52/52, `docs/data/kpi_smREL074/`).
  The line describes the bundles' bag folders; no KPI figure is read from
  it.
- The header: date 2026-11-29, revision f92adb3e5b6c, the new `--out`; the
  quoted command names the campaign `demo/out/hil_ntFIN5` without the
  quotes the 28 Nov header has.
- Nothing else: the episodes, the KPI summary, the per-family tables, the
  Shield test matrix and the baseline comparison are the same values.

The campaign command quoted in the report names the rig config
`<scratchpad>/hil_rig.json`, written after generation as in the 28 Nov
files.

## Replay at the flown revision

654 runs: 352 identical, 301 last float digits (109 plain, 192 through the
body-frame rotation; at most 3.7e-14), 0 not replayable, 1 differs in a
repair's pass count (`ntFIN5_306_dyn-nfz-rotate-spin`: a GeofenceSlide
convergence test on the last float digit, the same emitted action to
6.9e-14; as ntFIN4_304 and ntFIN3_306).

## How the files were made

The re-score and the replay ran in the lab checkout after the campaign; the
KPI report was made from a clean tree at b171c57 after the inputs were
committed. Local absolute paths in stored records are repo-relative, and the
scratchpad is written `<scratchpad>`.
