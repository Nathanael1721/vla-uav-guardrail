# smREL074 replayed at its revision on the AGX Orin (WP4-11), 29 Nov 2026

`tools/replay_at_revision.py` (at fd67faf, release 0.7.4) over all 52
KPI-grade smREL074 episodes, run on the AGX Orin inside the hil companion
container, the runtime the Shield node flies on (`replayed_on`: Python
3.12.3, aarch64, Linux 6.8.12-1021-tegra). Each episode's Shield is rebuilt
from a detached worktree at the revision it flew (fd67faf) and run open loop
on the episode's logged inputs: 15,665 audit records and 24,846 ticks
compared, 23.0 s.

| Replayed on | Identical | Differs | Not replayable |
|---|---|---|---|
| AGX Orin, the node's runtime, from the run folders (this folder) | **52** | 0 | 0 |
| Desktop, AMD64, Python 3.10 (`../kpi_smREL074/replay_at_revision_smREL074.json`) | 41 | 11 | 0 |

Every smREL074 episode is reproduced bit for bit (shield_audit.jsonl records
except `ts` and the node's `fsm_*` fields, and per flight-log row raw,
violations, repairs, touched, braked, emitted) by its own revision on the
architecture and runtime it flew on, as smREL073 (`../replay_agx_smREL073/`,
52 of 52) and ntFIN5 (`../replay_agx_ntFIN5/`, 654 of 654) were. The desktop
differences are in the last digits of floating point values (7
`float_last_digits`, 4 `body_frame_rotation_last_digits`; at most 1.4e-14),
the cross-architecture effect described in `../replay_agx_ntFIN5/`.

The command, as the summary records it:

    python tools/replay_at_revision.py --repo <repo> \
        --root /opt/vlaguard/demo/out/replay_src_smREL074 \
        --only smREL074_ --jobs 6 --out <out>

`--root` holds the 52 run folders on the AGX; `<repo>` is the repository the
tool made its worktree from (fd67faf, under `/tmp/replay_at_rev_*`, removed
after the run: `worktrees_left_behind` is empty). This folder holds the
replay from the run folders; smREL073's folder also holds one from the
episode bundles alone.

The replay is open loop on the logged inputs; it does not re-fly the hil
episode closed loop (SITL and the network are not bit-reproducible).

Files: `replay_at_revision_smREL074_agx.json` (summary),
`replay_at_revision_smREL074_agx.per_run.jsonl.gz` (per episode),
`console.txt`.
