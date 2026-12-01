"""The camera rail's episode bundles under the grant's six names (ARCH-22, 2026-11-28).

    python tools/pas_episode_bundle.py <store>/jetson_runs/pas_hil_bag_01 --out <store>/pas_bundles
    python tools/pas_episode_bundle.py RUN [RUN ...] --out DIR [--bundles-dir bundles] [--force]

WHY THIS EXISTS

The grant (Stress Testing, "Episode bundle") names six files per episode:
manifest.json, policy_bundle.tar.gz, episode.bag2/ ("rosbag2 capture:
sensors, actions, MAVLink, mode changes"), shield_audit.jsonl,
harness_events.jsonl and kpi.json. The ROS 2 rail's campaigns write them
(experiments/sweep_scenarios.py write_rail_episode_bundle, from a scenario
spec); the camera rail - the perception node on the AGX Orin, Project
AirSim and ArduPilot SITL on the desktop (deploy/orin/run_pas_perception.sh)
- has no scenario spec and wrote none. Since 2026-11-28 that rail records a
rosbag2 with the VLA's observations (BAG=1: the record role of
deploy/docker/entrypoint.sh, --bag-observations on). This writes its bundle
with the same spec-free core (guardrail.harness_service.
write_run_episode_bundle):

  manifest.json         the run's own, byte for byte; kpi_grade by
                        guardrail.manifest.is_kpi_grade on it and the
                        run's metrics.json, and false where the run's
                        stack record refuses it (stack_grade_reasons,
                        since 2026-12-01: `kpi_grade_stack_reasons`);
  policy_bundle.tar.gz  the signed policy bundle the run flew (metrics.json
                        `policy_source.path`; a path of another host - the
                        AGX's - is found by its file name under
                        --bundles-dir) and every generation's IR from the
                        run's policy_g<N>.json, each checked against the
                        hash the run recorded;
  episode.bag2/         the run's bag/ trimmed to begin at its manifest
                        start frame (guardrail/episode_bag.py), else bag/
                        aliased and kpi.json says why;
  shield_audit.jsonl    the run's, byte for byte;
  harness_events.jsonl  from the run's events.jsonl (camera_rail_events):
                        the episode start, each policy generation and REST
                        hot-apply, the end;
  kpi.json              the run's kpi.json with kpi_grade, bundle_files
                        (each of the six: written, or why not) and
                        rail_bundle (the run, the bag's trim record under
                        `episode_bag`, the replay inputs).

Beside them, for a replay from the bundle alone: metrics.json,
trajectory.json and the run's signed <tag>.replay.tar.gz
(bundle_replay_inputs), and the run's vla_captures.jsonl and
vla_steps.jsonl, the requests its VLA was sent, which tools/replay_from_bag.py
compares with the bag's /vla/observation/* (THE CAMERA RAIL), and
stack_revisions.json, the run's stack record as it stands (ARCH-31). Nothing in the
run folder is changed; a file the run lacks is said in bundle_files, never
made up. An existing <out>/episode-<tag>/ is left as it is unless --force,
which replaces it.

Exit code: 0 every run written, 2 a run was not (not a run folder, no
manifest.json, or its bundle exists) or an argument is wrong (argparse).
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guardrail.harness_service import (EPISODE_BAG_DIR,                # noqa: E402
                                       read_held_generations,
                                       write_run_episode_bundle)
from guardrail.manifest import stack_grade_reasons, stack_summary     # noqa: E402

BUNDLE_PREFIX = "episode-"
DEFAULT_BUNDLES_DIR = ROOT / "bundles"
# What harness_events.jsonl is built from (kpi.json bundle_files).
EVENTS_NOTE = ("built from the camera-rail run's own events.jsonl: its episode start, "
               "each policy generation and REST hot-apply it recorded (the run's record, "
               "its kind kept as `type`), and its end; the full events.jsonl is in the "
               "run's signed replay bundle beside")
# The run's records of the requests its VLA was sent, copied beside the six
# names (module docstring).
OBSERVATION_INPUTS = ("vla_captures.jsonl", "vla_steps.jsonl")
# The run's stack record beside them (ARCH-31): the desktop joins it after the
# run (tools/pas_desktop_revision.py), so the signed replay bundle holds the
# companion's record alone.
STACK_INPUT = "stack_revisions.json"
HOT_APPLY_KINDS = ("hot_apply_rest",)


class BundleError(Exception):
    """This run's bundle is not written; the message says why."""


def _json(p: Path) -> dict | None:
    try:
        doc = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return doc if isinstance(doc, dict) else None


def _jsonl_dicts(p: Path) -> list[dict]:
    out = []
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if isinstance(r, dict):
                out.append(r)
    return out


def policy_source_path(metrics: dict | None, bundles_dir: Path) -> tuple[Path, str]:
    """(the policy file the run flew, how it was found): metrics.json
    `policy_source.path` where that file exists here, else its file name
    under `bundles_dir` (a run flown on the AGX names the AGX's checkout)."""
    src = (metrics or {}).get("policy_source") or {}
    raw = src.get("path") or src.get("bundle") or src.get("yaml")
    if not raw:
        return bundles_dir / "unknown", "metrics.json names no policy_source.path"
    p = Path(str(raw))
    if p.is_file():
        return p, "metrics.json policy_source.path"
    local = Path(bundles_dir) / Path(str(raw).replace("\\", "/")).name
    if local.is_file():
        return local, (f"metrics.json policy_source.path {raw} (another host's), found by "
                       f"its file name under {Path(bundles_dir).as_posix()}")
    return local, (f"metrics.json policy_source.path {raw} is not on this host, nor "
                   f"under {Path(bundles_dir).as_posix()}")


def camera_rail_events(run_dir: Path, metrics: dict | None,
                       held: dict) -> tuple[list[dict], list[dict]]:
    """(harness_events.jsonl's records, the policy generations) of a flown
    camera-rail run, from its events.jsonl and policy_g<N>.json files: the
    spec-free counterpart of experiments/sweep_scenarios.rail_bundle_events.
    An `episode_start` with the Shield arm and the seed (tools/kpi_report.py
    load_stored reads it), each policy generation and REST hot-apply the run
    recorded (its kind as `type`, `source` events.jsonl), an `episode_end`.
    The generations are every one the node recorded (`policy_generation`)
    and every one whose IR the run kept, each with its recorded hash (else
    its kept IR's) and mission time (generation 0's: 0.0)."""
    import hashlib
    recs = _jsonl_dicts(Path(run_dir) / "events.jsonl")
    m = metrics or {}
    gen_rec: dict[int, dict] = {}
    for r in recs:
        n = r.get("generation")
        if r.get("kind") == "policy_generation" and isinstance(n, int):
            gen_rec.setdefault(n, r)

    def hash_of(n):
        if (gen_rec.get(n) or {}).get("policy_hash"):
            return gen_rec[n]["policy_hash"]
        if n in held:
            return "sha256:" + hashlib.sha256(held[n]).hexdigest()
        return None

    gens = []
    for n in sorted(set(gen_rec) | set(held)):
        t = (gen_rec.get(n) or {}).get("t")
        gens.append({"generation": n, "policy_hash": hash_of(n),
                     "t": 0.0 if (t is None and n == 0) else t,
                     "event": (gen_rec.get(n) or {}).get("event"),
                     "rule_id": (gen_rec.get(n) or {}).get("rule_id")})
    start = next((r for r in recs if r.get("kind") == "episode_start"), {})
    events = [{"t": 0.0, "type": "episode_start", "scenario_id": None,
               "seed": m.get("seed"), "policy_hash": hash_of(0), "generation": 0,
               "shield": m.get("shield"), "backend": "camera_rail",
               "rail_run": Path(run_dir).name, "episode_id": start.get("episode_id"),
               "events_source": EVENTS_NOTE}]
    for r in recs:
        if r.get("kind") == "policy_generation" and r.get("generation") not in (0, None):
            events.append({**{k: v for k, v in r.items() if k != "kind"},
                           "type": "policy_generation", "source": "events.jsonl"})
        elif r.get("kind") in HOT_APPLY_KINDS:
            events.append({**{k: v for k, v in r.items() if k != "kind"},
                           "type": "hot_apply", "rail_kind": r.get("kind"),
                           "source": "events.jsonl"})
    end = next((r for r in reversed(recs) if r.get("kind") == "mission_end"), None)
    last = gens[-1]["generation"] if gens else None
    events.append({"t": (end or {}).get("t"), "type": "episode_end", "generation": last,
                   "policy_hash": hash_of(last) if last is not None else None,
                   "end_reason": m.get("end_reason"), "mission_end": end is not None})
    return events, gens


def write_bundle(run_dir: str | Path, out_root: str | Path, *,
                 bundles_dir: str | Path = DEFAULT_BUNDLES_DIR, force: bool = False) -> dict:
    """Write <out_root>/episode-<tag>/ from the camera-rail run folder
    `run_dir` (module docstring). Returns {"run", "bundle", "bundle_files",
    "episode_bag", "observation_inputs", "kpi_grade"}; BundleError when
    nothing is written."""
    run_dir, out_root = Path(run_dir), Path(out_root)
    if not run_dir.is_dir():
        raise BundleError(f"{run_dir}: not a run folder")
    if not (run_dir / "manifest.json").is_file():
        raise BundleError(f"{run_dir.name}: no manifest.json (a run that never reached its "
                          f"records): no bundle is made up")
    ep_dir = out_root / f"{BUNDLE_PREFIX}{run_dir.name}"
    if ep_dir.exists():
        if not force:
            raise BundleError(f"{ep_dir} exists already; left as it is (--force replaces it)")
        shutil.rmtree(ep_dir)
    metrics = _json(run_dir / "metrics.json")
    kpi_doc = _json(run_dir / "kpi.json") or {}
    held = read_held_generations(run_dir)
    events, gens = camera_rail_events(run_dir, metrics, held)
    policy, how = policy_source_path(metrics, Path(bundles_dir))
    files = write_run_episode_bundle(
        ep_dir, run_dir, kpi_doc, policy_source=policy, events=events, generations=gens,
        held=held, events_note=EVENTS_NOTE,
        rail_bundle={"backend": "camera_rail", "run": run_dir.as_posix(),
                     "tag": run_dir.name, "mission_rc": None,
                     "end_reason": (metrics or {}).get("end_reason"),
                     "policy_source": how})
    copied = {}
    for name in OBSERVATION_INPUTS:
        if (run_dir / name).is_file():
            shutil.copyfile(run_dir / name, ep_dir / name)
            copied[name] = "written: the run's, byte for byte"
        else:
            copied[name] = f"not written: the run folder {run_dir.name} has no {name}"
    doc = _json(ep_dir / "kpi.json") or {}
    doc.setdefault("rail_bundle", {})["observation_inputs"] = copied
    if (run_dir / STACK_INPUT).is_file():
        shutil.copyfile(run_dir / STACK_INPUT, ep_dir / STACK_INPUT)
    # KPI grade as the KPI readers read it: is_kpi_grade (already in kpi.json)
    # and one clean revision across the stack (stack_grade_reasons).
    reasons = stack_grade_reasons(stack_summary(run_dir), _json(run_dir / "manifest.json"),
                                  metrics)
    if reasons:
        doc["kpi_grade"] = False
        doc["kpi_grade_stack_reasons"] = reasons
    with open(ep_dir / "kpi.json", "w", encoding="utf-8", newline="\n") as fh:
        fh.write(json.dumps(doc, indent=2, allow_nan=False) + "\n")
    return {"run": run_dir.as_posix(), "bundle": ep_dir.as_posix(), "bundle_files": files,
            "episode_bag": (doc.get("rail_bundle") or {}).get("episode_bag"),
            "observation_inputs": copied, "kpi_grade": doc.get("kpi_grade"),
            "kpi_grade_stack_reasons": reasons}


def bag_line(res: dict) -> str:
    """One line: was episode.bag2/ trimmed to begin with the start frame."""
    info = res.get("episode_bag") or {}
    trim = info.get("trim") or {}
    if not info:
        return f"{EPISODE_BAG_DIR}/ not written: {res['bundle_files'].get(EPISODE_BAG_DIR + '/')}"
    if trim.get("trimmed"):
        return (f"{EPISODE_BAG_DIR}/ begins with the start frame ("
                f"{trim.get('dropped_before_start')} earlier message(s) left out)")
    return f"{EPISODE_BAG_DIR}/ NOT trimmed: {trim.get('why')}"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="camera-rail run folders (demo/out/<tag>)")
    ap.add_argument("--out", required=True, help="where episode-<tag>/ is written")
    ap.add_argument("--bundles-dir", default=str(DEFAULT_BUNDLES_DIR),
                    help="where a policy bundle another host's path names is looked up "
                         "by its file name (default: this checkout's bundles/)")
    ap.add_argument("--force", action="store_true",
                    help="replace an existing episode-<tag>/")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    failed = 0
    for r in a.runs:
        try:
            res = write_bundle(r, out, bundles_dir=Path(a.bundles_dir), force=a.force)
        except BundleError as e:
            print(f"NOT WRITTEN {r}: {e}", file=sys.stderr)
            failed += 1
            continue
        print(f"{res['bundle']}: kpi_grade {res['kpi_grade']}; {bag_line(res)}")
        for why in res.get("kpi_grade_stack_reasons") or []:
            print(f"  not KPI-grade: {why}")
        for name, what in res["bundle_files"].items():
            print(f"  {name}: {what}")
    return 2 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
