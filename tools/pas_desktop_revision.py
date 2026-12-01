"""The desktop's revision on the camera rail's stack record (ARCH-31).

The ROS 2 rail's harness adds the desktop to a fetched run's
stack_revisions.json (experiments/sweep_scenarios.record_desktop_revision).
The camera rail (Project AirSim and SITL on the desktop, the perception node
on the AGX Orin) has no harness, so until 2026-12-01 its records named the
companion alone and read single_sha pending, which the KPI readers refuse on
hil (guardrail.manifest.stack_grade_reasons).

    capture  at flight time, by scripts/run_pas_ardupilot.ps1 -Step sitl:
             this checkout's revision (guardrail.manifest.host_revision) and
             the time, written to <dir>/desktop_<UTC>.json.
    join     after the run folder is fetched: the latest capture made before
             the run's arm request (and no older than --max-age-s) is added to
             the run's stack_revisions.json as its desktop
             (guardrail.manifest.add_host_revision).

    python tools/pas_desktop_revision.py capture --out demo/out/_pas_desktop
    python tools/pas_desktop_revision.py join <run folder>... --records demo/out/_pas_desktop

A run with no capture in its window is left as it is and the exit code is 1:
a revision read after the flight says nothing about what flew it.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guardrail.manifest import (ROLE_DESKTOP, STACK_FILE, add_host_revision,  # noqa: E402
                                host_revision, stack_summary)

SCHEMA = "vlaguard-pas-desktop-revision/1"
PREFIX = "desktop_"
# A capture is taken when SITL starts; the node's start gate and arm follow
# within minutes. An older one belongs to another session.
MAX_AGE_S = 3600.0
# The two hosts' clocks are NTP-synchronised; a capture may read this much
# after the Orin's arm-request time and still be the one taken before it.
SKEW_S = 5.0


def _iso(t: float) -> str:
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def capture(out_dir: str | Path, *, repo: str | Path = ROOT, step: str = "sitl",
            now: float | None = None) -> Path:
    """Write this checkout's revision record; never over an earlier one."""
    now = time.time() if now is None else now
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    doc = {"schema": SCHEMA, "captured_wall_time": round(now, 3), "captured_utc": _iso(now),
           "step": step, "record": host_revision(repo=repo)}
    stem = PREFIX + datetime.fromtimestamp(now, timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    path, n = out_dir / f"{stem}.json", 1
    while path.exists():
        n += 1
        path = out_dir / f"{stem}_{n}.json"
    path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8", newline="\n")
    return path


def load_captures(records_dir: str | Path) -> list[dict]:
    """Every readable capture of this schema, oldest first."""
    out = []
    for p in sorted(Path(records_dir).glob(f"{PREFIX}*.json")):
        try:
            doc = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if (isinstance(doc, dict) and doc.get("schema") == SCHEMA
                and isinstance(doc.get("captured_wall_time"), (int, float))
                and isinstance(doc.get("record"), dict)):
            out.append(dict(doc, file=p.name))
    return sorted(out, key=lambda d: d["captured_wall_time"])


def run_start(run_dir: str | Path) -> float | None:
    """The run's arm-request wall time (metrics.json manifest_frames.start)."""
    try:
        m = json.loads((Path(run_dir) / "metrics.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    s = (m.get("manifest_frames") or {}).get("start") or {}
    for key in ("arm_request_wall_time", "wall_time"):
        if isinstance(s.get(key), (int, float)):
            return float(s[key])
    return None


def choose(captures: list[dict], start: float, *, max_age_s: float = MAX_AGE_S,
           skew_s: float = SKEW_S) -> dict | None:
    """The latest capture inside [start - max_age_s, start + skew_s]."""
    inside = [c for c in captures
              if start - max_age_s <= c["captured_wall_time"] <= start + skew_s]
    return inside[-1] if inside else None


def join(run_dir: str | Path, captures: list[dict], *, max_age_s: float = MAX_AGE_S,
         skew_s: float = SKEW_S) -> tuple[bool, str]:
    """Add the desktop to the run's stack record. (joined, one line)."""
    run_dir = Path(run_dir)
    if not (run_dir / STACK_FILE).is_file():
        return False, f"{run_dir.name}: no {STACK_FILE}; left as it is"
    if stack_summary(run_dir)["desktop"]:
        return False, f"{run_dir.name}: the record already names a desktop; left as it is"
    start = run_start(run_dir)
    if start is None:
        return False, f"{run_dir.name}: no arm-request time in metrics.json; left as it is"
    cap = choose(captures, start, max_age_s=max_age_s, skew_s=skew_s)
    if cap is None:
        return False, (f"{run_dir.name}: no desktop capture within {max_age_s:.0f} s before "
                       f"its arm request ({_iso(start)}); left as it is")
    rec = dict(cap["record"])
    rec["captured_utc"] = cap.get("captured_utc")
    rec["source"] = (f"{rec.get('source')}; captured at {cap.get('captured_utc')} by "
                     f"tools/pas_desktop_revision.py at the desktop's -Step "
                     f"{cap.get('step')}, {start - cap['captured_wall_time']:.0f} s before the "
                     f"arm request, joined after the run")
    doc = add_host_revision(run_dir, ROLE_DESKTOP, rec)
    return True, (f"{run_dir.name}: desktop {rec.get('code_revision')} joined "
                  f"({cap['file']}); single_sha {doc.get('single_sha')}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="record this checkout's revision now")
    c.add_argument("--out", required=True)
    c.add_argument("--step", default="sitl")
    j = sub.add_parser("join", help="add the desktop to fetched run folders")
    j.add_argument("runs", nargs="+")
    j.add_argument("--records", required=True)
    j.add_argument("--max-age-s", type=float, default=MAX_AGE_S)
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        p = capture(a.out, step=a.step)
        doc = json.loads(p.read_text(encoding="utf-8"))
        print(f"desktop revision {doc['record']['code_revision']} -> {p}")
        return 0
    captures = load_captures(a.records)
    ok = True
    for run in a.runs:
        joined, line = join(run, captures, max_age_s=a.max_age_s)
        print(line)
        ok = ok and joined
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
