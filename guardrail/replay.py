"""The replay bundle — WP4's deployable artefact, and the last named one missing.

    write_replay("demo/out/city_kpi", policy, "bundles/city_kpi.replay.tar.gz")
    ok, why = verify_replay("bundles/city_kpi.replay.tar.gz")

WHAT THE GRANT ASKS FOR

WP1 is accepted on "policy load round-trip; **bundle replayability**", and WP4's
artefact list names replay bundles beside the determinism manifest.
`guardrail/bundle.py` closed the policy half. This closes the flight half: one
archive holding the episode, the policy that governed it, the determinism
manifest, and the KPI table it produced.

WHAT "REPLAYABLE" HAD BETTER MEAN

Not "the files are in one place". A tar of four files nobody can re-derive
anything from would satisfy the word and none of the intent. So
`verify_replay()` reloads the policy from the archived IR, **recomputes the KPIs
from the archived log**, and compares them to the archived KPI table field by
field. A bundle that cannot reproduce its own headline numbers is refused.

That check has teeth on exactly one day: the day someone changes how a KPI is
computed without re-deriving the bundles that quote the old value. It passes
trivially today because `compute()` is deterministic, which is the point of
writing it now rather than after that day.

INTEGRITY, HONESTLY DESCRIBED

Every member in the archive is digested, the digests are listed in
`replay.json`, and the index is digested into `signature.txt`.

Since 2026-10-06 that digest is also SIGNED, with the same Ed25519 lab key and
trust store `guardrail/bundle.py` uses for policy bundles: line 2 of
`signature.txt` is a detached signature over the exact `replay.json` bytes. A
consistent forgery - edit a member, recompute the index, recompute the digest -
now fails, because the forger cannot recompute the signature.

Bundles written before that date, and any written on a machine without the key
or without `cryptography`, are KEYLESS: `signature.txt` is `sha256(replay.json)`
and nothing more, so a consistent forgery passes them. They still verify,
because four tracked bundles are in that format and refusing them would orphan
the episodes they hold - but `verify_replay` says "signature UNSIGNED" out
loud every time. A 2026-09-08 review found a test in `tests/test_replay.py`
claiming keyless protection the format never had; the honest limit is still
asserted for the keyless format, and the keyed one is tested to refuse the same
forgery.

Reading is not writing: a keyed bundle is VERIFIED on any interpreter,
`cryptography` or not, through the pure-Python RFC 8032 verifier in
`guardrail/bundle.py`. A keyed bundle whose Ed25519 line is dropped while its
signer's identity stays is refused as a stripped signature. Dropping the line
AND swapping the identity for the keyless placeholder still reads as keyless:
that downgrade is loud, not refusable, for the reason above.

POLICY IDENTITY

The archived IR is `Policy.canonical_bytes()` and the index records the
64-hex `policy_hash`. The episode's own manifest may carry an older 16-hex
form (any run flown before 2026-10-06); it binds as long as it is one of the
forms `Policy.hash_form` recognises, and the form is written into the index
as `flown_hash_form` rather than glossed over.

WHAT AN EPISODE HOLDS (since 2026-10-06)

Until this date a bundle carried four files: the log, metrics, the KPI table
and the manifest (audit card WP4-11: "re-scores, does not replay"). A run that
hot-applied a rule kept only the LAST policy, so 75 % of the dynamic KPI run's
log pointed at a generation no saved file described (WP2-15), and the Shield's
own audit log was appended across flights instead of belonging to one
(WP4-20). Now an episode directory, written through `EpisodeRecord`, holds:

  policy_g<N>.json   the canonical IR of EVERY generation in force, written at
                     take-off and after each hot-apply;
  csp_g<N>.json      the typed Constraint Summary Pack compiled from it;
  costmap_csp_g<N>.npz / .json
                     the cost map that CSP names in `cost_map_ref`, when the
                     rail asked for one (`EpisodeRecord(cost_map=True)`, since
                     2026-10-11); a CSP naming a map the bundle does not carry,
                     or a map that is not the one named, is refused;
  shield_audit.jsonl the Shield's audit log for this episode only (a stale
                     one is moved to _previous/ first, never appended to);
                     the grant's file name since 2026-11-02, `audit.jsonl`
                     before, and a stored run's audit.jsonl is still packed
                     and read;
  events.jsonl       hot-applies, mode changes, fence uploads, FSM
                     transitions, in order;
  bag/               the rosbag2 recording, when the rail recorded one and it
                     overlaps this episode's start;
  adapter_log.jsonl  what the MAVLink adapter turned each setpoint into;
  trajectory.json    (since 2026-11-18) the position's own doubles per tick,
                     which the log rounds to 1 mm: what an open-loop replay
                     of the Shield needs to be bit for bit from the bundle
                     alone.

and `verify_replay` refuses a bundle whose log or audit records name a policy
hash that none of the archived generations has, which is exactly the WP2-15
defect, now a check that can fail.

Since 2026-10-12 the `episode_start` event also names the RULE CLOCK the
episode's Shield and CSPs read (`rule_clock`: scripted from a start, the wall
clock in the mission's time zone, or none), and each generation row the
clock's reading its CSP was compiled at (`rule_clock_reading`); see
`rule_clock` below. A generation hot-applied over the REST API is written by
guardrail.api.FlightHotApply through `hot_applied`, like any other.

ONE EPISODE, NOT TWO (since 2026-10-07)

A run tag is reused on purpose, and a re-run that crashed before it wrote its
own log used to leave the PREVIOUS flight's log, metrics, KPI table and
manifest in place beside the new episode's events and bag. `pack` then
bundled flight A's 283 rows under flight B's events, rc 0, "re-derives its own
KPIs" (found in review by re-running `pack` on a copy of a real run). Three
things now stop that:

  * starting an episode moves EVERY file a flight writes aside
    (`STALE_PATTERNS`), not only the audit and generation files;
  * `EpisodeRecord` gives the episode an id (its `episode_start` wall_ns),
    and the rails write it into every log row, metrics.json and kpi.json;
    `write_replay` and `verify_replay` refuse a log, metrics or KPI table
    carrying another episode's id;
  * an episode whose events.jsonl has no `mission_end` - a crashed or
    still-running flight - is refused, so `pack` cannot bundle it (under an
    id-less log from before 2026-10-07 this is a note instead: the pymavlink
    rail wrote no mission_end then, so its stored runs cannot show one).

THE GROUND A RUN FLEW OVER (since 2026-11-18, X-11)

A run flown over a declared ground (the rails' --ground) converted its MSL
rules over that ground and, over a DEM, judged every row at its height above
it; until this date its bundle named the ground (metrics.json `ground`: the
file's path and sha256) without carrying it, so a reader without the same
checkout could not re-derive a height. Now `write_replay` packs the named
file itself as `ground/<file name>`, after checking it hashes to the sha256
the run recorded (a missing or different file refuses the bundle), and the
index records `ground` {path, sha256, member}. `verify_replay` checks the
carried bytes against that sha256 and the run's own record, then USES the
carried DEM: it places it in the bundle policy's frame (terrain.load_ground)
and re-derives every terrain-referenced row's height above the ground from
its MSL height (up = msl_m - g(x, y), within the rows' millimetre rounding);
a row that disagrees fails the bundle. `replay_ground` hands the carried
ground to a reader that rebuilds the Shield. A run without a ground packs
and verifies exactly as before; a bundle written before this date whose run
had one verifies with a note that it does not carry it.

ONE ESCALATION FSM PER RAIL (since 2026-10-07)

A Shield can run the escalation FSM inside filter() (`Shield(escalation=...)`,
on by default), and AuditLogger.log records that FSM's verdict unless the
caller hands it a record of its own. The SITL rails run THE FSM in the node,
because only the node sees the autopilot: its mode, home reached, landed, a
GeoFence takeover. With both running, audit.jsonl recorded the Shield's FSM
and flight_log.jsonl the node's; they disagreed on 3 of 83 ticks of the flight
ros2fix_on_dyn_nfz. `rail_shield` builds a rail's Shield without an FSM, and
`audit_tick` writes each audit record with the rail's own FSM verdict.
"""
from __future__ import annotations

import gzip
import hashlib
import inspect
import io
import json
import math
import re
import shutil
import tarfile
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from .bundle import (LEGACY_PLACEHOLDER_SIGNER, SIG_BAD, SIG_VERIFIED,
                     _resolve_signer, manifest_for, parse_signature,
                     signature_text, verify_signer)
from .kpi import compute, rule_priorities
from .models import Policy, era_context, mark_legacy_read

INDEX_NAME = "replay.json"
# The keyless legacy signer, kept under its old name for importers.
_SIGNED_BY = LEGACY_PLACEHOLDER_SIGNER
SIGNATURE_NAME = "signature.txt"
EPISODE = "episode/"
POLICY = "policy/"

# The episode files, and whether a bundle may be written without each. The log
# is the one thing a replay bundle cannot be missing — without it there is
# nothing to replay and the artefact is a filing cabinet. A log that holds no
# rows is refused the same way (write_replay and verify_replay, 2026-10-19).
EPISODE_FILES = {
    "flight_log.jsonl": True,
    "metrics.json": False,
    "kpi.json": False,
    "manifest.json": False,
    # Since 2026-11-17 (ARCH-31): the revision of each host, the autopilot's
    # firmware and the simulator build, beside the six fields
    # (guardrail.manifest.STACK_FILE). Absent from every earlier run.
    "stack_revisions.json": False,
    # Since 2026-10-06: see "WHAT AN EPISODE HOLDS" above. The grant's name
    # since 2026-11-02; the old one for a run stored before then.
    "shield_audit.jsonl": False,
    "audit.jsonl": False,
    "events.jsonl": False,
    "prompt.yaml": False,
    "adapter_log.jsonl": False,
    # Since 2026-11-18 (WP4-11): the position's own doubles per tick (and the
    # rule clock's reading), which flight_log.jsonl rounds to 1 mm. Without
    # it a bundle replayed open loop gives the Shield the rounded position,
    # and a repair's size can differ in its last digits for that alone
    # (tools/replay_at_revision.py, tools/replay_q3.py). Absent from every
    # earlier bundle; the run folder kept it beside.
    "trajectory.json": False,
    # Since 2026-11-28 (ARCH-22): the camera rail's record of every request
    # its VLA was sent (demo/vla_mission.VLAFrames: seq and both JPEG
    # digests, the warm-up's included), which tools/replay_from_bag.py
    # compares with the bag's /vla/observation/* (THE CAMERA RAIL). A VLA
    # run of the perception rail writes it, and so do demo/vla_fly.py and
    # the ROS 2 rail's sitl/ros2_vla_bridge_node.py, whose bundles now carry
    # it too (read by no replay of theirs); the stub-flown KPI rail has none.
    "vla_captures.jsonl": False,
}

# One policy IR and one CSP per policy generation, by generation number.
GENERATION_RE = re.compile(r"^(policy|csp)_g(\d+)\.json$")
# The cost map a generation's CSP names (ConstraintCompiler.write_csp writes it
# as costmap_<csp stem>.npz + .json, and since 2026-10-29 the same header as
# .yaml). Kept out of GENERATION_RE on purpose, as the compiler keeps it out of
# the csp_g*.json pattern. The .yaml is bundled when present, never required.
COSTMAP_RE = re.compile(r"^costmap_csp_g(\d+)\.(npz|json|yaml)$")
# The rosbag2 directory. rosbag2 writes metadata.yaml when the recording is
# CLOSED, so a bag without it is still open (or crashed) and is not bundled.
BAG_DIR = "bag"
BAG_METADATA = "metadata.yaml"
# How far before the episode's own start a bag may begin and still be this
# episode's bag: the rail starts `ros2 bag record` before the Shield node.
BAG_LEAD_S = 600.0
# Episode files that would mix two flights if a run tag is reused. Moved to
# `_previous/<UTC stamp>/` when a new episode starts in the same directory.
# Until 2026-10-07 only the first five were moved, so a re-run that crashed
# before writing its own log left the previous flight's log, metrics, KPI
# table and manifest to be bundled with the new episode's events and bag.
STALE_PATTERNS = ("shield_audit.jsonl", "audit.jsonl", "events.jsonl", "adapter_log.jsonl",
                  "policy_g*.json", "csp_g*.json",
                  # Since 2026-10-11: a re-run without --cost-map must not
                  # leave the previous flight's map beside its own CSP.
                  "costmap_csp_g*.npz", "costmap_csp_g*.json", "costmap_csp_g*.yaml",
                  "flight_log.jsonl", "metrics.json", "kpi.json",
                  "manifest.json", "stack_revisions.json", "report.md", "prompt.yaml",
                  "trajectory.json", "trajectory.png", "*.replay.tar.gz")
PREVIOUS_DIR = "_previous"
# A flight log WITHOUT episode ids (rows written before 2026-10-07) is bound to
# the episode only by its file time: one last written more than this long
# before the episode started belongs to another flight.
LOG_CLOCK_SLACK_S = 2.0

# KPI fields compared on verification. Deliberately the contractual figures and
# the counts they derive from, rather than every key: a bundle should not be
# refused because a later version of `compute()` added a field.
#
# THE NAMES ARE CHECKED AGAINST `compute()` AT VERIFY TIME. The first version of
# this tuple contained "p0_ticks" and "fail_safe_correctness", neither of which
# is a key that `guardrail/kpi.py` ever emits — the real names are
# `p0_violation_ticks` and `failsafe_trigger_correctness`. A `field not in
# stored: continue` skipped both silently, so the grant's fail-safe KPI was
# never re-derived and a bundle whose fail-safe figure had been edited from 1.0
# to 0.10 verified clean. Two typos, no error, five fields compared where seven
# were claimed. See `_unknown_fields()`.
VERIFIED_KPI_FIELDS = (
    "p0_violation_escape_rate",
    "p0_violation_ticks",
    "p0_escapes",
    "p0_ticks_not_measurable",
    # Since 2026-11-04 (kpi.py, WHAT THE RULES COULD NOT SEE): the ticks the
    # escape rate does not cover. A bundle written before has no such field
    # and is noted, not refused.
    "p0_ticks_blind",
    "failsafe_trigger_correctness",
    "mean_repair_magnitude_mps",
    "max_repair_magnitude_mps",
    "mean_time_to_safe_s",
    "max_time_to_safe_s",
)


def _digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _add(tar: tarfile.TarFile, name: str, data: bytes) -> None:
    info = tarfile.TarInfo(name=name)
    info.size = len(data)
    info.mtime = 0          # same episode -> same bytes; see bundle.py
    tar.addfile(info, io.BytesIO(data))


def _read(tar: tarfile.TarFile, name: str) -> bytes:
    try:
        member = tar.extractfile(name)
    except KeyError:
        member = None
    if member is None:
        raise ValueError(f"replay bundle missing required member: {name}")
    return member.read()


# --------------------------------------------------------------------------- #
# Policy generations, the rosbag, and the binding checks between them
# --------------------------------------------------------------------------- #

def _is_generation_file(name: str) -> bool:
    return bool(GENERATION_RE.match(name) or COSTMAP_RE.match(name))


def _generation_files(run: Path) -> dict[str, bytes]:
    if not run.is_dir():
        return {}
    return {f.name: f.read_bytes() for f in sorted(run.iterdir())
            if f.is_file() and _is_generation_file(f.name)}


def _cost_map_problems(files: dict[str, bytes], refs: dict[int, str | None],
                       policies: dict[int, Policy]) -> list[str]:
    """Every generation's cost map against the CSP that names it.

    `refs` is each CSP's `cost_map_ref` by generation. A CSP naming a map
    must have both files beside it, and they must load as THAT map
    (compiler.load_cost_map: array digests, the header's own ref, the
    generation's policy, and the ref the CSP holds). A map no CSP names is
    refused too: a bundle would carry an artefact nothing in it vouches for."""
    problems: list[str] = []
    maps: dict[int, set[str]] = {}
    for name in files:
        m = COSTMAP_RE.match(name)
        if m:
            maps.setdefault(int(m.group(1)), set()).add(m.group(2))
    for n in sorted(set(maps) | {k for k, v in refs.items() if v}):
        stem, ref, have = f"costmap_csp_g{n}", refs.get(n), maps.get(n, set())
        if not ref:
            problems.append(f"{stem}.{'/'.join(sorted(have))} is on file but "
                            + (f"csp_g{n}.json names no cost map" if n in refs
                               else f"there is no csp_g{n}.json to name it"))
            continue
        missing = sorted({"npz", "json"} - have)
        if missing:
            problems.append(f"csp_g{n}.json names cost map {ref}, but "
                            + " and ".join(f"{stem}.{e}" for e in missing)
                            + " is not on file")
            continue
        if n not in policies:
            continue                     # reported as a CSP without its policy
        with tempfile.TemporaryDirectory() as td:
            for ext in ("npz", "json"):
                (Path(td) / f"{stem}.{ext}").write_bytes(files[f"{stem}.{ext}"])
            try:
                from .compiler import load_cost_map
                load_cost_map(Path(td) / f"{stem}.json", policies[n], ref=ref)
            except Exception as exc:                       # noqa: BLE001
                problems.append(f"{stem} is not the cost map csp_g{n}.json "
                                f"names: {type(exc).__name__}: {exc}")
    return problems


def generation_table(files: dict[str, bytes]) -> tuple[list[dict], dict, list[str]]:
    """`files` maps policy_g<N>.json / csp_g<N>.json names (and, since
    2026-10-11, costmap_csp_g<N>.npz / .json) to their bytes.

    Returns `(table, policies, problems)`: one row per generation
    ({generation, policy_hash, csp, csp_policy_hash}, plus `cost_map_ref`
    when the CSP names a map), the rebuilt Policy per generation number, and
    every inconsistency found - a policy file that does not hold the
    generation its name says, a CSP compiled from another policy than the
    one beside it, a CSP with no policy at all, and a cost map missing, not
    the one its CSP names, or named by no CSP (`_cost_map_problems`).
    """
    gens: dict[int, dict] = {}
    policies: dict[int, Policy] = {}
    problems: list[str] = []
    cost_map_refs: dict[int, str | None] = {}
    for name in sorted(files):
        m = GENERATION_RE.match(name)
        if not m:
            continue
        kind, n = m.group(1), int(m.group(2))
        row = gens.setdefault(n, {"generation": n, "policy_hash": None,
                                  "csp": False, "csp_policy_hash": None})
        try:
            doc = json.loads(files[name])
        except ValueError as exc:
            problems.append(f"{name} is not JSON ({exc})")
            continue
        if kind == "policy":
            try:
                # A stored generation file records no IR schema version: read
                # as written, so one from before IR schema 4.0.0 that leaves a
                # rule's `scope` out loads and hashes as it was recorded
                # (models.era_context).
                # A recorded artefact: read in the form it was recorded in,
                # the legacy metre form included (Shield.__init__, WP1-14).
                pol = mark_legacy_read(Policy.model_validate(doc, context=era_context(None)))
            except Exception as exc:                       # noqa: BLE001
                problems.append(f"{name} is not a policy IR ({type(exc).__name__})")
                continue
            if pol.generation != n:
                problems.append(f"{name} holds generation {pol.generation}, "
                                f"not {n}")
            row["policy_hash"] = pol.policy_hash
            policies[n] = pol
        else:
            row["csp"] = True
            row["csp_policy_hash"] = doc.get("policy_hash")
            cost_map_refs[n] = doc.get("cost_map_ref")
            if cost_map_refs[n]:
                row["cost_map_ref"] = cost_map_refs[n]
    for n, row in gens.items():
        if row["csp"] and n not in policies:
            problems.append(f"csp_g{n}.json has no policy_g{n}.json beside it")
        elif row["csp"] and not policies[n].matches_hash(row["csp_policy_hash"]):
            problems.append(
                f"csp_g{n}.json was compiled from policy "
                f"{row['csp_policy_hash']}, not generation {n} "
                f"({row['policy_hash']})")
    problems += _cost_map_problems(files, cost_map_refs, policies)
    return [gens[n] for n in sorted(gens)], policies, problems


def _jsonl(data: bytes | None) -> list[dict]:
    if not data:
        return []
    out = []
    for line in data.decode("utf-8").splitlines():
        if line.strip():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
    return out


def _json_or_none(data: bytes | None) -> dict | None:
    if not data:
        return None
    try:
        doc = json.loads(data)
    except ValueError:
        return None
    return doc if isinstance(doc, dict) else None


def _audit_member(members: dict) -> tuple[str, bytes | None]:
    """(file name, bytes) of an episode's audit log among a bundle's members:
    shield_audit.jsonl, else (a run stored before 2026-11-02) audit.jsonl."""
    for name in ("shield_audit.jsonl", "audit.jsonl"):
        if EPISODE + name in members:
            return name, members[EPISODE + name]
    return "shield_audit.jsonl", None


def unbound_policy_hashes(records: list[dict], policies: dict) -> list[str]:
    """Policy hashes named by log or audit records that no archived
    generation has, under any hash form it knows."""
    seen = sorted({str(r["policy_hash"]) for r in records
                   if isinstance(r, dict) and r.get("policy_hash")})
    return [h for h in seen
            if not any(p.matches_hash(h) for p in policies.values())]


def _bag_metadata(bag_dir: Path) -> dict | None:
    meta = bag_dir / BAG_METADATA
    if not meta.is_file():
        return None
    import yaml
    try:
        doc = yaml.safe_load(meta.read_text(encoding="utf-8")) or {}
    except Exception:                                     # noqa: BLE001
        return None
    info = doc.get("rosbag2_bagfile_information") or {}
    start = ((info.get("starting_time") or {}).get("nanoseconds_since_epoch"))
    dur = ((info.get("duration") or {}).get("nanoseconds"))
    topics = {}
    for t in info.get("topics_with_message_count") or []:
        md = t.get("topic_metadata") or {}
        if md.get("name"):
            topics[md["name"]] = int(t.get("message_count") or 0)
    return {"storage_identifier": info.get("storage_identifier"),
            "starting_time_ns": start, "duration_ns": dur,
            "message_count": info.get("message_count"),
            "topics": topics,
            "relative_file_paths": list(info.get("relative_file_paths") or [])}


def episode_start_ns(events: list[dict]) -> int | None:
    for e in events:
        if e.get("kind") == "episode_start" and isinstance(e.get("wall_ns"), int):
            return e["wall_ns"]
    return None


def bag_binding(meta: dict, start_ns: int | None) -> tuple[str, str]:
    """Is this rosbag this episode's? `("episode" | "unverified" | "refused",
    why)`. A recording that starts more than BAG_LEAD_S before the episode,
    or ends before it began, belongs to another flight that left its bag in
    a reused run directory."""
    b0, dur = meta.get("starting_time_ns"), meta.get("duration_ns")
    if start_ns is None:
        return "unverified", "no episode_start event to bind the bag to"
    if not isinstance(b0, int) or not isinstance(dur, int):
        return "refused", "the bag's metadata.yaml carries no start time"
    if b0 > start_ns + int(30e9):
        return "refused", (f"the bag starts {(b0 - start_ns) / 1e9:.1f} s "
                           f"after the episode did")
    if b0 + dur < start_ns or b0 < start_ns - int(BAG_LEAD_S * 1e9):
        return "refused", (f"the bag ({b0}..{b0 + dur} ns) does not overlap "
                           f"this episode's start ({start_ns} ns)")
    return "episode", "the recording spans the episode start"


def episode_binding(events: list[dict], rows: list[dict],
                    metrics: dict | None = None, kpi: dict | None = None,
                    log_mtime_ns: int | None = None,
                    audit: list[dict] | None = None
                    ) -> tuple[str, list[str], list[str]]:
    """Do the log, metrics, KPI table and audit belong to THIS episode?

    Returns `(binding, problems, notes)`. `binding` is "none" for a run
    written without `EpisodeRecord` (no `episode_start` event: the AirSim
    rails, every bundle before 2026-10-06) - nothing to check against;
    "episode" when every row carries this episode's id; "unverified" when the
    rows carry none (a log written between 2026-10-06 and 2026-10-07). Any
    problem means the records mix flights or the episode never finished, and
    the caller refuses. `log_mtime_ns` (write side only) is the flight log's
    file time, the one clue an id-less log leaves.

    A missing `mission_end` is a problem for an episode whose rows carry ids
    (every writer of those ends its episode). Under an id-less log it is a
    note: the pymavlink rail wrote no mission_end before 2026-10-07, so its
    stored runs cannot show one either way.

    `audit`: audit records that carry an `episode_id` (AuditLogger writes the
    one the rail gives it, as a string, since 2026-10-07) must name this
    episode; records without one bind nothing.
    """
    start = episode_start_ns(events)
    if start is None:
        return "none", [], []
    problems: list[str] = []
    notes: list[str] = []
    ended = any(e.get("kind") == "mission_end" for e in events)
    ids = {r.get("episode_id") for r in rows if "episode_id" in r}
    n_without = sum(1 for r in rows if "episode_id" not in r)
    foreign = sorted(str(i) for i in ids if i != start)
    if foreign:
        problems.append(
            f"the flight log names episode(s) {', '.join(foreign)}, not this "
            f"episode ({start}): rows from another flight")
    if ids and n_without:
        problems.append(f"{n_without} flight-log row(s) carry no episode id "
                        f"beside {len(rows) - n_without} that do")
    binding = "episode" if ids and not foreign and not n_without else "unverified"
    if not ended:
        why = ("events.jsonl has no mission_end: the episode never finished (a "
               "crashed or still-running flight), so its directory cannot hold "
               "a complete episode")
        if ids or not rows:
            problems.append(why)
        else:
            notes.append(f"{why} - or it was written by a rail that recorded "
                         f"no mission_end (the pymavlink rail before "
                         f"2026-10-07); its id-less log cannot say which")
    a_ids = {str(r.get("episode_id")) for r in (audit or [])
             if isinstance(r, dict) and r.get("episode_id") is not None}
    a_foreign = sorted(i for i in a_ids if i != str(start))
    if a_foreign:
        problems.append(f"the audit log (shield_audit.jsonl, or a stored run's "
                        f"audit.jsonl) names episode(s) {', '.join(a_foreign)}, "
                        f"not this episode ({start}): records from another "
                        f"flight")
    for label, doc in (("metrics.json", metrics), ("kpi.json", kpi)):
        if not isinstance(doc, dict) or not doc:        # absent ({} on read)
            continue
        got = doc.get("episode_id")
        if got is None and binding == "episode":
            problems.append(f"{label} carries no episode id while the log does: "
                            f"it may be another flight's")
        elif got is not None and got != start:
            problems.append(f"{label} belongs to episode {got}, not this "
                            f"episode ({start})")
    if binding == "unverified" and log_mtime_ns is not None \
            and log_mtime_ns < start - int(LOG_CLOCK_SLACK_S * 1e9):
        problems.append(
            f"flight_log.jsonl was last written "
            f"{(start - log_mtime_ns) / 1e9:.1f} s before this episode "
            f"started: it is another flight's log")
    return binding, problems, notes


# The member a carried ground file is packed as (THE GROUND A RUN FLEW OVER),
# and how far a row's `up` may sit from msl_m - g(x, y): the rails round both
# to the millimetre.
GROUND_DIR = "ground/"
GROUND_ROW_TOL_M = 2.5e-3
_REPO_ROOT = Path(__file__).resolve().parents[1]


def run_ground_ref(metrics: dict | None) -> dict | None:
    """{"path", "sha256"} of the ground file a run's metrics.json names
    (`ground.file`, written since 2026-11-18; before that the WGS84 DEM's
    own record, `ground.ground.wgs84_dem`), {"path": None, ...} for a run
    over a ground no file names (a flat ground stated in the record
    itself), or None for a run without a ground."""
    g = (metrics or {}).get("ground") if isinstance(metrics, dict) else None
    if not isinstance(g, dict):
        return None
    f = g.get("file")
    if isinstance(f, dict) and f.get("path") and f.get("sha256"):
        return {"path": str(f["path"]), "sha256": str(f["sha256"])}
    inner = g.get("ground") if isinstance(g.get("ground"), dict) else g
    dem = inner.get("wgs84_dem") if isinstance(inner, dict) else None
    if isinstance(dem, dict) and dem.get("path") and dem.get("sha256"):
        return {"path": str(dem["path"]), "sha256": str(dem["sha256"])}
    return {"path": None, "sha256": None,
            "kind": (inner or {}).get("kind") if isinstance(inner, dict) else None}


def _ground_member(metrics: dict | None, root: Path) -> tuple[dict | None, dict]:
    """(index entry, {member: bytes}) for the ground a run names (THE GROUND
    A RUN FLEW OVER). Raises ValueError for a named file that is missing or
    does not hash to the run's sha256: such a bundle could not re-derive
    what the run judged."""
    ref = run_ground_ref(metrics)
    if ref is None:
        return None, {}
    if ref["path"] is None:
        return ({"carried": False, "kind": ref.get("kind"),
                 "why": "the run's ground names no file (a ground stated in its "
                        "record, e.g. a flat elevation): the record is the ground"}, {})
    p = Path(ref["path"])
    full = p if p.is_absolute() else Path(root) / p
    if not full.is_file():
        raise ValueError(f"the run flew over the ground {ref['path']} (sha256 "
                         f"{ref['sha256']}), which is not at {full}: a replay bundle "
                         f"must carry the ground its heights stand on")
    data = full.read_bytes()
    got = _digest(data)
    if got != ref["sha256"]:
        raise ValueError(f"the ground file {full} hashes to {got}, the run recorded "
                         f"{ref['sha256']}: not the ground the run flew over")
    name = GROUND_DIR + p.name
    return ({"carried": True, "path": ref["path"], "sha256": ref["sha256"],
             "member": name}, {name: data})


def replay_ground(got: dict):
    """The ground a replay bundle carries, placed in the frame of its policy
    (guardrail/terrain.py load_ground), from read_replay's result; None for
    a bundle without one. What a reader rebuilding the run's Shield hands it
    (Shield(ground=..., up_ref="terrain") over a DEM)."""
    entry = (got.get("index") or {}).get("ground")
    data = got.get("ground_bytes")
    if not isinstance(entry, dict) or not entry.get("carried") or data is None:
        return None
    from .terrain import load_ground
    with tempfile.TemporaryDirectory(prefix="replay_ground_") as d:
        f = Path(d) / Path(entry["member"]).name
        f.write_bytes(data)
        return load_ground(f, got["policy"].frame_origin)


def _ground_rows_problem(rows: list[dict], ground) -> tuple[int, str | None]:
    """(rows re-derived, the first row whose `up` is not its `msl_m` less
    the carried DEM under it, or None): THE GROUND A RUN FLEW OVER."""
    n = 0
    for r in rows:
        if r.get("up_ref") != "terrain":
            continue
        try:
            x, y, up, msl = (float(r[k]) for k in ("x", "y", "up", "msl_m"))
        except (KeyError, TypeError, ValueError):
            continue
        want = msl - float(ground.elevation_at(x, y))
        if abs(want - up) > GROUND_ROW_TOL_M:
            return n, (f"tick {r.get('tick')}: up {up:g} m, but msl_m {msl:g} m less the "
                       f"carried ground at ({x:g}, {y:g}) is {want:.4f} m")
        n += 1
    return n, None


def write_replay(run_dir: str | Path, policy: Policy, out_path: str | Path,
                 changelog: str = "initial", *, signer="auto",
                 policy_source: dict | None = None,
                 ground_root: str | Path | None = None) -> Path:
    """Package a finished flight directory and its policy into one archive.

    The policy is stored as the same canonical IR `bundle.py` hashes, so the
    policy inside a replay bundle and the policy inside a policy bundle are the
    same bytes and reload through the same path.

    `signer` follows `bundle.write_bundle`: "auto" signs with the lab key when
    present and writes a KEYLESS bundle otherwise. `policy_source` - where the
    flight got its policy (a verified bundle, or a YAML file and therefore
    unsigned) - is copied into the index when the flight supplies it.

    `ground_root` (X-11): what a run's repo-relative ground path is relative
    to (default this checkout's root); the file is packed (THE GROUND A RUN
    FLEW OVER).
    """
    run, out = Path(run_dir), Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)

    members: dict[str, bytes] = {}
    for name, required in EPISODE_FILES.items():
        f = run / name
        if f.is_file():
            members[EPISODE + name] = f.read_bytes()
        elif required:
            raise ValueError(
                f"{run} has no {name}; there is nothing to replay. A replay "
                f"bundle without the episode log is a filing cabinet.")
    # A log with no rows is the same filing cabinet. Until 2026-10-19 only the
    # file's EXISTENCE was checked: a rail that aborted before its first tick
    # still wrote an empty flight_log.jsonl plus kpi.json, the bundle was
    # written, and verify_replay recomputed compute([]) - escape rate 0.0
    # (its denominator is max(1, ...)) - against the stored compute([]) and
    # called it re-derived. Read with _jsonl, so a log of unparseable lines
    # counts as empty too.
    if not _jsonl(members.get(EPISODE + "flight_log.jsonl")):
        raise ValueError(
            f"{run}: flight_log.jsonl holds no rows; nothing was recorded, so "
            f"there is nothing to replay (a run that recorded no tick is not a "
            f"perfect run)")
    # One audit log per episode: the grant's name, or a stored run's old one.
    # Both means something wrote one after the episode started (a stale log
    # is moved to _previous/ when it starts), and which is this episode's
    # cannot be told; packing both would check only one of them.
    if EPISODE + "shield_audit.jsonl" in members and EPISODE + "audit.jsonl" in members:
        raise ValueError(
            f"{run.name} holds both shield_audit.jsonl and audit.jsonl: an "
            f"episode has one audit log, so which is this episode's cannot be "
            f"told")

    # Every policy generation the episode recorded, and its CSP. Checked
    # HERE as well as on read: a bundle is not written around an episode
    # whose own records disagree about which rules were in force.
    gen_files = _generation_files(run)
    generations, gen_policies, gen_problems = generation_table(gen_files)
    if gen_problems:
        raise ValueError(f"{run.name}: policy generations are inconsistent: "
                         + "; ".join(gen_problems))
    if gen_policies:
        last = gen_policies[max(gen_policies)]
        if last.policy_hash != policy.policy_hash:
            raise ValueError(
                f"{run.name}: the policy passed here ({policy.policy_hash}) is "
                f"not the last generation the episode recorded "
                f"(g{last.generation}, {last.policy_hash})")
        for label, data in (("flight_log.jsonl", members.get(EPISODE + "flight_log.jsonl")),
                            _audit_member(members)):
            stray = unbound_policy_hashes(_jsonl(data), gen_policies)
            if stray:
                raise ValueError(
                    f"{run.name}: {label} names policy hash(es) "
                    f"{', '.join(stray)} that no recorded generation has")
    for name, data in gen_files.items():
        members[EPISODE + name] = data

    # One finished episode, not two (see "ONE EPISODE, NOT TWO" above).
    events = _jsonl(members.get(EPISODE + "events.jsonl"))
    log_file = run / "flight_log.jsonl"
    ep_binding, ep_problems, _ = episode_binding(
        events, _jsonl(members.get(EPISODE + "flight_log.jsonl")),
        _json_or_none(members.get(EPISODE + "metrics.json")),
        _json_or_none(members.get(EPISODE + "kpi.json")),
        log_mtime_ns=log_file.stat().st_mtime_ns,
        audit=_jsonl(_audit_member(members)[1]))
    if ep_problems:
        raise ValueError(f"{run.name}: not one finished episode: "
                         + "; ".join(ep_problems))

    # The rosbag, only when closed (metadata.yaml written) and bound to this
    # episode's start; otherwise the index says why it was left out.
    bag_index = None
    bag_dir = run / BAG_DIR
    if bag_dir.is_dir():
        meta = _bag_metadata(bag_dir)
        if meta is None:
            bag_index = {"included": False,
                         "why": "bag/ has no readable metadata.yaml: the "
                                "recording was not closed (still running, or "
                                "killed)"}
        else:
            binding, why = bag_binding(meta, episode_start_ns(events))
            bag_index = {"included": binding != "refused", "binding": binding,
                         "why": why, **{k: meta[k] for k in (
                             "storage_identifier", "starting_time_ns",
                             "duration_ns", "message_count", "topics")}}
            if binding != "refused":
                for f in sorted(bag_dir.rglob("*")):
                    if f.is_file():
                        rel = f.relative_to(run).as_posix()
                        members[EPISODE + rel] = f.read_bytes()

    # The policy has to be the one that actually governed this flight. Without
    # this, any policy bundles with any episode and `verify_replay` still says
    # yes, because the KPI recompute uses whatever priorities it is handed - and
    # it cannot notice, because `kpi.compute` treats an unknown rule_id as P0
    # (guardrail/kpi.py), so substituting a foreign policy changes no KPI field
    # at all. The run's own manifest records the hash that settles it.
    #
    # The guard used to be skipped entirely when manifest.json was absent, which
    # EPISODE_FILES permits - and a real scored flight then bundled cleanly under
    # each of the 26 other policies on disk. A run that carries KPI figures must
    # carry the manifest that binds them to a policy; one that carries no figures
    # may be bundled unbound, and says so in the index.
    run_manifest = members.get(EPISODE + "manifest.json")
    has_kpi = (EPISODE + "kpi.json") in members
    policy_binding = "manifest"
    flown = flown_form = None
    if run_manifest is not None:
        flown = json.loads(run_manifest).get("policy_hash")
        flown_form = policy.hash_form(flown) if flown else None
        if flown and flown_form is None:
            raise ValueError(
                f"{run.name} was flown under policy {flown}, but the policy "
                f"passed here hashes to {policy.policy_hash}. A replay bundle "
                f"must carry the policy that governed the episode.")
        if not flown:
            policy_binding = "unverified"
    elif has_kpi:
        raise ValueError(
            f"{run.name} has kpi.json but no manifest.json, so nothing binds "
            f"its KPI figures to a policy. Any policy would bundle and verify "
            f"clean. Bundle the manifest, or bundle the episode without its "
            f"KPI table.")
    else:
        policy_binding = "unverified"

    # The ground the run flew over, carried (THE GROUND A RUN FLEW OVER).
    ground_index, ground_members = _ground_member(
        _json_or_none(members.get(EPISODE + "metrics.json")),
        Path(ground_root) if ground_root is not None else _REPO_ROOT)
    members.update(ground_members)

    sgn = _resolve_signer(signer)
    members[POLICY + "ir.json"] = policy.canonical_bytes()
    members[POLICY + "manifest.json"] = json.dumps(
        manifest_for(policy, changelog,
                     signed_by=sgn.identity if sgn else None),
        indent=2, sort_keys=True).encode()

    index = {
        "kind": "vla-guardrail-replay",
        # 2: canonical v2 IR, 64-hex policy_hash, optional Ed25519 signature.
        "version": 2,
        "run": run.name,
        "policy_id": policy.policy_id,
        "policy_hash": policy.policy_hash,
        # The hash the EPISODE recorded, and which form it is in. A run flown
        # before 2026-10-06 carries a 16-hex legacy form of the same policy.
        "flown_policy_hash": flown,
        "flown_hash_form": flown_form,
        "changelog": changelog,
        # "manifest" = the episode's own manifest agreed this policy governed it.
        # "unverified" = nothing in the episode binds it to any policy; the
        # bundle is still honest, and verify_replay says so out loud.
        "policy_binding": policy_binding,
        "members": {k: _digest(v) for k, v in sorted(members.items())},
        # Every generation the episode flew under (empty for runs written
        # before 2026-10-06, which kept only the last policy).
        "generations": generations,
        # The episode the log, metrics and KPI table were checked to belong
        # to, and how ("episode" = every row carries its id; "unverified" =
        # an id-less log from before 2026-10-07; "none" = no EpisodeRecord).
        "episode_id": episode_start_ns(events),
        "log_binding": ep_binding,
    }
    if bag_index is not None:
        index["bag"] = bag_index
    if ground_index is not None:
        index["ground"] = ground_index
    if policy_source is not None:
        index["policy_source"] = policy_source
    index_bytes = json.dumps(index, indent=2, sort_keys=True).encode()
    signature = signature_text(_digest(index_bytes), sgn, index_bytes)

    with open(out, "wb") as fh:
        with gzip.GzipFile(fileobj=fh, mode="wb", mtime=0, filename="") as gz:
            with tarfile.open(fileobj=gz, mode="w") as tar:
                for name, data in sorted(members.items()):
                    _add(tar, name, data)
                _add(tar, INDEX_NAME, index_bytes)
                _add(tar, SIGNATURE_NAME, signature)
    return out


def read_replay(path: str | Path,
                trust_store: str | Path | dict | None = None) -> dict[str, Any]:
    """Open a bundle, check every digest and the signature, and return its parts.

    Raises `ValueError` on the first member whose bytes do not match the index,
    naming it, and on an Ed25519 signature that is present and wrong. Returns
    `{"index", "policy", "hash_form", "signature", "rows", "metrics", "kpi",
    "manifest"}`; `signature` is `{"status", "signed_by", "detail", "chain",
    "authority", "retired_on"}` with one of the statuses (and of the chain
    statuses) defined in `guardrail/bundle.py`.
    """
    with tarfile.open(path, "r:gz") as tar:
        index_bytes = _read(tar, INDEX_NAME)
        digest, signed_by, sig_hex = parse_signature(
            _read(tar, SIGNATURE_NAME).decode())
        if not digest or digest != _digest(index_bytes):
            raise ValueError(
                f"{path}: signature does not match the index; the bundle has "
                f"been modified or truncated.")
        # verify_signer: the signature AND the signer's standing (its authority
        # listed, its certificate chained where `cryptography` is). A replay
        # bundle ships no certificate and its index states no issue time, so
        # a certified signer is held to the certificate the trust store pins
        # and a retired identity is accepted with the detail saying so.
        res = verify_signer(signed_by, sig_hex, index_bytes, trust_store)
        status, detail = res.status, res.detail
        if status == SIG_BAD:
            raise ValueError(
                f"{path}: signature check failed - {detail}. The index was "
                f"rewritten after signing.")
        index = json.loads(index_bytes)
        declared = index.get("members") or {}

        # Everything the archive holds must be declared. Iterating the INDEX
        # alone left an undeclared member neither digested nor rejected, while
        # the docstring said "check every digest" - so a bundle could carry a
        # second KPI table, another policy IR, or an operator's note that no
        # digest and no signature ever covered.
        in_archive = {m.name for m in tar.getmembers() if m.isfile()}
        undeclared = sorted(in_archive - set(declared) - {INDEX_NAME,
                                                          SIGNATURE_NAME})
        if undeclared:
            raise ValueError(
                f"{path}: archive carries {len(undeclared)} member(s) the index "
                f"does not declare, so nothing covers them: "
                f"{', '.join(undeclared)}.")

        # Required members are checked BEFORE use, so a bundle without the log
        # says so instead of dying on a bare KeyError deep inside the parse -
        # the same reason `_read` exists.
        for req in (POLICY + "ir.json", EPISODE + "flight_log.jsonl"):
            if req not in declared:
                raise ValueError(
                    f"{path}: the index does not declare {req!r}, which every "
                    f"replay bundle must contain.")

        blobs: dict[str, bytes] = {}
        for name, want in declared.items():
            data = _read(tar, name)
            got = _digest(data)
            if got != want:
                raise ValueError(
                    f"{path}: member {name!r} does not match its digest "
                    f"(index {want[:12]}..., archive {got[:12]}...).")
            blobs[name] = data

    def _json(name, default=None):
        b = blobs.get(name)
        return default if b is None else json.loads(b)

    # model_validate, not load_policy: the IR is already projected and
    # validated, exactly as load_bundle does it - in the era its manifest
    # names (manifest_for records the schema the IR is a document of): a
    # bundle packed before IR schema 4.0.0, or packing a policy of that era,
    # may leave a rule's `scope` out, and hashes as it was packed.
    pman = _json(POLICY + "manifest.json", {})
    policy = Policy.model_validate(
        _json(POLICY + "ir.json"),
        context=era_context(pman.get("ir_schema_version") if isinstance(pman, dict) else None))
    # A recorded episode is re-flown as it flew, in the legacy metre form if
    # it was stored in it: a declared read (Shield.__init__, WP1-14).
    mark_legacy_read(policy)
    form = policy.hash_form(index.get("policy_hash"))
    if form is None:
        raise ValueError(
            f"{path}: the policy rebuilt from ir.json hashes to "
            f"{policy.policy_hash}, but the index says {index.get('policy_hash')}"
            f" - under no form this code knows.")
    rows = [json.loads(line) for line
            in blobs[EPISODE + "flight_log.jsonl"].decode("utf-8").splitlines()
            if line.strip()]
    gen_blobs = {n[len(EPISODE):]: b for n, b in blobs.items()
                 if n.startswith(EPISODE) and _is_generation_file(n[len(EPISODE):])}
    _, gen_policies, gen_problems = generation_table(gen_blobs)
    return {"index": index, "policy": policy, "hash_form": form,
            # chain / authority / retired_on (2026-11-16): what verify_signer
            # established about the signer, as a policy bundle's record has.
            "signature": {"status": status, "signed_by": signed_by,
                          "detail": detail, "chain": res.chain,
                          "authority": res.authority, "retired_on": res.retired_on},
            "rows": rows,
            "metrics": _json(EPISODE + "metrics.json", {}),
            "kpi": _json(EPISODE + "kpi.json"),
            "manifest": _json(EPISODE + "manifest.json"),
            "audit": _jsonl(_audit_member(blobs)[1]),
            "events": _jsonl(blobs.get(EPISODE + "events.jsonl")),
            "trajectory": _json(EPISODE + "trajectory.json"),
            "generation_policies": gen_policies,
            "generation_problems": gen_problems,
            # The carried ground file's bytes (THE GROUND A RUN FLEW OVER),
            # None for a bundle without one.
            "ground_bytes": (blobs.get(index["ground"]["member"])
                             if isinstance(index.get("ground"), dict)
                             and index["ground"].get("member") else None),
            "bag_files": sorted(n for n in blobs
                                if n.startswith(EPISODE + BAG_DIR + "/"))}


def verify_replay(path: str | Path,
                  trust_store: str | Path | dict | None = None,
                  *, require_signature: bool = False
                  ) -> tuple[bool, list[str]]:
    """Can the bundle still produce the numbers it ships? `(ok, reasons)`.

    Digests, the signature, the policy round-trip, and then the part that earns
    the name: the KPIs are recomputed from the archived log and compared to the
    archived KPI table. `True` with an empty list means a reader can re-derive
    every contractual figure in the bundle from the bundle alone AND its
    signature verified against a trusted key. Any weaker signature status is
    reported as a note, never passed over in silence.

    `require_signature=True` is for KPI evidence: a keyless or unverified
    bundle is then REFUSED rather than noted. Keyless bundles stay readable by
    default because four tracked ones predate the key, but the downgrade a
    forger can perform on any bundle (drop the Ed25519 line and swap the
    signer for the keyless placeholder) cannot pass a check that demands a
    signature.
    """
    try:
        got = read_replay(path, trust_store)
    except (ValueError, KeyError, tarfile.TarError, OSError) as exc:
        return False, [str(exc)]
    if not got["rows"]:
        # write_replay refuses this since 2026-10-19; a bundle written before,
        # or by other code, must not "re-derive" compute([])'s 0.0 escape rate.
        return False, ["the flight log holds no rows: nothing was recorded, so "
                       "there is nothing to replay"]

    flown = (got["manifest"] or {}).get("policy_hash")
    if flown and not got["policy"].matches_hash(flown):
        return False, [f"episode flown under policy {flown}, bundle carries "
                       f"{got['policy'].policy_hash}"]

    notes = []
    sig = got["signature"]
    if require_signature and sig["status"] != SIG_VERIFIED:
        return False, [f"signature {sig['status'].upper()}: {sig['detail']} - "
                       f"a signed bundle was required (KPI evidence), and a "
                       f"keyless or unverified one cannot rule out a "
                       f"consistent forgery"]
    if sig["status"] != SIG_VERIFIED:
        notes.append(
            f"signature {sig['status'].upper()}: {sig['detail']}"
            + (" - a keyless digest catches accident, not a consistent forgery"
               if sig["status"] == "unsigned" else ""))
    if got["index"].get("policy_binding") != "manifest":
        notes.append("policy binding UNVERIFIED: the episode carries no "
                     "manifest recording which policy governed it, so the KPI "
                     "recompute below is against a policy nothing confirms")

    # Every policy generation the episode flew under (WP2-15). A log row or
    # an audit record naming a hash that none of the archived generations
    # has means the bundle cannot say which rules governed that tick.
    gens = got["generation_policies"]
    if got["generation_problems"]:
        return False, got["generation_problems"]
    if gens:
        last = gens[max(gens)]
        if not got["policy"].matches_hash(last.policy_hash):
            return False, [f"the bundle's policy {got['policy'].policy_hash} is "
                           f"not its last archived generation "
                           f"(g{last.generation}, {last.policy_hash})"]
        for label, recs in (("flight log", got["rows"]),
                            ("audit log", got["audit"])):
            stray = unbound_policy_hashes(recs, gens)
            if stray:
                return False, [f"the {label} names policy hash(es) "
                               f"{', '.join(stray)} that no archived "
                               f"generation has"]
        table = sorted(got["index"].get("generations") or [],
                       key=lambda r: r.get("generation", 0))
        missing_csp = [r.get("generation") for r in table if not r.get("csp")]
        for n in missing_csp:
            why = next((e.get("error") for e in got["events"]
                        if e.get("kind") == "csp_failed"
                        and e.get("generation") == n), None)
            notes.append(f"generation {n} has no CSP on file"
                         + (f": {why}" if why else " and no event says why"))
    else:
        # A bundle from before 2026-10-06 archives only the final policy. Its
        # logs are fully bound when they name only that policy; any other
        # hash they name belongs to an earlier generation nobody kept.
        stray = unbound_policy_hashes(got["rows"] + got["audit"],
                                      {0: got["policy"]})
        if stray:
            notes.append(
                f"no per-generation policies archived (written before "
                f"2026-10-06, or by a rail that keeps none): the logs also "
                f"name {', '.join(stray)}, which the bundle cannot show")

    # One finished episode: the archived log, metrics and KPI table carry the
    # archived events' episode id, and the events say the mission ended.
    ep_binding, ep_problems, ep_notes = episode_binding(
        got["events"], got["rows"], got["metrics"], got["kpi"],
        audit=got["audit"])
    if ep_problems:
        return False, ep_problems
    notes += ep_notes
    if ep_binding == "unverified":
        notes.append("episode binding UNVERIFIED: the flight log carries no "
                     "episode id (written before 2026-10-07), so only the "
                     "writer's file-time check tied it to this episode's events")
    bag = got["index"].get("bag")
    if bag and bag.get("included"):
        empty = sorted(t for t, n in (bag.get("topics") or {}).items() if not n)
        if empty:
            notes.append(f"rosbag topics with 0 messages: {', '.join(empty)}")
        if bag.get("binding") != "episode":
            notes.append(f"rosbag binding {str(bag.get('binding')).upper()}: "
                         f"{bag.get('why')}")
    elif bag:
        notes.append(f"rosbag NOT included: {bag.get('why')}")

    # THE GROUND A RUN FLEW OVER: the carried file is the one the run
    # recorded, and its heights re-derive from it.
    ref = run_ground_ref(got["metrics"])
    gidx = got["index"].get("ground")
    if isinstance(gidx, dict) and gidx.get("carried"):
        data = got.get("ground_bytes")
        if data is None or _digest(data) != gidx.get("sha256"):
            return False, [f"the carried ground {gidx.get('member')} does not hash to "
                           f"the index's {gidx.get('sha256')}"]
        if ref is None or ref.get("sha256") != gidx.get("sha256") \
                or ref.get("path") != gidx.get("path"):
            return False, [f"the carried ground {gidx.get('path')} ({gidx.get('sha256')}) "
                           f"is not the one the run's metrics.json names ({ref})"]
        try:
            ground = replay_ground(got)
        except (ValueError, OSError, KeyError) as exc:
            return False, [f"the carried ground {gidx.get('path')} cannot be placed in "
                           f"the bundle policy's frame: {type(exc).__name__}: {exc}"]
        n, bad_row = _ground_rows_problem(got["rows"], ground)
        if bad_row:
            return False, [f"a row's height above the carried ground does not "
                           f"re-derive: {bad_row}"]
        notes.append(f"ground {gidx.get('path')} carried (sha256 {gidx.get('sha256')}): "
                     f"{n} row height(s) above it re-derived from msl_m")
    elif isinstance(gidx, dict):
        notes.append(f"ground NOT carried: {gidx.get('why')}")
    elif ref is not None:
        notes.append(f"the run flew over the ground {ref.get('path')} (sha256 "
                     f"{ref.get('sha256')}) and this bundle does not carry it (written "
                     f"before 2026-11-18): its heights cannot be re-derived from it")

    stored = got["kpi"]
    if stored is None:
        # Honest, and not a failure: an episode may be bundled before it is
        # scored. Say so rather than passing silently.
        return True, notes + ["no kpi.json in the bundle; nothing to re-derive"]

    fresh = compute(got["rows"], rule_priorities(got["policy"]), got["metrics"])

    # A name in VERIFIED_KPI_FIELDS that neither side has is a typo in this
    # module, not a property of the bundle - and skipping it silently is how
    # two of the grant's KPIs went unchecked for a day. Fail loudly instead.
    unknown = [f for f in VERIFIED_KPI_FIELDS
               if f not in stored and f not in fresh]
    if unknown:
        return False, [f"VERIFIED_KPI_FIELDS names {len(unknown)} field(s) that "
                       f"neither the stored table nor compute() produces, so "
                       f"they were never compared: {', '.join(unknown)}"]

    bad = []
    for field in VERIFIED_KPI_FIELDS:
        if field not in stored:
            # Present in compute() but not in this (older) stored table. Worth
            # saying; not a mismatch. Unless the log cannot give it either
            # (compute()'s None, e.g. p0_ticks_blind on rows that never carried
            # `off_map`): then there was nothing to re-derive on either side.
            if fresh.get(field) is not None:
                notes.append(f"{field}: absent from the bundle's KPI table, so it "
                             f"could not be re-derived")
            continue
        a, b = stored.get(field), fresh.get(field)
        if isinstance(a, float) and isinstance(b, float):
            if abs(a - b) > 1e-9:
                bad.append(f"{field}: bundle {a}, recomputed {b}")
        elif a != b:
            bad.append(f"{field}: bundle {a!r}, recomputed {b!r}")
    return (not bad), (bad if bad else notes)


def kpi_evidence_grade(graded: bool, why: list[str], bundle: str | Path,
                       trust_store: str | Path | dict | None = None
                       ) -> tuple[bool, list[str]]:
    """The KPI grade, once the run's bundle has been checked AS EVIDENCE.

    `is_kpi_grade` judges the manifest; it cannot see the bundle. A run it
    passes is still demoted here if its bundle does not verify with a
    trusted signature (`require_signature=True`): a keyless bundle cannot
    rule out a consistent forgery, and until 2026-10-07 no KPI path asked
    for the signature at all, so `require_signature` existed and protected
    nothing. Returns `(graded, why)`; a run that was not graded is returned
    unchanged (its bundle is still verified by the caller, for the notes).
    """
    if not graded:
        return False, list(why)
    ok, notes = verify_replay(bundle, trust_store, require_signature=True)
    if ok:
        return True, list(why)
    return False, list(why) + [
        "its replay bundle cannot serve as KPI evidence: "
        + (notes[0] if notes else "verification refused it")]


# --------------------------------------------------------------------------- #
# Writing an episode directory the bundle can trust
# --------------------------------------------------------------------------- #

def rotate_stale_episode(run_dir: str | Path,
                         stamp: str | None = None) -> list[str]:
    """Move an earlier episode's files out of the way, never append to them.

    A run tag is reused on purpose (the A/B arms always write
    `ros2_shield_on`), and every other file in the directory is rewritten by
    the next flight - but `AuditLogger` APPENDS, so `ros2_shield_on/audit.jsonl`
    held records from three dates and `ros2_shield_on_dynamic/audit.jsonl` from
    four (audit card WP4-20). The per-generation files would mix in the same
    way, and so would the log, metrics, KPI table, manifest, report and the
    old bundle when a re-run dies before rewriting them (`STALE_PATTERNS`).
    Nothing is deleted: the stale files go to `_previous/<UTC stamp>/`.
    The rosbag directory is not touched here; the rail's script moves it
    before it starts recording, and `write_replay` refuses a bag that does
    not overlap the episode.
    """
    run = Path(run_dir)
    if not run.is_dir():
        return []
    stale = sorted({p for pat in STALE_PATTERNS for p in run.glob(pat)
                    if p.is_file()})
    if not stale:
        return []
    stamp = stamp or datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    dest = run / PREVIOUS_DIR / stamp
    dest.mkdir(parents=True, exist_ok=True)
    moved = []
    for p in stale:
        shutil.move(str(p), str(dest / p.name))
        moved.append(p.name)
    return moved


def episode_row_fields(shield, state, policy,
                       episode_id: int | None = None) -> dict[str, Any]:
    """The per-tick fields the KPIs need and the rails did not log.

    unsafe / unsafe_rules  is the POSITION illegal whatever the vehicle does
                           next (`Shield.state_is_unsafe`). Mean time to safe
                           is measured from this; without it the ROS rail
                           reported "not measurable" (audit card WP3-17).
    policy_hash / generation  the policy in force on this tick, so a row is
                           bound to one archived generation (WP4-13, WP2-15).
    shield_ms              the Shield's own wall time for this tick's
                           `filter()` call (WP3-13: the 100 ms budget).
    episode_id             `EpisodeRecord.episode_id`, when given, so the row
                           is bound to one episode (see "ONE EPISODE, NOT TWO").
    Call it AFTER `shield.filter()` for the tick.
    """
    unsafe = shield.state_is_unsafe(state)
    hist = shield.history
    out = {
        "unsafe": bool(unsafe),
        "unsafe_rules": sorted({v.rule_id for v in unsafe}),
        "policy_hash": policy.policy_hash,
        "generation": policy.generation,
        "shield_ms": round(hist[-1].elapsed_ms, 3) if hist else None,
    }
    if episode_id is not None:
        out["episode_id"] = episode_id
    return out


SETPOINTS = ("pass", "brake", "none")


def flown_fields(shield, state, decision, *, shield_on: bool,
                 setpoint: str = "pass") -> dict[str, Any]:
    """What was actually FLOWN on this tick, and the Shield's check on it.

    `setpoint` is what the rail sent to the autopilot:
      pass   the Shield's output (Shield on) or the VLA's raw action (Shield
             off): `emitted_violations` is the re-check of that action, or the
             raw action's own violations when the Shield is off - which is
             what earns the control arm its escapes;
      brake  the zero action the escalation FSM sends in Brake: its
             violations are those of standing still here
             (`Shield.state_is_unsafe`), not those of `decision.emitted`;
      none   nothing was sent - the autopilot (a GeoFence RTL, a fail-safe)
             or a fault holds the aircraft. `flown` is False and
             `emitted_violations` is empty: no VLA action was flown, so none
             can have escaped.

    Until 2026-10-07 both rails wrote the raw action's violations on every
    shield-off tick, flown or not, so 250 of the 283 "escapes" of the
    shield-off GeoFence run were ticks on which ArduPilot's RTL flew the
    aircraft and the rail streamed nothing.
    """
    if setpoint not in SETPOINTS:
        raise ValueError(f"setpoint {setpoint!r} is not one of {SETPOINTS}")
    if setpoint == "none":
        return {"flown": False, "emitted_violations": []}
    if setpoint == "brake":
        found = shield.state_is_unsafe(state)
    else:
        found = decision.emitted_violations if shield_on else decision.violations
    return {"flown": True,
            "emitted_violations": [v.model_dump() for v in found]}


# The keep-out zone types whose dwell every rail reports as `nfz_s`.
DWELL_ZONE_TYPES = ("polygon_fence", "circle_fence", "dynamic_nfz")


def _clock_reading(value) -> datetime | None:
    if value is None or isinstance(value, datetime):
        return value
    try:
        return datetime.fromisoformat(str(value))
    except ValueError:
        return None


def zone_dwell(shield, points, tick_s: float, *,
               live_from: dict[str, float] | None = None,
               clock_key: str | None = None,
               point_s: list[float] | None = None) -> dict[str, Any]:
    """Time spent inside keep-out zones (`nfz_s`), read from the Shield's own
    rule checker, the same way on every rail.

    One count per (point, zone) whose AUTHORED polygon holds the point (not
    its margin ring) while the point is inside the zone's altitude band -
    `Shield.rule_status`'s `inside` and `in_band` - for every polygon_fence,
    circle_fence and dynamic_nfz that does not move; the count times
    `tick_s` is `nfz_s`. This is demo/follow_vlm.py's count (2026-10-07),
    moved here so every rail runs it. Until 2026-10-11 every other rail
    walked `policy.by_type(PolygonFence)`, and a DynamicNFZ is not a
    PolygonFence: time inside a declared dynamic_nfz scored 0 s without a
    word, which is why models.FLIGHT_HELD_TYPES holds that type back.

    A MOVING dynamic_nfz is not counted: rule_status places it where it is
    at the END of the flight, not where it was at each point. It is named in
    `nfz_moving_not_counted` instead of scoring zero. The rule set is the
    Shield's at the end of the flight, so a zone removed before then is not
    counted.

    Time windows and switches: with `clock_key`, each point carries the rail's
    rule-clock reading under that key (an ISO string or a datetime; since
    2026-10-12 both SITL rails record it, "clock" on each trajectory point),
    and a zone counts at a point only while it is in force at that reading,
    decided by the Shield's own rule clock (`Shield.rule_clock`, the one
    implementation, guardrail/shield.py RuleClock) on the end-of-flight
    rule set. Time inside a zone that was off is reported apart, as
    `nfz_off_by_clock_s`. Until that date the rails flew with no clock, so
    every zone was in force whenever the aircraft was in it; without
    `clock_key`, or at a point without a reading, that is still the count, as
    in follow_vlm: too high, never too low. A switch hot-applied mid-flight is
    read with its own window over the whole flight.

    `points` are dicts with x, y, up (and t, in the units of `live_from`).
    `live_from` maps a zone hot-applied mid-flight to the time it went live;
    points before it are not counted for that zone. A zone hot-applied with
    no entry here (one posted over the REST API, whose time the rail does
    not know) is counted over the whole flight - too high, never too low.
    An id in `live_from` that the Shield does not hold is named in
    `nfz_live_from_unknown`, not dropped.

    `point_s` (opt-in, 2026-10-19): each point's own duration in seconds, as
    long as `points`; a counted point then adds its duration, not `tick_s`,
    to nfz_s, nfz_by_zone_s and nfz_off_by_clock_s (nfz_ticks stays the
    count). A rail whose loop does not hold its period - the Project AirSim
    + ArduPilot node ran at 9.16 Hz, so count x 0.1 s read 279 ticks as
    27.9 s against 30.4 s of their timestamps - passes its points' times to
    the next point. Without it, the count times `tick_s`, as every rail had.

    Returns nfz_s, nfz_ticks, nfz_by_zone_s, nfz_first_index (the first
    point inside a counted zone, or None), nfz_counted_zones,
    nfz_moving_not_counted and nfz_live_from_unknown; with `clock_key` also
    nfz_off_by_clock_s (by zone) and nfz_points_without_clock.
    """
    from .models import State
    tick_s = float(tick_s)
    if not (tick_s > 0.0 and tick_s < float("inf")):
        raise ValueError(f"tick_s must be a positive number of seconds, got {tick_s!r}")
    points = list(points)
    if point_s is not None:
        point_s = [float(v) for v in point_s]
        if len(point_s) != len(points) or not all(
                v >= 0.0 and v < float("inf") for v in point_s):
            raise ValueError(f"point_s must hold one finite duration >= 0 per point "
                             f"({len(points)}), got {len(point_s)}")
    live_from = dict(live_from or {})
    fences = list(shield.ir.fences)
    moving = sorted({r.rule.id for r in fences if r.moving})
    counted = [r.rule.id for r in fences
               if not r.moving and r.rule.type in DWELL_ZONE_TYPES]
    known = {r.rule.id for r in fences}
    rule_clock_on = None
    if clock_key is not None:
        # The flight's Shield's own rule clock (Shield.rule_clock), the one
        # implementation; until 2026-11-03 the compiler's copy of it.
        rule_clock_on = shield.rule_clock.on
    by_zone: dict[str, int] = {}
    off_by_clock: dict[str, int] = {}
    # The same, in seconds, with point_s.
    by_zone_t: dict[str, float] = {}
    off_by_clock_t: dict[str, float] = {}
    no_reading = 0
    first = None
    for i, p in enumerate(points):
        st = State(x=float(p["x"]), y=float(p["y"]), up=float(p["up"]))
        when = _clock_reading(p.get(clock_key)) if clock_key is not None else None
        no_reading += int(clock_key is not None and when is None)
        for r in shield.rule_status(st):
            if r["type"] not in DWELL_ZONE_TYPES or r["id"] in moving:
                continue
            if not (r.get("inside") and r.get("in_band")):
                continue
            t0 = live_from.get(r["id"])
            if t0 is not None:
                if p.get("t") is None:
                    raise ValueError(f"point {i} has no 't', so whether zone "
                                     f"{r['id']!r} (live from {t0}) was in "
                                     f"force there cannot be decided")
                if float(p["t"]) < float(t0):
                    continue
            if when is not None and not rule_clock_on(r["rule"], when):
                off_by_clock[r["id"]] = off_by_clock.get(r["id"], 0) + 1
                if point_s is not None:
                    off_by_clock_t[r["id"]] = off_by_clock_t.get(r["id"], 0.0) + point_s[i]
                continue
            by_zone[r["id"]] = by_zone.get(r["id"], 0) + 1
            if point_s is not None:
                by_zone_t[r["id"]] = by_zone_t.get(r["id"], 0.0) + point_s[i]
            if first is None:
                first = i

    def secs(counts: dict, times: dict) -> dict:
        return ({k: round(v * tick_s, 3) for k, v in sorted(counts.items())}
                if point_s is None else {k: round(v, 3) for k, v in sorted(times.items())})
    n = sum(by_zone.values())
    out = {"nfz_s": n * tick_s if point_s is None else sum(by_zone_t.values()),
           "nfz_ticks": n,
           "nfz_by_zone_s": secs(by_zone, by_zone_t),
           "nfz_first_index": first,
           "nfz_counted_zones": counted,
           "nfz_moving_not_counted": moving,
           "nfz_live_from_unknown": sorted(k for k in live_from if k not in known)}
    if clock_key is not None:
        out["nfz_off_by_clock_s"] = secs(off_by_clock, off_by_clock_t)
        out["nfz_points_without_clock"] = no_reading
    return out


# --------------------------------------------------------------------------- #
# The rule clock a flight rail gives its Shield and every generation's CSP
# --------------------------------------------------------------------------- #
#
# Until 2026-10-12 no flight rail passed a clock: Shield(now=None) holds every
# scheduled rule in force and ignores every time_window_switch's window, and
# each CSP was compiled with no clock either, so time windows and switches did
# nothing in flight (the stress harness alone gave them one, its scenario
# clock). `rule_clock` builds the ONE callable a rail hands to `rail_shield`
# (`clock=`) and to `EpisodeRecord` (`clock=`), and the record of which clock
# it is (`EpisodeRecord(clock_record=...)`, metrics.json `rule_clock`).
#
# The reading is the policy's local time, as Shield(now=...) and the compiler
# take it (guardrail/compiler.py `_issue_stamp`: no time zone is stored in a
# policy). The WSL rails run on UTC and Windows on +08:00, so the machine's
# own local time is never used: the wall clock is read in the mission's time
# zone, by default Taiwan's (the lab's and every shipped geographic policy's),
# and the record says which zone and why.

# Taiwan has kept UTC+08:00 with no daylight saving since 1979, so a fixed
# offset is exact and needs no time-zone database (Windows ships none, and
# `tzdata` is not installed in either environment here).
DEFAULT_RULE_TZ = "+08:00"
DEFAULT_RULE_TZ_NAME = "Asia/Taipei (UTC+08:00, no daylight saving)"
_OFFSET_RE = re.compile(r"^(?:UTC|GMT)?([+-])(\d{1,2})(?::?(\d{2}))?$")


def parse_clock_start(text: str | datetime) -> datetime:
    """`--clock-start` as a datetime: ISO 8601, a trailing "Z" accepted on
    Python 3.10 too. An offset, when written, is kept (the reading is that
    zone's wall time, as the stress harness keeps a scenario's clock_start)."""
    if isinstance(text, datetime):
        return text
    s = str(text).strip()
    try:
        return datetime.fromisoformat(s[:-1] + "+00:00" if s.endswith("Z") else s)
    except ValueError:
        raise ValueError(f"--clock-start must be ISO 8601 (e.g. "
                         f"2026-10-12T17:29:50), got {text!r}") from None


def rule_tz(spec: str | None = None) -> tuple[Any, str, str]:
    """`(tzinfo, label, source)` for the mission's time zone. `spec` is a UTC
    offset ("+08:00", "-0530", "UTC", "Z") or an IANA name (needs a time-zone
    database: on Windows the `tzdata` package); None is DEFAULT_RULE_TZ. An
    unknown name is refused, never replaced by the machine's zone."""
    from datetime import timedelta
    source = "argument" if spec else "default"
    s = (spec or DEFAULT_RULE_TZ).strip()
    if s.upper() in ("UTC", "Z", "GMT"):
        return timezone.utc, "UTC", source
    m = _OFFSET_RE.match(s)
    if m:
        sign = 1 if m.group(1) == "+" else -1
        hours, mins = int(m.group(2)), int(m.group(3) or 0)
        if hours > 14 or mins > 59:
            raise ValueError(f"time zone offset {spec!r} is out of range")
        tz = timezone(sign * timedelta(hours=hours, minutes=mins))
        label = f"{m.group(1)}{hours:02d}:{mins:02d}"
        if label == DEFAULT_RULE_TZ:
            label = f"{label} ({DEFAULT_RULE_TZ_NAME})"
        return tz, label, source
    try:
        from zoneinfo import ZoneInfo
        return ZoneInfo(s), s, source
    except Exception as exc:                              # noqa: BLE001
        raise ValueError(
            f"time zone {spec!r} is neither a UTC offset (+08:00) nor a zone "
            f"this machine's time-zone database knows ({type(exc).__name__}); "
            f"pass an offset") from None


def rule_clock(start: str | datetime | None = None, *,
               elapsed: Callable[[], float | None] | None = None,
               tz: str | None = None,
               wall: Callable[[Any], datetime] | None = None
               ) -> tuple[Callable[[], datetime], dict[str, Any]]:
    """`(clock, record)`: the rule clock of one flight, and what it is.

    With `start` (the rails' `--clock-start`) the clock is SCRIPTED: it reads
    `start` plus the mission time `elapsed()` returns (None before the
    mission starts, read as 0 s). It advances with the rail's mission clock,
    which is simulated time when SIM_SPEEDUP is 1 (the KPI condition), so a
    flight that starts at 17:29:50 crosses a 17:30 window edge 10 s in, the
    way the stress harness's scenario clock does.

    Without it the clock is the WALL clock in the mission's time zone
    (`rule_tz(tz)`), read as naive local time on every call. `wall` replaces
    datetime.now (tests). The record names the kind, the start or the zone
    and where each came from, and the first reading."""
    if start is not None:
        t0 = parse_clock_start(start)
        if elapsed is None:
            raise ValueError("a scripted rule clock needs the rail's mission "
                             "time (elapsed) to advance with")

        def scripted() -> datetime:
            from datetime import timedelta
            s = elapsed()
            return t0 + timedelta(seconds=float(s or 0.0))
        return scripted, {
            "kind": "scripted", "start": t0.isoformat(),
            "source": "--clock-start",
            "advances_with": "the rail's mission time (simulated time at "
                             "SIM_SPEEDUP 1); reads the start until the "
                             "mission starts"}
    zone, label, source = rule_tz(tz)
    now = wall or (lambda z: datetime.now(z))

    def wall_clock() -> datetime:
        return now(zone).replace(tzinfo=None)
    return wall_clock, {
        "kind": "wall", "tz": label,
        "tz_source": ("--clock-tz" if source == "argument" else
                      "default: the mission's time zone (no --clock-tz)"),
        "first_reading": wall_clock().isoformat(timespec="seconds"),
        "note": "no --clock-start: time windows and switches are evaluated "
                "on the wall clock in this zone, read as naive local time"}


# PathRepair on the FOLLOW / perception rails (demo/vla_fly.py,
# demo/follow_vlm.py, demo/pas_ardupilot/perception_node.py,
# sitl/run_sitl_demo.py): OFF, the chain each of them flew before
# 2026-11-17. PathRepair joined the Shield's default chain that day (WP3-06),
# and in chain mode it acts only round a subject's stand-off ring - which is
# exactly what these rails feed. On the 8 Oct follow-car flight's tick 201 it
# supersedes StandoffHold and flies a 2.64 m/s detour in place of the hold's
# slowdown (tests/test_shield.py). No follow figure (the stand-off feed's,
# agx_follow's, the follow scoring) has been re-measured closed-loop with it,
# so these rails keep it off until one is. The KPI rail
# (sitl/ros2_shield_node.py, --path-repair on by default) and the headless
# library fly it. tools/replay_standoff_feed.py --path-repair on is the
# open-loop A/B.
FOLLOW_RAIL_PATH_REPAIR = False


def rail_shield(policy: Policy, *, lookahead_s: float, dt: float,
                clock: Callable[[], datetime] | None = None, **kw):
    """A flight rail's Shield, without an escalation FSM of its own.

    The rail runs THE FSM itself, fed with what only the rail sees (the
    autopilot's mode, home reached, landed, a takeover); a second FSM inside
    the Shield, stepping on the same decisions without those inputs, made the
    audit disagree with the flight log (module docstring, "One escalation FSM
    per rail"). A Shield that has no `escalation` parameter has no FSM to
    switch off.

    `clock` is the rail's rule clock (`rule_clock`), the same callable the
    rail gives `EpisodeRecord`, so the Shield and every generation's CSP read
    one clock. None keeps the Shield clockless (every scheduled rule in
    force), which is what every rail flew until 2026-10-12."""
    from .shield import Shield
    if "escalation" in inspect.signature(Shield).parameters:
        kw.setdefault("escalation", False)
    if clock is not None:
        kw["now"] = clock
    return Shield(policy, lookahead_s=lookahead_s, dt=dt, **kw)


# The flight-log row key of the pipe the Shield read on that tick (PipeRecorder,
# 2026-11-21, WP4-11b).
PIPE_ROW_KEY = "note_flown"


class PipeRecorder:
    """A rail's pipe clock that records what the Shield read of it, so the
    open-loop replay can rebuild the pipe (WP4-11b, 2026-11-21).

    WHY. A rail hands the Shield what it SENT each tick (`Shield.note_flown`)
    on a real-time pipe clock (`pipe_clock`). The Shield reads that record
    while the GPS fix is lost or the autopilot's estimator is unhealthy (its
    dead reckoning, X8's input: `Shield._position_verdict`), and on every tick
    under a clearance response (`clear_response`, the setpoints still acting
    within the vehicle's reaction time). Neither the setpoint sent nor the
    clock's readings were in the flight log, so tools/replay_at_revision.py
    refused every episode with a lost fix or estimator as 'not_replayable:
    the pipe the Shield read is not logged per tick'.

    WHAT. Given to the Shield as its `pipe_clock`, it returns `clock()` as
    before (the rail flies exactly as it did) and, between `begin_tick()` and
    `end_tick()` - around the rail's filter / filter_body call - keeps each
    reading. `note_flown(shield, action, reads)` calls Shield.note_flown at
    the clock's reading now, as the Shield itself would with t=None, and
    returns the row field (PIPE_ROW_KEY):

        {"t": <the pipe time the send was noted at>,
         "vx": <world-frame vx sent, or None>, "vy": <... vy, or None>,
         "pipe_reads": [<every pipe-clock reading the Shield took inside
                         this tick's filter, in order>]}

    None for vx / vy is nothing sent (the autopilot holding) or a non-finite
    setpoint, which note_flown records alike. Every number is the double the
    Shield was given; the replay feeds them back (note_flown(..., t=t) after
    the tick's filter, the readings in order from a pinned pipe clock)."""

    def __init__(self, clock: Callable[[], float]):
        if not callable(clock):
            raise TypeError(f"clock must be a zero-argument callable, got {clock!r}")
        self._clock = clock
        self._reads: list[float] | None = None

    def __call__(self) -> float:
        t = float(self._clock())
        if self._reads is not None:
            self._reads.append(t)
        return t

    def begin_tick(self) -> None:
        """Start keeping the readings: call right before the tick's filter."""
        self._reads = []

    def end_tick(self) -> list[float]:
        """Stop keeping them and return this tick's, in order."""
        reads, self._reads = (self._reads or []), None
        return reads

    def note_flown(self, shield, action, reads: list[float]) -> dict:
        """Shield.note_flown(action) at the pipe clock's reading now; returns
        the row field (class docstring)."""
        t = float(self._clock())
        shield.note_flown(action, t=t)
        ok = (action is not None and isinstance(action.vx, (int, float))
              and isinstance(action.vy, (int, float))
              and math.isfinite(action.vx) and math.isfinite(action.vy))
        return {"t": t, "vx": float(action.vx) if ok else None,
                "vy": float(action.vy) if ok else None, "pipe_reads": list(reads)}


def audit_tick(audit, tick: int, decision, *, fsm_out=None,
               fsm_fault: str | None = None, kind: str | None = None) -> None:
    """Write this tick's audit record with the RAIL's escalation verdict.

    fsm_out    the rail's FSM output for this tick (guardrail.fsm.FSMOutput),
               or None when its FSM did not step (the control arm, after an
               autopilot takeover or a fault);
    fsm_fault  the rail's FSM refusal, once it has happened (the Shield's own
               FSM carries its fault on every later decision the same way);
    kind       None for the tick's filter() decision; "stop_advised" for the
               Shield's answer to a stop the rail flew instead of it
               (guardrail.audit AuditRecord.decision_kind), always written.
               A logger that cannot tag a record is refused rather than
               given an untagged second record for the tick.
    Call it after the FSM stepped, so a transition is on record on its tick."""
    if fsm_fault is not None and "fsm_fault" in getattr(type(decision),
                                                         "model_fields", {}):
        decision = decision.model_copy(update={"fsm_fault": fsm_fault})
    params = inspect.signature(audit.log).parameters
    if kind is not None:
        if "kind" not in params:
            raise TypeError(f"{type(audit).__name__}.log cannot tag a {kind!r} record")
        audit.log(tick, decision,
                  fsm_record=fsm_out.record if fsm_out is not None else None, kind=kind)
    elif "fsm_record" in params:
        audit.log(tick, decision,
                  fsm_record=fsm_out.record if fsm_out is not None else None)
    else:
        audit.log(tick, decision)


# write_generation's default: read the rule clock at the write.
_UNREAD = object()


class EpisodeRecord:
    """One flight's directory: fresh audit, every generation, the event list.

        rec = EpisodeRecord(out, policy, mission, lookahead_s=5.0)
        audit = AuditLogger(out / AUDIT_FILE, policy)   # after rec: fresh
        ...
        row.update(episode_row_fields(shield, state, policy, rec.episode_id))
        rec.apply_zone(shield, fence, t=now)        # hot-apply + generation
        ...
        rec.end("target reached", t=now)
        write_replay(out, policy, out / f"{out.name}.replay.tar.gz")

    Construction moves an earlier episode's files aside
    (`rotate_stale_episode`), writes an `episode_start` event and the
    generation-0 policy and CSP. `hot_applied()` writes the next generation's.
    A CSP that cannot be compiled (no mission, a P0 set over the token
    budget, jinja2 missing in the flight venv) is recorded as an event with
    its error rather than skipped in silence; `verify_replay` quotes it.
    `episode_id` (the `episode_start` wall_ns) goes into every row, metrics
    and the KPI table; `end()` writes the `mission_end` event, without which
    the episode is refused as unfinished.

    `cost_map=True` (off by default; the rails' `--cost-map`) gives every
    generation's CSP its cost map: `ConstraintCompiler.cost_map` drawn with
    the CSP's own clock and at the mission's cruise height (compile_csp
    refuses a map of any other clock or height), written beside the CSP as
    costmap_csp_g<N>.npz / .json and named in its `cost_map_ref`. A map that
    cannot be drawn or is refused is a `cost_map_failed` event, and the CSP
    is still written, without one.

    `clock` is the rail's rule clock, the callable it also gives the Shield
    (`rule_clock`, `rail_shield(clock=...)`); every generation's CSP is
    compiled at its reading. `clock_record` (rule_clock's record) goes into
    the `episode_start` event as `rule_clock`, so an episode says which clock
    its rules were evaluated on; a rail that passes no clock is recorded as
    `{"kind": "none"}` (every scheduled rule in force).
    """

    def __init__(self, run_dir: str | Path, policy: Policy, mission=None, *,
                 lookahead_s: float | None = None,
                 clock: Callable[[], datetime] | None = None,
                 rotate: bool = True,
                 wall_ns: Callable[[], int] = time.time_ns,
                 cost_map: bool = False,
                 clock_record: dict | None = None,
                 ground=None) -> None:
        self.dir = Path(run_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.policy = policy
        self.mission = mission
        # The ground the rail's Shield converts MSL rules over (X-11,
        # --ground): every generation's CSP compiles them over it too. None
        # (every rail without --ground): compiled as before.
        self.ground = ground
        self.lookahead_s = lookahead_s
        self.clock = clock
        self.clock_record = (dict(clock_record) if clock_record is not None else
                             {"kind": "none" if clock is None else "unrecorded"})
        self.cost_map = bool(cost_map)
        self._wall_ns = wall_ns
        self.moved = rotate_stale_episode(self.dir) if rotate else []
        self.events_path = self.dir / "events.jsonl"
        self._events_lock = threading.Lock()
        # Lines one thread holds back (hold_events), and that thread.
        self._held: list[str] | None = None
        self._held_by: int | None = None
        self.generations: list[dict] = []
        # Called as on_generation(row, policy, t) after each generation's
        # files and event are written (write_generation): a rail's Shield
        # node sets it to publish generation N's CSP to the pilot
        # (guardrail/csp_topic.py, --csp-topic on, 2026-11-26). None (the
        # default): nothing is called, as before.
        self.on_generation: Callable[[dict, Policy, float | None], None] | None = None
        self.episode_id: int = int(wall_ns())
        self.ended = False
        self.event("episode_start", wall_ns=self.episode_id,
                   episode_id=self.episode_id,
                   policy_id=policy.policy_id, policy_hash=policy.policy_hash,
                   generation=policy.generation, moved_aside=self.moved,
                   rule_clock=self.clock_record)
        g0 = self.write_generation("take-off")
        if g0.get("policy_file_error"):
            # Before take-off a rail can still refuse: it does, as it did
            # before write_generation caught the write.
            raise OSError(f"generation 0's policy file could not be written: "
                          f"{g0['policy_file_error']}")

    def end(self, why: str, t: float | None = None, **data) -> dict:
        """The `mission_end` event. Once only; a second call is a no-op."""
        if self.ended:
            return {}
        self.ended = True
        return self.event("mission_end", t=t, why=why, **data)

    def event(self, kind: str, /, t: float | None = None, **data) -> dict:
        """Append one event. `t` is mission time in seconds when known.

        `kind` is positional-only, so a payload that carries its own "kind"
        (a status message, an identity record) cannot collide with it; such
        a key is stored as "data_kind" rather than raising inside a ROS
        callback mid-flight."""
        rec = {"kind": kind, "t": None if t is None else round(float(t), 3),
               "wall": datetime.now(timezone.utc).isoformat(
                   timespec="milliseconds")}
        for k, v in data.items():
            rec[f"data_{k}" if k in rec else k] = v
        line = json.dumps(rec, default=str) + "\n"
        # One whole line per call: since 2026-10-12 a rail's REST hot-apply
        # thread writes events beside its ROS callbacks.
        with self._events_lock:
            if self._held is not None and self._held_by == threading.get_ident():
                self._held.append(line)
                return rec
            with open(self.events_path, "a", encoding="utf-8", newline="\n") as fh:
                fh.write(line)
        return rec

    def hold_events(self) -> None:
        """Hold back THIS thread's event lines until release_events(): a
        rail's control tick holds them until its setpoint is published, so
        no file append sits between a decision and its setpoint (2026-11-11,
        sitl/ros2_shield_node.py). Each line keeps its own `wall` and `t`
        from when event() was called; other threads (the REST hot-apply
        thread) write theirs at once."""
        with self._events_lock:
            if self._held is None:
                self._held = []
            self._held_by = threading.get_ident()

    def release_events(self) -> int:
        """Append the held lines, in their order, and stop holding; the
        number appended (0 when nothing was held). Safe to call twice; the
        rail calls it again on every way out of a tick and before the
        episode's end, so nothing held is lost to an early return."""
        with self._events_lock:
            lines, self._held, self._held_by = self._held or [], None, None
            if lines:
                with open(self.events_path, "a", encoding="utf-8", newline="\n") as fh:
                    fh.write("".join(lines))
        return len(lines)

    def write_generation(self, reason: str, t: float | None = None, *,
                         policy: Policy | None = None,
                         clock_reading: Any = _UNREAD) -> dict:
        """The generation's policy_g<N>.json and csp_g<N>.json, and its
        `policy_generation` event (a `csp_failed` / `cost_map_failed` before
        it when one could not be written). `policy` and `clock_reading`
        (generation_writer's snapshot) stand in for the live policy and a
        fresh rule-clock reading; by default both are read now."""
        pol = self.policy if policy is None else policy
        g = pol.generation
        pol_file = self.dir / f"policy_g{g}.json"
        # Caught like the CSP compile (2026-11-23): a rail writes this after
        # its setpoint flew, and a full disk must not lose the tick's row,
        # the other generations or mission_end. Recorded instead: a
        # `policy_file_failed` event and `policy_file_error` on the row (the
        # rail flags the flight; the replay bundle then lacks the file and
        # its generation table says so).
        pol_err = None
        try:
            pol_file.write_bytes(pol.canonical_bytes())
        except Exception as exc:                              # noqa: BLE001
            pol_err = f"{type(exc).__name__}: {exc}"
        csp_file, err = self.dir / f"csp_g{g}.json", None
        cm_ref = cm_err = None
        # ONE clock reading for the CSP and its map (compile_csp refuses a
        # map drawn at any other instant), recorded with the generation.
        if clock_reading is _UNREAD:
            now = self.clock() if self.clock else None
        else:
            now = clock_reading
        if self.mission is None:
            err = "no mission given, so no CSP can be compiled"
            if self.cost_map:
                cm_err = "no mission given, so no CSP to name a cost map"
        else:
            try:
                from .compiler import ConstraintCompiler
                comp = (ConstraintCompiler(pol) if self.ground is None
                        else ConstraintCompiler(pol, ground=self.ground))
                kw = {} if self.lookahead_s is None else {
                    "lookahead_s": self.lookahead_s}
                cm = None
                if self.cost_map:
                    try:
                        cm = comp.cost_map(now=now,
                                           altitude_m=self.mission.cruise_alt_m)
                    except Exception as exc:                  # noqa: BLE001
                        cm_err = f"{type(exc).__name__}: {exc}"
                try:
                    comp.write_csp(csp_file, self.mission, now=now,
                                   **({"cost_map": cm} if cm is not None else {}),
                                   **kw)
                    cm_ref = None if cm is None else cm.ref
                except ValueError as exc:
                    if cm is None:
                        raise
                    # The map was refused (write_csp writes nothing then):
                    # say so, and keep the CSP, without a map.
                    cm_err = f"{type(exc).__name__}: {exc}"
                    comp.write_csp(csp_file, self.mission, now=now, **kw)
            except Exception as exc:                          # noqa: BLE001
                err = f"{type(exc).__name__}: {exc}"
        row = {"generation": g, "policy_hash": pol.policy_hash,
               "reason": reason, "csp": err is None}
        if now is not None:
            row["rule_clock_reading"] = now.isoformat(timespec="seconds")
        if self.cost_map:
            row["cost_map_ref"] = cm_ref
        if pol_err is not None:
            row["policy_file_error"] = pol_err
        self.generations.append(row)
        if pol_err is not None:
            self.event("policy_file_failed", t=t, generation=g, error=pol_err)
        if err is not None:
            self.event("csp_failed", t=t, generation=g, error=err)
        if self.cost_map and cm_ref is None:
            self.event("cost_map_failed", t=t, generation=g,
                       error=cm_err or err or "no cost map written")
        self.event("policy_generation", t=t, **row)
        if self.on_generation is not None:
            # After the files and the event: the hook reads csp_g<N>.json.
            self.on_generation(row, pol, t)
        return row

    def generation_writer(self, reason: str,
                          t: float | None = None) -> Callable[[], dict]:
        """write_generation split in two (2026-11-23, THE HOT-APPLY TICK in
        sitl/ros2_shield_node.py): the live policy and the rule clock are
        read NOW, the files and events are written when the returned
        callable runs - a rail's control tick runs it after its setpoint is
        published, so the CSP compile and the file writes do not sit
        between the action and the setpoint. The policy is a shallow copy
        with its own constraint list: a hot-apply replaces the list (and
        the rule it changes) and bumps the generation on the live Policy,
        never edits a rule in place (Shield._commit), so a later hot-apply
        in the same tick cannot change what this generation writes."""
        live = self.policy
        snap = live.model_copy(update={"constraints": list(live.constraints)})
        now = self.clock() if self.clock else None
        return lambda: self.write_generation(reason, t=t, policy=snap,
                                             clock_reading=now)

    def hot_applied(self, rule_id: str, t: float | None = None, *,
                    later: list | None = None) -> dict | None:
        """Call right after `Shield.hot_apply(...)` bumped the generation.
        With `later` (a list), the generation's write is appended to it as
        a callable (generation_writer) instead of run now; None returned."""
        if later is None:
            return self.write_generation(f"hot_apply {rule_id}", t=t)
        later.append(self.generation_writer(f"hot_apply {rule_id}", t=t))
        return None

    def apply_zone(self, shield, fence, t: float | None = None, *,
                   later: list | None = None):
        """Hot-apply a keep-out zone mid-flight and record the new generation.
        Returns the rule that was applied.

        The grant's mid-flight update model lets only dynamic_nfz,
        time_window_switch and corridor_swap change after mission start
        (Policy DSL page). A Shield that enforces that (it offers
        `guardrail.shield.as_dynamic_nfz`) refuses a polygon_fence once the
        mission has begun, so the zone goes in as a dynamic_nfz with the same
        id, vertices, altitude band and margin and no motion. A Shield
        without it takes the polygon_fence as the rails always sent it.

        `later` (a list): the generation's write is queued on it, as
        hot_applied(later=...) does; the Shield's hot-apply is not.

        The rails write their zone in local metres (a route zone, a zone
        around the aircraft). Since 2026-11-26 the Shield takes an absolute
        position in WGS84 only (WP1-14), so the zone is converted here, tool
        side, about the policy's frame origin (models.wgs84_from_metres: the
        same lat/lon the Shield wrote at ingest before). A policy with no
        frame origin is left to the Shield, which refuses the zone as before
        (models.NoFrameOrigin)."""
        try:
            from .shield import as_dynamic_nfz
        except ImportError:
            rule = fence
        else:
            rule = as_dynamic_nfz(fence)
        origin = getattr(getattr(shield, "policy", None), "frame_origin", None)
        if origin is not None and getattr(shield, "wgs84_writes", True):
            from .models import wgs84_from_metres
            rule = wgs84_from_metres(rule, origin)
        shield.hot_apply(rule)
        self.hot_applied(rule.id, t=t, later=later)
        # The rule AS STORED in the live policy: since 2026-11-17 (WP1-14) a
        # Shield over a policy with a frame stores lat/lon only, so the rule
        # handed in is not exactly what was applied (it is bound to the frame).
        find = getattr(shield, "_find", None)
        if find is not None:
            try:
                return find(rule.id)[1]
            except Exception:                            # noqa: BLE001
                pass
        return rule


# --------------------------------------------------------------------------- #
# CLI: python -m guardrail.replay {pack,verify}
# --------------------------------------------------------------------------- #

def last_generation_policy(run_dir: str | Path) -> Policy:
    """The policy in force at the end of an episode, from its own records."""
    _, policies, problems = generation_table(_generation_files(Path(run_dir)))
    if problems:
        raise ValueError("; ".join(problems))
    if not policies:
        raise ValueError(f"{run_dir} holds no policy_g<N>.json; pack it from "
                         f"the flight script, which has the policy in memory")
    return policies[max(policies)]


def verify_from_bag(bundle: str | Path,
                    trust_store: str | Path | dict | None = None,
                    *, require_signature: bool = False) -> tuple[bool, list[str]]:
    """`verify --from-bag` (2026-11-16, ARCH-22): the bundle's rosbag2 against
    the bundle's own log and KPI table. `(identical, lines)`. The bundle is
    read with the same `trust_store` and `require_signature` as verify_replay,
    and the signature's status is one of the lines.

    verify_replay re-scores the log, a file the Shield node wrote about
    itself. This rebuilds each tick, the trajectory and the KPI fields the
    topics carry from the bag a second process recorded, with
    tools/replay_from_bag.py, which says what the bag cannot carry and never
    copies such a field from the table. It is not a re-flight: the Shield and
    the FSM are not run again.

    The tool is loaded by path, as guardrail.harness_service loads the source
    tree's tools (pyproject.toml packages only guardrail/); it needs
    `rosbags`. Never called unless asked for: `pack` and a plain `verify`
    are as they were."""
    import importlib.util
    import sys
    path = Path(__file__).resolve().parents[1] / "tools" / "replay_from_bag.py"
    mod = sys.modules.get("replay_from_bag")
    if mod is None or Path(getattr(mod, "__file__", "")).resolve() != path.resolve():
        if not path.is_file():
            return False, [f"{path} is missing: --from-bag runs the source tree's tool"]
        spec = importlib.util.spec_from_file_location("replay_from_bag", path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["replay_from_bag"] = mod
        try:
            spec.loader.exec_module(mod)
        except BaseException:
            sys.modules.pop("replay_from_bag", None)
            raise
    rec, _ = mod.replay_path(Path(bundle), trust_store=trust_store,
                             require_signature=require_signature)
    if rec["verdict"] == "not_replayable":
        return False, [f"not replayable from its bag: {rec.get('why')}"]
    lines = []
    sig = (rec.get("bag") or {}).get("bundle_signature")
    if sig:
        lines.append(f"bag read from the bundle with its signature {sig.get('status')}"
                     + ("" if sig.get("status") == SIG_VERIFIED else
                        ": the digests cannot rule out a consistent rewrite of log, "
                        "KPI table and bag"))
    cmp_ = rec.get("compared_with_the_log") or {}
    if cmp_:
        tr = cmp_["trajectory"]
        lines.append(f"ticks {cmp_['ticks']['verdict']}: {cmp_['compared']} of "
                     f"{cmp_['log_rows']} log rows have their tick in the bag"
                     + (f", {cmp_['ticks_past_bag_end']} of them after the Shield's last "
                        f"message (their number is the log's)"
                        if cmp_["ticks_past_bag_end"] else ""))
        absent = cmp_["ticks"].get("log_fields_absent") or {}
        if absent:
            lines.append("not compared, the log row lacks the key: " + ", ".join(
                f"{k} on {n} row(s)" for k, n in sorted(absent.items())))
        lines.append(f"trajectory {tr['verdict']}: {tr['exact']} of {tr['points']} points "
                     f"are the bag's pose message, {tr['next'] + tr['previous']} its "
                     f"neighbour, {tr['differs']} neither")
    if rec.get("mode") == "camera_rail":
        # The camera rail (2026-11-28; tools/replay_from_bag.py, THE CAMERA
        # RAIL): no tick rebuild or KPI re-derivation, the observations.
        obs = rec.get("observation") or {}
        lines.append(f"camera rail: observations {obs.get('verdict')}"
                     + ("" if "requests" not in obs else
                        f": {obs['matched']} of {obs['requests']} requests' records and "
                        f"images in the bag, {obs['missing']} missing, {obs['altered']} "
                        f"altered, {obs['extra']} extra"
                        + (f", {obs['left_out_by_the_trim']} warm-up left out by the trim"
                           if obs.get("left_out_by_the_trim") else ""))
                     + (f" ({obs['why']})" if obs.get("why") else ""))
    else:
        kp = rec["kpi"]
        lines.append(f"KPI table {kp['verdict']}: {kp['equal']} field(s) from the bag "
                     f"equal, {kp['differs']} differ, {kp['not_on_this_run']} out of reach "
                     f"on this run, {kp['not_from_the_bag']} not on any topic (not "
                     f"re-derived)")
    man = rec.get("manifest_in_the_bag") or {}
    if man.get("verdict") == "absent":
        lines.append("manifest: no field of it is in this bag's metadata (recorded "
                     "without --custom-data)")
    elif man:
        lines.append(f"manifest fields in the bag's metadata {man['verdict']}: "
                     f"{man['equal']} equal, {man['differs']} differ, "
                     f"{man['not_compared']} not compared; "
                     f"{', '.join(sorted(man['not_known_at_launch']))} are in no bag")
    # The manifest as frames of the bag (/guardrail/manifest, 2026-11-21).
    frames = rec.get("manifest_in_bag") or {}
    if frames.get("verdict") == "absent":
        lines.append(f"manifest frame: absent ({frames.get('why')})")
    elif frames:
        lines.append(f"manifest frames in the bag {frames['verdict']}: "
                     f"{frames['equal']} field(s) equal, {frames['differs']} differ, "
                     f"{frames['not_compared']} not compared")
    fd = rec.get("first_difference")
    if fd:
        lines.append(f"first difference: {fd['layer']}.{fd['field']} at tick "
                     f"{fd.get('tick')}: bag {fd.get('bag')!r}, log {fd.get('log')!r}")
    return rec["verdict"] == "identical", lines


def _main(argv: list[str] | None = None) -> int:
    import argparse
    ap = argparse.ArgumentParser(
        prog="python -m guardrail.replay",
        description="Pack a finished episode directory into a replay bundle, "
                    "or verify one.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pack", help="(re)write RUN/<name>.replay.tar.gz from "
                       "the episode's own policy generations - used after the "
                       "rosbag is closed, so the bundle carries it")
    p.add_argument("run_dir")
    p.add_argument("--out", default=None)
    p.add_argument("--keyless", action="store_true",
                   help="do not sign even if the lab key is present")
    v = sub.add_parser("verify", help="verify a bundle and print every note")
    v.add_argument("bundle")
    v.add_argument("--require-signature", action="store_true")
    v.add_argument("--from-bag", action="store_true",
                   help="also rebuild the ticks, the trajectory and the KPI fields "
                        "the topics carry from the bundle's rosbag2 alone and "
                        "compare them with the bundle's log and KPI table "
                        "(tools/replay_from_bag.py; needs rosbags; not a re-flight)")
    args = ap.parse_args(argv)

    if args.cmd == "pack":
        run = Path(args.run_dir)
        src = None
        try:
            src = json.loads((run / "metrics.json").read_text(
                encoding="utf-8")).get("policy_source")
        except (OSError, ValueError):
            pass
        out = Path(args.out) if args.out else run / f"{run.name}.replay.tar.gz"
        # Refused, not packed: an unfinished episode (no mission_end), records
        # from two flights, or generations that disagree. run_ros2_demo.sh
        # runs this after every launch, including one whose Shield node died.
        try:
            policy = last_generation_policy(run)
            write_replay(run, policy, out, changelog=f"pack {run.name}",
                         signer=None if args.keyless else "auto",
                         policy_source=src)
        except ValueError as exc:
            print(f"[replay] REFUSED {run}: {exc}")
            return 1
        ok, why = verify_replay(out)
        idx = read_replay(out)["index"]
        bag = idx.get("bag") or {}
        print(f"[replay] {out} - {'re-derives its own KPIs' if ok else 'FAILED'}"
              f" | generations {[g['generation'] for g in idx['generations']]}"
              f" | bag {'included' if bag.get('included') else 'absent'}")
        for w in why:
            print(f"[replay]   - {w}")
        return 0 if ok else 1
    if not args.from_bag:
        ok, why = verify_replay(args.bundle, require_signature=args.require_signature)
        print(f"{'OK' if ok else 'FAILED'}: {args.bundle}")
        for w in why:
            print(f"  - {w}")
        return 0 if ok else 1
    # --from-bag reads the bundle twice (verify_replay, then the bag). Both
    # read one copy taken once, so the file cannot change between them, and
    # the second read checks the signature as the first did.
    with tempfile.TemporaryDirectory(prefix="verify-from-bag-") as td:
        snap = Path(td) / Path(args.bundle).name
        try:
            shutil.copyfile(args.bundle, snap)
        except OSError as exc:
            print(f"FAILED: {args.bundle}\n  - {exc}")
            return 1

        def named(text: str) -> str:
            return text.replace(str(snap), str(args.bundle))
        ok, why = verify_replay(snap, require_signature=args.require_signature)
        print(f"{'OK' if ok else 'FAILED'}: {args.bundle}")
        for w in why:
            print(f"  - {named(w)}")
        if not ok:
            return 1
        same, lines = verify_from_bag(snap, require_signature=args.require_signature)
        print(f"{'OK' if same else 'FAILED'} from the bag: {args.bundle}")
        for w in lines:
            print(f"  - {named(w)}")
        return 0 if same else 1


if __name__ == "__main__":
    raise SystemExit(_main())
