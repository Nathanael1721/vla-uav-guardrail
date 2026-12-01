"""tools/pas_episode_bundle.py: the camera rail's episode bundle under the
grant's six names (ARCH-22, 2026-11-28).

    python tests/test_pas_episode_bundle.py      (no pytest needed)

The grant (Stress Testing, "Episode bundle") names six files per episode;
the ROS 2 rail's campaigns write them from a scenario spec
(experiments/sweep_scenarios.write_rail_episode_bundle), the camera rail -
the perception node on the AGX Orin - wrote none. These tests build a
stand-in camera-rail run folder (its bag/ a real rosbag2 written with
`rosbags`, as the record role records it) and check that:

  * the six names are written from it, with the spec-free core the rail
    campaigns share (guardrail.harness_service.write_run_episode_bundle):
    the manifest byte for byte, the policy bundle with the signed bundle the
    run flew - found by its file name where metrics.json names another
    host's path - and every generation's IR, episode.bag2/ trimmed to begin
    at its manifest start frame, the audit, the harness events from the
    run's events.jsonl, kpi.json with bundle_files and the bag's trim
    record; the replay inputs and the requests the VLA was sent beside;
  * nothing in the run folder changes;
  * bundle_files is honest: a run with no bag/ says so, never makes one up;
    a run with no manifest.json is refused; an existing bundle is left as it
    is unless --force;
  * the KPI rail's writer, refactored onto the same core, writes what it did.

Each fails on be8f562: there is no tools/pas_episode_bundle.py. SKIPPED
where `rosbags` is not installed (the vla-real environment has 0.10.11).
"""
from __future__ import annotations

import hashlib
import io
import json
import shutil
import sys
import tarfile
import tempfile
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "tools", ROOT / "tests"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import pas_episode_bundle as P                                       # noqa: E402

SKIP = "SKIP"
_TMP: list[Path] = []
AGX_BUNDLE = "/home/<user>/vla-drone/bundles/follow-car-citylife-v0.1.3.tar.gz"
SIX = ("manifest.json", "policy_bundle.tar.gz", "episode.bag2/", "shield_audit.jsonl",
       "harness_events.jsonl", "kpi.json")


def _tmp(prefix: str) -> Path:
    d = Path(tempfile.mkdtemp(prefix=prefix))
    _TMP.append(d)
    return d


def _have_rosbags() -> bool:
    try:
        import rosbags.rosbag2                                       # noqa: F401
        return True
    except ImportError:
        return False


def _digest(d: Path) -> dict:
    return {p.relative_to(d).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(d.rglob("*")) if p.is_file()}


def _camera_run(root: Path, tag: str = "pas_hil_bag_t01", *, bag: bool = True) -> tuple:
    """(run folder, bundles dir): a camera-rail run as deploy/orin/
    run_pas_perception.sh BAG=1 leaves it, its bag/ the camera recording
    of tests/test_episode_bag.py (the start frame before the arm, warm-up
    observations before it)."""
    import test_episode_bag as E
    run = root / "jetson_runs" / tag
    run.mkdir(parents=True)
    bundles = root / "bundles"
    bundles.mkdir()
    (bundles / Path(AGX_BUNDLE).name).write_bytes(b"signed bundle bytes")
    ir = json.dumps({"policy_id": "follow-car-citylife", "generation": 0}).encode()
    (run / "policy_g0.json").write_bytes(ir)
    g0 = "sha256:" + hashlib.sha256(ir).hexdigest()
    man = dict(E.MAN, policy_hash=g0)
    (run / "manifest.json").write_text(json.dumps(man, indent=2), encoding="utf-8")
    (run / "metrics.json").write_text(json.dumps({
        "tag": tag, "rail": "projectairsim-ardupilot", "shield": "on", "seed": 1001,
        "end_reason": "time cap", "policy_source": {"kind": "bundle", "path": AGX_BUNDLE},
        "bag_observations": {"enabled": True, "why": None}}), encoding="utf-8")
    (run / "kpi.json").write_text(json.dumps({"p0_violation_escape_rate": 0.0,
                                              "kpi_grade": True}), encoding="utf-8")
    events = [{"kind": "episode_start", "t": None, "episode_id": 9, "policy_hash": g0,
               "generation": 0},
              {"kind": "policy_generation", "t": 0.0, "generation": 0, "policy_hash": g0},
              {"kind": "mission_end", "t": 420.0, "why": "time cap"}]
    (run / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events),
                                      encoding="utf-8")
    (run / "shield_audit.jsonl").write_text('{"tick": 0}\n', encoding="utf-8")
    (run / "flight_log.jsonl").write_text('{"tick": 0, "t": 0.0}\n', encoding="utf-8")
    (run / "trajectory.json").write_text("[]", encoding="utf-8")
    (run / f"{tag}.replay.tar.gz").write_bytes(b"a signed replay bundle")
    (run / "vla_captures.jsonl").write_text('{"seq": 1, "front_jpg_sha256": "ab"}\n',
                                            encoding="utf-8")
    (run / "vla_steps.jsonl").write_text('{"seq": 4}\n', encoding="utf-8")
    if bag:
        E._write_camera(run / "bag", E._camera_recording())
    return run, bundles


def test_a_camera_rail_run_gets_the_six_names_and_its_bag_begins_with_the_frame():
    if not _have_rosbags():
        print("      SKIP: rosbags is not installed")
        return SKIP
    from rosbags.rosbag2 import Reader
    root = _tmp("pasbundle_")
    run, bundles = _camera_run(root)
    before = _digest(run)
    out = root / "pas_bundles"
    res = P.write_bundle(run, out, bundles_dir=bundles)
    ep = out / "episode-pas_hil_bag_t01"
    assert Path(res["bundle"]) == ep and _digest(run) == before, "the run folder changed"
    files = res["bundle_files"]
    assert set(SIX) <= set(files) and all(files[n].startswith("written") for n in SIX), files
    for n in SIX:
        assert (ep / n.rstrip("/")).exists(), n
    assert (ep / "manifest.json").read_bytes() == (run / "manifest.json").read_bytes()
    # episode.bag2/ begins with the start frame, the warm-up left out
    trim = res["episode_bag"]["trim"]
    assert trim["trimmed"] is True and trim["dropped_before_start"] == 3, trim
    with Reader(ep / "episode.bag2") as r:
        first = next(iter(r.messages()))
    assert first[0].topic == "/guardrail/manifest", first[0].topic
    assert "begins with the start frame" in P.bag_line(res)
    # the policy bundle: the signed bundle the run flew, found by its name
    with tarfile.open(ep / "policy_bundle.tar.gz") as tar:
        names = tar.getnames()
        index = json.loads(tar.extractfile("policy_bundle.json").read())
    assert "injected/follow-car-citylife-v0.1.3.tar.gz" in names and \
        "generations/policy_g0.json" in names, names
    assert index["complete"] is True, index
    # the harness events from the run's own
    ev = [json.loads(x) for x in (ep / "harness_events.jsonl").read_text().splitlines()]
    assert [e["type"] for e in ev] == ["episode_start", "episode_end"], ev
    assert ev[0]["shield"] == "on" and ev[0]["seed"] == 1001 and \
        ev[0]["backend"] == "camera_rail" and ev[-1]["mission_end"] is True, ev
    # kpi.json: the run's, with the bundle's own records
    k = json.loads((ep / "kpi.json").read_text(encoding="utf-8"))
    assert k["p0_violation_escape_rate"] == 0.0 and k["bundle_files"] == files
    rb = k["rail_bundle"]
    assert rb["backend"] == "camera_rail" and rb["tag"] == "pas_hil_bag_t01"
    assert rb["episode_bag"]["trim"]["trimmed"] is True
    assert "found by its file name" in rb["policy_source"], rb["policy_source"]
    assert rb["observation_inputs"] == {n: "written: the run's, byte for byte"
                                        for n in P.OBSERVATION_INPUTS}, rb
    for n in ("metrics.json", "trajectory.json", "pas_hil_bag_t01.replay.tar.gz",
              *P.OBSERVATION_INPUTS):
        assert (ep / n).read_bytes() == (run / n).read_bytes(), n
    assert not (ep / "flight_log.jsonl").exists(), "the log beside kpi.json reads headless"


def test_bundle_files_are_honest_and_nothing_is_overwritten_or_made_up():
    if not _have_rosbags():
        print("      SKIP: rosbags is not installed")
        return SKIP
    root = _tmp("pasbundle_no_")
    run, bundles = _camera_run(root, "pas_hil_nobag", bag=False)
    out = root / "out"
    res = P.write_bundle(run, out, bundles_dir=bundles)
    assert res["bundle_files"]["episode.bag2/"].startswith("not written") and \
        "no bag/" in res["bundle_files"]["episode.bag2/"], res["bundle_files"]
    assert not (out / "episode-pas_hil_nobag" / "episode.bag2").exists()
    assert "not written" in P.bag_line(res)
    # an existing bundle is left as it is, --force replaces it
    try:
        P.write_bundle(run, out, bundles_dir=bundles)
    except P.BundleError as e:
        assert "exists already" in str(e)
    else:
        raise AssertionError("an existing bundle was overwritten")
    P.write_bundle(run, out, bundles_dir=bundles, force=True)
    # no manifest.json: refused, nothing written
    (run / "manifest.json").unlink()
    try:
        P.write_bundle(run, root / "out2", bundles_dir=bundles)
    except P.BundleError as e:
        assert "no manifest.json" in str(e)
    else:
        raise AssertionError("a bundle was written with no manifest")
    assert not (root / "out2").exists()
    # a policy bundle found nowhere: written, incomplete, and said
    run2, _ = _camera_run(root / "x", "pas_hil_nopol", bag=False)
    res = P.write_bundle(run2, out, bundles_dir=root / "empty")
    assert res["bundle_files"]["policy_bundle.tar.gz"].startswith("written, incomplete"), res
    # the CLI: one line per run, exit 2 when one is not written
    buf = io.StringIO()
    with redirect_stdout(buf), redirect_stderr(buf):
        rc = P.main([str(run2), str(root / "nowhere"), "--out", str(root / "cli"),
                     "--bundles-dir", str(bundles)])
    assert rc == 2 and "NOT WRITTEN" in buf.getvalue() and \
        "episode-pas_hil_nopol" in buf.getvalue(), buf.getvalue()


def test_a_pending_stack_record_is_not_kpi_grade_in_the_bundle():
    """A hil run whose stack record never got the desktop reads kpi_grade
    false, with stack_grade_reasons' line, as the KPI readers read it; with
    one clean revision on both hosts the run's own grade stands. Fails on
    fc9f17e: kpi_grade came from is_kpi_grade alone."""
    if not _have_rosbags():
        print("      SKIP: rosbags is not installed")
        return SKIP
    from guardrail.manifest import STACK_FILE, STACK_SCHEMA
    root = _tmp("pasbundle_stack_")
    run, bundles = _camera_run(root, "pas_hil_stack", bag=False)
    man = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    man["topology"] = "hil"
    (run / "manifest.json").write_text(json.dumps(man), encoding="utf-8")
    base = {"schema": STACK_SCHEMA, "topology": "hil", "problems": [], "hosts": {}}
    for state, doc in ((None, dict(base, single_sha=None, problems=["desktop has not reported"])),
                       (True, dict(base, single_sha=True))):
        (run / STACK_FILE).write_text(json.dumps(doc), encoding="utf-8")
        res = P.write_bundle(run, root / f"out_{state}", bundles_dir=bundles)
        ep = Path(res["bundle"])
        k = json.loads((ep / "kpi.json").read_text(encoding="utf-8"))
        assert (ep / STACK_FILE).read_bytes() == (run / STACK_FILE).read_bytes()
        if state is None:
            assert res["kpi_grade"] is False and k["kpi_grade"] is False, res
            assert "single_sha pending" in k["kpi_grade_stack_reasons"][0], k
        else:
            assert res["kpi_grade_stack_reasons"] == [] and                 "kpi_grade_stack_reasons" not in k, k


def test_the_kpi_rails_writer_shares_the_core_and_writes_what_it_did():
    """experiments/sweep_scenarios.write_rail_episode_bundle is the spec's
    part (its events, generations, policy file) over the same core: the six
    names, the same kpi.json keys and the rail_bundle record in the order it
    wrote before the refactor."""
    import inspect
    sys.path.insert(0, str(ROOT / "experiments"))
    import sweep_scenarios as S
    src = inspect.getsource(S.write_rail_episode_bundle)
    assert "write_run_episode_bundle(" in src and "rail_bag_and_audit" not in src
    from guardrail.harness_service import write_run_episode_bundle
    root = _tmp("pasbundle_core_")
    run, bundles = _camera_run(root, "core_001", bag=False)
    ep = root / "ep"
    files = write_run_episode_bundle(
        ep, run, {"kpi": {"x": 1}}, policy_source=bundles / Path(AGX_BUNDLE).name,
        events=[{"type": "episode_start"}], generations=[], held={},
        events_note="the note", rail_bundle={"backend": "hil", "run": "r", "tag": "t",
                                             "mission_rc": 0}, extras={"a": 1})
    assert list(files) == ["manifest.json", "policy_bundle.tar.gz", "episode.bag2/",
                           "shield_audit.jsonl", "harness_events.jsonl", "kpi.json"], files
    k = json.loads((ep / "kpi.json").read_text(encoding="utf-8"))
    assert list(k) == ["kpi", "kpi_grade", "kpi_grade_reasons", "bundle_files",
                       "rail_bundle"], list(k)
    assert list(k["rail_bundle"]) == ["backend", "run", "tag", "mission_rc", "episode_bag",
                                      "replay_files", "flight_log.jsonl"], k["rail_bundle"]
    assert files["harness_events.jsonl"] == "written: the note"
    assert json.loads((ep / "manifest_extras.json").read_text()) == {"a": 1}


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = skipped = 0
    for fn in fns:
        try:
            if fn() == SKIP:
                skipped += 1
                print(f"SKIP  {fn.__name__}")
                continue
            print(f"PASS  {fn.__name__}")
        except AssertionError as e:
            failed += 1
            print(f"FAIL  {fn.__name__}\n      {e}")
        except (Exception, SystemExit) as e:         # noqa: BLE001
            failed += 1
            print(f"ERROR {fn.__name__}\n      {type(e).__name__}: {e}")
    for d in _TMP:
        shutil.rmtree(d, ignore_errors=True)
    tail = f", {skipped} skipped" if skipped else ""
    print(f"\n{len(fns) - failed - skipped}/{len(fns)} passed{tail}")
    sys.exit(1 if failed else 0)
