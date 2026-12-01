"""tools/pas_desktop_revision.py: the desktop on the camera rail's stack record
(ARCH-31, 2026-12-01).

    python tests/test_pas_desktop_revision.py      (no pytest needed)

Until 2026-12-01 the camera rail's runs named the companion alone, so
single_sha read pending and the KPI readers refused them on hil
(pas_hil_bag_01-03, 29 Nov). These tests build a pending record as the node
writes it and check that the desktop is joined only from a capture made at
flight time, before the arm request; that another or a dirty revision reads
single_sha false; and that scripts/run_pas_ardupilot.ps1 captures it at the
SITL step. Each fails on fc9f17e: there is no tools/pas_desktop_revision.py.
"""
from __future__ import annotations

import json
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "tools"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import pas_desktop_revision as D                                      # noqa: E402
from guardrail.manifest import (STACK_FILE, STACK_SCHEMA,             # noqa: E402
                                stack_grade_reasons, stack_summary)

REV = "fd67fafe9a0d"
ARM = 1_795_895_746.5
_TMP: list[Path] = []


def _tmp() -> Path:
    d = Path(tempfile.mkdtemp(prefix="pasdesk_"))
    _TMP.append(d)
    return d


def _run(root: Path, *, arm: float | None = ARM) -> Path:
    """A fetched camera-rail run as the node leaves it: the companion alone."""
    run = root / "pas_hil_x"
    run.mkdir()
    comp = {"hostname": "orin", "device_model": "NVIDIA Jetson AGX Orin Developer Kit",
            "role": "companion", "code_revision": REV, "dirty": False}
    doc = {"schema": STACK_SCHEMA, "run_manifest_schema": 2, "code_revision": REV,
           "topology": "hil", "hosts": {"companion": comp}, "autopilot": None,
           "simulator": None, "required_hosts": ["companion", "desktop"],
           "single_sha": None, "problems": ["desktop has not reported its revision"]}
    (run / STACK_FILE).write_text(json.dumps(doc), encoding="utf-8")
    start = {} if arm is None else {"arm_request_wall_time": arm}
    (run / "metrics.json").write_text(json.dumps({"manifest_frames": {"start": start}}),
                                      encoding="utf-8")
    (run / "manifest.json").write_text(json.dumps({"topology": "hil"}), encoding="utf-8")
    return run


def _cap(at: float, rev: str = REV, *, dirty: bool = False) -> dict:
    return {"schema": D.SCHEMA, "captured_wall_time": at, "captured_utc": D._iso(at),
            "step": "sitl", "file": f"desktop_{int(at)}.json",
            "record": {"hostname": "desk", "device_model": None, "role": "desktop",
                       "code_revision": rev + ("-dirty" if dirty else ""), "dirty": dirty,
                       "source": "git in this host's own checkout"}}


def test_a_capture_before_the_arm_request_joins_the_desktop():
    run = _run(_tmp())
    assert stack_summary(run)["state"] == "pending"
    joined, line = D.join(run, [_cap(ARM - 160)])
    assert joined, line
    s = stack_summary(run)
    assert s["state"] == "true" and s["desktop"] == [REV], s
    assert stack_grade_reasons(s, {"topology": "hil"}, {}) == []
    rec = json.loads((run / STACK_FILE).read_text(encoding="utf-8"))["hosts"]["desktop"]
    assert "160 s before the arm request" in rec["source"], rec
    # a second join changes nothing
    before = (run / STACK_FILE).read_bytes()
    assert D.join(run, [_cap(ARM - 10, "000000000000")])[0] is False
    assert (run / STACK_FILE).read_bytes() == before


def test_another_or_a_dirty_revision_reads_single_sha_false():
    for cap in (_cap(ARM - 100, "000000000000"), _cap(ARM - 100, dirty=True)):
        run = _run(_tmp())
        joined, line = D.join(run, [cap])
        assert joined, line
        assert stack_summary(run)["state"] == "false", line


def test_a_capture_outside_the_window_is_never_used():
    """Read after the flight, or in another session: it says nothing about
    what flew. The latest capture inside the window is the one taken."""
    late, old = _cap(ARM + 60), _cap(ARM - D.MAX_AGE_S - 1)
    for caps in ([], [late], [old], [old, late]):
        run = _run(_tmp())
        before = (run / STACK_FILE).read_bytes()
        joined, line = D.join(run, caps)
        assert not joined and (run / STACK_FILE).read_bytes() == before, line
    a, b = _cap(ARM - 900, "000000000000"), _cap(ARM - 100)
    assert D.choose([a, b, late], ARM) is b
    run = _run(_tmp(), arm=None)
    assert D.join(run, [_cap(ARM - 100)])[0] is False


def test_capture_writes_this_checkouts_revision_and_never_over_an_earlier_one():
    out = _tmp() / "records"
    p1 = D.capture(out, now=ARM)
    p2 = D.capture(out, now=ARM)
    assert p1 != p2 and p1.is_file() and p2.is_file()
    caps = D.load_captures(out)
    assert len(caps) == 2 and caps[0]["record"]["code_revision"], caps
    assert caps[0]["record"]["role"] == "desktop" or caps[0]["record"]["role"] is not None
    (out / "desktop_broken.json").write_text("{", encoding="utf-8")
    assert len(D.load_captures(out)) == 2
    # the CLI: exit 1 when a run cannot be joined
    run = _run(_tmp(), arm=ARM + 10 * D.MAX_AGE_S)
    assert D.main(["join", str(run), "--records", str(out)]) == 1


def test_the_launcher_captures_at_the_sitl_step_before_sitl_starts():
    src = (ROOT / "scripts" / "run_pas_ardupilot.ps1").read_text(encoding="utf-8")
    step = src[src.index('        "sitl" {'):src.index('        "node" {')]
    call = r"tools\pas_desktop_revision.py"
    assert call in step and " capture --out " in step, step
    assert step.index(call) < step.index("wsl.exe -d $Distro -- bash $wslScript")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for fn in fns:
        try:
            fn()
            print(f"ok    {fn.__name__}")
        except Exception as e:                                # noqa: BLE001
            failed += 1
            print(f"FAIL  {fn.__name__}: {type(e).__name__}: {e}")
    for d in _TMP:
        shutil.rmtree(d, ignore_errors=True)
    print(f"\n{len(fns) - failed}/{len(fns)} passed")
    sys.exit(1 if failed else 0)
