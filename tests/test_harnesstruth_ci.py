"""The CI workflows: the scheduled nightly profile, and a per-build header that
says what is true.

    python tests/test_harnesstruth_ci.py      (no pytest needed)

WHY THIS FILE EXISTS

The grant's test schedule (Stress Testing, "Test scheduling") has three rows:
smoke per build, nightly KPI nightly, broad nightly. Until 2026-10-12 only the
first was a workflow; the nightly profile ran when somebody started it. And
the per-build workflow's header still said it had never been pushed, four
days after GitHub had been running it (red until 4418ae0). A workflow file is
read by people deciding what CI covers, so what it says is checked here.

Shown failing first: every test below fails when this file is run from a
pristine copy of HEAD 4418ae0 (`git archive HEAD | tar -x`, this file copied
into its tests/): nightly.yml does not exist there, tests.yml's header says
"NOT YET RUN ON GITHUB", and the harnesstruth test files are not listed.
"""
from __future__ import annotations

import ast
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WF = ROOT / ".github" / "workflows"
SKIP = "SKIP"


def _yaml(p: Path) -> dict:
    import yaml
    return yaml.safe_load(p.read_text(encoding="utf-8"))


def _on(doc: dict) -> dict:
    # PyYAML reads the bare key `on` as the boolean True (YAML 1.1).
    return doc.get("on") or doc.get(True) or {}


def _steps(doc: dict) -> list[dict]:
    return [s for job in doc["jobs"].values() for s in job["steps"]]


def test_the_nightly_profile_runs_on_a_schedule_headless_and_keeps_its_results():
    p = WF / "nightly.yml"
    assert p.is_file(), f"{p.relative_to(ROOT)} does not exist"
    doc = _yaml(p)
    sched = _on(doc).get("schedule") or []
    assert sched and all(re.fullmatch(r"[\d*/,\- ]+", s["cron"]) for s in sched), sched
    assert "workflow_dispatch" in _on(doc)
    steps = doc["jobs"]["nightly"]["steps"]
    runs = [s.get("run", "") for s in steps]
    sweep = [r for r in runs if "sweep_scenarios.py" in r]
    assert len(sweep) == 1, runs
    assert "--profile nightly" in sweep[0] and "--backend sitl" not in sweep[0], sweep[0]
    assert "--out nightly/" in sweep[0] and "--runs nightly/" in sweep[0], sweep[0]
    assert "--no-bundles" not in sweep[0], "the bundles are what makes an episode re-runnable"
    assert any("-r requirements.txt" in r for r in runs), "the pinned requirements"
    up = [s for s in steps if "upload-artifact" in str(s.get("uses", ""))]
    assert up and up[0].get("if") == "always()" and up[0]["with"]["path"] == "nightly/", up
    for job in doc["jobs"].values():
        assert int(job["timeout-minutes"]) <= 360, "GitHub-hosted jobs stop at 6 h"


def test_the_broad_sweep_runs_nightly_in_shards_that_one_merge_completes():
    """Grant, Stress Testing, "Test scheduling": "Broad sweep | nightly |
    ~3000 scenarios x 5 seeds" (2026-11-28). The profile is too long for one
    GitHub-hosted job, so the `broad` job's matrix flies every shard 1..N of
    `--shard I/N` into checkpoints, and `broad-merge`, after all of them,
    collects every shard's checkpoints into one folder and merges with the
    shards' own options (checkpoint.json pins `--no-bundles` and `--runs`; a
    merge with other options is refused). Shown failing first at c44a360:
    nightly.yml had no broad job."""
    doc = _yaml(WF / "nightly.yml")
    jobs = doc["jobs"]
    assert {"broad", "broad-merge"} <= set(jobs), sorted(jobs)
    shards = jobs["broad"]["strategy"]["matrix"]["shard"]
    run = next(s["run"] for s in jobs["broad"]["steps"] if "sweep_scenarios.py" in str(s.get("run", "")))
    m = re.search(r"--shard \$\{\{ matrix\.shard \}\}/(\d+)", run)
    assert m, run
    n = int(m.group(1))
    assert sorted(shards) == list(range(1, n + 1)), (shards, n)
    assert jobs["broad"]["strategy"].get("fail-fast") is False, "one shard's failure must not cancel the rest"
    # Outside the checkout (runner.temp): the merge job downloads the
    # checkpoints before it starts, and an untracked folder in the tree reads
    # as code_revision "-dirty", which the merge refuses as another sweep's
    # checkpoints (nightly run 46143747489, 2026-11-28).
    T = "${{ runner.temp }}/broad"
    opts = ("--profile broad", f"--resume {T}/ck", f"--runs {T}/runs", "--no-bundles")
    for o in opts:
        assert o in run, (o, run)
    up = next(s for s in jobs["broad"]["steps"] if "upload-artifact" in str(s.get("uses", "")))
    assert up.get("if") == "always()" and up["with"]["path"] == f"{T}/ck/", up
    assert up["with"]["name"].startswith("broad-ck-") and "matrix.shard" in up["with"]["name"], up
    merge = jobs["broad-merge"]
    assert merge.get("needs") == "broad" and merge.get("if") == "always()", merge
    dl = next(s for s in merge["steps"] if "download-artifact" in str(s.get("uses", "")))
    assert dl["with"]["pattern"] == "broad-ck-*" and dl["with"]["path"] == f"{T}/ck/", dl
    assert dl["with"].get("merge-multiple") is True, "the shards' checkpoints into ONE folder"
    mrun = next(s["run"] for s in merge["steps"] if "sweep_scenarios.py" in str(s.get("run", "")))
    assert "--merge-only" in mrun and "--shard" not in mrun, mrun
    for o in opts:
        assert o in mrun, (o, mrun)
    keep = next(s for s in merge["steps"] if "upload-artifact" in str(s.get("uses", "")))
    assert keep.get("if") == "always()" and f"{T}/sweep.json" in keep["with"]["path"], keep
    prof = (ROOT / "experiments" / "profiles" / "broad.yaml").read_text(encoding="utf-8")
    assert re.search(r"(?m)^seeds:\s*\[1001, 1002, 1003, 1004, 1005\]", prof), "the grant's 5 seeds"


def test_the_nightly_job_runs_the_profile_the_repository_defines():
    """The profile file it names must exist and keep the grant's scope."""
    sys.path.insert(0, str(ROOT))
    from guardrail.scenario_spec import Library, expand, load_profile
    prof = load_profile(ROOT / "experiments" / "profiles" / "nightly.yaml")
    _, info = expand(Library(ROOT / prof.library), prof)
    assert info["cells_within_expected"], (info["cells"], info["expected_cells"])
    assert prof.seeds == [1001, 1002, 1003]


def test_the_per_build_header_says_what_is_true():
    """A DOC CHECK, not a regression guard: it reads the workflow headers, so
    it can say only that they no longer claim what is false. tests.yml must
    not say it never ran (it ran red from 8 Oct, green at 4418ae0), and each
    file must name the default branch, from which alone scheduled workflows
    fire: `main` on GitHub until 2026-11-28, `master` since then (gh:
    defaultBranchRef; nightly.yml's first run, 46143747489, was dispatched
    that day). None may claim "runs every night on GitHub": what a schedule
    has flown is read from GitHub's run list, not from a header."""
    text = (WF / "tests.yml").read_text(encoding="utf-8")
    head = text.split("\nname:", 1)[0]
    assert "NOT YET RUN ON GITHUB" not in head and "nothing has been pushed" not in head, \
        "the header still says the workflow never ran"
    assert "4418ae0" in head, "the first green commit is named"
    assert "nightly.yml" in head, "the header says where the nightly profile is defined"
    nightly = (WF / "nightly.yml").read_text(encoding="utf-8").split("\nname:", 1)[0]
    prof = (ROOT / "experiments" / "profiles" / "nightly.yaml").read_text(encoding="utf-8")
    for name, doc in (("tests.yml", head), ("nightly.yml", nightly),
                      ("profiles/nightly.yaml", prof)):
        flat = " ".join(doc.replace("#", " ").split())
        assert "runs every night on GitHub" not in flat, f"{name} claims a nightly run"
        assert "default branch" in flat, f"{name} does not name the default branch"


def test_every_harnesstruth_test_file_runs_in_ci_and_exists():
    text = (WF / "tests.yml").read_text(encoding="utf-8")
    loop = text.split("for t in", 1)[1].split("; do", 1)[0]
    listed = set(re.findall(r"tests/(test_[a-z0-9_]+\.py)", loop))
    for name in listed:
        assert (ROOT / "tests" / name).is_file(), f"tests.yml lists missing tests/{name}"
    mine = {p.name for p in (ROOT / "tests").glob("test_harnesstruth_*.py")}
    assert mine and mine <= listed, f"not run in CI: {sorted(mine - listed)}"
    assert "--profile smoke" in text, "the smoke step is still there"


# --------------------------------------------------------------------------- #
# The header's list against the loop (review of 2026-10-19)
#
# Shown failing first: at f93283d the header had no list (it named families
# and a few files), said "tests/test_env_pins.py is not listed" four lines
# after saying the loop ran it, and the loop held none of the files below.
# --------------------------------------------------------------------------- #
def _tests_yml() -> str:
    return (WF / "tests.yml").read_text(encoding="utf-8")


def _flat_header() -> str:
    head = _tests_yml().split("\nname:", 1)[0]
    return " ".join(head.replace("#", " ").split())


def _loop() -> set[str]:
    loop = _tests_yml().split("for t in", 1)[1].split("; do", 1)[0]
    return set(re.findall(r"tests/(test_[a-z0-9_]+\.py)", loop))


def _block(flat: str, start: str, end: str) -> str:
    assert start in flat and end in flat, f"the header has no {start!r} ... {end!r} block"
    return flat.split(start, 1)[1].split(end, 1)[0]


def _names(block: str) -> set[str]:
    """Test file names in a header block, bare or with .py; `test_x_*` stands
    for every tests/test_x_*.py, and must stand for at least one."""
    out: set[str] = set()
    for tok in re.findall(r"\b(test_[a-z0-9_]+\*?)(?:\.py)?", block):
        if tok.endswith("*"):
            fam = {p.name for p in (ROOT / "tests").glob(tok + ".py")}
            assert fam, f"the header names {tok} and no tests/{tok}.py exists"
            out |= fam
        else:
            out.add(tok + ".py")
    return out


def test_the_header_lists_exactly_the_files_the_loop_runs():
    """A reader deciding what CI covers reads the header, not the bash loop.
    `test_x_*` in the header must mean every such file, so a family member
    left off the loop shows up here too."""
    said = _names(_block(_flat_header(), "THE LOOP RUNS", "END OF THE LIST"))
    ran = _loop()
    assert said == ran, (f"the header names but the loop does not run: "
                         f"{sorted(said - ran)}; the loop runs but the header "
                         f"does not name: {sorted(ran - said)}")


def test_a_file_the_header_calls_unlisted_is_not_in_the_loop():
    """The flattened header (the env_pins sentence broke its line between
    "is not" and "listed"), matched case-blind ("is NOT listed"), compared by
    exact name (a substring test would call test_kpi_report.py listed because
    of test_wp4outputs_kpi_report.py)."""
    flat = _flat_header()
    excluded = _names(_block(flat, "NOT LISTED, on purpose:", "END OF THE EXCLUSIONS"))
    excluded |= {m + ".py" if not m.endswith(".py") else m for m in re.findall(
        r"(test_[a-z0-9_]+(?:\.py)?) is not listed", flat, flags=re.I)}
    assert excluded, "the header names no excluded file: did the wording move?"
    both = excluded & _loop()
    assert not both, f"the header says these are not listed, but the loop runs them: {sorted(both)}"


def test_the_files_the_october_review_asked_for_run_in_ci():
    """Each was run first in a clean `git archive` copy on Linux (WSL, one
    venv per job) and on Windows; see the header. test_fsm drives every FSM
    edge (guardrail/fsm.py says so), test_pas_ardupilot is the ArduPilot
    perception rail's own file (type_mask, frames, takeover), test_sitl_rails
    and test_mavlink_adapter hold the pymavlink rail's pacing and the mode
    routing, test_public_docs runs the README's code sample."""
    want = {"test_fsm.py", "test_policy_hash.py", "test_csp.py",
            "test_policy_dsl_grant_form.py", "test_replay_identity.py",
            "test_vla_backends.py", "test_prefix_eval.py", "test_fenceguard.py",
            "test_follow_motion.py", "test_identity.py", "test_identity_lock.py",
            "test_pas_ardupilot.py", "test_sitl_rails.py", "test_mavlink_adapter.py",
            "test_deploy_configs.py", "test_public_docs.py", "test_ft_report.py"}
    missing = want - _loop()
    assert not missing, f"not run in CI: {sorted(missing)}"


def test_the_rest_listener_tests_cannot_skip_on_the_job_that_installs_their_imports():
    """K4: the hot-apply-over-REST and mTLS allow-list tests import fastapi,
    uvicorn and httpx (and cryptography for the PKI). Until 2026-10-19 no job
    installed uvicorn, so all three SKIPped on every job and the loop, which
    reads only exit codes, stayed green. Now one job installs all four and
    lists both files in `no_skip`, and the loop fails on their SKIP lines."""
    doc = _yaml(WF / "tests.yml")
    jobs = doc["jobs"]["guardrail"]["strategy"]["matrix"]["include"]
    need = ("fastapi", "uvicorn", "httpx", "cryptography")
    full = [j for j in jobs
            if all(re.search(rf"(^|\s){n}(==|\s|$)", j.get("extras", "")) for n in need)]
    assert full, f"no job installs {need} together: {[j.get('extras') for j in jobs]}"
    files = {"tests/test_railinputs_node.py", "tests/test_railinputs_hotapply.py"}
    for j in full:
        assert files <= set(str(j.get("no_skip", "")).split()), j
    run = next(s["run"] for s in _steps(doc) if s.get("name") == "Standalone test files")
    assert "matrix.no_skip" in run and "grep -q '^SKIP'" in run, \
        "the loop does not read the SKIP lines of the no_skip files"
    assert "PIPESTATUS[0]" in run, "the loop must fail on python's exit code, not tee's"
    for f in files:
        src = (ROOT / f).read_text(encoding="utf-8")
        assert "import uvicorn" in src, f"{f} no longer imports uvicorn: re-check `need`"


# --------------------------------------------------------------------------- #
# Complete by construction (review of the 2026-10-19 merges: docs-ci P1, P4,
# P8; harness-tools P1)
#
# Shown failing first: at 2b3ad56 the header said "Every other test file stays
# off CI for the reasons under WHAT DOES NOT RUN HERE" (demo/out, simulators,
# WSL, ROS 2, SITL, GPU), while test_paraphraser (84/84, the WP2 Paraphraser's
# own file), test_geo_to_policy, test_vla_bridge and seven more ran clean on a
# clean copy, and the harness-tools review's regression tests (the claims
# scan's, the tracker server's CSRF guard, the deliverable encoder's, the
# update log's) were neither run nor excluded. Its NOT LISTED reasons had gone stale too:
# test_replay ran 40 of its 60 tests on a clean copy, not "2 of its 20".
# no_skip named the two railinputs files only, so test_harness_service's gRPC
# tests and test_api's routes could turn into SKIPs on the jobs that install
# their imports while the job stayed green.
# --------------------------------------------------------------------------- #

# Every tests/test_*.py the loop does not run: the pip package whose absence
# makes it fail on every job ("" when the cause is not a package), and why.
# The header's NOT LISTED block names exactly these files, and each file's
# entry there carries its reason's "N of its M" count and names its package
# (test_the_exclusion_reasons_are_the_headers below). Measured 2026-10-19 on
# a clean `git archive` copy under WSL Ubuntu, in one venv per job
# (requirements.txt plus that job's extras) on Python 3.12, and all six
# re-measured the same day on real 3.10.22 and 3.11.17 venvs with each job's
# exact packages.
EXCLUDED: dict[str, tuple[str, str]] = {
    "test_capture_pairing.py": (
        "opencv", "5 of its 8 tests ERROR: demo/semantic_demo.py's capture path imports cv2"),
    "test_city_traffic.py": (
        "projectairsim", "1 of its 34 tests FAILs (the update stagger): the fake world's pose "
                         "calls come only after demo/moving_car.py imports projectairsim"),
    "test_deck_scorer_parity.py": (
        "", "7 of its 13 tests need flight logs under demo/out/, and its JavaScript "
            "comparisons return early, counted as passes, where node is absent (WSL has none)"),
    "test_policy_hud.py": ("pillow", "6 of its 45 tests ERROR without Pillow (the overlay drawing)"),
    "test_hud_fits.py": ("pillow", "8 of its 12 tests ERROR without Pillow (the panels drawn "
                                   "on blank frames)"),
    "test_range_and_lock.py": ("opencv", "16 of its 112 tests ERROR without OpenCV"),
    "test_two_view.py": ("opencv", "6 of its 9 tests ERROR without OpenCV and Pillow"),
}


def _matrix_jobs() -> list[dict]:
    return _yaml(WF / "tests.yml")["jobs"]["guardrail"]["strategy"]["matrix"]["include"]


def _package(spec: str) -> str:
    """`'protobuf>=7.35.1'` -> `protobuf`; `numpy==1.26.4; python_version < "3.11"`
    -> `numpy`."""
    return re.split(r"[<>=!~;\[\s]", spec.strip().strip("'\""), maxsplit=1)[0].lower()


def _installed(job: dict) -> set[str]:
    """What a job's install step names: requirements.txt plus its extras."""
    req = [ln for ln in (ROOT / "requirements.txt").read_text(encoding="utf-8").splitlines()
           if ln.strip() and not ln.lstrip().startswith("#")]
    return {_package(s) for s in req + str(job.get("extras", "")).split()} - {""}


def test_every_test_file_is_in_the_loop_or_excluded_with_its_reason():
    """The header cannot drift again: a new tests/test_*.py must go into the
    loop or into NOT LISTED (and EXCLUDED) with a reason, and an exclusion
    whose package a job starts installing must be re-run there."""
    files = {p.name for p in (ROOT / "tests").glob("test_*.py")}
    ran = _loop()
    said = _names(_block(_flat_header(), "NOT LISTED, on purpose:", "END OF THE EXCLUSIONS"))
    assert said == set(EXCLUDED), (f"the header's NOT LISTED block and EXCLUDED differ: header "
                                   f"only {sorted(said - set(EXCLUDED))}, EXCLUDED only "
                                   f"{sorted(set(EXCLUDED) - said)}")
    assert set(EXCLUDED) <= files, f"excluded files that do not exist: {sorted(set(EXCLUDED) - files)}"
    both = ran & set(EXCLUDED)
    assert not both, f"excluded and in the loop: {sorted(both)}"
    left = files - ran - set(EXCLUDED)
    assert not left, (f"neither run in CI nor excluded with a reason: {sorted(left)}; run each "
                      f"on a clean copy in the three job configurations, then list or exclude it")
    jobs = _matrix_jobs()
    for name, (pkg, why) in EXCLUDED.items():
        assert len(why.split()) >= 6, f"{name}: say what fails and why, not {why!r}"
        if pkg:
            for j in jobs:
                assert not any(p.startswith(pkg) for p in _installed(j)), \
                    (f"the {j['python']} job installs {pkg} now: run {name} there and list it, "
                     f"or say why it still cannot run")


def _excluded_entries(flat: str) -> dict[str, str]:
    """The NOT LISTED block split per file: name -> the text of its entry."""
    block = _block(flat, "NOT LISTED, on purpose:", "END OF THE EXCLUSIONS")
    parts = re.split(r"\b(test_[a-z0-9_]+\.py):", block)
    return {parts[i]: parts[i + 1] for i in range(1, len(parts) - 1, 2)}


def test_the_exclusion_reasons_are_the_headers():
    """Review of the F9b merge (P6): the EXCLUDED comment said the header
    names these files "with the same reasons", and only the names were
    compared, so a reason could drift on one side unnoticed. Each EXCLUDED
    reason carries its measured "N of its M" count; the header's entry for
    that file must carry the same count and name the package. Shown failing
    first: at a8ae8d5 EXCLUDED said test_city_traffic's "update-stagger test
    FAILs" with no count, where the header said "1 of its 34 tests FAILs"."""
    entries = _excluded_entries(_flat_header())
    assert set(entries) == set(EXCLUDED), (sorted(entries), sorted(EXCLUDED))
    for name, (pkg, why) in EXCLUDED.items():
        m = re.search(r"\b\d+ of its \d+\b", why)
        assert m, f"{name}: the EXCLUDED reason gives no 'N of its M' count: {why!r}"
        assert m.group(0) in entries[name], \
            f"{name}: the header's entry does not say {m.group(0)!r}: {entries[name]!r}"
        if pkg:
            assert pkg in entries[name].lower(), \
                f"{name}: the header's entry does not name {pkg!r}: {entries[name]!r}"


# --------------------------------------------------------------------------- #
# A listed test cannot pass by returning early (review of the F9b merge, P2)
#
# Shown failing first: at a8ae8d5 the header said "Every SKIP prints its line",
# and in listed files a test that found no flight log, map or git history
# returned None, which the runner printed as PASS. On a clean copy (measured
# 2026-10-19 on real 3.10.22 / 3.11.17): test_track_truth's two
# recorded-flight checks, test_recorder's sidecar check, test_citylife_peds'
# street-mask check (its runner counted no SKIP at all) and test_build_eval_
# data's git check, as the review found, and, found by this check the same
# day, test_identity's CityLife street-mask check and test_manifest's
# code-revision (no git) and reference-repository checks; and
# test_guardrail_coverage's runner printed PASS for the SKIP its
# recorded-flight check returned. Nine more guarded the tracked city map
# (demo/out/citymap/, there on every clean copy) the same way, so they ran
# on CI but would have read PASS without it: test_fenceguard's five,
# test_guardrail_coverage's two and test_check_contract's two.
# --------------------------------------------------------------------------- #

# A bare `return` under an `if` after the test has already asserted its own
# half: the half that needs a missing import is dropped, and the header says
# so. Each entry is (file, test) -> why it is a partial check, not a no-op.
PARTIAL_RETURNS: dict[tuple[str, str], str] = {
    ("test_harness_service.py",
     "test_a_lat_lon_that_is_not_a_number_is_invalid_argument_not_internal"): (
        "the in-process Harness half asserts first; the gRPC half needs grpcio, which only "
        "the requirements-only job lacks (the file is no_skip on the other two)"),
    ("test_wp4outputs_harness.py", "test_ticks_flown_is_unset_until_it_is_known"): (
        "the in-process Harness half asserts first; the gRPC status half needs grpcio, "
        "which only the requirements-only job lacks"),
}


def _is_none(node) -> bool:
    return node is None or (isinstance(node, ast.Constant) and node.value is None)


def _recording_helpers(tree: ast.Module) -> set[str]:
    """The module's `_skip` / `_need_*` functions that record a skip where the
    runner counts it: they raise (tests/test_real_vla_prompt.py's `_skip`
    raises Skipped), append to SKIPPED (tests/test_env_pins.py's `_skip`), or
    call one that does (its `_need_bash`). A helper that only prints is not
    one: a bare return after it is still a PASS."""
    defs = {n.name: n for n in tree.body if isinstance(n, ast.FunctionDef)
            and re.fullmatch(r"_skip|_need_\w+", n.name)}
    rec: set[str] = set()
    grew = True
    while grew:
        grew = False
        for name, fn in defs.items():
            if name in rec:
                continue
            for n in ast.walk(fn):
                call = n.func if isinstance(n, ast.Call) else None
                if isinstance(n, ast.Raise) or \
                        (isinstance(call, ast.Attribute) and call.attr == "append"
                         and isinstance(call.value, ast.Name) and call.value.id == "SKIPPED") or \
                        (isinstance(call, ast.Name) and call.id in rec):
                    rec.add(name)
                    grew = True
                    break
    return rec


def _calls_one_of(node, names: set[str]) -> bool:
    return any(isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in names
               for n in ast.walk(node))


def _early_returns(fn: ast.FunctionDef, recording: set[str]) -> list[int]:
    """Lines of the bare / None returns under an `if` in a test function (not
    in a nested def, not in an except handler), unless that `if` records a
    skip through one of the `recording` helpers."""
    out: list[int] = []

    def visit(node, guarded):
        for child in ast.iter_child_nodes(node):
            if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef,
                                  ast.Lambda, ast.ExceptHandler)):
                continue
            if isinstance(child, ast.If):
                visit(child, not _calls_one_of(child, recording))
            elif isinstance(child, ast.Return):
                if guarded and _is_none(child.value):
                    out.append(child.lineno)
            else:
                visit(child, guarded)
    visit(fn, False)
    return out


def _returns_a_value(fn: ast.FunctionDef) -> bool:
    stack = list(fn.body)
    while stack:
        n = stack.pop()
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Lambda)):
            continue
        if isinstance(n, ast.Return) and not _is_none(n.value):
            return True
        stack.extend(ast.iter_child_nodes(n))
    return False


def test_no_listed_test_can_pass_by_returning_early():
    """Every test function in a file the loop runs: no bare `return` under an
    `if` (the test returns the SKIP sentinel instead, or asserts), and a file
    whose tests return a value has a runner that counts it as a skip. The
    exceptions are PARTIAL_RETURNS, each with its reason, and an `if` that
    records its skip through a helper (_recording_helpers), whose file's
    runner must count that kind."""
    early, uncounted, used = [], [], set()
    for name in sorted(_loop()):
        src = (ROOT / "tests" / name).read_text(encoding="utf-8")
        tree = ast.parse(src)
        recording = _recording_helpers(tree)
        valued = helper = False
        for fn in tree.body:
            if not (isinstance(fn, ast.FunctionDef) and fn.name.startswith("test_")):
                continue
            valued |= _returns_a_value(fn)
            helper |= _calls_one_of(fn, recording)
            for line in _early_returns(fn, recording):
                if (name, fn.name) in PARTIAL_RETURNS:
                    used.add((name, fn.name))
                else:
                    early.append(f"{name}:{line} {fn.name}")
        runner = src.split('if __name__ == "__main__":', 1)[-1]
        counts_returned = re.search(r"==\s*(SKIP\b|\"SKIP\"|'SKIP')", runner)
        counts_own = re.search(r"\bSKIPPED\b|except\s+Skipped\b", runner)
        if (valued and not counts_returned) or (helper and not (counts_returned or counts_own)):
            uncounted.append(name)
    assert not early, ("these tests return None early, which the runner prints as PASS "
                       "with nothing checked; return the SKIP sentinel (and print why): "
                       + "; ".join(early))
    assert not uncounted, f"tests here return SKIP but the runner does not count it: {uncounted}"
    stale = set(PARTIAL_RETURNS) - used
    assert not stale, f"PARTIAL_RETURNS names returns that no longer exist: {sorted(stale)}"
    for key, why in PARTIAL_RETURNS.items():
        assert len(why.split()) >= 8, f"{key}: say what still runs and what is dropped"


def test_the_harness_and_api_tests_cannot_skip_where_their_imports_are_installed():
    """docs-ci P4: the header said test_harness_service runs in full on the
    3.10 job and the 3.11 extras job, and that test_api's routes run on the
    extras job, and nothing enforced either; an import regression would SKIP
    them under a green job (the K4 failure mode). Measured with the loop's own
    step in WSL: test_harness_service 56/56 on both jobs, test_api 14/14."""
    jobs = _matrix_jobs()
    grpc = [j for j in jobs if {"grpcio", "protobuf", "grpcio-tools", "cryptography"} <= _installed(j)]
    api = [j for j in jobs if {"fastapi", "httpx", "uvicorn"} <= _installed(j)]
    assert sorted(j["python"] for j in grpc) == ["3.10", "3.11"], [j.get("extras") for j in jobs]
    assert api, "no job installs fastapi, httpx and uvicorn together"
    for j in grpc:
        assert "tests/test_harness_service.py" in str(j.get("no_skip", "")).split(), j
    for j in api:
        assert "tests/test_api.py" in str(j.get("no_skip", "")).split(), j
    for j in jobs:
        for f in str(j.get("no_skip", "")).split():
            assert Path(f).name in _loop(), f"no_skip names {f}, which the loop does not run"
    assert "grpc_tools" in (ROOT / "tests/test_harness_service.py").read_text(encoding="utf-8")
    assert "fastapi" in (ROOT / "tests/test_api.py").read_text(encoding="utf-8")


def test_the_parquet_tests_run_on_the_job_that_installs_pyarrow():
    """Review of the T1d branch (P5): the Parquet writer and its read-back
    check (tools/export_episodes.py) were tested only on the lab desktop: no
    job installed pyarrow, so test_wp4outputs_exporters' Parquet tests SKIPped
    on all three while the jobs stayed green (the K4 failure mode). Shown
    failing at 044f0fc: no job's extras named pyarrow. Now the 3.11 extras
    job installs the version the writer was built with and lists the file in
    `no_skip`; the requirements-only job installs none, so the absent-pyarrow
    paths (SKIP line, stale-file removal, exit 3) still run there. pyarrow
    26.0.0 requires Python >= 3.11 (PyPI metadata; no cp310 wheel), so the
    3.10 job cannot take it."""
    jobs = _matrix_jobs()
    with_pq = [j for j in jobs if "pyarrow" in _installed(j)]
    assert [j["python"] for j in with_pq] == ["3.11"], [j.get("extras") for j in jobs]
    for j in with_pq:
        assert re.search(r"(^|\s)pyarrow==26\.0\.0(\s|$)", j["extras"]), j["extras"]
        assert "tests/test_wp4outputs_exporters.py" in str(j.get("no_skip", "")).split(), j
    bare = [j for j in jobs if not str(j.get("extras", "")).strip()]
    assert bare and not any("pyarrow" in _installed(j) for j in bare), bare
    assert "test_wp4outputs_exporters.py" in _loop()
    src = (ROOT / "tests" / "test_wp4outputs_exporters.py").read_text(encoding="utf-8")
    assert "import pyarrow" in src, "the file no longer imports pyarrow: re-check the job"


def test_the_rosbag2_tests_run_on_the_job_that_lists_the_exporters_in_no_skip():
    """Run 44991484912 (2026-11-22): test_wp4outputs_exporters gained a round
    trip through a real rosbag2 on 2026-11-02 that SKIPs without `rosbags`,
    while the 3.11 extras job, which lists the file in `no_skip`, did not
    install rosbags, so that job failed on the SKIP line. A job that lists
    the file in `no_skip` must install rosbags, pinned to vla-real's version."""
    jobs = _matrix_jobs()
    strict = [j for j in jobs
              if "tests/test_wp4outputs_exporters.py" in str(j.get("no_skip", "")).split()]
    assert strict, "no job lists test_wp4outputs_exporters.py in no_skip"
    for j in strict:
        assert re.search(r"(^|\s)rosbags==0\.10\.11(\s|$)", j["extras"]), j["extras"]
    src = (ROOT / "tests" / "test_wp4outputs_exporters.py").read_text(encoding="utf-8")
    assert "have_rosbags()" in src, "the file no longer reads rosbags: re-check the job"


def test_the_job_name_does_not_carry_the_matrix_lists():
    """docs-ci P8: without a `name`, GitHub names each job after every matrix
    value, so adding a file to `no_skip` renamed the job and would break any
    required check keyed on its name. The name must say only the interpreter
    and whether extras are installed, and tell the three jobs apart."""
    job = _yaml(WF / "tests.yml")["jobs"]["guardrail"]
    name = str(job.get("name", ""))
    assert name.startswith("guardrail (") and "matrix.python" in name, name
    assert "no_skip" not in name and "matrix.extras }}" not in name, name
    shown = {(j["python"], j.get("extras", "") == "") for j in _matrix_jobs()}
    assert len(shown) == len(_matrix_jobs()), "two jobs would share a name"


def test_the_claims_scan_runs_as_its_own_step():
    """harness-tools P1: check_claims passes on a clean clone since
    2026-10-19 (272/272 files clean, 4 SKIP-LOCAL, exit 0 in all three WSL
    venvs), so CI runs the tool itself, whose exit code covers the missing
    corrected values the test file does not check over the whole scope."""
    runs = [str(s.get("run", "")).strip() for s in _steps(_yaml(WF / "tests.yml"))]
    assert "python tools/check_claims.py" in runs, runs


def test_the_files_the_second_october_review_found_off_ci_run_in_ci():
    """Named by the two reviews of the 2026-10-19 merges: the harness-tools
    regression tests, and the files the docs-ci review ran clean on a clean
    copy (plus test_replay and test_kpi_report, whose stated exclusions were
    stale). And test_demo_negative_xy (review of the F8b merge, P3): neither
    in the loop nor excluded at a8ae8d5, so this file's completeness check
    failed there; 2/2 on a clean copy in all three jobs' packages on real
    Python 3.10.22 and 3.11.17 (demo/follow_vlm.py and demo/semantic_seek.py
    import numpy, shapely and guardrail, not the simulator)."""
    want = {"test_check_claims.py", "test_tracker_serve.py", "test_encode_deliverable.py",
            "test_add_update.py", "test_make_demo_video.py", "test_track_truth.py",
            "test_paraphraser.py", "test_geo_to_policy.py", "test_drive_signals_dsl.py",
            "test_vla_bridge.py", "test_ros2_package.py", "test_search.py",
            "test_target_state.py", "test_trail.py", "test_camera_model.py",
            "test_occ_bands.py", "test_real_vla_prompt.py", "test_replay.py",
            "test_kpi_report.py", "test_demo_negative_xy.py"}
    missing = want - _loop()
    assert not missing, f"not run in CI: {sorted(missing)}"


def test_the_hold_point_and_window_lead_files_run_in_ci():
    """The escalation FSM's hold points (guardrail/holdpoint.py) and the
    DSL's time-window lead warning (guardrail/compiler.py) have their own
    files since 2026-10-19, and the hold transit's every-instant guarantee
    (transit_breaks) its own since 2026-10-20, and a window opening on the
    aircraft sooner than it can leave (Shield._opening_imposed, C2) its own
    since 2026-10-21; all run headless on every job."""
    missing = {"test_hold_points.py", "test_hold_transit.py",
               "test_window_lead_lint.py", "test_window_opens_on.py"} - _loop()
    assert not missing, f"not run in CI: {sorted(missing)}"


def test_the_tracker_dashboard_files_run_in_ci():
    """Wave V1 (2026-10-21): the tracker's Dashboard data builder, its live
    status (heartbeats written inside the flight scripts) and the to-do list
    each have a file; all build their own fixtures headless, and only their
    real-data checks SKIP where tracker/data is absent (a clean clone)."""
    missing = {"test_build_dashboard.py", "test_live_status.py", "test_todo.py"} - _loop()
    assert not missing, f"not run in CI: {sorted(missing)}"


def test_the_own_velocity_forecast_test_runs_in_ci():
    """Wave T1 (2026-10-20): the own-velocity forecast's file - the 18,000-
    decision identity proof against c77c77d, the response fit on the
    committed recorded flights, the closed loop - on its tests/fixtures/
    copies, so it needs no demo/out."""
    assert "test_own_velocity_forecast.py" in _loop(), "not run in CI"


def test_the_aerialvla_codec_and_server_tests_run_in_ci():
    """Wave V1 (2026-10-21): the strict AerialVLA output reader (every
    malformed output of the 4 Aug ablation pinned as a parse failure), the
    byte-exact prompt, and the protocol-v2 server driven by a scripted model.
    Neither needs a GPU or torch; their few Pillow / D:/models checks SKIP,
    counted, where those are absent."""
    missing = {"test_aerialvla_codec.py", "test_vla_server.py"} - _loop()
    assert not missing, f"not run in CI: {sorted(missing)}"


def test_the_aerialvla_image_tests_run_with_pillow_on_one_job():
    """Review of V1a (P9): the image tests - the mosaic a flight depends on,
    the base64/JPEG round trip, the decompression-bomb refusal, real frames
    through the server - SKIPped on every job, because no job installs
    Pillow; a regression in build_mosaic or decode_image_b64 would ship
    green. Shown failing at 5e2ff31: no step installed Pillow. Now one step
    of the 3.10 job (vla-real is 3.10 with Pillow 12.2.0) installs it into a
    directory only that step puts on PYTHONPATH - so the loop, where
    test_railvideo_recording's wall-clock tests stay lab-only, and the smoke
    step never see it - and runs both files with GUARDRAIL_REQUIRE_PILLOW=1,
    which turns their Pillow SKIPs into failures."""
    steps = [s for s in _steps(_yaml(WF / "tests.yml")) if "pillow==" in str(s.get("run", ""))]
    assert len(steps) == 1, [s.get("name") for s in steps]
    st = steps[0]
    run = st["run"]
    assert re.search(r"pip install --target \S+ pillow==12\.2\.0", run), run
    assert "PYTHONPATH=" in run, "Pillow must reach only this step's interpreter"
    assert "matrix.python == '3.10'" in str(st.get("if", "")), st.get("if")
    assert str((st.get("env") or {}).get("GUARDRAIL_REQUIRE_PILLOW")) == "1", st.get("env")
    for f in ("test_aerialvla_codec.py", "test_vla_server.py"):
        assert f"tests/{f}" in run, f
        src = (ROOT / "tests" / f).read_text(encoding="utf-8")
        assert "GUARDRAIL_REQUIRE_PILLOW" in src, f"{f} would still SKIP without Pillow there"
    names = [s.get("name") for s in _steps(_yaml(WF / "tests.yml"))]
    assert names.index(st["name"]) > names.index("Standalone test files"), names
    for j in _matrix_jobs():
        assert "pillow" not in _installed(j), f"a job installs Pillow for the loop: {j}"


def test_the_vla_pilot_link_test_runs_in_ci():
    """Wave V1 (2026-10-21): guardrail/vla_link.py, the AerialVLA pilot's
    protocol v2 client, step tracker and records. Its file needs no model,
    GPU or simulator: the TCP tests run against tests/vla_fake_server.py on
    loopback, and the closed loops are point-vehicle kinematics. Its helper
    is not a test file, so it must not be listed as one."""
    assert "test_vla_link.py" in _loop(), "not run in CI"
    assert (ROOT / "tests" / "vla_fake_server.py").is_file()
    assert "vla_fake_server.py" not in _loop()


def test_the_ros2_vla_bridge_test_runs_in_ci():
    """Wave V2 branch c (2026-10-23): sitl/ros2_vla_bridge_node.py, AerialVLA
    in the ROS 2 rail's VLA slot (to-do VLA-08), and the Shield node's side
    of it. Its file needs no ROS, model or simulator: the bridge's pure core
    flies a point vehicle against tests/vla_fake_server.py on loopback, the
    real ShieldNode runs on tests/test_railinputs_node.py's stand-in ROS
    stack, and the bridge's ROS class on a stand-in rclpy. It imports
    neither OpenCV nor Pillow at module level (Pillow only to check the
    JPEG codec where it is installed, the PNG one where it is not)."""
    assert "test_ros2_vla_bridge.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_ros2_vla_bridge.py").read_text(encoding="utf-8")
    assert "import cv2" not in src and "vla_fake_server" in src
    assert "test_railinputs_node" in src, "the Shield node's stand-in stack moved"


def test_the_vla_flight_tests_run_in_ci():
    """Wave V2 (2026-10-22): the CityLife VLA flight (demo/vla_fly.py,
    demo/vla_mission.py) and its offline replay gate (tools/
    vla_replay_gate.py). Their files need no simulator, GPU or model: a
    point vehicle and tests/vla_fake_server.py stand in, the server
    lifecycle starts demo/vla_server_v2.py's scripted stand-in, and the
    launcher test runs scripts/run_vla_fly.ps1 itself with -PrintArgs - its
    real parameter binding, nothing started (SKIP without PowerShell, after
    its text checks)."""
    loop = _loop()
    for f in ("test_vla_fly.py", "test_vla_fly_fakesim.py", "test_vla_replay_gate.py"):
        assert f in loop, f"{f} is not run in CI"
        assert (ROOT / "tests" / f).is_file()
    # The fake-simulator file needs OpenCV and Pillow: it must SKIP, not
    # pass, where they are absent, and no job may pretend to install them.
    src = (ROOT / "tests" / "test_vla_fly_fakesim.py").read_text(encoding="utf-8")
    assert "return SKIP" in src and "import cv2" in src
    for j in _matrix_jobs():
        assert not any(p.startswith(("opencv", "pillow")) for p in _installed(j)), j


def test_the_follow_dataset_test_runs_in_ci_and_its_mosaic_with_pillow():
    """Wave FT-D (2026-10-23): the follow expert's AerialVLA recording
    (demo/vla_record.py, follow_vlm --record-vla) and the step-label builder
    (tools/build_follow_dataset.py). No simulator, GPU or model: synthetic
    recordings, the real SemanticObs pose ring and VLAFrames with a fake
    encoder. Its training-mosaic test needs Pillow, so it SKIPs in the loop
    and runs in the 3.10 job's Pillow step, where GUARDRAIL_REQUIRE_PILLOW=1
    makes a missing Pillow a failure; its flight-encoder test needs OpenCV,
    which no job installs, and SKIPs everywhere but the lab."""
    assert "test_follow_dataset.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_follow_dataset.py").read_text(encoding="utf-8")
    assert "GUARDRAIL_REQUIRE_PILLOW" in src and "return SKIP" in src
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"
    steps = [s for s in _steps(_yaml(WF / "tests.yml")) if "pillow==" in str(s.get("run", ""))]
    assert len(steps) == 1 and "tests/test_follow_dataset.py" in steps[0]["run"], steps


def test_the_follow_fine_tune_and_smoothing_tests_run_in_ci():
    """Wave FT (2026-10-23): the follow fine-tune (training/
    finetune_aerialvla_follow.py: the format-exact encoding, the held-out
    metrics, the checkpoint's identity through the server, the dashboard
    rule and the adapter evaluation tool) and the step tracker's follow
    smoothing with tools/compare_motion.py. Neither needs a GPU, a model or
    a simulator; the fine-tune file's Pillow / torch / real-tokenizer checks
    SKIP where those are absent, and its runner counts them."""
    loop = _loop()
    for f in ("test_finetune_follow.py", "test_vla_follow_smooth.py"):
        assert f in loop, f"{f} is not run in CI"
        src = (ROOT / "tests" / f).read_text(encoding="utf-8")
        runner = src.split('if __name__ == "__main__":', 1)[-1]
        assert "== SKIP" in runner, f"{f}: the runner does not count the SKIP"
    src = (ROOT / "tests" / "test_finetune_follow.py").read_text(encoding="utf-8")
    assert "return SKIP" in src and "GUARDRAIL_REQUIRE_PILLOW" in src


def test_the_dagger_recording_test_runs_in_ci():
    """DAgger for the follow fine-tune (2026-10-24): AerialVLA flying seeded
    windows of the follow expert's recording (demo/vla_dagger.py, follow_vlm
    --record-perturb-vla, run_citylife_follow.ps1 -RecordPerturbVla) and the
    dataset builder's rule on its records. No simulator, GPU or model: a stub
    client on a fake clock, and tests/vla_fake_server.py on an ephemeral
    loopback port with the real protocol-v2 client. It needs neither OpenCV
    nor Pillow (a fake JPEG encoder), so nothing in it may SKIP; its runner
    counts a SKIP all the same."""
    assert "test_vla_dagger.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_dagger.py").read_text(encoding="utf-8")
    assert "import vla_fake_server" in src and "assert srv.port != 8790" in src
    # Every address a test connects to is an ephemeral port, never 8790 (the
    # real server's, which may be serving the model on the lab machine).
    addrs = re.findall(r'\bD\.make_vla_perturber\(\s*(f?"[^"]*")', src)
    assert addrs and all(a.startswith('f"127.0.0.1:{') for a in addrs), addrs
    assert "import cv2" not in src and "from PIL" not in src
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"


def test_the_prev_front_tile_and_rate_execution_test_runs_in_ci():
    """The follow fine-tune's two fixes (2026-10-24): the mosaic's lower tile
    as the front frame 1 s earlier (one codec rule for tools/
    build_follow_dataset.py and vla_mission.VLAFrames, the trainer's
    provenance, the refusal before take-off in vla_fly and the DAgger
    recorder) and a step flown as a rate over its label horizon
    (vla_link.TrackerConfig.rate_horizon_s, vla_fly --step-as-rate). No
    simulator, GPU or model: synthetic recordings, a fake pose ring, a stub
    client, tests/vla_fake_server.py on an ephemeral port (never 8790). Its
    prev_front mosaic and evaluation tests need Pillow and run in the 3.10
    job's Pillow step (GUARDRAIL_REQUIRE_PILLOW=1); its training-loop test
    needs torch and SKIPs on every job; the runner counts both."""
    assert "test_vla_prev_front_rate.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_prev_front_rate.py").read_text(encoding="utf-8")
    assert "GUARDRAIL_REQUIRE_PILLOW" in src and "return SKIP" in src
    assert "import vla_fake_server" in src and "assert srv.port != 8790" in src
    addrs = re.findall(r'\bD\.make_vla_perturber\(\s*(f?"[^"]*")', src)
    assert addrs and all(a.startswith('f"127.0.0.1:{') for a in addrs), addrs
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"
    steps = [s for s in _steps(_yaml(WF / "tests.yml")) if "pillow==" in str(s.get("run", ""))]
    assert len(steps) == 1 and "tests/test_vla_prev_front_rate.py" in steps[0]["run"], steps


def test_the_follow_hint_modes_test_runs_in_ci():
    """The follow dataset's memory and search samples and its close rule
    (2026-10-24): one hint rule (vla_mission.follow_hint_step) for the
    flight's DetectorHint and tools/build_follow_dataset.py --hint-modes /
    --close-bottom-frac, the mirror, the stats per kind, the default
    unchanged, the trainer's reading and the evaluation tool's per-kind
    metrics. Synthetic recordings with no images: no simulator, GPU, model,
    Pillow, OpenCV or socket, so nothing in it may SKIP; its runner counts
    a SKIP all the same."""
    assert "test_follow_hint_modes.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_follow_hint_modes.py").read_text(encoding="utf-8")
    assert "return SKIP" not in src and "images=True" not in src and "images=False" in src
    for dep in ("import cv2", "from PIL", "import PIL", "socket", "8790"):
        assert dep not in src, dep


def test_the_ceiling_flight_test_runs_in_ci():
    """The follow fine-tune's ceiling flight (2026-10-24): the follow expert
    held to a VLA's decision rate (demo/decide_rate.py, follow_vlm
    --decide-every-s / --decide-delay-s, run_citylife_follow.ps1
    -DecideEveryS / -DecideDelayS). Synthetic ticks only: no simulator, GPU,
    model, network, OpenCV or Pillow, so nothing in it may SKIP; its runner
    counts a SKIP all the same. main() is asked only to refuse, with fly()
    stubbed, so a refusal that regressed cannot start a flight in CI."""
    assert "test_follow_decide_rate.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_follow_decide_rate.py").read_text(encoding="utf-8")
    assert "real, F.fly = F.fly, _no_flight" in src, "main() is asked without fly() stubbed"
    assert "return SKIP" not in src, "nothing in it may SKIP"
    for banned in ("import cv2", "from PIL", "import socket", "8790"):
        assert banned not in src, banned
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"


def test_the_speed_words_test_runs_in_ci():
    """The follow fine-tune's proprioception (2026-10-24): the aircraft's
    own speed as words after the object (one codec rule for tools/
    build_follow_dataset.py --speed-words and vla_mission.VLAFrames, the
    trainer's provenance, the refusal before take-off in vla_fly and the
    DAgger recorder either way). No simulator, GPU or model: synthetic
    recordings, SemanticObs fed by hand, a stub client, tests/
    vla_fake_server.py on an ephemeral port (never 8790), the server's core
    with injected decoders. Its evaluation through the server's mosaic
    needs Pillow and runs in the 3.10 job's Pillow step
    (GUARDRAIL_REQUIRE_PILLOW=1); its training-loop test needs torch and
    SKIPs on every job; the runner counts both."""
    assert "test_vla_speed_words.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_speed_words.py").read_text(encoding="utf-8")
    assert "GUARDRAIL_REQUIRE_PILLOW" in src and "return SKIP" in src
    assert "import vla_fake_server" in src and "assert srv.port != 8790" in src
    addrs = re.findall(r'\bD\.make_vla_perturber\(\s*(f?"[^"]*")', src)
    assert addrs and all(a.startswith('f"127.0.0.1:{') for a in addrs), addrs
    assert "import cv2" not in src
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"
    steps = [s for s in _steps(_yaml(WF / "tests.yml")) if "pillow==" in str(s.get("run", ""))]
    assert len(steps) == 1 and "tests/test_vla_speed_words.py" in steps[0]["run"], steps


def test_the_follow_reacquire_test_runs_in_ci():
    """The AerialVLA follow's re-acquisition after a long loss (2026-10-25):
    follow_vlm.Reacquirer's opt-in pass gaps and vla_fly --acquire-gap-s,
    replayed on the flight that never took the car back. No simulator, GPU,
    model or network: its tests/fixtures/ slice of that flight's detections
    (never demo/out, which a clean clone has not), follow_vlm's real
    Reacquirer, Grounder state and strict lock; no Pillow or OpenCV, so
    nothing may SKIP."""
    assert "test_vla_follow_reacquire.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_follow_reacquire.py").read_text(encoding="utf-8")
    fx = ROOT / "tests" / "fixtures" / "vla_follow_ft_07_reacquire.slim.json"
    assert fx.name in src and fx.is_file() and fx.stat().st_size < 100_000
    assert "demo/out" not in src and '"out"' not in src
    assert "import cv2" not in src and "PIL" not in src and "return SKIP" not in src


def test_the_hierarchy_test_runs_in_ci():
    """Hierarchical control of the follow (2026-10-25): AerialVLA decides the
    intent, the hand-written controller executes it (demo/vla_hierarchy.py,
    follow_vlm --vla-hierarchy, run_citylife_follow.ps1 -VlaHierarchy). No
    simulator, GPU or model: tests/test_vla_dagger.py's stub client on a fake
    clock, and tests/vla_fake_server.py on an ephemeral loopback port (never
    8790) with the real protocol-v2 client; main() is asked only to refuse,
    with fly() stubbed. It needs neither OpenCV nor Pillow (a fake JPEG
    encoder), so nothing in it may SKIP; its runner counts a SKIP all the
    same."""
    assert "test_vla_hierarchy.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_hierarchy.py").read_text(encoding="utf-8")
    assert "import vla_fake_server" in src and "assert srv.port != 8790" in src
    addrs = re.findall(r'\bH\.make_vla_hierarchy\(\s*(f?"[^"]*")', src)
    assert addrs and all(a.startswith('f"127.0.0.1:{') for a in addrs), addrs
    assert "real, FV.fly = FV.fly, _no_flight" in src, "main() is asked without fly() stubbed"
    assert "import cv2" not in src and "from PIL" not in src and "return SKIP" not in src
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"


def test_the_foreign_vla_test_runs_in_ci():
    """Foreign drone VLAs behind protocol v2 (2026-10-27): demo/vla_server_foreign.py
    serving DroneCATS and RaceVLA to the AeroVLA clients, the native-to-step
    mappings and the allow-list that records them as themselves. No model,
    GPU or Pillow: scripted native outputs, a stand-in frame decoder, the
    real protocol-v2 client on an ephemeral loopback port (never 8790). Its
    one check of the downloaded prompt files SKIPs where D:/models is
    absent, printing why, and its runner counts the SKIP."""
    assert "test_vla_foreign.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_vla_foreign.py").read_text(encoding="utf-8")
    assert "assert port != 8790" in src and 'F.make_tcp_server(core, "127.0.0.1", 0)' in src
    assert "RemoteVLA(" in src and "strict_identity=True" in src, "the real client is not used"
    assert "import cv2" not in src and "from PIL" not in src and "import torch" not in src
    skips = src.count("return SKIP")
    assert skips == 1 and 'print("SKIP: the DroneCATS download' in src, skips
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"


def test_the_ardupilot_vla_pilot_test_runs_in_ci():
    """Wave V2b (2026-10-23): the ArduPilot rail's AerialVLA pilot
    (perception_node --pilot vla, to-do VLA-07) and its VLA cameras (VLA-03).
    The file needs no simulator, ArduPilot, GPU or model: the rail's own
    stand-ins (tests/test_pas_ardupilot.py's FakeLink family) fly it against
    tests/vla_fake_server.py on loopback. Its Pillow check (the panel drawn
    on the rail's frames) SKIPs where no job installs Pillow, and its check
    of the documented goal on the gitignored CityLife map where the map is
    absent; its runner counts both."""
    assert "test_pas_vla.py" in _loop(), "not run in CI"
    src = (ROOT / "tests" / "test_pas_vla.py").read_text(encoding="utf-8")
    assert "import vla_fake_server" in src and "return SKIP" in src
    runner = src.split('if __name__ == "__main__":', 1)[-1]
    assert "== SKIP" in runner, "the runner does not count the SKIP"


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
        except Exception as e:                       # noqa: BLE001
            failed += 1
            print(f"ERROR {fn.__name__}\n      {type(e).__name__}: {e}")
    tail = f", {skipped} skipped" if skipped else ""
    print(f"\n{len(fns) - failed - skipped}/{len(fns)} passed{tail}")
    sys.exit(1 if failed else 0)
