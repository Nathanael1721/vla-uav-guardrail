"""The contract map's totals in docs/FINAL-REPORT.md and
docs/FINAL-REPORT-outline.md agree with their own Appendix A.

    python tests/test_final_report_counts.py      (no pytest needed)

WHY THIS FILE EXISTS

Both files print the Appendix A totals in several places (the outline's
header, the report's summary, the report's Appendix A preamble, one
"N items:" line per section) and copy the same rows. Before 17 Nov the
outline's WP4 and architecture section lines read 12 / 9 and 18 / 9 while
their rows counted 13 / 8 and 17 / 10: hand-edited totals drift from the
rows they summarise. This test recounts the rows and holds every printed
total to the recount, and holds the two appendices to the same status per
row. It also pins the 17 Nov wording rules: the team is stated as in
the grant (1 PI + 4 Master students, one team), never as one person, and
the dated deliverables are reported on what was delivered, without a
lateness column. And the 28-29 Nov ones: section 9 is the scope rules and
readings, each rule stated as delivered scope with a date and a document,
with no decision, reading, confirmation or waiver attributed to a person
or a body; the evidence note on the GUIDED hold is
docs/EVIDENCE-guided-hold.md; and every "delivered release" the two files
name is the repository's VERSION.
"""
from __future__ import annotations

import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORT = "docs/FINAL-REPORT.md"
OUTLINE = "docs/FINAL-REPORT-outline.md"
STATUSES = ("DONE", "PARTIAL", "DRIFT", "MISSING")
ROW = re.compile(r"^\| ([A-Z]+[0-9]*-[0-9]+) \| [^|]* \| (DONE|PARTIAL|DRIFT|MISSING) \|")
SECTION_LINE = re.compile(r"^(\d+) items: (.*)\.$")


def _text(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


def appendix(rel: str) -> tuple[dict[str, str], list[tuple[str, Counter, str]]]:
    """Return {row id: status} and, per section, (heading, recount, printed line)."""
    rows: dict[str, str] = {}
    sections: list[tuple[str, Counter, str]] = []
    in_a = False
    for line in _text(rel).split("\n"):
        if line.startswith("## Appendix A"):
            in_a = True
            continue
        if in_a and line.startswith("## "):
            break
        if not in_a:
            continue
        if line.startswith("### "):
            sections.append((line, Counter(), ""))
            continue
        m = SECTION_LINE.match(line)
        if m and sections:
            head, cnt, _ = sections[-1]
            sections[-1] = (head, cnt, line)
            continue
        m = ROW.match(line)
        if m and sections:
            assert m.group(1) not in rows, f"{rel}: row {m.group(1)} appears twice in Appendix A"
            rows[m.group(1)] = m.group(2)
            sections[-1][1][m.group(2)] += 1
    return rows, sections


def _printed(line: str) -> Counter:
    m = SECTION_LINE.match(line)
    assert m, f"not a section total line: {line!r}"
    out: Counter = Counter()
    for part in m.group(2).split(", "):
        n, status = part.split(" ")
        out[status] = int(n)
    assert sum(out.values()) == int(m.group(1)), f"{line!r}: its parts do not add up to its total"
    return out


def _totals(rel: str) -> Counter:
    rows, _ = appendix(rel)
    return Counter(rows.values())


def _phrase(c: Counter) -> str:
    return ", ".join(f"{c[s]} {s}" for s in STATUSES)


def test_each_section_line_matches_its_rows():
    for rel in (REPORT, OUTLINE):
        _, sections = appendix(rel)
        assert len(sections) == 6, f"{rel}: expected 6 Appendix A sections, found {len(sections)}"
        for head, cnt, line in sections:
            assert line, f"{rel} {head}: no 'N items:' line"
            assert _printed(line) == +cnt, f"{rel} {head}: prints {line!r}, the rows count {dict(cnt)}"


def test_the_two_appendices_agree_row_by_row():
    rep, _ = appendix(REPORT)
    out, _ = appendix(OUTLINE)
    assert len(out) == 136, f"the outline's Appendix A has {len(out)} rows, not 136"
    assert rep == out, {k: (rep.get(k), out.get(k)) for k in set(rep) | set(out) if rep.get(k) != out.get(k)}


def test_every_printed_total_is_the_recount():
    tot = _totals(OUTLINE)
    phrase = _phrase(tot)
    flat_outline = " ".join(_text(OUTLINE).split())
    flat_report = " ".join(_text(REPORT).split())
    assert f"**{phrase}.**" in flat_outline, f"the outline's header does not print **{phrase}.**"
    assert f"**{phrase}**" in flat_report, f"the report's summary does not print **{phrase}**"
    assert re.search(rf"re-assessed \d+ \w+: {re.escape(phrase)}\)", flat_report), \
        f"the report's Appendix A preamble does not print {phrase}"
    # no stale total of the four statuses survives in either file's current
    # text (the dated independent-review notes at the end keep their own)
    any_total = re.compile(r"\b(\d+) DONE, (\d+) PARTIAL, (\d+) DRIFT, (\d+) MISSING\b")
    for rel, flat, note in ((OUTLINE, flat_outline, "## Independent-review note"),
                            (REPORT, flat_report, "## Appendix B")):
        assert note in flat, f"{rel}: no {note!r} heading"
        for m in any_total.finditer(flat.split(note)[0]):
            assert m.group(0) == phrase, f"{rel}: a stale total {m.group(0)!r} (recount: {phrase})"


def test_the_rows_the_17_nov_rule_fixes():
    # the totals are not pinned here: test_every_printed_total_is_the_recount
    # holds every printed total to the rows, whatever later row moves bring
    rows, _ = appendix(OUTLINE)
    for rid in ("WP1-21", "WP3-01", "ARCH-16", "ARCH-17", "ARCH-23", "ARCH-24"):
        assert rows[rid] == "DONE", f"{rid} is {rows[rid]}"
    # G1's test passed over SIM_AirSim JSON, not HIL_GPS / HIL_SENSOR, and the
    # gate's swap rule was not applied. Until 28 Nov that was DRIFT; since the
    # recorded deviation is the reading the project applies (reading (n),
    # section 7.1) the row is DONE, and it must still say what the transport
    # was, with no claim that the gate's THEN branch held.
    assert rows["ARCH-15"] in ("DRIFT", "DONE")
    if rows["ARCH-15"] == "DONE":
        for rel in (REPORT, OUTLINE):
            row = next(l for l in _text(rel).split("\n") if l.startswith("| ARCH-15 |"))
            assert "SIM_AirSim" in row and "section 7.1" in row, row[:300]
    for rel in (REPORT, OUTLINE):
        assert "THEN branch" not in " ".join(_text(rel).split()), f"{rel}: claims G1's THEN branch"


def test_the_team_is_stated_as_in_the_grant():
    one_person = re.compile(r"one[- ]person|one developer|a single developer|reported as one person", re.I)
    for rel in (REPORT, OUTLINE):
        text = _text(rel)
        hit = one_person.search(text)
        assert hit is None, f"{rel}: {text[max(0, hit.start() - 80):hit.end() + 40]!r}"
        row = next(l for l in text.split("\n") if l.startswith("| ARCH-24 |") and "| DONE |" in l)
        assert "1 PI + 4 Master students (one team)" in row, row


def test_no_lateness_column_or_narrative():
    late = re.compile(r"\| Late by \||dated gate missed|gate missed by|\d+ days after its|"
                      r"after the 20 July gate|the 20 July gate was missed|Dated gates: the grant's dates|"
                      r"after the gate's \d+ \w+ date|passed after its date")
    for rel in (REPORT, OUTLINE):
        text = _text(rel)
        hit = late.search(text)
        assert hit is None, f"{rel}: {text[max(0, hit.start() - 80):hit.end() + 40]!r}"


# The dated notes at the end of each file are historical records, kept as
# they were written; the rules below hold the current text before them.
DATED_NOTE = {REPORT: "\n## Appendix B", OUTLINE: "\n## Independent-review note"}


def _current(rel: str) -> tuple[str, str]:
    """(the text outside Appendix A, Appendix A), both before the dated note."""
    text = _text(rel)
    note = DATED_NOTE[rel]
    assert note in text, f"{rel}: no {note.strip()!r} heading"
    text = text.split(note)[0]
    a = text.index("\n## Appendix A")
    return text[:a], text[a:]


# Attribution of a decision, reading, confirmation, acceptance or waiver to
# a person or body, and the decision-record numbering section 9 replaced
# (28-29 Nov). Grant quotes ("the grant's 3.11+ decision", "Rust hot-path
# decision"), the X-01 Approval block and "1 PI + 4 Master students" are
# not matched.
ATTRIBUTION = re.compile(
    r"\bdecisions? \d+\b(?![.\d])|Decisions and readings|Decisions needed from the PI|"
    r"written waiver|\bwaiver of\b|independent review|\breviewers\b|\blab decision\b|"
    r"the user's (?:decision|instruction|ruling|call|choice)|decided by|approved by|"
    r"(?:confirmed|accepted|settled|waived) by the (?:PI|lab|user|researcher|reviewers?|panel|ITRI)\b|"
    r"settled by the lab|PI's (?:confirmation|acceptance|decision|waiver|ruling|call)|"
    r"pending the PI|by the PI\b|for the PI\b|not the PI's|brief-decision7",
    re.I,
)


def _hits(text: str) -> list[str]:
    flat = " ".join(text.split())          # a phrase may wrap across lines
    return [flat[max(0, m.start() - 60):m.end() + 30] for m in ATTRIBUTION.finditer(flat)]


def test_section_9_is_the_scope_rules_and_readings():
    for rel in (REPORT, OUTLINE):
        body, _ = _current(rel)
        heads = [l for l in body.split("\n") if l.startswith("## 9.")]
        assert len(heads) == 1 and heads[0].startswith("## 9. Scope rules and readings"), (rel, heads)
    body, _ = _current(REPORT)
    sec9 = body[body.index("\n## 9."):body.index("\n## 10.")]
    assert "\n### 9.2 Readings applied" in sec9
    rules = sec9[:sec9.index("\n### 9.1")]
    heads = [l for l in rules.split("\n") if l.startswith("|") and "| Items |" in l]
    assert len(heads) == 3, heads
    for head in heads:
        assert "| Rule | Items | Delivered as | What was done |" in head, f"{REPORT} section 9: {head!r}"


def test_no_attribution_in_the_current_text():
    # the body first, so a failure says which part holds the phrase
    for rel in (REPORT, OUTLINE):
        body, _ = _current(rel)
        assert not _hits(body), f"{rel} (outside Appendix A): {_hits(body)[:5]}"
    for rel in (REPORT, OUTLINE):
        _, app = _current(rel)
        assert not _hits(app), f"{rel} (Appendix A): {len(_hits(app))} hit(s), e.g. {_hits(app)[:3]}"


def test_the_guided_hold_evidence_note():
    note = "docs/EVIDENCE-guided-hold.md"
    assert (ROOT / note).is_file(), note
    assert not (ROOT / "docs/brief-decision7-guided-hold.md").exists()
    for rel in (REPORT, OUTLINE):
        body, _ = _current(rel)
        assert note in body, f"{rel}: no link to {note}"


def test_the_delivered_release_is_version():
    version = (ROOT / "VERSION").read_text(encoding="utf-8").strip()
    named = re.compile(r"[Dd]elivered release\**:?\**\s+(\d+\.\d+\.\d+)")
    for rel in (REPORT, OUTLINE):
        body, app = _current(rel)
        found = named.findall(" ".join(body.split()))
        assert found, f"{rel}: names no delivered release"
        for part, text in (("outside Appendix A", body), ("Appendix A", app)):
            stale = sorted(set(v for v in named.findall(" ".join(text.split())) if v != version))
            assert not stale, f"{rel} ({part}): delivered release {stale}, VERSION is {version}"
    status = _text(REPORT).split("\n## 1.")[0]
    assert f"Delivered release: {version} (tag v{version}," in " ".join(status.split()), \
        "the report's status block does not name the delivered release as VERSION"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for fn in fns:
        try:
            fn()
            print(f"PASS  {fn.__name__}")
        except AssertionError as e:
            failed += 1
            print(f"FAIL  {fn.__name__}\n      {e}")
        except Exception as e:                       # noqa: BLE001
            failed += 1
            print(f"ERROR {fn.__name__}\n      {type(e).__name__}: {e}")
    print(f"\n{len(fns) - failed}/{len(fns)} passed")
    sys.exit(1 if failed else 0)
