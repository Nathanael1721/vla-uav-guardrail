"""
One AP_DDS stage-2 run folder in a few numbers (ARCH-08; written by
sitl/ap_dds/run_ap_dds_stage2.sh after each run, read by the runbook's table).

    python sitl/ap_dds/stage2_summary.py <run dir>      -> <run dir>/stage2_summary.json

From the Shield node's own records (metrics.json, kpi.json, events.jsonl),
the launcher's stage2_post.json (the autopilot's /ap/status watched after
the Shield node exited), the SITL's dataflash log (its MODE records and
their logged reasons: DDS_COMMAND for a mode set over /ap/mode_switch,
FENCE_BREACHED for ArduPilot's own fence action) and, on S2-00,
crosscheck.json. No value is filled in that a record does not hold: a
missing file reads None.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path


# libraries/AP_Vehicle/ModeReason.h at Copter-4.7.1: the reasons a stage-2
# run's dataflash MODE records can carry (others are named by number).
MODE_REASONS = {0: "UNKNOWN", 1: "RC_COMMAND", 2: "GCS_COMMAND", 3: "RADIO_FAILSAFE",
                4: "BATTERY_FAILSAFE", 5: "GCS_FAILSAFE", 6: "EKF_FAILSAFE", 7: "GPS_GLITCH",
                8: "MISSION_END", 10: "FENCE_BREACHED", 12: "BRAKE_TIMEOUT", 25: "FAILSAFE",
                26: "INITIALISED", 31: "STARTUP", 52: "DDS_COMMAND"}


def dataflash_modes(path: Path) -> list[dict] | None:
    """The MODE records of the SITL's dataflash log (pymavlink): boot time,
    ArduCopter mode name and the reason ArduPilot logged; None without the
    log or pymavlink."""
    if not Path(path).is_file():
        return None
    here = Path(__file__).resolve()
    for p in (here.parents[2], here.parents[1]):          # the repo, sitl/
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    try:
        from pymavlink import mavutil
        import ap_dds_vehicle as APV
    except ImportError:
        return None
    out: list[dict] = []
    try:
        log = mavutil.mavlink_connection(str(path))
        while True:
            msg = log.recv_match(type=["MODE"], blocking=False)
            if msg is None:
                break
            d = msg.to_dict()
            rsn = int(d.get("Rsn", -1))
            out.append({"t_boot_s": round(d.get("TimeUS", 0) / 1e6, 2),
                        "mode": APV.mode_name(d.get("Mode")),
                        "reason": MODE_REASONS.get(rsn, f"reason {rsn}")})
    except Exception:                                        # noqa: BLE001
        return out or None
    return out


def _load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _events(p: Path) -> list[dict]:
    out = []
    try:
        for ln in p.read_text(encoding="utf-8").splitlines():
            try:
                rec = json.loads(ln)
            except ValueError:
                continue
            if isinstance(rec, dict):
                out.append(rec)
    except OSError:
        pass
    return out


def summarise(run: Path) -> dict:
    """The run's ticks, P0 escapes, target, mode path, RTL confirmation,
    landing, delivery and vehicle I/O, each from the record that holds it."""
    run = Path(run)
    m = _load(run / "metrics.json") or {}
    k = _load(run / "kpi.json") or {}
    post = _load(run / "stage2_post.json") or {}
    cc = _load(run / "crosscheck.json")
    ev = _events(run / "events.jsonl")
    modes = [e.get("mode") for e in ev if e.get("kind") == "mode"]
    reqs = [{"t": e.get("t"), "mode": e.get("mode"), "via": e.get("via")}
            for e in ev if e.get("kind") == "mode_request"]
    asked_rtl = [r["t"] for r in reqs if str(r["mode"]).upper() == "RTL"]
    rtl_seen = [e.get("t") for e in ev if e.get("kind") == "mode" and e.get("mode") == "RTL"]
    rtl_confirmed = None
    if asked_rtl:
        t_ask = asked_rtl[0]
        rtl_confirmed = any(t is not None and t_ask is not None and t >= t_ask
                            for t in rtl_seen)
    deliv = m.get("setpoint_delivery") or {}
    vio = m.get("vehicle_io") or {}
    fsm = m.get("fsm") or {}
    return {
        "tag": m.get("tag") or run.name,
        "shield": m.get("shield"),
        "ticks": m.get("ticks"), "ticks_flown": m.get("ticks_flown"),
        "p0_escapes": k.get("p0_escapes"),
        "p0_violation_escape_rate": k.get("p0_violation_escape_rate"),
        "nfz_s": m.get("nfz_s"),
        "reached": m.get("reached"),
        "mode_path": modes,
        "mode_requests": reqs,
        "rtl_requested_by_fsm": bool(asked_rtl),
        "rtl_confirmed": rtl_confirmed,
        "fsm_max_state": fsm.get("max_state"), "fsm_visited": fsm.get("visited"),
        "autopilot_took_over": m.get("autopilot_took_over"),
        "after_terminal": m.get("after_terminal"),
        "landed_after_run": post.get("landed"), "disarmed_after_run": post.get("disarmed"),
        "final_mode": post.get("mode"),
        "delivery": {k2: deliv.get(k2) for k2 in ("published", "reports", "beats",
                                                   "shortfall", "n_gaps", "gaps_s_total")},
        "topology": m.get("topology"), "topology_refused": m.get("topology_refused"),
        "vehicle_io": vio.get("mode"),
        "mavros_nodes_seen": vio.get("mavros_nodes_seen"),
        "path": (m.get("setpoint_path") or {}).get("path"),
        "autopilot": (m.get("hil_evidence") or {}).get("ardupilot_version"),
        "gcs_backstop_ok": (m.get("autopilot_fence") or {}).get("gcs", {}).get("ok")
        if isinstance((m.get("autopilot_fence") or {}).get("gcs"), dict) else None,
        "crosscheck_ok": None if cc is None else cc.get("ok"),
        "dataflash_modes": dataflash_modes(run / "dataflash.BIN"),
    }


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__)
        return 64
    run = Path(argv[0])
    rec = summarise(run)
    (run / "stage2_summary.json").write_text(json.dumps(rec, indent=2) + "\n",
                                             encoding="utf-8")
    print(json.dumps(rec, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
