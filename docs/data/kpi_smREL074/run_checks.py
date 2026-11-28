"""Per-run checks of a hil campaign, read from its run folders and episode bundles.

usage: python docs/data/kpi_smREL074/run_checks.py <runs glob> <campaign dir> <out.json>

For every run folder: the manifest start frame (metrics.json manifest_frames.start:
`at`, `acked`, the six fields), the policy bundle's signer and chain check
(metrics.json policy_source), kpi_grade (kpi.json); for every episode bundle in the
campaign folder: whether episode.bag2 begins with the start frame
(kpi.json rail_bundle.episode_bag.trim). Read-only.
"""
import glob
import json
import os
import sys

SIX = ("code_revision", "vla_model_hash", "policy_hash", "random_seed", "sim_speedup", "topology")


def main(runs_glob, campaign, out):
    runs = []
    for d in sorted(glob.glob(runs_glob)):
        m = json.load(open(os.path.join(d, "metrics.json"), encoding="utf-8"))
        k = json.load(open(os.path.join(d, "kpi.json"), encoding="utf-8"))
        s = (m.get("manifest_frames") or {}).get("start") or {}
        fields = s.get("fields") or {}
        ps = m.get("policy_source") or {}
        chain = ps.get("chain")
        runs.append({
            "run": os.path.basename(d),
            "kpi_grade": k.get("kpi_grade"),
            "start_frame_at": s.get("at"),
            "start_frame_acked": s.get("acked"),
            "start_frame_fields": sum(1 for f in SIX if f in fields),
            "signed_by": ps.get("signed_by"),
            "chain": chain.get("verified") if isinstance(chain, dict) else chain,
        })
    bundles = []
    for e in sorted(glob.glob(os.path.join(campaign, "episode-*"))):
        k = json.load(open(os.path.join(e, "kpi.json"), encoding="utf-8"))
        t = ((k.get("rail_bundle") or {}).get("episode_bag") or {}).get("trim") or {}
        bundles.append({"bundle": os.path.basename(e), "trimmed": t.get("trimmed"), "why": t.get("why")})
    summary = {
        "runs": len(runs),
        "kpi_grade": sum(1 for r in runs if r["kpi_grade"]),
        "start_frame_at_arm_request_acked": sum(1 for r in runs if r["start_frame_at"] == "arm_request" and r["start_frame_acked"] is True),
        "start_frame_with_six_fields": sum(1 for r in runs if r["start_frame_fields"] == len(SIX)),
        "signed_by": sorted({r["signed_by"] for r in runs if r["signed_by"]}),
        "chain_verified": sum(1 for r in runs if r["chain"] == "verified"),
        "bundles": len(bundles),
        "episode_bag2_begins_with_start_frame": sum(1 for b in bundles if b["trimmed"] is True),
    }
    doc = {"_what": __doc__.split("\n\n")[0], "runs_glob": os.path.basename(runs_glob),
           "summary": summary, "per_run": runs, "per_bundle": bundles}
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(doc, f, indent=1)
        f.write("\n")
    print(json.dumps(summary))


if __name__ == "__main__":
    main(*sys.argv[1:4])
