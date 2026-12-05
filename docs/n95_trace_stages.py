"""Per-look stage split from the box's two bam_trace profiles (python IK vs C++ IK) -> n95_stages.json beside them.

    python3 /home/bam/like_keras/docs/n95_trace_stages.py

Reads reports/media/core-language-2026-12-04/n95/{python,cpp}.trace.json (Chrome-trace "X" spans; ~35 MB each, gitignored)
and, for every heightmap_pick._plan_look span, sums its direct children by name. Standard library only.
"""

from __future__ import annotations

import collections
import json
import pathlib
import statistics

N95 = pathlib.Path(__file__).resolve().parents[1] / "reports" / "media" / "core-language-2026-12-04" / "n95"
STAGES = {"heightmap_pick.plan_grasp": "grasp plan (arm IK + legs + checks)", "heightmap_pick.detect": "detect (height map)",
          "heightmap_pick.view_clear_trigger": "view-clear trigger", "rngnet_propose.propose_pairs": "RNGNet grasp proposals"}


def direct_children(spans: list[dict], parent: dict) -> list[dict]:
    end, out, busy_until = parent["ts"] + parent["dur"], [], None
    for span in spans:
        if span is parent or span["ts"] < parent["ts"]:
            continue
        if span["ts"] >= end:
            break
        if busy_until is not None and span["ts"] < busy_until:
            continue
        out.append(span)
        busy_until = span["ts"] + span["dur"]
    return out


def stages(trace: pathlib.Path) -> dict:
    spans = [e for e in json.loads(trace.read_text())["traceEvents"] if e.get("ph") == "X"]
    by_thread = collections.defaultdict(list)
    for span in spans:
        by_thread[(span["pid"], span["tid"])].append(span)
    for thread in by_thread.values():
        thread.sort(key=lambda s: (s["ts"], -s["dur"]))
    looks = [s for s in spans if s["name"] == "heightmap_pick._plan_look"]
    per = {name: [] for name in STAGES}
    for look in looks:
        took = collections.Counter()
        for child in direct_children(by_thread[(look["pid"], look["tid"])], look):
            took[child["name"]] += child["dur"]
        for name in STAGES:
            per[name].append(took.get(name, 0) / 1e6)
    whole = [look["dur"] / 1e6 for look in looks]
    row = {"looks": len(looks), "plan_look (detect + plan)": {"median": statistics.median(whole), "mean": statistics.mean(whole)}}
    row.update({STAGES[n]: {"median": statistics.median(v), "mean": statistics.mean(v)} for n, v in per.items()})
    return row


if __name__ == "__main__":
    out = {"source": (N95 / "RUNS.txt").read_text().strip(), "python": stages(N95 / "python.trace.json"), "cpp": stages(N95 / "cpp.trace.json")}
    (N95 / "n95_stages.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))
