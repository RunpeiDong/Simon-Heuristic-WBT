"""Finds impossible jumps in the motion files of the public leaderboard and writes a copy without those at the end of a file. The original is only read.

    python leaderboard/repair_dataset.py ORIGINAL_ROOT COPY_ROOT        (roots with the folders locomotion, manipulation, ground, dance)

The rule was fixed before the files were scanned. Between two frames (120 Hz) a jump is: pelvis faster than 10 m/s, a joint faster than 50 rad/s, or the pelvis turning
faster than 50 rad/s. If at most 12 frames (0.1 s) follow it, they take the value of the last good frame. Any other jump is listed in COPY_ROOT/jumps.csv and left alone.
Length and everything else stay. The copy gets its own checksums.json, so that the evaluator's unchanged test of the files passes on it.
"""
import csv
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gtrack.convert import broken_end, hold_end, jumps

RULE = dict(base=10., joint=50., turn=50.)
SPLITS = ("locomotion", "manipulation", "ground", "dance")


def main(source, target):
    if target.exists():
        raise SystemExit(f"{target} exists: choose a new folder")
    rows = []
    for split in SPLITS:
        a, b, repaired = source / split, target / split, 0
        sums = json.loads((a / "checksums.json").read_text())
        for name, expected in sums.items():
            if hashlib.sha256((a / name).read_bytes()).hexdigest() != expected:
                raise SystemExit(f"{a / name} is not the published file")
        shutil.copytree(a, b, ignore=shutil.ignore_patterns(".cache"))
        for name in (a / "motion-list.txt").read_text().splitlines():
            with np.load(a / name, allow_pickle=False) as d:
                data = {k: d[k] for k in d.files}
            q, fps = data["qpos"], 120
            x = q.astype(float)
            good = broken_end(x, fps, **RULE)
            for k in jumps(x, fps, **RULE):
                rows.append(dict(split=split, motion=Path(name).stem, frames=len(q), after_frame=int(k), place="end" if good is not None and k >= good else "inside",
                                 pelvis_m=round(float(np.linalg.norm(x[k + 1, :3] - x[k, :3])), 4), joint_rad=round(float(np.abs(x[k + 1, 7:] - x[k, 7:]).max()), 4)))
            if good is not None:
                np.savez(b / name, **dict(data, qpos=hold_end(q, fps, **RULE)))
                sums[name] = hashlib.sha256((b / name).read_bytes()).hexdigest()
                repaired += 1
        (b / "checksums.json").write_text(json.dumps(sums, indent=2) + "\n")
        inside = [r["motion"] for r in rows if r["split"] == split and r["place"] == "inside"]
        print(f"{split}: {repaired} files repaired at the end; {len(inside)} jumps inside {len(set(inside))} motions listed only")
    (target / "REPAIRED_COPY.txt").write_text("Not the published data: jumps at the end removed by leaderboard/repair_dataset.py. For evaluation only.\n")
    with (target / "jumps.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, ["split", "motion", "frames", "after_frame", "place", "pelvis_m", "joint_rad"])
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(Path(sys.argv[1]), Path(sys.argv[2]))
