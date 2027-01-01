"""Your motion of a G1, tracked: warnings about the file, errors in the world, and a film.

    python examples/track_my_motion.py MOTION [--out film.mp4] [--condition clean] [--fps 30] [--start 0 --seconds 10] [--hold-end]

MOTION: .npz with `qpos`, or a .csv of the LAFAN1 Retargeting Dataset or of BONES-SEED (gtrack/convert.py). It has to be a motion of the G1: a
recording of a person must be retargeted to the robot first. It is resampled to 50 Hz and put on the floor, and saved beside the film as a clip that all tools take.
The tracker trusts every frame, and it looks 1 s ahead: one broken frame can make it fall before that frame comes. Look at the warnings about jumps.
--hold-end repeats the last good frame if the motion jumps within its last 0.1 s. Jumps before that are only reported: cut them out with --start and --seconds.
--condition: clean (exact sensors), train, hard or push (gtrack/randomize.py).
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

HOME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HOME))
from cbwbt import plant
from gtrack import convert


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("motion", type=Path)
    p.add_argument("--out", type=Path, help=".mp4, .gif or .png (default runs/NAME.png)")
    p.add_argument("--condition", default="clean")
    p.add_argument("--fps", type=float, help="frames per second of the file, if it is not the usual one of its format")
    p.add_argument("--start", type=float, default=0., help="s")
    p.add_argument("--seconds", type=float, default=10., help="at most; a run of gtrack.play lasts up to 10 s")
    p.add_argument("--hold-end", action="store_true", help="repeat the last good frame if the motion jumps within its last 0.1 s")
    a = p.parse_args()
    q, fps = convert.read(a.motion, a.fps)
    q = q[int(a.start * fps):int((a.start + a.seconds) * fps) + 1]
    print(f"{a.motion.name}: {len(q)} frames at {fps:g} fps, {(len(q) - 1) / fps:.1f} s")
    good = convert.broken_end(q, fps)
    if a.hold_end and good is not None:
        q = convert.hold_end(q, fps)
        print(f"  the motion jumps at its end: its last {len(q) - 1 - good} frame(s) now repeat the one at {good / fps:.2f} s")
    for w in convert.warnings(q, fps):
        print("  WARNING:", w)
    if not a.hold_end and good is not None:
        print("  The jump is in the last 0.1 s. The tracker sees it 1 s before and may fall: --hold-end repeats the last good frame instead.")
    q, shift = convert.prepare(q, fps, plant.build())
    print(f"  moved {100 * shift:+.1f} cm in height to stand on the floor" + (": more than 12 cm, is the motion meant for the G1?" if abs(shift) > .12 else ""))
    out = a.out or HOME / f"runs/{a.motion.stem}.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    clip = out.with_suffix(".npz")
    np.savez(clip, qpos=q, fps=50)
    print("  clip for all tools:", clip, flush=True)
    sys.exit(subprocess.run([sys.executable, "-m", "gtrack.play", str(HOME / "controller"), str(clip.resolve()), "--condition", a.condition, "--out", str(out.resolve())], cwd=HOME).returncode)


if __name__ == "__main__":
    main()
