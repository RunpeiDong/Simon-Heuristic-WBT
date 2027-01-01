"""From a sweep over all standard motions: lists of failures and random samples for the learning sessions.

    python -m gtrack.shards SWEEP.npy [--sessions 8]        writes sets/bones_sK_hard.txt and sets/bones_sK_rand.txt

A session's share are the kinds of motion (names without take and actor) whose hash falls to it, so that two sessions never work on takes of one
motion. The lists of failures take every kind once, then twice and so on, kinds with most failures first. Motions of the validation and
test lists in sets/ are left out. (The run of December 2026 did not leave them out: docs/method.md, "What is unseen".)
"""
import argparse
import collections
import hashlib
import re
from pathlib import Path

import numpy as np

from .clips import HOME, catalogue, reserved


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sweep", type=Path)
    p.add_argument("--sessions", type=int, default=8)
    a = p.parse_args()
    x = np.load(a.sweep)
    names = {int(r[0]): Path(r[5]).stem for r in catalogue()}
    held = reserved("valid", "test")
    x = x[[int(n) not in held for n in x[:, 0]]]
    kind = lambda n: re.sub(r"(_\d+)?__A\d+(_M)?$", "", names[n])
    share = lambda k: int(hashlib.sha256(k.encode()).hexdigest(), 16) % a.sessions + 1
    failures, hard, sample = collections.Counter(), collections.defaultdict(list), collections.defaultdict(list)
    for row in x[np.random.default_rng(0).permutation(len(x))]:
        n, failed = int(row[0]), row[3] != 0
        k = kind(n)
        sample[share(k)].append(n)
        if failed:
            failures[k] += 1
            hard[share(k)].append((k, n))
    for s in range(1, a.sessions + 1):
        seen, order = collections.Counter(), []
        for k, n in hard[s]:
            seen[k] += 1
            order.append((seen[k], -failures[k], k, n))
        for name, numbers in (("hard", [o[3] for o in sorted(order)]), ("rand", sample[s][:2000])):
            (HOME / f"sets/bones_s{s}_{name}.txt").write_text("".join(f"{n}\n" for n in numbers))
    print(f"{len(x)} motions, {(x[:, 3] == 0).sum()} finished; most failures:", *(f"{k} {n}" for k, n in failures.most_common(20)), sep="\n  ")


if __name__ == "__main__":
    main()
