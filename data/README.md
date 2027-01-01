# Motions

[README](../README.md) · [Method](../docs/method.md)

No motion data is included. Two public collections, downloaded with your own account, give all practice, validation and test sets; `sets/` names their motions.

| | Terms | Size |
|---|---|---|
| [LAFAN1 Retargeting Dataset](https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset), G1 | LAFAN1 by Ubisoft La Forge: CC BY-NC-ND 4.0 | 90 MB |
| [BONES-SEED](https://huggingface.co/datasets/bones-studio/seed), G1 archive | [Bones Studio](https://bones.studio/info/seed-license); accept the licence on the page first | 23.5 GB, and 7.5 GB unpacked |

## LAFAN1

```bash
pip install huggingface_hub
hf download lvhaidong/LAFAN1_Retargeting_Dataset --repo-type dataset --include "g1/*.csv" --local-dir data/lafan1
python -m gtrack.prepare clips --sets practice,valid
```

This alone is enough for `practice_lafan` and `valid_lafan`. Sets whose source is missing are skipped.

## BONES-SEED

```bash
hf auth login
hf download bones-studio/seed g1.tar.gz --repo-type dataset --local-dir data/bones_archive
git clone https://github.com/cr8br0ze/heuristic-humanoid third_party/heuristic-humanoid
git -C third_party/heuristic-humanoid checkout 0d7c5ad
pip install -e '.[data]'
python -m gtrack.prepare bones --archive data/bones_archive/g1.tar.gz --tools third_party/heuristic-humanoid/G1-Boneseed-tracker/benchmark
python -m gtrack.prepare clips --sets practice,valid
```

The archive, the catalogue and the poses are checked by their sha256. The store `data/bones` then holds all 142,220 motions at 50 Hz, 129,514 of them standard; `bones_N` is motion number N.

## Sets

| Lists in `sets/` | Motions | Use |
|---|---|---|
| `practice_lafan`, `practice_everyday`, `practice_floor` | 160, 320, 128 | the sessions |
| `bones_sK_hard`, `bones_sK_rand` | failures of learning step 7, and random motions, per session | the sessions; made by `gtrack.sweep` and `gtrack.shards` |
| `valid_lafan`, `valid_everyday`, `valid_floor` | 40, 60, 30 | the gate only |
| `test_lafan`, `test_everyday`, `test_floor`, `test_cartwheel` | 47, 92, 48, 3 | to measure, **never for learning**: build them with `--sets test` when the learning is over, on a computer that the sessions cannot reach |

`python -m gtrack.prepare split --out NEW` draws new lists by the same rules.

The LAFAN1 clips are those of the first run to 1e-7. Its clips of BONES-SEED in the named sets came from an earlier conversion of the same recordings: against yours they
differ by less than 0.1 deg in half of the joint readings and by up to 12 deg at the fastest moments, and can be one frame shorter. Results on those sets will therefore not repeat run by run.
The sweeps and `bonesrand` used the store that you build here.
