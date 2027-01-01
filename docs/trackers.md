# The other trackers

[README](../README.md) · [Results](../results/README.md)

`gtrack` runs them in the same referee as our program. Their code and weights are not in this repository; these commands fetch them from their authors. Everything goes to
`third_party/`, which git ignores.

| KIND:FOLDER | Reads its position | |
|---|---|---|
| `program:baselines/cbwbt` | no | the program of Xie, Wang, & Yue, included (MIT) |
| `hh:third_party/heuristic-humanoid/G1-Boneseed-tracker` | no | heuristic-humanoid (Zichong's), MIT |
| `mimicnow:third_party/mimicnow_seed0.npz` | no | MimicNow, Apache-2.0 |
| `sonic:third_party/sonic` | no | SONIC v1.0, NVIDIA's licence |

HERO-S: results only. Its weights are not released yet; the release is still under review at the authors' institution.

```bash
# heuristic-humanoid
git clone https://github.com/cr8br0ze/heuristic-humanoid third_party/heuristic-humanoid
git -C third_party/heuristic-humanoid checkout 0d7c5ad

# MimicNow: convert the released policy of seed 0 (needs torch for this step only)
git clone https://github.com/wangyenjen/MimicNow third_party/MimicNow
git -C third_party/MimicNow checkout 438fdcc
pip install torch
python -m gtrack.mimicnow third_party/MimicNow/checkpoints/mimicnow_seed0.pt third_party/mimicnow_seed0.npz

# SONIC v1.0
pip install -e '.[trackers]'
mkdir -p third_party/sonic
for f in model_encoder.onnx model_decoder.onnx; do
  curl -L -o third_party/sonic/$f https://huggingface.co/nvidia/GEAR-SONIC/resolve/6733128a3d8a523b1418b06bca3cdf61c8b0987f/$f
done
```

```bash
python -m gtrack.bench hh:third_party/heuristic-humanoid/G1-Boneseed-tracker --on example --conditions clean --out runs/hh.json
```

What each of them gets is at the head of its adapter in `gtrack/`. All have the referee's robot, motors, noise and randomization, with the drive gains that they were made with. In the referee a
run also ends when the base is more than 0.5 m from the reference, which trackers without a position input cannot prevent; `gtrack.sweep --free` and `gtrack.cbwbt_bench` end a run only at a fall.

## Surfaces of the G1 for films

```bash
git clone --depth 1 https://github.com/unitreerobotics/unitree_ros third_party/unitree_ros     # BSD 3-Clause
pip install bpy
python film/scene.py runs/scene.npz example controller baselines/cbwbt --ghost --apart 1.6
python film/render.py runs/scene.npz runs/film --meshes third_party/unitree_ros/robots/g1_description/meshes
```
