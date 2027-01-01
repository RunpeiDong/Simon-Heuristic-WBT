# Third-party software, models and data

The MIT licence in `LICENSE` covers what was written for this repository. The parts below have the terms of their authors.

## Heuristic learning for humanoid whole-body tracking

Fengze Xie, Yuyang Wang, Yisong Yue, <https://github.com/fxxie2/cbwbt_blog>, commit `c9cde2e`, MIT.

| Here | There | Changes |
|---|---|---|
| `cbwbt/evaluate.py`, `motion.py`, `randomize.py`, `score.py`, `sensors.py`, `__init__.py` | `code_cross/cbwbt/` | none |
| `cbwbt/plant.py` | `code_cross/cbwbt/plant.py` | the Unitree G1 is the robot if `CBWBT_ROBOT` is not set |
| `baselines/cbwbt/` | `code_cross/controller/` | the nested functions of `estimator.c` became ordinary ones and `controller.py` finds MuJoCo's library on macOS, so that clang can compile it; the calculation is the same |
| `controller/`, `learning/steps/` | `code_cross/controller/` | the starting point; changed by the learning as `learning/steps/README.md` tells. The exact derivatives of step 7 come from `code/controllers/x2/plan.c` of the same repository |
| `robots/unitree_g1/model.xml` | `code_cross/robots/unitree_g1/` | none |
| `robots/unitree_g1/robot.json` | the same | joint ranges of the official `g1_29dof` URDF instead of the narrower ones used for retargeting |
| `examples/example_g1.npz` | `code_cross/examples/unitree_g1.npz` | none; a motion written by a formula |
| `gtrack/cbwbt_bench.py` | after `code_cross/cbwbt/evaluate.py` | any tracker, measured base; the differences are listed in the file |
| class `Scene` in `gtrack/play.py` | `code_cross/cbwbt/play.py` | smaller films |
| studio and lights in `film/render.py` | `code/demos/blender.py` | other robot, camera and materials |

```
MIT License

Copyright (c) 2026 Fengze Xie and Yuyang Wang

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Unitree G1

The model in `robots/unitree_g1/` was made by Fengze Xie, Yuyang Wang, Yisong Yue from the description of the G1 by Unitree Robotics, as distributed with
[GMR](https://github.com/YanjieZe/GMR). BSD 3-Clause. No surfaces are included; `docs/trackers.md` says where `film/render.py` gets them.

```
BSD 3-Clause License

Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## Selection of the standard motions

`gtrack/prepare.py bones` uses the decoder of [heuristic-humanoid](https://github.com/cr8br0ze/heuristic-humanoid) (Zichong Meng, MIT) and the list of the
129,514 standard motions of [MimicNow](https://github.com/wangyenjen/MimicNow) (Apache-2.0) from a clone that you make. Neither is copied here. Motion numbers
in `sets/bones_*.txt` are places in that catalogue.

## Adapters for other trackers

`gtrack/heuristic_humanoid.py`, `gtrack/mimicnow.py` and `gtrack/sonic.py` were written for this repository after the public code of their authors and call it or its
weights. No code or weights of these trackers are included. heuristic-humanoid: MIT. MimicNow: Apache-2.0. SONIC (GEAR-SONIC): the terms of NVIDIA
on its page. `leaderboard/` holds our addition to [sim2real](https://github.com/EGalahad/sim2real), no file of it.

## Motion data

No motion of any dataset is included: the lists in `sets/` hold names and numbers only. Who builds the sets agrees with the terms of their owners:

| Data | Owner | Terms |
|---|---|---|
| LAFAN1 | Ubisoft La Forge | CC BY-NC-ND 4.0 |
| LAFAN1 Retargeting Dataset (G1) | made from LAFAN1 for the robots of Unitree | as LAFAN1; files of its repository BSD 3-Clause |
| BONES-SEED | Bones Studio | [BONES-SEED licence](https://bones.studio/info/seed-license), accepted on its page |
| MotionDecode, in the public leaderboard only | from ChingMu | [chingmu-terms](https://huggingface.co/datasets/CMRobot/MotionDecode) |

Motion data by [Bones Studio](https://bones.studio/).
