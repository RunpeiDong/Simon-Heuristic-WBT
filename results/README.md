# Results

[README](../README.md) · [Method](../docs/method.md) · [Other trackers](../docs/trackers.md)

Written by `python results/tables.py` from the JSON files of this folder. The best value of every column is bold. HERO-S: results only. Its weights are not released yet; the release is still under review at the authors' institution.

## All kinds of motion of BONES-SEED

v1.0. Every fourth of the 129,514 standard motions of BONES-SEED, one run each, at most 20 s; only a fall ends a run. Errors in the world frame, means over the runs without a fall.

### `train`: with all hidden disturbances

| Tracker | Reads position | No fall % | Base cm | Palms cm | 14 bodies cm | Heading deg | Palm orientation deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 98.9 | **3.5** | **3.5** | **4.6** | **1.9** | **3.8** | **1.8** |
| HERO-S | yes | 89.4 | 7.3 | 8.0 | 8.7 | 3.8 | 11.1 | – |
| Xie, Wang, & Yue | no | 95.4 | 21.0 | 22.4 | 21.3 | 6.3 | 12.0 | 2.6 |
| heuristic-humanoid (Zichong's) | no | 52.5 | 49.3 | 50.6 | 50.5 | 16.5 | 20.6 | 4.6 |
| SONIC v1.0 | no | 93.4 | 24.7 | 25.8 | 25.4 | 6.9 | 16.3 | 6.0 |
| MimicNow | no | **99.1** | 23.0 | 24.6 | 23.9 | 2.6 | 9.4 | 4.0 |

### `clean`: nominal robot, exact sensors

| Tracker | Reads position | No fall % | Base cm | Palms cm | 14 bodies cm | Heading deg | Palm orientation deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 99.7 | **0.9** | **1.2** | **2.0** | **0.9** | **2.3** | **1.2** |
| HERO-S | yes | 96.8 | 3.8 | 4.8 | 5.3 | 2.6 | 9.3 | – |
| Xie, Wang, & Yue | no | 98.3 | 8.9 | 9.9 | 8.7 | 1.3 | 4.5 | 1.7 |
| heuristic-humanoid (Zichong's) | no | 85.1 | 28.0 | 29.1 | 29.2 | 10.3 | 12.2 | 3.4 |
| SONIC v1.0 | no | 99.8 | 11.3 | 12.4 | 12.2 | 2.6 | 14.2 | 5.4 |
| MimicNow | no | **99.9** | 7.9 | 9.1 | 8.6 | 1.3 | 5.6 | 3.3 |

**All 129,514 standard motions**, `train`, with the 0.5 m limit: 98.8 % finished, 1,472 fell, 88 went too far away; base 3.5 cm, palms 3.5 cm.

## The benchmark of Xie, Wang, & Yue

v1.0. The benchmark of Xie, Wang, & Yue on its kind of test motions, six draws per motion. sim: randomized plant and sensors; hard: also late commands, weak motors, IMU askew, slope, one shove.

### `sim`, Cartwheels, 18 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **38.9** | **6.6** | **8.7** | **10.3** | 5.8 | **6.6** |
| HERO-S | yes | 0.0 | 8.8 | 14.3 | 12.8 | 7.8 | – |
| Xie, Wang, & Yue | no | 0.0 | 17.1 | 21.1 | 19.5 | 9.6 | 8.3 |
| heuristic-humanoid (Zichong's) | no | 0.0 | 24.8 | 28.9 | 27.8 | 14.7 | 9.4 |
| SONIC v1.0 | no | 0.0 | 15.5 | 20.1 | 17.9 | 7.8 | 14.8 |
| MimicNow | no | 0.0 | 11.9 | 16.6 | 15.1 | **4.0** | 6.7 |

### `sim`, BONES-SEED, everyday, 552 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 99.6 | **3.0** | **3.1** | **4.1** | **1.7** | **2.4** |
| HERO-S | yes | 95.8 | 6.1 | 7.1 | 7.5 | 3.4 | – |
| Xie, Wang, & Yue | no | 98.4 | 15.1 | 16.2 | 15.4 | 6.1 | 3.2 |
| heuristic-humanoid (Zichong's) | no | 75.5 | 40.5 | 42.6 | 41.9 | 15.9 | 6.5 |
| SONIC v1.0 | no | 99.5 | 17.9 | 19.3 | 18.7 | 6.7 | 8.0 |
| MimicNow | no | **100.0** | 14.5 | 15.4 | 15.1 | 2.6 | 4.5 |

### `sim`, BONES-SEED, on the floor, 288 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **99.7** | **2.8** | **4.1** | **5.8** | **8.2** | **3.3** |
| HERO-S | yes | 86.8 | 16.0 | 17.5 | 19.4 | 21.4 | – |
| Xie, Wang, & Yue | no | 84.7 | 11.5 | 14.5 | 13.8 | 12.2 | 4.2 |
| heuristic-humanoid (Zichong's) | no | 72.9 | 31.8 | 35.0 | 34.5 | 30.5 | 11.3 |
| SONIC v1.0 | no | 95.1 | 20.1 | 22.9 | 23.0 | 19.6 | 14.0 |
| MimicNow | no | 95.8 | 20.9 | 23.8 | 23.2 | 11.7 | 7.3 |

### `sim`, LAFAN1, 282 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **89.7** | **4.0** | **4.2** | **5.8** | **2.5** | **3.5** |
| HERO-S | yes | 61.3 | 12.8 | 13.6 | 15.1 | 7.1 | – |
| Xie, Wang, & Yue | no | 88.3 | 25.6 | 27.2 | 26.4 | 6.8 | 4.1 |
| heuristic-humanoid (Zichong's) | no | 22.7 | 40.4 | 45.1 | 44.0 | 15.1 | 10.3 |
| SONIC v1.0 | no | 88.3 | 55.4 | 56.9 | 56.7 | 7.5 | 9.9 |
| MimicNow | no | 88.7 | 42.5 | 43.7 | 43.5 | 4.1 | 6.2 |

### `hard`, Cartwheels, 18 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **44.4** | **8.2** | **9.8** | **11.3** | **5.0** | **6.8** |
| HERO-S | yes | 0.0 | 12.2 | 17.1 | 15.9 | 9.0 | – |
| Xie, Wang, & Yue | no | 5.6 | 24.7 | 28.4 | 26.7 | 9.7 | 9.2 |
| heuristic-humanoid (Zichong's) | no | 0.0 | 24.4 | 32.5 | 28.2 | 18.9 | 11.1 |
| SONIC v1.0 | no | 0.0 | 19.0 | 25.1 | 21.5 | 10.3 | 14.6 |
| MimicNow | no | 0.0 | 16.8 | 21.5 | 19.9 | 5.8 | 8.0 |

### `hard`, BONES-SEED, everyday, 552 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **99.1** | **4.7** | **4.7** | **5.7** | **2.4** | **2.9** |
| HERO-S | yes | 82.2 | 9.7 | 10.8 | 11.3 | 5.5 | – |
| Xie, Wang, & Yue | no | 96.9 | 22.9 | 24.0 | 23.2 | 6.6 | 4.5 |
| heuristic-humanoid (Zichong's) | no | 27.4 | 36.4 | 40.7 | 38.5 | 20.6 | 9.5 |
| SONIC v1.0 | no | 51.1 | 27.1 | 29.7 | 28.6 | 9.7 | 12.2 |
| MimicNow | no | 82.2 | 25.8 | 27.8 | 26.9 | 4.6 | 6.5 |

### `hard`, BONES-SEED, on the floor, 288 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **100.0** | **4.2** | **5.4** | **6.8** | **9.4** | **3.6** |
| HERO-S | yes | 84.0 | 17.6 | 19.1 | 20.8 | 22.6 | – |
| Xie, Wang, & Yue | no | 85.1 | 16.6 | 19.4 | 18.8 | 12.6 | 5.0 |
| heuristic-humanoid (Zichong's) | no | 54.5 | 28.3 | 32.2 | 31.4 | 34.1 | 12.6 |
| SONIC v1.0 | no | 69.4 | 28.1 | 33.0 | 31.8 | 24.1 | 16.8 |
| MimicNow | no | 86.8 | 27.4 | 30.3 | 29.8 | 16.0 | 8.4 |

### `hard`, LAFAN1, 282 runs

| Tracker | Reads position | Finished % | Base cm | Palms cm | 14 bodies cm | Heading deg | Joints deg |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **81.9** | **6.1** | **6.5** | **8.2** | **3.7** | **4.4** |
| HERO-S | yes | 33.3 | 16.5 | 18.0 | 19.3 | 9.5 | – |
| Xie, Wang, & Yue | no | 73.0 | 31.2 | 32.9 | 32.1 | 7.5 | 5.7 |
| heuristic-humanoid (Zichong's) | no | 3.5 | 28.1 | 34.9 | 33.2 | 15.9 | 11.7 |
| SONIC v1.0 | no | 28.0 | 41.7 | 45.5 | 44.5 | 10.6 | 14.8 |
| MimicNow | no | 35.5 | 45.8 | 48.9 | 48.2 | 8.6 | 9.4 |

## Reaching with one hand

v1.0. 512 reaches with one hand (EE Reach) and 192 in a deep crouch (Low Reach), hands of 0.78 kg. Success: the palm stays within 3 cm of its target in the world on average over 3 s, without a fall. Errors: medians over the 3 s.

### EE Reach, true base position

| Tracker | Reads position | Success % | Palm cm | Base cm | Palm orientation deg |
|---|---|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **100.0** | **0.31** | **0.20** | **0.3** |
| HERO-S | yes | 92.2 | 1.43 | 0.77 | 2.8 |
| Xie, Wang, & Yue | no | 43.9 | 3.30 | 2.39 | 1.7 |
| heuristic-humanoid (Zichong's) | no | 14.3 | 4.64 | 0.93 | 12.3 |
| SONIC v1.0 | no | 35.7 | 3.89 | 2.46 | 17.5 |
| MimicNow | no | 9.4 | 8.15 | 2.27 | 16.8 |

### EE Reach, measured base position

| Tracker | Reads position | Success % | Palm cm | Base cm | Palm orientation deg |
|---|---|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **99.2** | **1.23** | 1.11 | **0.3** |
| HERO-S | yes | 89.6 | 1.88 | 1.18 | 2.8 |
| Xie, Wang, & Yue | no | 43.9 | 3.30 | 2.39 | 1.7 |
| heuristic-humanoid (Zichong's) | no | 14.3 | 4.64 | **0.93** | 12.3 |
| SONIC v1.0 | no | 35.7 | 3.89 | 2.46 | 17.5 |
| MimicNow | no | 9.4 | 8.15 | 2.27 | 16.8 |

### Low Reach, true base position

| Tracker | Reads position | Success % | Palm cm | Base cm | Palm orientation deg |
|---|---|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **100.0** | **0.35** | **0.20** | **0.6** |
| HERO-S | yes | 96.4 | 1.70 | 1.02 | 2.4 |
| Xie, Wang, & Yue | no | 70.3 | 2.68 | 1.83 | 1.9 |
| heuristic-humanoid (Zichong's) | no | 85.9 | 2.22 | 4.92 | 9.8 |
| SONIC v1.0 | no | 0.0 | 9.03 | 5.89 | 23.8 |
| MimicNow | no | 29.7 | 3.72 | 3.36 | 19.4 |

### Low Reach, measured base position

| Tracker | Reads position | Success % | Palm cm | Base cm | Palm orientation deg |
|---|---|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **99.5** | **1.15** | **1.09** | **0.6** |
| HERO-S | yes | 89.1 | 1.94 | 1.28 | 2.4 |
| Xie, Wang, & Yue | no | 70.3 | 2.68 | 1.83 | 1.9 |
| heuristic-humanoid (Zichong's) | no | 85.9 | 2.22 | 4.92 | 9.8 |
| SONIC v1.0 | no | 0.0 | 9.03 | 5.89 | 23.8 |
| MimicNow | no | 29.7 | 3.72 | 3.36 | 19.4 |

## Pushed

v1.0. One horizontal push on the torso for 0.1 s from eight directions, 40 N·s are 400 N; condition train without its own shoves, the clock that the planners read is stopped. 50 motions of the test lists, ten each of standing, walking, running, dancing and on the floor, two draws: 800 runs per strength and tracker, 100 without a push. Falls before the push count too. Intervals: 95 %, bootstrap over motions. The script of this test is not part of this repository.

### 3 s after a push of 40 N·s

| Tracker | Reads position | In place without a push % | Up and in place % | Still up % | Half of the runs fall at, N·s |
|---|---|---|---|---|---|
| SIMON (Heuristic HERO-S) | yes | **98 [95, 100]** | **76 [69, 82]** | 76 [70, 82] | 54 [51, 58] |
| HERO-S | yes | 66 [55, 77] | 22 [16, 29] | 37 [29, 46] | 34 [29, 38] |
| Xie, Wang, & Yue | no | 27 [17, 38] | 10 [4, 16] | 56 [49, 63] | 44 [39, 48] |
| heuristic-humanoid (Zichong's) | no | 6 [1, 13] | 3 [0, 8] | 19 [12, 28] | 0 [0, 13] |
| SONIC v1.0 | no | 19 [10, 28] | 3 [0, 8] | 60 [52, 68] | 46 [41, 52] |
| MimicNow | no | 21 [12, 31] | 6 [2, 12] | **84 [78, 90]** | **65 [59, 70]** |

**MimicNow is the hardest to push over.** Four trackers have no input for their position and cannot know that they were moved; most of their runs are not in place even without a push. The impulse at which half of the runs fall is 0 where more than half fall unpushed.

### Still up, %, by impulse in N·s

| Tracker | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 80 | 100 | 120 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | **98** | **98** | **96** | 88 | 76 | 58 | 38 | 21 | 14 | **12** |
| HERO-S | 86 | 81 | 73 | 57 | 37 | 21 | 14 | 11 | 10 | 10 |
| Xie, Wang, & Yue | 91 | 89 | 86 | 76 | 56 | 39 | 23 | 14 | 12 | 11 |
| heuristic-humanoid (Zichong's) | 42 | 41 | 36 | 27 | 19 | 15 | 12 | 10 | 10 | 10 |
| SONIC v1.0 | 87 | 86 | 83 | 76 | 60 | 44 | 30 | 13 | 10 | 10 |
| MimicNow | 93 | 92 | 92 | **90** | **84** | **73** | **57** | **27** | **15** | 11 |

### Up and in place, %, by impulse in N·s

| Tracker | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 80 | 100 | 120 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | **98** | **97** | **96** | **88** | **76** | **57** | **38** | **20** | **13** | **11** |
| HERO-S | 66 | 63 | 55 | 40 | 22 | 9 | 3 | 0 | 0 | 0 |
| Xie, Wang, & Yue | 27 | 24 | 18 | 13 | 10 | 6 | 3 | 1 | 1 | 0 |
| heuristic-humanoid (Zichong's) | 6 | 6 | 6 | 4 | 3 | 2 | 0 | 0 | 0 | 0 |
| SONIC v1.0 | 19 | 14 | 8 | 5 | 3 | 2 | 1 | 0 | 0 | 0 |
| MimicNow | 21 | 16 | 10 | 7 | 6 | 4 | 2 | 0 | 0 | 0 |

### Back and staying

This is another measure than being in place at 3 s. In place looks at one moment and at all runs, fallen ones too. Back and staying looks only at the runs that stay up after 40 N·s: from some moment on, the base stays within 10 cm of the reference until the 3 s are over.
Every tracker is up in other runs, so its share is one of a different selection.

| Tracker | Runs still up, of 800 | Back and staying % |
|---|---|---:|
| SIMON (Heuristic HERO-S) | 610 | **95** |
| HERO-S | 296 | 45 |
| Xie, Wang, & Yue | 450 | 14 |
| heuristic-humanoid (Zichong's) | 154 | 18 |
| SONIC v1.0 | 481 | 5 |
| MimicNow | 676 | 7 |

### Impulse at which half of the runs fall, N·s, by kind of motion

| Tracker | Stand | Walk | Run | Dance | Floor |
|---|---|---|---|---|---|
| SIMON (Heuristic HERO-S) | 57 | 49 | 38 | 52 | above 120 |
| HERO-S | 38 | 34 | 0 | 30 | 104 |
| Xie, Wang, & Yue | 49 | 38 | 35 | 41 | above 120 |
| heuristic-humanoid (Zichong's) | 19 | 0 | 0 | 0 | 100 |
| SONIC v1.0 | 52 | 42 | 25 | 48 | 95 |
| MimicNow | 68 | 61 | 50 | 63 | above 120 |

## Motions of the public leaderboard

v1.0. The motions of the public Motion Tracking Leaderboard with its own evaluator, our runs; errors in the world up to a failure, so read them with the failures.

### Locomotion, 80 motions

| Tracker | Reads position | Failed | Progress % | Base cm | Base at the end cm | Palms cm | 14 bodies cm | Heading deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 15 | 97.4 | **3.0** | **11.7** | **4.1** | **4.2** | 1.4 |
| HERO-S | yes | 12 | 91.5 | 6.8 | 13.6 | 7.3 | 7.8 | 2.8 |
| Xie, Wang, & Yue | no | 20 | 91.8 | 42.5 | 75.3 | 43.5 | 42.0 | 2.0 |
| heuristic-humanoid (Zichong's) | no | 22 | 86.3 | 35.7 | 67.2 | 36.7 | 36.5 | 4.2 |
| SONIC v1.0 | no | **0** | **100.0** | 35.4 | 50.7 | 35.8 | 35.6 | 2.2 |
| MimicNow | no | **0** | **100.0** | 26.2 | 39.8 | 26.8 | 26.4 | 1.1 |
| HEFT-Harness | no | **0** | **100.0** | 17.3 | 24.3 | 17.6 | 17.4 | **0.8** |
| HEFT | no | **0** | **100.0** | 40.1 | 49.9 | 40.2 | 39.9 | 1.7 |
| PartyMimic | no | 2 | 99.0 | 44.6 | 67.1 | 44.9 | 44.8 | 1.2 |
| HoloMotion | no | **0** | **100.0** | 88.7 | 115.8 | 88.7 | 88.6 | 4.8 |
| Mimic Lite v1.1 | no | 1 | 99.4 | 30.3 | 47.0 | 30.6 | 30.4 | 1.4 |

### Manipulation, 48 motions

| Tracker | Reads position | Failed | Progress % | Base cm | Base at the end cm | Palms cm | 14 bodies cm | Heading deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | **0** | **100.0** | **1.5** | **3.1** | **1.7** | **2.4** | **0.8** |
| HERO-S | yes | 2 | 96.1 | 3.4 | 5.5 | 4.4 | 4.3 | 1.4 |
| Xie, Wang, & Yue | no | **0** | **100.0** | 25.1 | 42.4 | 25.9 | 24.2 | 1.0 |
| heuristic-humanoid (Zichong's) | no | 4 | 95.3 | 75.2 | 143.6 | 75.2 | 75.1 | 2.7 |
| SONIC v1.0 | no | **0** | **100.0** | 25.2 | 37.5 | 27.2 | 25.9 | 1.6 |
| MimicNow | no | **0** | **100.0** | 87.1 | 181.0 | 88.0 | 87.3 | 0.9 |
| HEFT-Harness | no | **0** | **100.0** | 27.8 | 50.1 | 28.8 | 27.9 | 1.3 |
| HEFT | no | 1 | 98.7 | 60.0 | 115.8 | 60.9 | 60.0 | 2.3 |
| PartyMimic | no | **0** | **100.0** | 37.5 | 67.7 | 37.9 | 37.8 | 0.9 |
| HoloMotion | no | 2 | 97.1 | 13.2 | 22.6 | 13.9 | 12.7 | 6.2 |
| Mimic Lite v1.1 | no | 4 | 93.6 | 17.8 | 38.1 | 18.1 | 17.9 | 1.3 |

### Ground, 60 motions

| Tracker | Reads position | Failed | Progress % | Base cm | Base at the end cm | Palms cm | 14 bodies cm | Heading deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 7 | 96.7 | **2.7** | **7.9** | **4.2** | **4.1** | 7.1 |
| HERO-S | yes | 51 | 69.9 | 15.3 | 39.3 | 16.9 | 16.5 | 18.7 |
| Xie, Wang, & Yue | no | 7 | 95.6 | 11.4 | 26.6 | 13.1 | 11.5 | **6.2** |
| heuristic-humanoid (Zichong's) | no | 59 | 67.0 | 20.8 | 63.6 | 26.6 | 24.3 | 25.0 |
| SONIC v1.0 | no | 25 | 86.0 | 23.7 | 80.2 | 26.6 | 24.8 | 9.9 |
| MimicNow | no | 23 | 86.2 | 33.4 | 82.4 | 37.2 | 34.7 | 13.3 |
| HEFT-Harness | no | **2** | **99.1** | 13.8 | 26.4 | 15.1 | 14.3 | 8.9 |
| HEFT | no | 27 | 86.4 | 29.9 | 76.1 | 32.4 | 30.8 | 15.2 |
| PartyMimic | no | 11 | 94.7 | 37.0 | 95.3 | 39.5 | 37.9 | 10.7 |
| HoloMotion | no | 52 | 72.0 | 24.4 | 50.4 | 27.6 | 25.6 | 20.1 |
| Mimic Lite v1.1 | no | 59 | 65.7 | 16.9 | 46.2 | 20.9 | 19.5 | 26.0 |

### Dance, 40 motions

| Tracker | Reads position | Failed | Progress % | Base cm | Base at the end cm | Palms cm | 14 bodies cm | Heading deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 10 | 87.1 | **2.8** | **15.9** | **4.4** | **4.2** | 2.1 |
| HERO-S | yes | 20 | 69.5 | 7.2 | 40.3 | 11.3 | 8.8 | 4.8 |
| Xie, Wang, & Yue | no | 8 | 86.0 | 93.0 | 196.3 | 94.3 | 91.8 | 2.2 |
| heuristic-humanoid (Zichong's) | no | 31 | 52.0 | 81.0 | 193.1 | 82.7 | 81.8 | 9.3 |
| SONIC v1.0 | no | **1** | **98.9** | 115.0 | 241.8 | 116.3 | 115.4 | 3.0 |
| MimicNow | no | 2 | 97.6 | 131.2 | 264.4 | 131.9 | 131.0 | 2.7 |
| HEFT-Harness | no | **1** | **98.9** | 56.3 | 107.7 | 56.9 | 56.3 | **1.8** |
| HEFT | no | 5 | 90.2 | 130.5 | 270.7 | 131.5 | 130.4 | 4.7 |
| PartyMimic | no | **1** | 98.4 | 259.0 | 537.0 | 259.2 | 258.9 | 2.3 |
| HoloMotion | no | 4 | 95.3 | 96.1 | 183.3 | 97.1 | 96.2 | 8.2 |
| Mimic Lite v1.1 | no | 27 | 54.0 | 78.2 | 227.0 | 79.3 | 78.4 | 3.7 |

### A second look: the same with the broken last frames repaired

**The official result stays the one above.** We found this because of our own failures: in 104 of the 228 published files the last frame does not belong to the motion, the pelvis jumps by up to 15 m in 1/120 s.
A tracker that plans ahead sees that frame coming and acts on it. So we repeated the runs of six trackers on a copy in which the last good frame is held, the same repair for all. It helps only the two programs that plan, and ours most:
32 → 19 failures for ours, 35 → 25 for Xie, Wang, & Yue. The other four fail exactly as often as before.

Failures, published files → repaired copy; the errors are those on the copy, means over all motions up to a failure.

| Tracker | All 228 | Locomotion | Manipulation | Ground | Dance | Progress % | Base cm | Base at the end cm | Palms cm |
|---|---|---|---|---|---|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | 32 → 19 | 15 → 5 | 0 → 0 | 7 → 6 | 10 → 8 | **96.1** | **2.5** | **4.0** | **3.6** |
| HERO-S | 85 → 85 | 12 → 12 | 2 → 2 | 51 → 51 | 20 → 20 | 82.9 | 8.4 | 22.4 | 9.9 |
| Xie, Wang, & Yue | 35 → 25 | 20 → 10 | 0 → 0 | 7 → 7 | 8 → 8 | 93.8 | 39.8 | 69.2 | 41.0 |
| heuristic-humanoid (Zichong's) | 116 → 116 | 22 → 22 | 4 → 4 | 59 → 59 | 31 → 31 | 77.1 | 48.0 | 104.1 | 50.2 |
| SONIC v1.0 | 26 → 26 | 0 → 0 | 0 → 0 | 25 → 25 | 1 → 1 | **96.1** | 44.1 | 88.8 | 45.6 |
| MimicNow | 25 → 25 | 0 → 0 | 0 → 0 | 23 → 23 | 2 → 2 | 96.0 | 59.4 | 120.1 | 60.8 |

How the frames were found and repaired: [leaderboard/README.md](../leaderboard/README.md#broken-last-frames).
