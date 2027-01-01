"""Runs a tracker on one motion and shows it, with the reference as a transparent blue robot.

    python -m gtrack.play controller examples/example_g1.npz                       window, replayed until it is closed (macOS: mjpython)
    python -m gtrack.play controller examples/example_g1.npz --out film.mp4        film (.mp4 or .gif, needs ffmpeg), or five moments as .png

MOTION: what gtrack/clips.py can load, or the name of a clip in data/clips. The run is computed first and shown afterwards, so drawing costs the
tracker no time. The robot is drawn by its contact shapes; film/ has a renderer with the surfaces of the G1.
"""
import argparse
import os
import shutil
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path

if sys.platform == "linux" and "--out" in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from cbwbt import plant

from . import clips, episode
from .trace import find
from .trackers import make

GHOST = np.array([.15, .45, .95, .28], np.float32)


class Scene:
    """Robot and reference, [T, 36] each, in one picture. From cbwbt/play.py of the repository of Xie, Wang, & Yue (MIT)."""

    def __init__(self, robot, reference):
        self.model = plant.build(visual=True)
        self.data, self.other, self.robot, self.reference = mujoco.MjData(self.model), mujoco.MjData(self.model), robot, reference
        self.option, self.perturb = mujoco.MjvOption(), mujoco.MjvPerturb()

    def pose(self, k):
        self.data.qpos[:], self.other.qpos[:] = self.robot[k], self.reference[k]
        mujoco.mj_forward(self.model, self.data)
        mujoco.mj_forward(self.model, self.other)

    def ghost(self, scene):
        first = scene.ngeom
        mujoco.mjv_addGeoms(self.model, self.other, self.option, self.perturb, mujoco.mjtCatBit.mjCAT_DYNAMIC, scene)
        for g in scene.geoms[first:scene.ngeom]:
            g.rgba[:] = GHOST

    def film(self, path, width=1280, height=720):
        self.model.vis.global_.offwidth, self.model.vis.global_.offheight = width, height
        self.model.vis.quality.offsamples = 8
        camera = mujoco.MjvCamera()
        camera.distance, camera.azimuth, camera.elevation = 3., 140, -12
        encoder = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", "50", "-i", "-",
                                    "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
        with mujoco.Renderer(self.model, height, width) as renderer:
            camera.lookat[:] = self.robot[0][:3]
            for k in range(len(self.robot)):
                self.pose(k)
                camera.lookat[:2] += .08 * (self.robot[k][:2] - camera.lookat[:2])
                camera.lookat[2] = .7
                renderer.update_scene(self.data, camera)
                self.ghost(renderer.scene)
                encoder.stdin.write(renderer.render().tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit("ffmpeg failed")

    def window(self):
        import mujoco.viewer
        with mujoco.viewer.launch_passive(self.model, self.data, show_left_ui=False, show_right_ui=False) as view:
            view.cam.distance, view.cam.azimuth, view.cam.elevation = 3., 140, -12
            while view.is_running():
                for k in range(len(self.robot)):
                    start = time.time()
                    if not view.is_running():
                        break
                    with view.lock():
                        self.pose(k)
                        view.cam.lookat[:] = *self.robot[k][:2], .7
                        view.user_scn.ngeom = 0
                        self.ghost(view.user_scn)
                    view.sync()
                    time.sleep(max(0, plant.DT - (time.time() - start)))
                time.sleep(.5)


def strip(scene, path, width=480, height=540):
    """Five moments side by side."""
    scene.model.vis.global_.offwidth, scene.model.vis.global_.offheight = width, height
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 2.9, 140, -12
    shots = []
    with mujoco.Renderer(scene.model, height, width) as renderer:
        for k in np.linspace(0, len(scene.robot) - 1, 7)[1:-1].astype(int):
            scene.pose(k)
            camera.lookat[:] = *scene.robot[k][:2], .7
            renderer.update_scene(scene.data, camera)
            scene.ghost(renderer.scene)
            shots.append(renderer.render().copy())
    write_png(path, np.concatenate(shots, 1))


def write_png(path, picture):
    """picture: [height, width, 3] bytes."""
    chunk = lambda kind, data: struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    lines = np.pad(picture.reshape(len(picture), -1), ((0, 0), (1, 0))).astype(np.uint8)  # each line starts with its filter, 0
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", picture.shape[1], len(picture), 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(lines.tobytes(), 9)) + chunk(b"IEND", b""))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("controller", help="a controller folder, or KIND:FOLDER (gtrack/trackers.py)")
    p.add_argument("motion")
    p.add_argument("--condition", default="train", help="train, hard, push or clean (gtrack/randomize.py)")
    p.add_argument("--seed", type=int, default=0, help="which random draw")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    if a.out and a.out.suffix != ".png" and not shutil.which("ffmpeg"):
        raise SystemExit("films need ffmpeg; --out NAME.png works without it")
    who = a.controller if ":" in a.controller else f"program:{a.controller}"
    path, model = find(a.motion), plant.build()
    ref, (controller, tracker) = clips.load(path, model), make(who)
    r, log = episode.run(controller, model, ref, path, a.seed, a.condition, trace=True, tracker=tracker)
    print(f"{who}: {'finished' if r['success'] else r['fail'] + ' after'} {r['steps'] * plant.DT:.1f} s. World frame: base {r['root_xy_cm']:.1f} cm, "
          f"palms {r['ee_global_cm']:.1f} cm, heading {r['yaw_deg']:.1f} deg. Joints {r['joint_deg']:.1f} deg. {r['ms50']:.1f} ms per step.")
    scene = Scene(np.array([x[0] for x in log]), ref.qpos[1:])
    if not a.out:
        return scene.window()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    if a.out.suffix == ".png":
        strip(scene, a.out)
    elif a.out.suffix == ".gif":
        film = a.out.with_suffix(".mp4")
        scene.film(film, 640, 480)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(film), "-vf", "fps=20,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
                        str(a.out)], check=True)
    else:
        scene.film(a.out)
    print("saved", a.out)


if __name__ == "__main__":
    main()
