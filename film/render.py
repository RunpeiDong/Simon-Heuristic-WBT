"""Path-traced pictures of the Unitree G1 from a scene of film/scene.py, and a film of them if ffmpeg is there.

    python film/render.py SCENE.npz OUT_DIR --meshes unitree_ros/robots/g1_description/meshes [--size 960x720] [--samples 40] [--first 0 --last 250]

Needs Blender as a Python module (pip install bpy) and the surfaces of the robot from Unitree (docs/trackers.md says where). Studio, lights and the
shadow catcher follow demos/blender.py of the repository of Xie, Wang, & Yue (MIT).
"""
import argparse
import math
import shutil
import struct
import subprocess
from pathlib import Path

import bpy
import numpy as np
from mathutils import Quaternion, Vector

HEAD = .0039635, 0, -.044
VISUAL = dict(pelvis=[("pelvis", "dark"), ("pelvis_contour_link", "shell")], waist_yaw_link=[("waist_yaw_link_rev_1_0", "metal")],
              waist_roll_link=[("waist_roll_link_rev_1_0", "metal")], torso_link=[("torso_link_rev_1_0", "shell"), ("logo_link", "dark", HEAD), ("head_link", "glass", HEAD)])
for side, y in (("left", .003), ("right", -.003)):
    for part in ("hip_roll", "hip_yaw", "knee", "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll"):
        VISUAL[f"{side}_{part}_link"] = [(f"{side}_{part}_link", "shell")]
    for part, finish in (("hip_pitch", "dark"), ("ankle_pitch", "metal"), ("ankle_roll", "dark"), ("wrist_pitch", "metal")):
        VISUAL[f"{side}_{part}_link"] = [(f"{side}_{part}_link", finish)]
    VISUAL[f"{side}_wrist_yaw_link"] = [(f"{side}_wrist_yaw_link", "shell"), (f"{side}_rubber_hand", "rubber", (.0415, y, 0))]
# colour, roughness, metallic, coat, alpha
FINISH = dict(shell=("C9CCD0", .38, .35, .12, 1), dark=("1B1C1F", .45, .1, .1, 1), metal=("8C9197", .36, .7, 0, 1), glass=("0B0C0E", .1, 0, 1, 1),
              rubber=("232427", .7, 0, 0, 1), ghost=("C23B22", .6, 0, 0, .2))


def material(name):
    colour, rough, metal, coat, alpha = FINISH[name]
    channels = [int(colour[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    linear = [x / 12.92 if x <= .04045 else ((x + .055) / 1.055) ** 2.4 for x in channels]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    shader = m.node_tree.nodes["Principled BSDF"]
    for k, v in {"Base Color": (*linear, 1), "Roughness": rough, "Metallic": metal, "Coat Weight": coat, "Alpha": alpha}.items():
        shader.inputs[k].default_value = v
    return m


def read_stl(path):
    raw = path.read_bytes()
    count = struct.unpack("<I", raw[80:84])[0]
    triangles = np.frombuffer(raw, np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("extra", "<u2")]), count, 84)["corners"]
    points, faces = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh = bpy.data.meshes.new(path.stem)
    mesh.from_pydata(points.tolist(), [], faces.reshape(-1, 3).tolist())
    mesh.validate()
    mesh.shade_smooth()
    mesh.set_sharp_from_angle(angle=math.radians(32))
    mesh.materials.append(None)
    return mesh


def build_robots(scene, bodies, ghosts, folder):
    """Per robot a list of (body, place in the body, object)."""
    look, meshes, robots = {k: material(k) for k in FINISH}, {}, []
    for ghost in ghosts:
        parts = []
        for body, items in VISUAL.items():
            for name, finish, *at in items:
                if name not in meshes:
                    meshes[name] = read_stl(folder / f"{name}.STL")
                o = bpy.data.objects.new(name, meshes[name])
                scene.collection.objects.link(o)
                o.rotation_mode, o.visible_shadow = "QUATERNION", not ghost
                o.material_slots[0].link, o.material_slots[0].material = "OBJECT", look["ghost" if ghost else finish]
                parts.append((bodies.index(body), Vector(at[0] if at else (0, 0, 0)), o))
        robots.append(parts)
    return robots


def studio(scene, size, samples, threads):
    bpy.ops.mesh.primitive_plane_add(size=300)
    bpy.context.object.is_shadow_catcher = True
    camera, sun = (bpy.data.objects.new(n, d) for n, d in (("camera", bpy.data.cameras.new("camera")), ("sun", bpy.data.lights.new("sun", "SUN"))))
    for o in (camera, sun):
        scene.collection.objects.link(o)
    scene.camera, camera.data.lens, sun.data.energy, sun.data.angle = camera, 58, 2.5, math.radians(12)
    scene.world = bpy.data.worlds.new("world")
    scene.world.use_nodes = True
    sky = scene.world.node_tree.nodes["Background"].inputs
    sky[0].default_value, sky[1].default_value = (.97, .97, 1, 1), .62
    render, cycles = scene.render, scene.cycles
    render.engine, cycles.device, cycles.samples, cycles.use_denoising, cycles.max_bounces, cycles.transparent_max_bounces = "CYCLES", "CPU", samples, True, 4, 24
    render.film_transparent, render.use_persistent_data = True, True
    render.resolution_x, render.resolution_y = size
    render.image_settings.file_format, render.image_settings.color_mode = "PNG", "RGBA"
    if threads:
        render.threads_mode, render.threads = "FIXED", threads
    scene.view_settings.view_transform = "Khronos PBR Neutral"
    return camera, sun


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--meshes", type=Path, required=True)
    p.add_argument("--size", default="960x720")
    p.add_argument("--samples", type=int, default=40)
    p.add_argument("--first", type=int, default=0)
    p.add_argument("--last", type=int)
    p.add_argument("--turn", type=float, default=35., help="direction of the camera, degrees")
    p.add_argument("--rise", type=float, default=11., help="height of the camera, degrees")
    p.add_argument("--far", type=float, default=4.6, help="distance of the camera, m")
    p.add_argument("--threads", type=int, default=0, help="0: all cores")
    a = p.parse_args()
    s = np.load(a.scene)
    pos, quat, ghosts = s["pos"], s["quat"], s["ghost"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    size = [int(x) for x in a.size.split("x")]
    robots = build_robots(scene, [str(b) for b in s["bodies"]], ghosts, a.meshes)
    camera, sun = studio(scene, size, a.samples, a.threads)
    centre = pos[:, ~ghosts, 1, :2].mean(1)  # the camera follows the mean pelvis, smoothed over a second
    centre = np.stack([np.convolve(np.pad(centre[:, i], 12, mode="edge"), np.ones(25) / 25, "valid") for i in range(2)], 1)
    turn, rise = math.radians(a.turn), math.radians(a.rise)
    back = a.far * Vector((math.cos(rise) * math.cos(turn), math.cos(rise) * math.sin(turn), math.sin(rise)))
    camera.rotation_euler = (-back).to_track_quat("-Z", "Y").to_euler()
    side = (-back).cross(Vector((0, 0, 1))).normalized()
    forward = Vector((0, 0, 1)).cross(side)
    sun.rotation_euler = (side * .95 + forward * .55 - Vector((0, 0, 1))).to_track_quat("-Z", "Y").to_euler()
    a.out.mkdir(parents=True, exist_ok=True)
    for t in range(a.first, min(a.last or len(pos), len(pos))):
        for n, parts in enumerate(robots):
            for body, at, o in parts:
                q = Quaternion(quat[t, n, body])
                o.location, o.rotation_quaternion = Vector(pos[t, n, body]) + q @ at, q
        camera.location = Vector((*centre[t], .72)) + back
        scene.render.filepath = str(a.out / f"{t:05d}.png")
        bpy.ops.render.render(write_still=True)
    if shutil.which("ffmpeg"):  # on white
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(s["fps"]), "-start_number", str(a.first), "-i", str(a.out / "%05d.png"), "-filter_complex",
                        f"color=white:{a.size}[w];[w][0]overlay=shortest=1,format=yuv420p", "-crf", "20", "-movflags", "+faststart", str(a.out.with_suffix(".mp4"))], check=True)


if __name__ == "__main__":
    main()
