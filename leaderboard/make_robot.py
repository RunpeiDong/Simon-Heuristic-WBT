"""Describe the leaderboard's G1 in our robot format: robot_lb_g1/{model.xml, robot.json} from their MJCF and their joint table.

    python make_robot.py THEIR_MJCF OUR_ROBOT_DIR OUT_DIR

Taken from them: body tree and frames, masses and inertias, joint axes and ranges, body capsules, excluded pairs, place of the IMU, torque limits,
armature, dry friction, speed limits. Kept from us: kp and kd (the evaluator takes them from the policy), and the seven full-length capsules of each
sole, because the program reads the outline of the foot from rows of equal length (theirs: two of seven rows are 5 cm stubs).
Their numbers in sim2real/config/robots/g1.py are repeated here, so that this script needs nothing but the MJCF, sim_env/.../g1-mode_13_15.xml.
"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

two_stage = lambda rotor, gear: rotor[0] * (gear[1] * gear[2]) ** 2 + rotor[1] * gear[2] ** 2 + rotor[2]
A5020 = two_stage((0.139e-4, 0.017e-4, 0.169e-4), (1, 1 + 46 / 18, 1 + 56 / 16))
A7520_14 = two_stage((0.489e-4, 0.098e-4, 0.533e-4), (1, 4.5, 1 + 48 / 22))
A7520_22 = two_stage((0.489e-4, 0.109e-4, 0.738e-4), (1, 4.5, 5))
A5010 = two_stage((0.084e-4, 0.015e-4, 0.068e-4), (1, 4, 4))
# substring of the joint name: armature, torque limit, speed limit
MOTORS = [("hip_pitch", A7520_22, 88, 32), ("hip_roll", A7520_22, 88, 32), ("hip_yaw", A7520_14, 88, 32), ("knee", A7520_22, 139, 20),
          ("ankle", 2 * A5020, 50, 37), ("waist_yaw", A7520_14, 88, 32), ("waist", 2 * A5020, 50, 37), ("shoulder", A5020, 25, 37),
          ("elbow", A5020, 25, 37), ("wrist_roll", A5020, 25, 37), ("wrist", A5010, 5, 22)]
FRICTIONLOSS = 0.01


def main(theirs, ours, out):
    root, mine = ET.parse(theirs).getroot(), ET.parse(ours / "model.xml").getroot()
    table = json.loads((ours / "robot.json").read_text())
    pelvis = root.find("worldbody/body[@name='pelvis']")
    for parent in list(pelvis.iter()):
        for el in list(parent):
            if el.tag in ("light", "camera", "site") or el.tag == "geom" and el.get("class") == "visual" or el.get("class") == "foot_capsule" \
                    or el.tag == "body" and el.get("name").endswith(("toe_link", "palm_link")):
                parent.remove(el)
    pelvis.attrib.pop("childclass"); pelvis.set("pos", "0 0 0")
    arm = ET.parse(theirs).getroot().find(".//site[@name='imu_in_pelvis']").get("pos")
    pelvis.insert(2, ET.Element("site", name="imu", pos=arm, size="0.01"))
    for g in pelvis.iter("geom"):
        g.set("type", g.get("type", "capsule"))
    for side in ("left", "right"):
        foot = pelvis.find(f".//body[@name='{side}_ankle_roll_link']")
        foot.extend(mine.findall(f".//body[@name='{side}_ankle_roll_link']/geom"))
    model = ET.Element("mujoco", model="g1_leaderboard")
    ET.SubElement(model, "compiler", angle="radian", autolimits="true", meshdir=".")
    ET.SubElement(model, "option", timestep="0.005")
    model.append(mine.find("default"))
    ET.SubElement(model, "asset")
    ET.SubElement(model, "worldbody").append(pelvis)
    model.append(root.find("contact"))
    ET.indent(model)
    out.mkdir(exist_ok=True)
    ET.ElementTree(model).write(out / "model.xml")

    ranges = {j.get("name"): [float(x) for x in j.get("range").split()] for j in pelvis.iter("joint")}
    assert list(ranges) == [j["name"] for j in table["joints"]]
    for j in table["joints"]:
        _, armature, effort, speed = next(m for m in MOTORS if m[0] in j["name"])
        j.update(armature=armature, effort=float(effort), speed=float(speed), frictionloss=FRICTIONLOSS, range=ranges[j["name"]])
        j.pop("stall", None)  # their motors give full torque at any speed
    table.update(name="g1_leaderboard", source="sim2real g1-mode_13_15.xml and sim2real/config/robots/g1.py, by leaderboard/make_robot.py",
                 total_mass=sum(float(i.get("mass")) for i in pelvis.iter("inertial")), motor=dict(brake_limited=False),
                 excluded_pairs=[[e.get("body1"), e.get("body2")] for e in root.find("contact")])
    (out / "robot.json").write_text(json.dumps(table, indent=1))


main(*map(Path, sys.argv[1:4]))
