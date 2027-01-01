"""The trackers that the benches can run, as KIND:FOLDER.

    program   a controller folder (controller.py, plan.c, estimator.c, robot.h): ours, and that of Xie, Wang, & Yue
    hh        heuristic-humanoid (Zichong's), folder G1-Boneseed-tracker of its repository
    mimicnow  MimicNow, weights converted by gtrack/mimicnow.py
    sonic     SONIC v1.0 (ONNX)
docs/trackers.md says where to get each of them.
"""
import mujoco

from cbwbt import plant

KINDS = "program", "hh", "mimicnow", "sonic"


class OwnGains:
    """A tracker whose drives have the stiffness `kp` and damping `kd` that it was made with. Everything else is the referee's robot."""
    SENSORS = "stream"

    def drives(self, model, nominal):
        """Sets the gains in a run's model; the hidden error of each drive, as a share, stays."""
        kp = self.kp * (model.actuator_gainprm[:, 0] / nominal.actuator_gainprm[:, 0])
        kd = self.kd * (model.actuator_biasprm[:, 2] / nominal.actuator_biasprm[:, 2])
        model.actuator_gainprm[:, 0], model.actuator_biasprm[:, 1], model.actuator_biasprm[:, 2] = kp, -kp, -kd

    def advance(self, model, data, motor):
        plant.limit_speed(model, data, motor)
        mujoco.mj_step(model, data)


def make(who):
    """(controller, tracker) for `KIND:FOLDER`: one of the two is None. A tracker brings its own drive gains (`drives`, `advance`)."""
    kind, _, folder = str(who).partition(":")
    if kind not in KINDS or not folder:
        raise SystemExit(f"{who}: expected KIND:FOLDER with KIND one of {', '.join(KINDS)}")
    if kind == "program":
        from cbwbt import evaluate
        return evaluate.load_controller(folder)(plant.build()), None
    if kind == "hh":
        from .heuristic_humanoid import HeuristicHumanoid as Tracker
    elif kind == "mimicnow":
        from .mimicnow import MimicNow as Tracker
    else:
        from .sonic import Sonic as Tracker
    return None, Tracker(folder)
