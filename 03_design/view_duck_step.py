"""The duck mid-step, head turned and tilted: the picture on the project page. Every joint is inside its limits and
the links are placed by the robot's own kinematics (``views.posed_duck``). Display only."""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import posed_duck

STEP = {
    "left_hip_pitch": -0.75, "left_knee": 1.15, "left_ankle": -0.40,
    "right_hip_pitch": -0.05, "right_knee": 0.45, "right_ankle": -0.50,
    "neck_pitch": 0.15, "head_pitch": -0.10, "head_yaw": 0.30, "head_roll": 0.22,
    "left_antenna": 0.35, "right_antenna": -0.15,
}

assembly = posed_duck("view_duck_step", STEP)

if __name__ == "__main__":
    show(assembly)
