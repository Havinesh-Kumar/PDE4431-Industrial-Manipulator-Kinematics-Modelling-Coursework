# config.py
# All the numbers for my robot and the scene are kept in this one file,
# so the link lengths / joint limits / ball and shelf positions can be
# changed here without touching the kinematics code.

import numpy as np

deg = np.radians

# ---------------------------------------------------------------------------
# LINK LENGTHS (metres)
# ---------------------------------------------------------------------------
BASE_HEIGHT = 0.35      # d1 : floor -> shoulder
UPPER_MIN = 0.30        # fixed sleeve of the upper arm
UPPER_STROKE = 0.40     # slide of the upper arm (prismatic q3)
FOREARM = 0.40          # a4 : elbow -> wrist
TOOL = 0.15             # a5 : wrist -> gripper centre

LIMITS = [
    (deg(-180), deg(180)),      # q1 waist
    (deg(-30), deg(150)),       # q2 shoulder
    (0.0, UPPER_STROKE),        # q3 upper arm slide (prismatic)
    (deg(-170), deg(10)),       # q4 elbow
    (deg(-150), deg(150)),      # q5 wrist
]

JOINT_NAMES = ["Waist", "Shoulder", "Upper-arm slide", "Elbow", "Wrist"]
JOINT_TYPES = ["R", "R", "P", "R", "R"]

DH = [
    # theta_off      d_off         a           alpha
    [0.0,            BASE_HEIGHT,  0.0,        deg(90)],    # 1 waist     (R)
    [deg(90),        0.0,          0.0,        deg(90)],    # 2 shoulder  (R)
    [0.0,            UPPER_MIN,    0.0,        deg(-90)],   # 3 slide     (P)
    [deg(-90),       0.0,          FOREARM,    0.0],        # 4 elbow     (R)
    [0.0,            0.0,          TOOL,       0.0],        # 5 wrist     (R)
]

HOME = np.array([deg(0), deg(75), 0.05, deg(-105), deg(-60)])

# ---------------------------------------------------------------------------
# SCENE
# ---------------------------------------------------------------------------
BALL_RADIUS = 0.045
LIFT_HEIGHT = 0.12          # how high above a ball / shelf the gripper approaches from

# balls on the floor, given as (distance from robot, angle in degrees)
BALLS = [
    (0.60, 120),
    (0.75, 150),
    (0.85, 175),
]

# shelves: name, top height, distance from robot, angle (deg)
SHELVES = [
    ("Low shelf",  0.20, 0.70, -25),
    ("Mid shelf",  0.50, 0.55, 25),
    ("High shelf", 0.80, 0.50, 75),
]
SHELF_SIZE = 0.22           # square top, side length
SHELF_THICK = 0.025

BALL_COLOURS = ["tab:red", "tab:orange", "tab:purple"]


def polar_to_xyz(r, angle_deg, z):
    a = np.radians(angle_deg)
    return np.array([r * np.cos(a), r * np.sin(a), z])


def ball_start_positions():
    return [polar_to_xyz(r, a, BALL_RADIUS) for r, a in BALLS]


def shelf_drop_positions():
    # centre of the ball when it is sitting on the shelf
    return [polar_to_xyz(r, a, h + BALL_RADIUS) for _, h, r, a in SHELVES]
