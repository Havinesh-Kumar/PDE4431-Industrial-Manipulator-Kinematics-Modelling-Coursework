# motion.py
# Builds the motion for the pick-and-place job as a list of frames.
# Every frame stores: joint values, a caption, which ball is in the gripper
# and where all three balls are.

import numpy as np

import config as cfg
import kinematics as kin

FPS = 30

# rough top speeds used to work out how long a move should take
MAX_SPEED = np.array([0.20 if t == "P" else np.radians(70) for t in cfg.JOINT_TYPES])


def quintic(n):
    """5th order polynomial s(t), 0 -> 1, with zero speed and acceleration at both ends."""
    t = np.linspace(0, 1, n)
    return 10 * t**3 - 15 * t**4 + 6 * t**5


class Motion:
    def __init__(self, q_start, balls):
        self.q = [np.array(q_start, dtype=float)]
        self.text = ["Start"]
        self.holding = [-1]
        self.balls = [np.array(balls, dtype=float)]
        self.carry = -1

    @property
    def last(self):
        return self.q[-1]

    def _add(self, q, text):
        balls = self.balls[-1].copy()
        if self.carry >= 0:
            balls[self.carry] = kin.end_effector(q)      # ball moves with the gripper
        self.q.append(q)
        self.text.append(text)
        self.holding.append(self.carry)
        self.balls.append(balls)

    def joint_move(self, q_goal, text):
        """Every joint moves together and they all start and finish at the same time."""
        q0 = self.last
        T = max(1.0, 1.5 * np.max(np.abs(q_goal - q0) / MAX_SPEED))
        for s in quintic(int(T * FPS))[1:]:
            self._add(q0 + s * (q_goal - q0), text)

    def line_move(self, p_goal, text, T=1.0):
        """Gripper goes in a straight line; numerical IK is solved at every frame."""
        p0 = kin.end_effector(self.last)
        for s in quintic(int(T * FPS))[1:]:
            q = kin.ik_numeric(p0 + s * (p_goal - p0), self.last)
            self._add(q, text)

    def wait(self, text, T=0.5):
        for _ in range(int(T * FPS)):
            self._add(self.last.copy(), text)

    def as_arrays(self):
        return dict(q=np.array(self.q), text=self.text,
                    holding=np.array(self.holding), balls=np.array(self.balls))


def move_to(q_now, target, balls, text):
    """Used by the GUI buttons: a single smooth move to one point."""
    m = Motion(q_now, balls)
    m.joint_move(kin.ik(target), text)
    return m.as_arrays()


def pick_and_place(balls=None):
    balls = cfg.ball_start_positions() if balls is None else balls
    drops = cfg.shelf_drop_positions()
    above = np.array([0, 0, cfg.LIFT_HEIGHT])

    m = Motion(cfg.HOME, balls)
    m.wait("Home position", 0.8)
    for i in range(3):
        ball = cfg.ball_start_positions()[i]
        shelf = cfg.SHELVES[i][0]
        n = i + 1
        m.joint_move(kin.ik(ball + above), f"Ball {n}: going above the ball")
        m.line_move(ball, f"Ball {n}: straight down to the ball")
        m.wait(f"Ball {n}: closing gripper")
        m.carry = i
        m.line_move(ball + above, f"Ball {n}: lifting straight up")
        m.joint_move(kin.ik(drops[i] + above), f"Ball {n}: carrying to the {shelf.lower()}")
        m.line_move(drops[i], f"Ball {n}: lowering onto the {shelf.lower()}")
        m.carry = -1
        m.wait(f"Ball {n}: opening gripper")
        m.line_move(drops[i] + above, f"Ball {n}: moving back up")
    m.joint_move(cfg.HOME, "Going back home")
    m.wait("Done - all three balls are on the shelves", 1.2)
    return m.as_arrays()
