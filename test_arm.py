# test_arm.py  -  quick checks of the kinematics.   Run:  python test_arm.py

import numpy as np

import config as cfg
import kinematics as kin
import motion


def check_home():
    T = kin.forward_kinematics(cfg.HOME)[-1]
    assert np.allclose(T[:3, 0], [0, 0, -1]), "gripper should point down at home"
    print("home pose gripper at", np.round(T[:3, 3], 3))


def check_all_targets():
    up = np.array([0, 0, cfg.LIFT_HEIGHT])
    names = [f"ball {i+1}" for i in range(3)] + [s[0] for s in cfg.SHELVES]
    for name, p in zip(names, cfg.ball_start_positions() + cfg.shelf_drop_positions()):
        for t in (p, p + up):
            q = kin.ik(t)
            err = np.linalg.norm(kin.end_effector(q) - t)
            assert err < 1e-9 and kin.in_limits(q)
        print(f"{name:<11} reachable, IK->FK error {err:.1e} m, slide {q[2]*100:.1f} cm")


def check_random_ik():
    rng = np.random.default_rng(3)
    ok = 0
    for _ in range(300):
        q_true = np.array([rng.uniform(lo, hi) for lo, hi in cfg.LIMITS])
        p = kin.end_effector(q_true)
        try:
            q = kin.ik(p)
        except kin.Unreachable:
            continue
        assert np.allclose(kin.end_effector(q), p, atol=1e-9)
        ok += 1
    print(f"random IK round trip: {ok} reachable points all matched")


def check_jacobian():
    q = np.array([0.4, 0.9, 0.1, -1.2, -0.5])
    J = kin.jacobian(q)[:3]
    e = 1e-6
    Jn = np.column_stack([(kin.end_effector(q + e * d) - kin.end_effector(q)) / e for d in np.eye(5)])
    assert np.allclose(J, Jn, atol=1e-5)
    print("Jacobian matches finite differences")


def check_task():
    m = motion.pick_and_place()
    assert np.allclose(m["balls"][-1], cfg.shelf_drop_positions())
    assert all(kin.in_limits(q) for q in m["q"])
    print(f"pick and place: {len(m['q'])} frames ({len(m['q'])/motion.FPS:.0f} s), all balls on shelves")


if __name__ == "__main__":
    check_home()
    check_all_targets()
    check_random_ik()
    check_jacobian()
    check_task()
    print("ALL CHECKS PASSED")
