# main.py
# 3D simulator for my R-R-P-R-R pick-and-place arm.
#
#   python main.py                  -> opens the simulator window
#   python main.py --gif demo.gif   -> saves the full task as an animated gif

import argparse

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.widgets import Button, Slider, TextBox
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import config as cfg
import kinematics as kin
import motion

# camera: looks into the gap between the high shelf and the first ball,
# so the robot does not hide anything
VIEW_BOX = ((-0.9, 0.85), (-0.5, 0.75), (0.0, 1.05))
CAM_ELEV, CAM_AZIM = 30, -82

COL = {"tower": "#37474f", "upper": "#1565c0", "sleeve": "#42a5f5", "slide": "#fbc02d",
       "tool": "#455a64", "rjoint": "#ef6c00", "pjoint": "#2e7d32"}


def square_slab(centre, side, thick, angle):
    """Faces of a square slab rotated by angle about z (used for shelf tops)."""
    h, t = side / 2, thick / 2
    c, s = np.cos(angle), np.sin(angle)
    corners = []
    for z in (-t, t):
        for x, y in ((-h, -h), (h, -h), (h, h), (-h, h)):
            corners.append(centre + [c * x - s * y, s * x + c * y, z])
    v = np.array(corners)
    faces = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
    return [v[f] for f in faces]


class ArmSim:
    def __init__(self, with_controls=True):
        self.q = cfg.HOME.copy()
        self.balls = np.array(cfg.ball_start_positions())
        self.holding = -1
        self.caption = "Home position"
        self.clip = None          # motion currently playing
        self.i = 0
        self.paused = False
        self.frames_on = False
        self.path = []
        self.busy_sliders = False

        self.fig = plt.figure("PDE4431 CW2 - RRPRR arm", figsize=(16, 9))
        w3d = 0.60 if with_controls else 1.0
        self.ax = self.fig.add_axes([0.03, 0.10, w3d - 0.03, 0.84], projection="3d", computed_zorder=False)
        self.head = self.fig.text(w3d / 2, 0.95, "", ha="center", fontsize=15, weight="bold")
        self.readout = self.fig.text(0.012, 0.03, "", family="monospace", fontsize=9, va="bottom",
                                     bbox=dict(fc="white", ec="#b0bec5", alpha=0.85))
        self.draw_world()
        self.make_robot_artists()
        if with_controls:
            self.make_graph()
            self.make_controls()
            self.timer = self.fig.canvas.new_timer(interval=1000 // motion.FPS)
            self.timer.add_callback(self.step)
        self.redraw()

    # ---------------------------------------------------------------- world
    def draw_world(self):
        ax = self.ax
        (x0, x1), (y0, y1), (z0, z1) = VIEW_BOX
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(z0, z1)
        ax.set_box_aspect((x1 - x0, y1 - y0, z1 - z0), zoom=1.35)
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):      # plain white walls so the robot stands out
            axis.set_pane_color((1, 1, 1, 1))
            axis._axinfo["grid"].update(color="#eceff1", linewidth=0.5)
        ax.view_init(elev=CAM_ELEV, azim=CAM_AZIM)

        # floor tiles
        for v in np.arange(np.ceil(x0 * 5) / 5, x1, 0.2):
            ax.plot([v, v], [y0, y1], [0, 0], color="#cfd8dc", lw=0.6, zorder=0)
        for v in np.arange(np.ceil(y0 * 5) / 5, y1, 0.2):
            ax.plot([x0, x1], [v, v], [0, 0], color="#cfd8dc", lw=0.6, zorder=0)

        # shelves: square top on a single post
        for k, (name, h, r, a) in enumerate(cfg.SHELVES):
            c = cfg.polar_to_xyz(r, a, h - cfg.SHELF_THICK / 2)
            ax.add_collection3d(Poly3DCollection(
                square_slab(c, cfg.SHELF_SIZE, cfg.SHELF_THICK, np.radians(a)),
                facecolor="#8d6e63", edgecolor="#4e342e", alpha=1.0, zorder=1))
            ax.plot([c[0], c[0]], [c[1], c[1]], [0, h - cfg.SHELF_THICK], color="#4e342e", lw=5, zorder=1)
            ax.text(c[0], c[1], h + 0.17, f"{name} ({h:.2f} m)", ha="center", fontsize=10, weight="bold", zorder=6,
                    bbox=dict(fc="white", ec="#8d6e63", alpha=0.9, boxstyle="round,pad=0.2"))

        # where each ball starts (circle on the floor)
        for k, p in enumerate(cfg.ball_start_positions()):
            t = np.linspace(0, 2 * np.pi, 30)
            ax.plot(p[0] + 0.05 * np.cos(t), p[1] + 0.05 * np.sin(t), 0 * t,
                    color=cfg.BALL_COLOURS[k], lw=1, ls="--", zorder=0)

        # reachable workspace: forward kinematics of random joint values
        rng = np.random.default_rng(7)
        pts = []
        for _ in range(3000):
            q = [rng.uniform(lo, hi) for lo, hi in cfg.LIMITS]
            pts.append(kin.end_effector(q))
        pts = np.array(pts)
        inside = (pts[:, 2] > 0) & (pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1)
        pts = pts[inside]
        self.cloud = ax.scatter(*pts.T, s=1, c=pts[:, 2], cmap="cool", alpha=0.2, zorder=2)
        self.cloud.set_visible(False)

    def draw_ball(self, p, colour):
        u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 24), np.linspace(0, np.pi, 14))
        R = cfg.BALL_RADIUS
        return self.ax.plot_surface(p[0] + R * np.cos(u) * np.sin(v), p[1] + R * np.sin(u) * np.sin(v),
                                    p[2] + R * np.cos(v), color=colour, shade=False, linewidth=0, antialiased=True, zorder=3)

    def make_robot_artists(self):
        ax = self.ax
        line = lambda c, w: ax.plot([], [], [], color=c, lw=w, solid_capstyle="round", zorder=4)[0]
        self.l_tower = line(COL["tower"], 12)
        self.l_forearm = line(COL["upper"], 8)
        self.l_sleeve = line(COL["sleeve"], 9)
        self.l_slide = line(COL["slide"], 5)
        self.l_tool = line(COL["tool"], 4)
        self.l_fingers = [line("black", 2.5) for _ in range(3)]
        self.m_rev = ax.plot([], [], [], "o", ms=11, color=COL["rjoint"], mec="k", zorder=5)[0]
        self.m_pri = ax.plot([], [], [], "s", ms=10, color=COL["pjoint"], mec="k", zorder=5)[0]
        self.l_path = ax.plot([], [], [], ":", color="#d81b60", lw=1.8, zorder=2)[0]
        self.axes_lines = [[ax.plot([], [], [], color=c, lw=1.4, zorder=5)[0] for c in "rgb"] for _ in range(6)]
        self.ball_surf = [None] * 3          # real spheres, redrawn only when a ball moves
        self.ball_drawn = [None] * 3

    # --------------------------------------------------------- joint graph
    def make_graph(self):
        self.gax = self.fig.add_axes([0.655, 0.70, 0.33, 0.24])
        self.gax2 = self.gax.twinx()
        self.gax.set_xlabel("time [s]", fontsize=8)
        self.gax.set_ylabel("angle [deg]", fontsize=8)
        self.gax2.set_ylabel("slide [cm]", fontsize=8, color=COL["pjoint"])
        self.gax.tick_params(labelsize=7); self.gax2.tick_params(labelsize=7)
        self.cursor = self.gax.axvline(0, color="k", lw=1)

    def plot_clip(self, clip):
        for l in list(self.gax.lines) + list(self.gax2.lines):
            l.remove()
        t = np.arange(len(clip["q"])) / motion.FPS
        q = clip["q"]
        rev = [j for j in range(5) if cfg.JOINT_TYPES[j] == "R"]
        pri = cfg.JOINT_TYPES.index("P")
        for j, c in zip(rev, ["#6a1b9a", "#1565c0", "#00838f", "#ef6c00"]):
            self.gax.plot(t, np.degrees(q[:, j]), color=c, lw=1.2, label=f"q{j+1} {cfg.JOINT_NAMES[j]}")
        self.gax2.plot(t, 100 * q[:, pri], color=COL["pjoint"], lw=1.5, ls="--", label=f"q{pri+1} slide")
        self.gax.set_xlim(0, max(t[-1], 0.1))
        self.gax2.set_ylim(-2, 100 * cfg.LIMITS[pri][1] + 2)
        h1, l1 = self.gax.get_legend_handles_labels()
        h2, l2 = self.gax2.get_legend_handles_labels()
        self.gax.legend(h1 + h2, l1 + l2, fontsize=7, ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False)
        self.cursor = self.gax.axvline(0, color="k", lw=1)

    # ------------------------------------------------------------ controls
    def make_controls(self):
        f = self.fig
        x = 0.655

        def btn(pos, label, fn, colour="#eceff1"):
            b = Button(f.add_axes(pos), label, color=colour, hovercolor="#cfd8dc")
            b.on_clicked(lambda _e: fn())
            return b

        self.btns = []
        targets = [("Home", None), ("Floor", cfg.ball_start_positions()[0])]
        targets += [(n.split()[0] + " shelf", p) for (n, *_), p in zip(cfg.SHELVES, cfg.shelf_drop_positions())]
        for k, (label, p) in enumerate(targets):
            self.btns.append(btn([x + k * 0.067, 0.60, 0.062, 0.045], label,
                                 lambda label=label, p=p: self.go(label, p)))
        self.btns.append(btn([x, 0.54, 0.13, 0.045], "Start pick & place", self.start_task, "#c8e6c9"))
        self.b_pause = btn([x + 0.135, 0.54, 0.06, 0.045], "Pause", self.pause)
        self.btns.append(btn([x + 0.20, 0.54, 0.13, 0.045], "Reset balls", self.reset))
        self.btns.append(btn([x, 0.48, 0.105, 0.045], "Show DH frames", self.toggle_frames))
        self.btns.append(btn([x + 0.11, 0.48, 0.105, 0.045], "Show workspace", self.toggle_cloud))
        self.btns.append(btn([x + 0.22, 0.48, 0.11, 0.045], "Clear path", self.clear_path))

        self.box = TextBox(f.add_axes([x + 0.12, 0.415, 0.21, 0.04]), "Go to x, y, z [m]: ",
                           initial="0.4, -0.4, 0.3")
        self.box.on_submit(self.go_typed)

        self.sliders = []
        for j in range(5):
            lo, hi = cfg.LIMITS[j]
            prismatic = cfg.JOINT_TYPES[j] == "P"
            s = Slider(f.add_axes([x + 0.1, 0.34 - j * 0.055, 0.19, 0.03]),
                       f"q{j+1} {cfg.JOINT_NAMES[j]}" + (" [m]" if prismatic else " [deg]"),
                       lo if prismatic else np.degrees(lo), hi if prismatic else np.degrees(hi),
                       valinit=self.q[j] if prismatic else np.degrees(self.q[j]),
                       valfmt="%.2f" if prismatic else "%.0f",
                       color=COL["pjoint"] if prismatic else COL["upper"])
            s.label.set_fontsize(8)
            s.on_changed(lambda v, j=j: self.slider_moved(j, v))
            self.sliders.append(s)
        f.text(x, 0.045, "Sliders move one joint at a time (forward kinematics).\n"
                         "Buttons and the x,y,z box use inverse kinematics.",
               fontsize=8, color="#546e7a")

    # ------------------------------------------------------------ drawing
    def redraw(self):
        F = kin.forward_kinematics(self.q)
        o = [T[:3, 3] for T in F]                 # frame origins
        shoulder, elbow, wrist, tip = o[1], o[3], o[4], o[5]
        # the upper arm is a fixed sleeve with the slide coming out of it
        sleeve_end = shoulder + cfg.UPPER_MIN * F[2][:3, 2]
        tool_dir, side = F[5][:3, 0], F[5][:3, 2]
        palm = tip - 0.06 * tool_dir

        def put(art, *pts):
            p = np.array(pts)
            art.set_data_3d(p[:, 0], p[:, 1], p[:, 2])

        put(self.l_tower, o[0], shoulder)
        put(self.l_sleeve, shoulder, sleeve_end)
        put(self.l_slide, sleeve_end, elbow)
        put(self.l_forearm, elbow, wrist)
        put(self.l_tool, wrist, palm)
        gap = cfg.BALL_RADIUS + (0.005 if self.holding >= 0 else 0.03)
        a, b = palm + gap * side, palm - gap * side
        put(self.l_fingers[0], a, b)
        put(self.l_fingers[1], a, a + 0.08 * tool_dir)
        put(self.l_fingers[2], b, b + 0.08 * tool_dir)
        put(self.m_rev, o[0] + [0, 0, 0.03], shoulder, elbow, wrist)
        put(self.m_pri, sleeve_end)

        for k, lines in enumerate(self.axes_lines):
            for j, ln in enumerate(lines):
                if self.frames_on:
                    put(ln, o[k], o[k] + 0.12 * F[k][:3, j])
                else:
                    ln.set_data_3d([], [], [])

        self.path.append(tip)                     # whole path is kept (Clear path empties it)
        put(self.l_path, *self.path)
        for k in range(3):
            if self.ball_drawn[k] is None or not np.allclose(self.ball_drawn[k], self.balls[k]):
                if self.ball_surf[k] is not None:
                    self.ball_surf[k].remove()
                self.ball_surf[k] = self.draw_ball(self.balls[k], cfg.BALL_COLOURS[k])
                self.ball_drawn[k] = self.balls[k].copy()

        self.head.set_text(self.caption)
        lines = [f"q{j+1} {cfg.JOINT_NAMES[j]:<13}" +
                 (f"{self.q[j]*100:7.1f} cm" if cfg.JOINT_TYPES[j] == "P" else f"{np.degrees(self.q[j]):7.1f} deg")
                 for j in range(5)]
        lines += ["", f"gripper  x {tip[0]:6.3f}  y {tip[1]:6.3f}  z {tip[2]:6.3f} m",
                  f"manipulability  {kin.manipulability(self.q):.3f}"]
        self.readout.set_text("\n".join(lines))
        self.fig.canvas.draw_idle()

    def show_frame(self, clip, k):
        self.q = clip["q"][k].copy()
        self.balls = clip["balls"][k].copy()
        self.holding = int(clip["holding"][k])
        self.caption = clip["text"][k]
        self.redraw()

    # ---------------------------------------------------------- playback
    def play(self, clip):
        self.timer.stop()
        self.clip, self.i, self.paused = clip, 0, False
        self.b_pause.label.set_text("Pause")
        self.plot_clip(clip)
        self.timer.start()

    def step(self):
        if self.clip is None or self.paused:
            return
        self.show_frame(self.clip, self.i)
        self.cursor.set_xdata([self.i / motion.FPS] * 2)
        self.i += 1
        if self.i >= len(self.clip["q"]):
            self.timer.stop()
            self.clip = None
            self.sync_sliders()

    def sync_sliders(self):
        self.busy_sliders = True
        for j, s in enumerate(self.sliders):
            s.set_val(self.q[j] if cfg.JOINT_TYPES[j] == "P" else np.degrees(self.q[j]))
        self.busy_sliders = False

    # --------------------------------------------------------- callbacks
    def go(self, label, p):
        if p is None:
            m = motion.Motion(self.q, self.balls)
            m.joint_move(cfg.HOME, "Home position")
            self.play(m.as_arrays())
            return
        self.go_to_point(p, f"Reaching: {label}  (z = {p[2]:.2f} m)")

    def go_to_point(self, p, text):
        try:
            self.play(motion.move_to(self.q, np.array(p, float), self.balls, text))
        except kin.Unreachable as e:
            self.caption = f"Out of reach - {e}"
            self.redraw()

    def go_typed(self, s):
        try:
            p = [float(v) for v in s.split(",")]
            if len(p) != 3:
                raise ValueError
        except ValueError:
            self.caption = "Type the point as  x, y, z"
            self.redraw()
            return
        self.go_to_point(p, f"Inverse kinematics to ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})")

    def start_task(self):
        self.balls = np.array(cfg.ball_start_positions())
        self.path = []
        self.play(motion.pick_and_place())

    def pause(self):
        self.paused = not self.paused
        self.b_pause.label.set_text("Play" if self.paused else "Pause")
        self.fig.canvas.draw_idle()

    def reset(self):
        self.timer.stop()
        self.clip = None
        self.q = cfg.HOME.copy()
        self.balls = np.array(cfg.ball_start_positions())
        self.holding = -1
        self.caption = "Home position"
        self.path = []
        self.sync_sliders()
        self.redraw()

    def toggle_frames(self):
        self.frames_on = not self.frames_on
        self.redraw()

    def toggle_cloud(self):
        self.cloud.set_visible(not self.cloud.get_visible())
        self.fig.canvas.draw_idle()

    def clear_path(self):
        self.path = []
        self.redraw()

    def slider_moved(self, j, v):
        if self.busy_sliders:
            return
        self.timer.stop()
        self.clip = None
        self.q[j] = v if cfg.JOINT_TYPES[j] == "P" else np.radians(v)
        self.caption = f"Moving q{j+1} ({cfg.JOINT_NAMES[j]}) by hand"
        self.redraw()


def save_gif(filename, skip=5):
    sim = ArmSim(with_controls=False)
    sim.fig.set_size_inches(12, 7.5)
    clip = motion.pick_and_place()
    idx = range(0, len(clip["q"]), skip)

    def frame(k):
        sim.show_frame(clip, k)
        sim.ax.view_init(elev=CAM_ELEV, azim=CAM_AZIM + 10 * np.sin(k / 250))   # camera sways a little
        return []

    anim = FuncAnimation(sim.fig, frame, frames=idx)
    anim.save(filename, writer=PillowWriter(fps=motion.FPS // skip), dpi=70)
    print("saved", filename)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gif", help="save the pick and place animation to this file")
    args = ap.parse_args()
    if args.gif:
        save_gif(args.gif)
    else:
        ArmSim()
        plt.show()
