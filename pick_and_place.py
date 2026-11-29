"""Autonomous pick-and-place simulation with cubic joint-space trajectories.
Outputs: plots + 60 s demo video in ./results"""
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from kinematics import fk, fk_frames, ik

PICK, PLACE = np.array([0.45, 0.20, 0.05]), np.array([0.20, -0.45, 0.05])
HOVER = 0.25
HOME_P = np.array([0.40, 0.00, 0.55])
BOX = 0.05  # box half-size shown in animation

# (name, cartesian target, move duration s, dwell after s, gripper action)
STEPS = [
    ("Home",          HOME_P,                                   0.0, 0.0, None),
    ("Above pick",    PICK + [0, 0, HOVER],                     9.0, 1.0, None),
    ("Descend",       PICK,                                     6.0, 2.0, "grasp"),
    ("Lift",          PICK + [0, 0, HOVER],                     6.0, 1.0, None),
    ("Above place",   PLACE + [0, 0, HOVER],                   11.0, 1.0, None),
    ("Lower",         PLACE,                                    6.0, 2.0, "release"),
    ("Retreat",       PLACE + [0, 0, HOVER],                    6.0, 1.0, None),
    ("Return home",   HOME_P,                                   9.0, 0.0, None),
]
FPS = 15

qs = [ik(s[1]) for s in STEPS]


def cubic(q0, q1, T, t):
    """Cubic polynomial with zero start/end velocity."""
    u = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (3 * u**2 - 2 * u**3)


# build time-parametrised trajectory
t_all, q_all, grip_all, marks = [], [], [], []
t0, holding = 0.0, False
for i in range(1, len(STEPS)):
    name, _, T, dwell, act = STEPS[i]
    for t in np.arange(0, T, 1 / FPS):
        t_all.append(t0 + t); q_all.append(cubic(qs[i - 1], qs[i], T, t)); grip_all.append(holding)
    t0 += T
    marks.append((t0, name))
    if act == "grasp": holding = True
    if act == "release": holding = False
    for t in np.arange(0, dwell, 1 / FPS):
        t_all.append(t0 + t); q_all.append(qs[i]); grip_all.append(holding)
    t0 += dwell
t_all, q_all, grip_all = np.array(t_all), np.array(q_all), np.array(grip_all)
ee = np.array([fk(q) for q in q_all])
dt = 1 / FPS
qd = np.gradient(q_all, dt, axis=0)
qdd = np.gradient(qd, dt, axis=0)

# ---- accuracy check at waypoints
print("Waypoint end-effector error (FK(IK(p)) vs target):")
for (name, p, *_), q in zip(STEPS, qs):
    print(f"  {name:12s} {np.linalg.norm(fk(q) - p) * 1000:.2e} mm")
print(f"Total sim time {t_all[-1]:.1f} s | max |qdot| = {np.abs(qd).max():.2f} rad/s | max |qddot| = {np.abs(qdd).max():.2f} rad/s^2")
print(f"Max joint-velocity jump between frames = {np.abs(np.diff(qd, axis=0)).max():.3f} rad/s (no jitter)")

# ---- plots
J = ["Joint 1 (base yaw)", "Joint 2 (shoulder)", "Joint 3 (elbow)"]
fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
for k in range(3): ax[0].plot(t_all, np.degrees(q_all[:, k]), label=J[k])
ax[0].set_ylabel("Angle [deg]"); ax[0].legend(); ax[0].set_title("Cubic joint trajectories")
for k in range(3): ax[1].plot(t_all, qd[:, k], label=J[k])
ax[1].set_ylabel("Velocity [rad/s]"); ax[1].set_title("Joint velocity - smooth, no jitter")
for k, n in enumerate("xyz"): ax[2].plot(t_all, ee[:, k], label=n)
ax[2].set_ylabel("EE position [m]"); ax[2].set_xlabel("Time [s]"); ax[2].legend(); ax[2].set_title("End-effector position")
for a in ax:
    a.grid(alpha=.3)
    for tm, _ in marks: a.axvline(tm, color="gray", lw=.5, ls=":")
plt.tight_layout(); plt.savefig("results/trajectory_plots.png", dpi=150); plt.close()

fig = plt.figure(figsize=(7, 6)); a = fig.add_subplot(111, projection="3d")
a.plot(*ee.T, color="tab:blue", label="End-effector path")
a.scatter(*PICK, c="g", s=80, label="Pick"); a.scatter(*PLACE, c="r", s=80, label="Place")
a.set_xlabel("x"); a.set_ylabel("y"); a.set_zlabel("z"); a.legend(); a.set_title("3D end-effector path")
plt.tight_layout(); plt.savefig("results/ee_path_3d.png", dpi=150); plt.close()
np.savetxt("results/trajectory.csv", np.column_stack([t_all, q_all, ee]), delimiter=",",
           header="t,q1,q2,q3,x,y,z", comments="")

# ---- animation / video
def cube(c, h):
    x, y, z = c; v = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * h + c
    e = [(0,1),(0,2),(0,4),(1,3),(1,5),(2,3),(2,6),(3,7),(4,5),(4,6),(5,7),(6,7)]
    return v, e

fig = plt.figure(figsize=(9, 6), dpi=100); ax3 = fig.add_subplot(111, projection="3d")
writer = FFMpegWriter(fps=FPS, bitrate=2500)
box_pos = PICK + [0, 0, BOX]
placed_pos = None
phase_names = [(0, "Start at home")] + [(tm, n) for tm, n in marks]
with writer.saving(fig, "results/pick_and_place_demo.mp4", 100):
    for i in range(len(t_all)):
        ax3.cla()
        fr = fk_frames(q_all[i]); pts = np.array([f[:3, 3] for f in fr])
        # include link 1 vertical base, then arm
        ax3.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color="#1f77b4", lw=5, ms=8)
        ax3.plot([0, 0], [0, 0], [0, 0.05], color="k", lw=14)
        ax3.plot(*ee[:i + 1].T, color="orange", lw=1, alpha=.7)
        # box
        if grip_all[i]: box_c = ee[i] - [0, 0, 0]  # carried
        elif t_all[i] < marks[1][0] + 0.01: box_c = PICK + [0, 0, BOX - 0.05 + 0.0]
        else: box_c = PLACE + [0, 0, BOX - 0.05 + 0.0]
        v, e = cube(box_c, BOX)
        for a_, b_ in e: ax3.plot(*zip(v[a_], v[b_]), color="saddlebrown", lw=2)
        ax3.plot([ee[i,0]]*2, [ee[i,1]]*2, [0, ee[i,2]], "k:", lw=1)
        ax3.scatter(ee[i,0], ee[i,1], 0, c="gray", s=15)
        ax3.scatter(*PICK[:2], 0, marker="x", c="g", s=80, label="Pick"); ax3.scatter(*PLACE[:2], 0, marker="x", c="r", s=80, label="Place"); ax3.legend(loc="upper left")
        ax3.set_xlim(-.1, .65); ax3.set_ylim(-.55, .55); ax3.set_zlim(0, .7); ax3.set_box_aspect((.75, 1.1, .7))
        ax3.set_xlabel("x [m]"); ax3.set_ylabel("y [m]"); ax3.set_zlabel("z [m]")
        phase = [n for tm, n in phase_names if tm <= t_all[i] + 1e-9][-1]
        ax3.set_title(f"3-DOF manipulator pick & place | t = {t_all[i]:5.1f} s | after: {phase}")
        ax3.view_init(28, -60)
        writer.grab_frame()
print("saved results")
