"""Forward / Inverse kinematics for a 3-DOF RRR manipulator using Denavit-Hartenberg parameters."""
import numpy as np

# Link parameters (metres)
D1, A2, A3 = 0.30, 0.40, 0.30

# DH table: (theta_offset, d, a, alpha)
DH = [
    (0.0, D1, 0.0, np.pi / 2),
    (0.0, 0.0, A2, 0.0),
    (0.0, 0.0, A3, 0.0),
]
JOINT_LIMITS = np.array([[-np.pi, np.pi], [-0.1, np.pi - 0.1], [-2.6, 2.6]])


def dh_matrix(theta, d, a, alpha):
    """Standard (distal) DH homogeneous transform  i-1_T_i."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0,        sa,       ca,      d],
        [0,         0,        0,      1],
    ])


def fk_frames(q):
    """Return list of base-to-frame transforms (frame 0 ... 3)."""
    T = np.eye(4)
    frames = [T.copy()]
    for qi, (off, d, a, al) in zip(q, DH):
        T = T @ dh_matrix(qi + off, d, a, al)
        frames.append(T.copy())
    return frames


def fk(q):
    """End-effector position [x, y, z]."""
    return fk_frames(q)[-1][:3, 3]


def ik(p, elbow_up=True):
    """Analytical IK. Returns joint vector q or raises ValueError if unreachable."""
    x, y, z = p
    th1 = np.arctan2(y, x)
    r = np.hypot(x, y)
    s = z - D1
    c3 = (r**2 + s**2 - A2**2 - A3**2) / (2 * A2 * A3)
    if abs(c3) > 1.0:
        raise ValueError(f"Target {np.round(p, 3)} is outside the workspace")
    s3 = np.sqrt(1 - c3**2) * (-1 if elbow_up else 1)
    th3 = np.arctan2(s3, c3)
    th2 = np.arctan2(s, r) - np.arctan2(A3 * s3, A2 + A3 * c3)
    return np.array([th1, th2, th3])


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    errs = []
    for _ in range(10000):
        q = rng.uniform(JOINT_LIMITS[:, 0] * 0.8, JOINT_LIMITS[:, 1] * 0.8)
        p = fk(q)
        errs.append(np.linalg.norm(fk(ik(p, elbow_up=q[2] < 0)) - p))
    errs = np.array(errs)
    print(f"IK round-trip over 10,000 random poses: max error = {errs.max()*1000:.2e} mm, mean = {errs.mean()*1000:.2e} mm")
