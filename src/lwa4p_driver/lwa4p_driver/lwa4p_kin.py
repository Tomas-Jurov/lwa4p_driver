"""Forward kinematics and geometric Jacobian of the SCHUNK LWA 4P in numpy.

The chain is the one of lwa4p_description/urdf/lwa4p.urdf.xacro (all joint axes are the joint frame's z).
The admittance node checks it against TF at start-up, so a changed URDF cannot go unnoticed.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation as R

# (xyz, rpy) of arm_1_joint ... arm_6_joint, from the xacro
_JOINTS = [((0, 0, 0), (0, 0, 0)),
           ((0, 0, 0), (1.5708, 0, 0)),
           ((0, 0.350, 0), (0, 3.14159, 0)),
           ((0, 0, 0), (-1.5708, 3.14159, 0)),
           ((0, 0.005263, 0.305), (1.5708, 0, 3.14159)),
           ((0, 0, 0), (-1.5708, 0, 0))]
_BASE = (0, 0, 0.10)        # arm_podest_link (at world origin) -> arm_base_link
_TOOL0 = (0, 0, 0.084)      # arm_6_link -> arm_tool0

DEG = math.pi / 180.0
LIMITS = [(-166 * DEG, 166 * DEG), (-166 * DEG, 166 * DEG), (-151 * DEG, 151 * DEG),
          (-166 * DEG, 166 * DEG), (-166 * DEG, 166 * DEG), (-166 * DEG, 166 * DEG)]   # URDF limits (170/155 - 4 deg)


def transform(xyz, rpy=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    T[:3, :3] = R.from_euler("xyz", rpy).as_matrix()      # URDF rpy: fixed-axis x, y, z
    T[:3, 3] = xyz
    return T


_ORIGINS = [transform(x, r) for x, r in _JOINTS]
_T_BASE = transform(_BASE)
_T_TOOL0 = transform(_TOOL0)


def frames(q):
    """(joint frames before their own rotation = the joint axes, T_world_arm_tool0)."""
    T = _T_BASE.copy()
    axes = []
    for i in range(6):
        T = T @ _ORIGINS[i]
        axes.append(T.copy())
        c, s = math.cos(q[i]), math.sin(q[i])
        Rz = np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        T = T @ Rz
    return axes, T @ _T_TOOL0


def tool0(q):
    return frames(q)[1]


def jacobian(q, p_world):
    """Geometric 6x6 Jacobian [v; w] (world frame) of the point p_world rigidly attached to the tool."""
    axes, _ = frames(q)
    J = np.zeros((6, 6))
    for i, A in enumerate(axes):
        z, o = A[:3, 2], A[:3, 3]
        J[:3, i] = np.cross(z, p_world - o)
        J[3:, i] = z
    return J


def dls(J, twist, sv_min=0.05, lam_max=0.08):
    """Damped least squares joint velocities for a Cartesian twist; returns (qd, smallest singular value)."""
    U, S, Vt = np.linalg.svd(J)
    smin = float(S[-1])
    lam = 0.0 if smin >= sv_min else lam_max * math.sqrt(1.0 - (smin / sv_min) ** 2)
    qd = Vt.T @ np.diag(S / (S ** 2 + lam ** 2)) @ U.T @ twist
    return qd, smin


def dls_matrix(J, sv_min=0.05, lam_max=0.08):
    """Damped pseudo-inverse A (6x6) with  qd = A @ twist;  returns (A, smallest singular value)."""
    U, S, Vt = np.linalg.svd(J)
    smin = float(S[-1])
    lam = 0.0 if smin >= sv_min else lam_max * math.sqrt(1.0 - (smin / sv_min) ** 2)
    return Vt.T @ np.diag(S / (S ** 2 + lam ** 2)) @ U.T, smin


def wrist_center(q):
    """World position of the wrist centre (where the axes of joints 4, 5 and 6 meet)."""
    return frames(q)[0][4][:3, 3].copy()
