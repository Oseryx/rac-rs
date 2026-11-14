"""
Denavit-Hartenberg (DH) Kinematics Engine.

Calculates forward kinematics for serial robotic manipulators using Standard
Denavit-Hartenberg parameters. Implemented with pure Python (no external dependencies required)
for maximum portability and simplicity.
"""

from dataclasses import dataclass
import math
from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple, Union

JointType = Literal["revolute", "prismatic"]


@dataclass
class DHParam:
    """Represents the Denavit-Hartenberg parameters for a single link/joint.

    Standard DH parameters:
    - theta: rotation about z_{i-1} from x_{i-1} to x_i (degrees or radians)
    - d: translation along z_{i-1} from x_{i-1} to x_i (link offset)
    - a: translation along x_i from z_{i-1} to z_i (link length)
    - alpha: rotation about x_i from z_{i-1} to z_i (link twist, degrees or radians)
    - joint_type: 'revolute' (theta varies) or 'prismatic' (d varies)
    - min_val, max_val: limits for the joint variable in the interactive visualizer
    """

    theta: float = 0.0
    d: float = 0.0
    a: float = 0.0
    alpha: float = 0.0
    joint_type: JointType = "revolute"
    name: Optional[str] = None
    min_val: float = -180.0
    max_val: float = 180.0

    @classmethod
    def from_item(cls, item: Union["DHParam", Dict[str, Any], Sequence[float]]) -> "DHParam":
        """Convert a dict, tuple/list, or existing DHParam to a DHParam instance."""
        if isinstance(item, cls):
            return item
        if isinstance(item, dict):
            return cls(
                theta=float(item.get("theta", 0.0)),
                d=float(item.get("d", 0.0)),
                a=float(item.get("a", 0.0)),
                alpha=float(item.get("alpha", 0.0)),
                joint_type=item.get("joint_type", "revolute"),
                name=item.get("name"),
                min_val=float(item.get("min_val", -180.0 if item.get("joint_type") != "prismatic" else 0.0)),
                max_val=float(item.get("max_val", 180.0 if item.get("joint_type") != "prismatic" else 1.0)),
            )
        if isinstance(item, (list, tuple)):
            # Assume (theta, d, a, alpha, [joint_type])
            theta = float(item[0]) if len(item) > 0 else 0.0
            d = float(item[1]) if len(item) > 1 else 0.0
            a = float(item[2]) if len(item) > 2 else 0.0
            alpha = float(item[3]) if len(item) > 3 else 0.0
            joint_type = item[4] if len(item) > 4 else "revolute"
            return cls(theta=theta, d=d, a=a, alpha=alpha, joint_type=joint_type)
        raise ValueError(f"Unsupported DH parameter format: {item}")


def identity_matrix() -> List[List[float]]:
    """Return a 4x4 identity matrix."""
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matmul(A: Sequence[Sequence[float]], B: Sequence[Sequence[float]]) -> List[List[float]]:
    """Multiply two 4x4 matrices."""
    result = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            val = 0.0
            for k in range(4):
                val += A[i][k] * B[k][j]
            result[i][j] = val
    return result


def dh_transform(theta: float, d: float, a: float, alpha: float, degrees: bool = False) -> List[List[float]]:
    """Calculate the Standard DH 4x4 homogeneous transformation matrix.

    T_{i-1}^i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
    """
    if degrees:
        theta_rad = math.radians(theta)
        alpha_rad = math.radians(alpha)
    else:
        theta_rad = theta
        alpha_rad = alpha

    ct = math.cos(theta_rad)
    st = math.sin(theta_rad)
    ca = math.cos(alpha_rad)
    sa = math.sin(alpha_rad)

    return [
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


@dataclass
class CoordinateFrame:
    """Coordinate frame represented by its origin and unit axis vectors in 3D."""
    origin: Tuple[float, float, float]
    x_axis: Tuple[float, float, float]
    y_axis: Tuple[float, float, float]
    z_axis: Tuple[float, float, float]


@dataclass
class KinematicsResult:
    """Output of forward kinematics computation."""
    transforms: List[List[List[float]]]              # T_0^i for each frame i=0..N
    positions: List[Tuple[float, float, float]]        # Origin coordinates (x, y, z)
    frames: List[CoordinateFrame]                    # Axes for each frame
    end_effector_pos: Tuple[float, float, float]       # (x, y, z) of end effector
    intermediate_positions: List[Tuple[float, float, float]]  # P_{i-1} + d_i * z_{i-1} per link


def matrix_to_rpy(T: Sequence[Sequence[float]], degrees: bool = True) -> Tuple[float, float, float]:
    """Extract Roll-Pitch-Yaw (XYZ extrinsic / ZYX intrinsic) Euler angles from a 4x4 or 3x3 matrix."""
    sy = math.hypot(T[0][0], T[1][0])
    pitch = math.atan2(-T[2][0], sy)
    if sy > 1e-6:
        roll = math.atan2(T[2][1], T[2][2])
        yaw = math.atan2(T[1][0], T[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-T[0][1], T[1][1])

    if degrees:
        return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
    return (roll, pitch, yaw)


def forward_kinematics(
    dh_params: Sequence[Union[DHParam, Dict[str, Any], Sequence[float]]],
    joint_values: Optional[Sequence[float]] = None,
    degrees: bool = True,
) -> KinematicsResult:
    """Compute forward kinematics for a serial chain of DH parameters.

    Args:
        dh_params: Sequence of DHParam instances or equivalent dicts/tuples.
        joint_values: Optional sequence of joint variables to override default values.
                      For revolute joints, this overrides theta.
                      For prismatic joints, this overrides d.
        degrees: If True, angles (theta, alpha) are in degrees; otherwise radians.

    Returns:
        KinematicsResult containing all cumulative transforms, joint positions,
        coordinate frames, and the end-effector position.
    """
    parsed_params = [DHParam.from_item(p) for p in dh_params]

    # Base frame T_0^0 is identity
    current_T = identity_matrix()
    transforms = [current_T]

    # Extract origin and axes of base frame
    positions = [(0.0, 0.0, 0.0)]
    intermediate_positions: List[Tuple[float, float, float]] = []
    frames = [
        CoordinateFrame(
            origin=(0.0, 0.0, 0.0),
            x_axis=(1.0, 0.0, 0.0),
            y_axis=(0.0, 1.0, 0.0),
            z_axis=(0.0, 0.0, 1.0),
        )
    ]

    for i, p in enumerate(parsed_params):
        theta = p.theta
        d = p.d
        a = p.a
        alpha = p.alpha

        if joint_values is not None and i < len(joint_values):
            if p.joint_type == "prismatic":
                d = joint_values[i]
            else:
                theta = joint_values[i]

        prev_frame = frames[-1]
        p_mid = (
            prev_frame.origin[0] + d * prev_frame.z_axis[0],
            prev_frame.origin[1] + d * prev_frame.z_axis[1],
            prev_frame.origin[2] + d * prev_frame.z_axis[2],
        )
        intermediate_positions.append(p_mid)

        T_link = dh_transform(theta=theta, d=d, a=a, alpha=alpha, degrees=degrees)
        current_T = matmul(current_T, T_link)
        transforms.append(current_T)

        origin = (current_T[0][3], current_T[1][3], current_T[2][3])
        x_axis = (current_T[0][0], current_T[1][0], current_T[2][0])
        y_axis = (current_T[0][1], current_T[1][1], current_T[2][1])
        z_axis = (current_T[0][2], current_T[1][2], current_T[2][2])

        positions.append(origin)
        frames.append(CoordinateFrame(origin=origin, x_axis=x_axis, y_axis=y_axis, z_axis=z_axis))

    end_effector_pos = positions[-1]

    return KinematicsResult(
        transforms=transforms,
        positions=positions,
        frames=frames,
        end_effector_pos=end_effector_pos,
        intermediate_positions=intermediate_positions,
    )
