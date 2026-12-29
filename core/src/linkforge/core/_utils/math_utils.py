"""Mathematical utility functions."""

from __future__ import annotations

import math
from typing import TypeAlias

from ..constants import (
    EPSILON,
    FLOAT_CLEAN_EPSILON,
    SCIENTIFIC_NOTATION_THRESHOLD,
    SYLVESTER_TOLERANCE_EPSILON,
)

Matrix3x3: TypeAlias = tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]


def clean_float(value: float, epsilon: float = FLOAT_CLEAN_EPSILON) -> float:
    """Clean up floating point values to avoid -0.0 and very small numbers.

    Args:
        value: Float value to clean
        epsilon: Threshold below which values become 0.0

    Returns:
        Cleaned float value
    """
    if abs(value) < epsilon:
        return 0.0
    return value


def format_float(value: float, precision: int = 6) -> str:
    """Format float with reasonable precision, removing trailing zeros.

    Args:
        value: Float value to format
        precision: Maximum number of decimal places

    Returns:
        Formatted string
    """
    # Clean up small values and -0.0 first
    cleaned = clean_float(value)
    if cleaned == 0.0:
        return "0"

    # Use scientific notation for very small numbers to avoid zeroing them out
    if abs(cleaned) < SCIENTIFIC_NOTATION_THRESHOLD:
        formatted = f"{cleaned:.{precision}e}"
        mantissa, exp = formatted.split("e")
        mantissa = mantissa.rstrip("0").rstrip(".")
        return f"{mantissa}e{exp}"

    # Format with specified precision
    formatted = f"{cleaned:.{precision}f}"
    # Remove trailing zeros and decimal point if not needed
    formatted = formatted.rstrip("0").rstrip(".")
    return formatted if formatted != "-0" else "0"


def normalize_vector(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Normalize a 3D vector to unit length.

    Args:
        x, y, z: Vector components

    Returns:
        Normalized components (x, y, z)
    """
    magnitude = math.sqrt(x**2 + y**2 + z**2)
    if magnitude < EPSILON:
        return (0.0, 0.0, 0.0)
    return (x / magnitude, y / magnitude, z / magnitude)


def rpy_to_rotation_matrix(
    roll: float, pitch: float, yaw: float
) -> tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]:
    """Convert URDF RPY (extrinsic XYZ / intrinsic ZYX) Euler angles to a 3x3 rotation matrix.

    Args:
        roll: Rotation around X-axis in radians.
        pitch: Rotation around Y-axis in radians.
        yaw: Rotation around Z-axis in radians.

    Returns:
        3x3 rotation matrix as a tuple of 3 row tuples.
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def format_vector(x: float, y: float, z: float, precision: int = 6) -> str:
    """Format 3D vector with reasonable precision.

    Converts three float components into a space-separated string suitable
    for URDF attributes like xyz, rpy, size, etc.

    Args:
        x, y, z: Vector components
        precision: Floating point precision

    Returns:
        Space-separated string (e.g., "1.0 2.0 3.0")
    """
    return f"{format_float(x, precision)} {format_float(y, precision)} {format_float(z, precision)}"


def symmetric_matrix_eigenvalues_3x3(
    a: float,
    b: float,
    c: float,
    d: float = 0.0,
    e: float = 0.0,
    f: float = 0.0,
) -> tuple[float, float, float]:
    """Compute the three real eigenvalues of a 3x3 real symmetric matrix analytically.

    Uses Oliver K. Smith's closed-form trigonometric algorithm (1961) for real
    symmetric 3x3 matrices:
        A = [[a, d, e],
             [d, b, f],
             [e, f, c]]

    Args:
        a: A[0, 0] component (e.g. Ixx)
        b: A[1, 1] component (e.g. Iyy)
        c: A[2, 2] component (e.g. Izz)
        d: A[0, 1] / A[1, 0] component (e.g. Ixy)
        e: A[0, 2] / A[2, 0] component (e.g. Ixz)
        f: A[1, 2] / A[2, 1] component (e.g. Iyz)

    Returns:
        Tuple of three eigenvalues (lambda1, lambda2, lambda3) sorted in descending order.
    """
    q = (a + b + c) / 3.0
    p1 = d**2 + e**2 + f**2
    if p1 < 1e-15:
        # Matrix is diagonal
        eigs = sorted([a, b, c], reverse=True)
        return (eigs[0], eigs[1], eigs[2])

    p2 = (a - q) ** 2 + (b - q) ** 2 + (c - q) ** 2 + 2.0 * p1
    p = math.sqrt(p2 / 6.0)

    # Normalized shifted matrix B = (A - q*I)/p
    b00, b11, b22 = (a - q) / p, (b - q) / p, (c - q) / p
    b01, b02, b12 = d / p, e / p, f / p

    det_b = (
        b00 * (b11 * b22 - b12**2) - b01 * (b01 * b22 - b02 * b12) + b02 * (b01 * b12 - b11 * b02)
    )
    r = max(-1.0, min(1.0, det_b / 2.0))
    phi = math.acos(r) / 3.0

    eig1 = q + 2.0 * p * math.cos(phi)
    eig3 = q + 2.0 * p * math.cos(phi + 2.0 * math.pi / 3.0)
    eig2 = 3.0 * q - eig1 - eig3

    eigs = sorted([eig1, eig2, eig3], reverse=True)
    return (eigs[0], eigs[1], eigs[2])


def sylvester_minors_3x3(
    a: float,
    b: float,
    c: float,
    d: float = 0.0,
    e: float = 0.0,
    f: float = 0.0,
) -> tuple[float, float, float]:
    """Compute the leading principal minors (Delta1, Delta2, Delta3) of a 3x3 symmetric matrix.

        A = [[a, d, e],
             [d, b, f],
             [e, f, c]]

    Args:
        a, b, c: Diagonal elements (e.g. Ixx, Iyy, Izz)
        d, e, f: Off-diagonal elements (e.g. Ixy, Ixz, Iyz)

    Returns:
        Tuple of leading principal minors (Delta1, Delta2, Delta3).
    """
    delta1 = a
    delta2 = a * b - d**2
    delta3 = a * (b * c - f**2) - d * (d * c - e * f) + e * (d * f - b * e)
    return (delta1, delta2, delta3)


def is_positive_semi_definite_3x3(
    a: float,
    b: float,
    c: float,
    d: float = 0.0,
    e: float = 0.0,
    f: float = 0.0,
    eps: float = SYLVESTER_TOLERANCE_EPSILON,
) -> bool:
    """Check if a 3x3 symmetric matrix is positive semi-definite using Sylvester's criterion.

    Args:
        a, b, c: Diagonal elements (Ixx, Iyy, Izz)
        d, e, f: Off-diagonal elements (Ixy, Ixz, Iyz)
        eps: Numerical tolerance factor

    Returns:
        True if all leading principal minors are non-negative within tolerance.
    """
    scale = max(abs(a), abs(b), abs(c), abs(d), abs(e), abs(f), 1.0)
    delta1, delta2, delta3 = sylvester_minors_3x3(a, b, c, d, e, f)
    tol1 = eps * scale
    tol2 = eps * (scale**2)
    tol3 = eps * (scale**3)
    return delta1 >= -tol1 and delta2 >= -tol2 and delta3 >= -tol3


def _mat3_mul(a: Matrix3x3, b: Matrix3x3) -> Matrix3x3:
    """Multiply two 3x3 matrices."""
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def _mat3_transpose(m: Matrix3x3) -> Matrix3x3:
    """Return the transpose of a 3x3 matrix."""
    return (
        (m[0][0], m[1][0], m[2][0]),
        (m[0][1], m[1][1], m[2][1]),
        (m[0][2], m[1][2], m[2][2]),
    )


def _axis_rotation_matrix(axis: str, angle: float) -> Matrix3x3:
    """Return the elementary 3x3 rotation matrix around 'x', 'y', or 'z'."""
    c, s = math.cos(angle), math.sin(angle)
    ax = axis.lower()
    if ax == "x":
        return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
    if ax == "y":
        return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
    if ax == "z":
        return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))
    msg = f"Invalid rotation axis '{axis}' (expected 'x', 'y', or 'z')"
    raise ValueError(msg)


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert URDF RPY (extrinsic XYZ / intrinsic ZYX) radians to canonical (w, x, y, z) quaternion."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < EPSILON:
        return (1.0, 0.0, 0.0, 0.0)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm

    # Canonical hemisphere for deterministic serialization (q and -q represent the same rotation)
    for comp in (w, x, y, z):
        if abs(comp) > EPSILON:
            if comp < 0.0:
                w, x, y, z = -w, -x, -y, -z
            break

    return (clean_float(w), clean_float(x), clean_float(y), clean_float(z))


def quaternion_to_rotation_matrix(w: float, x: float, y: float, z: float) -> Matrix3x3:
    """Convert a (w, x, y, z) Hamilton quaternion to a 3x3 rotation matrix."""
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < EPSILON:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    w, x, y, z = w / norm, x / norm, y / norm, z / norm

    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z

    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def rotation_matrix_to_rpy(rot: Matrix3x3) -> tuple[float, float, float]:
    """Convert a 3x3 rotation matrix to URDF RPY (extrinsic XYZ) angles in radians."""
    sin_pitch = max(-1.0, min(1.0, -rot[2][0]))
    pitch = math.asin(sin_pitch)
    cos_pitch = math.cos(pitch)

    if abs(cos_pitch) > 1e-6:
        roll = math.atan2(rot[2][1], rot[2][2])
        yaw = math.atan2(rot[1][0], rot[0][0])
    else:
        # Gimbal lock (pitch = +/- pi/2): set roll = 0 and resolve yaw
        roll = 0.0
        yaw = math.atan2(-rot[0][1], rot[1][1])

    return (clean_float(roll), clean_float(pitch), clean_float(yaw))


def quaternion_to_rpy(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Convert a (w, x, y, z) quaternion to URDF RPY angles in radians."""
    return rotation_matrix_to_rpy(quaternion_to_rotation_matrix(w, x, y, z))


def euler_to_rotation_matrix(a: float, b: float, c: float, seq: str = "xyz") -> Matrix3x3:
    """Convert Euler angles (radians) in MuJoCo eulerseq convention to a 3x3 rotation matrix.

    Lowercase axes ('x', 'y', 'z') denote intrinsic rotations (R = R0 @ R1 @ R2);
    uppercase axes ('X', 'Y', 'Z') denote extrinsic rotations (R = R2 @ R1 @ R0).
    """
    if len(seq) != 3:
        msg = f"Euler sequence must have exactly 3 axes, got '{seq}'"
        raise ValueError(msg)
    r0 = _axis_rotation_matrix(seq[0], a)
    r1 = _axis_rotation_matrix(seq[1], b)
    r2 = _axis_rotation_matrix(seq[2], c)
    if seq.isupper():
        return _mat3_mul(_mat3_mul(r2, r1), r0)
    return _mat3_mul(_mat3_mul(r0, r1), r2)


def axisangle_to_rotation_matrix(ax: float, ay: float, az: float, angle: float) -> Matrix3x3:
    """Convert an axis-angle rotation (angle in radians) to a 3x3 rotation matrix."""
    nx, ny, nz = normalize_vector(ax, ay, az)
    if nx == 0.0 and ny == 0.0 and nz == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    return (
        (t * nx * nx + c, t * nx * ny - s * nz, t * nx * nz + s * ny),
        (t * nx * ny + s * nz, t * ny * ny + c, t * ny * nz - s * nx),
        (t * nx * nz - s * ny, t * ny * nz + s * nx, t * nz * nz + c),
    )


def xyaxes_to_rotation_matrix(
    x1: float, x2: float, x3: float, y1: float, y2: float, y3: float
) -> Matrix3x3:
    """Convert MuJoCo xyaxes (first two columns of rotation matrix) to an orthonormal 3x3 matrix."""
    ux, uy, uz = normalize_vector(x1, x2, x3)
    if ux == 0.0 and uy == 0.0 and uz == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    dot_xy = ux * y1 + uy * y2 + uz * y3
    vx, vy, vz = normalize_vector(y1 - dot_xy * ux, y2 - dot_xy * uy, y3 - dot_xy * uz)
    if vx == 0.0 and vy == 0.0 and vz == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    wx = uy * vz - uz * vy
    wy = uz * vx - ux * vz
    wz = ux * vy - uy * vx
    return ((ux, vx, wx), (uy, vy, wy), (uz, vz, wz))


def zaxis_to_rotation_matrix(zx: float, zy: float, zz: float) -> Matrix3x3:
    """Compute minimal rotation matrix aligning local +Z to the target vector (MuJoCo zaxis)."""
    tx, ty, tz = normalize_vector(zx, zy, zz)
    if tx == 0.0 and ty == 0.0 and tz == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    # Cross product of (0, 0, 1) with (tx, ty, tz) is (-ty, tx, 0)
    if tz > 1.0 - EPSILON:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    if tz < -1.0 + EPSILON:
        # Anti-parallel: 180-degree rotation around +X (matches mju_quatZ2Vec)
        return ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))

    angle = math.acos(max(-1.0, min(1.0, tz)))
    return axisangle_to_rotation_matrix(-ty, tx, 0.0, angle)


def rotate_inertia_tensor(
    ixx: float,
    iyy: float,
    izz: float,
    ixy: float,
    ixz: float,
    iyz: float,
    rot: Matrix3x3,
) -> tuple[float, float, float, float, float, float]:
    """Rotate a 3x3 symmetric inertia tensor I' = R @ I @ R^T into a parent frame.

    Args:
        ixx, iyy, izz, ixy, ixz, iyz: Symmetric inertia tensor entries in local frame.
        rot: 3x3 rotation matrix mapping local frame vectors to target frame.

    Returns:
        Rotated tensor components (ixx, iyy, izz, ixy, ixz, iyz).
    """
    tensor: Matrix3x3 = (
        (ixx, ixy, ixz),
        (ixy, iyy, iyz),
        (ixz, iyz, izz),
    )
    rotated = _mat3_mul(_mat3_mul(rot, tensor), _mat3_transpose(rot))
    return (
        rotated[0][0],
        rotated[1][1],
        rotated[2][2],
        0.5 * (rotated[0][1] + rotated[1][0]),
        0.5 * (rotated[0][2] + rotated[2][0]),
        0.5 * (rotated[1][2] + rotated[2][1]),
    )


def orthonormal_basis_from_normal(
    nx: float, ny: float, nz: float
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Return two orthonormal tangent vectors spanning the plane perpendicular to normal n."""
    ux, uy, uz = normalize_vector(nx, ny, nz)
    if ux == 0.0 and uy == 0.0 and uz == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))

    # Pick reference vector least aligned with normal
    rx, ry, rz = (1.0, 0.0, 0.0) if abs(ux) < 0.9 else (0.0, 1.0, 0.0)
    t1x, t1y, t1z = normalize_vector(
        ry * uz - rz * uy,
        rz * ux - rx * uz,
        rx * uy - ry * ux,
    )
    t2x, t2y, t2z = normalize_vector(
        uy * t1z - uz * t1y,
        uz * t1x - ux * t1z,
        ux * t1y - uy * t1x,
    )
    return ((t1x, t1y, t1z), (t2x, t2y, t2z))
