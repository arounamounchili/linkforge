"""Tests for mathematical utility functions."""

from __future__ import annotations

import math

from linkforge.core._utils.math_utils import (
    axisangle_to_rotation_matrix,
    clean_float,
    euler_to_rotation_matrix,
    format_float,
    is_positive_semi_definite_3x3,
    normalize_vector,
    orthonormal_basis_from_normal,
    quaternion_to_rotation_matrix,
    quaternion_to_rpy,
    rotate_inertia_tensor,
    rotation_matrix_to_rpy,
    rpy_to_quaternion,
    rpy_to_rotation_matrix,
    sylvester_minors_3x3,
    symmetric_matrix_eigenvalues_3x3,
    xyaxes_to_rotation_matrix,
    zaxis_to_rotation_matrix,
)
from linkforge.core.constants import MIN_REASONABLE_INERTIA


def test_clean_float() -> None:
    """Test cleaning floating point values."""
    assert clean_float(1.0) == 1.0
    assert clean_float(1e-11) == 0.0
    assert clean_float(-1e-11) == 0.0
    assert clean_float(1e-9, epsilon=1e-8) == 0.0


def test_format_float() -> None:
    """Test formatting floating point values."""
    assert format_float(1.1234567) == "1.123457"
    assert format_float(1.0) == "1"
    assert format_float(1.100) == "1.1"
    assert format_float(1e-11) == "0"
    assert format_float(-0.0) == "0"
    assert format_float(MIN_REASONABLE_INERTIA) == "1e-09"
    assert format_float(-MIN_REASONABLE_INERTIA) == "-1e-09"


def test_normalize_vector() -> None:
    """Test normalizing 3D vectors."""
    # Unit vectors
    assert normalize_vector(1, 0, 0) == (1.0, 0.0, 0.0)
    assert normalize_vector(0, 5, 0) == (0.0, 1.0, 0.0)

    # Arbitrary vector
    x, y, z = normalize_vector(1, 1, 1)
    mag = (x**2 + y**2 + z**2) ** 0.5
    assert abs(mag - 1.0) < 1e-10

    # Zero vector
    assert normalize_vector(0, 0, 0) == (0.0, 0.0, 0.0)
    assert normalize_vector(1e-11, 0, 0) == (0.0, 0.0, 0.0)


def test_symmetric_matrix_eigenvalues_3x3() -> None:
    """Test analytical 3x3 symmetric matrix eigenvalue calculation."""
    # Identity matrix
    e1, e2, e3 = symmetric_matrix_eigenvalues_3x3(1.0, 1.0, 1.0, 0.0, 0.0, 0.0)
    assert (abs(e1 - 1.0), abs(e2 - 1.0), abs(e3 - 1.0)) < (1e-9, 1e-9, 1e-9)

    # Distinct diagonal matrix
    e1, e2, e3 = symmetric_matrix_eigenvalues_3x3(5.0, 2.0, 9.0, 0.0, 0.0, 0.0)
    assert (abs(e1 - 9.0), abs(e2 - 5.0), abs(e3 - 2.0)) < (1e-9, 1e-9, 1e-9)

    # Known matrix with off-diagonals: [[2, 1, 0], [1, 2, 0], [0, 0, 3]] -> eigenvalues 3, 3, 1
    e1, e2, e3 = symmetric_matrix_eigenvalues_3x3(2.0, 2.0, 3.0, 1.0, 0.0, 0.0)
    assert abs(e1 - 3.0) < 1e-6
    assert abs(e2 - 3.0) < 1e-6
    assert abs(e3 - 1.0) < 1e-6

    # Unphysical matrix with negative eigenvalue: [[2, 3, 0], [3, 2, 0], [0, 0, 2]] -> eigenvalues 5, 2, -1
    e1, e2, e3 = symmetric_matrix_eigenvalues_3x3(2.0, 2.0, 2.0, 3.0, 0.0, 0.0)
    assert abs(e1 - 5.0) < 1e-6
    assert abs(e2 - 2.0) < 1e-6
    assert abs(e3 - (-1.0)) < 1e-6


def test_sylvester_minors_and_psd() -> None:
    """Test Sylvester's principal minors and positive semi-definiteness checks."""
    # Positive definite matrix: [[2, 0.5, 0.3], [0.5, 2, 0.4], [0.3, 0.4, 2]]
    d1, d2, d3 = sylvester_minors_3x3(2.0, 2.0, 2.0, 0.5, 0.3, 0.4)
    assert d1 > 0
    assert d2 > 0
    assert d3 > 0
    assert is_positive_semi_definite_3x3(2.0, 2.0, 2.0, 0.5, 0.3, 0.4)

    # Non-positive definite matrix: [[2, 3, 0], [3, 2, 0], [0, 0, 2]] -> D2 = 4 - 9 = -5
    d1, d2, d3 = sylvester_minors_3x3(2.0, 2.0, 2.0, 3.0, 0.0, 0.0)
    assert d1 == 2.0
    assert d2 == -5.0
    assert not is_positive_semi_definite_3x3(2.0, 2.0, 2.0, 3.0, 0.0, 0.0)


def _assert_mat_close(
    a: tuple[tuple[float, float, float], ...],
    b: tuple[tuple[float, float, float], ...],
    tol: float = 1e-6,
) -> None:
    for r in range(3):
        for c in range(3):
            assert abs(a[r][c] - b[r][c]) < tol


def test_rpy_quaternion_and_matrix_roundtrip() -> None:
    """Test RPY <-> quaternion <-> rotation matrix conversions including gimbal lock."""
    cases = [
        (0.0, 0.0, 0.0),
        (0.3, -0.5, 1.1),
        (-1.2, 0.7, -2.3),
        (math.pi / 2, 0.0, 0.0),
        (0.0, math.pi / 2, 0.4),  # positive gimbal lock
        (0.0, -math.pi / 2, -0.7),  # negative gimbal lock
    ]
    for r, p, y in cases:
        mat = rpy_to_rotation_matrix(r, p, y)
        quat = rpy_to_quaternion(r, p, y)
        # Unit norm quaternion with non-negative w
        norm = math.sqrt(sum(q * q for q in quat))
        assert abs(norm - 1.0) < 1e-9
        assert quat[0] >= 0.0

        mat_from_q = quaternion_to_rotation_matrix(*quat)
        _assert_mat_close(mat, mat_from_q)

        rr, pp, yy = rotation_matrix_to_rpy(mat)
        _assert_mat_close(mat, rpy_to_rotation_matrix(rr, pp, yy))

        qr, qp, qy = quaternion_to_rpy(*quat)
        _assert_mat_close(mat, rpy_to_rotation_matrix(qr, qp, qy))

    # Zero quaternion falls back safely to identity
    _assert_mat_close(
        quaternion_to_rotation_matrix(0.0, 0.0, 0.0, 0.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )


def test_euler_axisangle_xyaxes_zaxis_rotations() -> None:
    """Test all MuJoCo orientation helpers against analytical matrices."""
    # Extrinsic XYZ matches URDF RPY; intrinsic xyz is reverse order
    r, p, y = 0.25, -0.4, 0.9
    _assert_mat_close(
        euler_to_rotation_matrix(r, p, y, "XYZ"),
        rpy_to_rotation_matrix(r, p, y),
    )
    _assert_mat_close(
        euler_to_rotation_matrix(y, p, r, "zyx"),
        rpy_to_rotation_matrix(r, p, y),
    )
    # Invalid sequence length raises ValueError
    import pytest

    with pytest.raises(ValueError):
        euler_to_rotation_matrix(0.0, 0.0, 0.0, "xy")
    with pytest.raises(ValueError):
        euler_to_rotation_matrix(0.0, 0.0, 0.0, "xya")

    # Axis-angle 90 deg around Z
    rot_z90 = axisangle_to_rotation_matrix(0.0, 0.0, 1.0, math.pi / 2)
    _assert_mat_close(rot_z90, rpy_to_rotation_matrix(0.0, 0.0, math.pi / 2))
    # Zero axis falls back to identity
    _assert_mat_close(
        axisangle_to_rotation_matrix(0.0, 0.0, 0.0, 1.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )

    # xyaxes with non-unit / slightly non-orthogonal vectors gets orthonormalized
    rot_xy = xyaxes_to_rotation_matrix(0.0, 2.0, 0.0, -3.0, 0.5, 0.0)
    _assert_mat_close(rot_xy, rpy_to_rotation_matrix(0.0, 0.0, math.pi / 2))
    # Degenerate xyaxes
    _assert_mat_close(
        xyaxes_to_rotation_matrix(0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )
    _assert_mat_close(
        xyaxes_to_rotation_matrix(1.0, 0.0, 0.0, 2.0, 0.0, 0.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )

    # zaxis: identity, +X, anti-parallel -Z, zero vector
    _assert_mat_close(
        zaxis_to_rotation_matrix(0.0, 0.0, 1.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )
    _assert_mat_close(
        zaxis_to_rotation_matrix(0.0, 0.0, 0.0),
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    )
    rot_x = zaxis_to_rotation_matrix(1.0, 0.0, 0.0)
    assert abs(rot_x[0][2] - 1.0) < 1e-6 and abs(rot_x[2][2]) < 1e-6
    rot_neg_z = zaxis_to_rotation_matrix(0.0, 0.0, -1.0)
    assert abs(rot_neg_z[2][2] - (-1.0)) < 1e-6


def test_rotate_inertia_tensor_invariants() -> None:
    """Test R @ I @ R^T preserves eigenvalues, trace, and matches analytical swap."""
    # 90 deg rotation around Z swaps ixx and iyy (arg order: ixx, iyy, izz, ixy, ixz, iyz)
    rot_z90 = rpy_to_rotation_matrix(0.0, 0.0, math.pi / 2)
    ixx, iyy, izz, ixy, ixz, iyz = rotate_inertia_tensor(1.0, 2.0, 3.0, 0.0, 0.0, 0.0, rot_z90)
    assert abs(ixx - 2.0) < 1e-9
    assert abs(iyy - 1.0) < 1e-9
    assert abs(izz - 3.0) < 1e-9
    assert abs(ixy) < 1e-9 and abs(ixz) < 1e-9 and abs(iyz) < 1e-9

    # Arbitrary rotation preserves trace and eigenvalues
    rot = rpy_to_rotation_matrix(0.4, -0.7, 1.2)
    orig = (2.5, 3.1, 4.0, 0.3, -0.2, 0.4)
    rotated = rotate_inertia_tensor(*orig, rot)
    assert abs((rotated[0] + rotated[1] + rotated[2]) - (orig[0] + orig[1] + orig[2])) < 1e-9
    e_orig = symmetric_matrix_eigenvalues_3x3(*orig)
    e_rot = symmetric_matrix_eigenvalues_3x3(*rotated)
    for a, b in zip(e_orig, e_rot, strict=True):
        assert abs(a - b) < 1e-6


def test_orthonormal_basis_from_normal() -> None:
    """Test orthonormal plane basis construction for general and Z-aligned normals."""
    for normal in ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 2.0, 3.0)):
        t1, t2 = orthonormal_basis_from_normal(*normal)
        nx, ny, nz = normalize_vector(*normal)
        # Unit lengths and mutual orthogonality
        assert abs(sum(c * c for c in t1) - 1.0) < 1e-9
        assert abs(sum(c * c for c in t2) - 1.0) < 1e-9
        assert abs(t1[0] * nx + t1[1] * ny + t1[2] * nz) < 1e-9
        assert abs(t2[0] * nx + t2[1] * ny + t2[2] * nz) < 1e-9
        assert abs(t1[0] * t2[0] + t1[1] * t2[1] + t1[2] * t2[2]) < 1e-9

    # Zero normal falls back to X, Y axes
    assert orthonormal_basis_from_normal(0.0, 0.0, 0.0) == ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
