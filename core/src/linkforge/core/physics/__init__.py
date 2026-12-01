"""Physics and inertial property calculations.

This sub-package implements the mathematical engines for calculating
mass, center of mass, and inertia tensors. It supports both standard
geometric primitives and complex mesh data, ensuring physically accurate
robot simulations.
"""

from .inertia import (
    InertialPart,
    calculate_box_inertia,
    calculate_cylinder_inertia,
    calculate_geometry_mass_properties,
    calculate_inertia,
    calculate_mesh_inertia_approximation,
    calculate_mesh_inertia_from_triangles,
    calculate_mesh_mass_properties_from_triangles,
    calculate_sphere_inertia,
    combine_inertias,
)
from .mesh_validation import validate_mesh_topology

__all__ = [
    # Inertia
    "InertialPart",
    "calculate_inertia",
    "calculate_box_inertia",
    "calculate_cylinder_inertia",
    "calculate_geometry_mass_properties",
    "calculate_sphere_inertia",
    "calculate_mesh_inertia_approximation",
    "calculate_mesh_inertia_from_triangles",
    "calculate_mesh_mass_properties_from_triangles",
    "combine_inertias",
    # Validation
    "validate_mesh_topology",
]
