"""Estimate physical properties (mass, inertia, CoM) for scanned objects."""

from dataclasses import dataclass
from typing import Optional

import numpy as np
import trimesh


@dataclass
class PhysicsProperties:
    """Physical properties required by MuJoCo."""

    mass: float          # kg
    center_of_mass: np.ndarray  # shape (3,)
    inertia: np.ndarray  # shape (3, 3) — inertia matrix at CoM
    density: float       # kg/m³ (assumed uniform)

    def inertia_diag(self) -> np.ndarray:
        """Return the principal moments of inertia (diagonal of inertia matrix)."""
        return np.diag(self.inertia)


class PhysicsEstimator:
    """Estimate physics properties from a mesh.

    If the object is hollow (e.g., scanned fruit skin), the estimator can
    optionally compute a shell-based inertia instead of solid volume.
    """

    # Typical densities (kg/m³) for common materials
    DEFAULT_DENSITY = 1000.0  # water / generic solid
    DENSITY_TABLE = {
        "apple": 800.0,
        "banana": 950.0,
        "orange": 900.0,
        "plastic": 1200.0,
        "wood": 700.0,
        "metal": 2700.0,
        "ceramic": 2300.0,
    }

    def __init__(
        self,
        mesh: trimesh.Trimesh,
        density: Optional[float] = None,
        material_hint: Optional[str] = None,
    ):
        self.mesh = mesh
        self.density = density or self._lookup_density(material_hint)

    def _lookup_density(self, hint: Optional[str]) -> float:
        if hint is None:
            return self.DEFAULT_DENSITY
        return self.DENSITY_TABLE.get(hint.lower(), self.DEFAULT_DENSITY)

    def estimate(self, shell_thickness: Optional[float] = None) -> PhysicsProperties:
        """Estimate mass and inertia.

        Args:
            shell_thickness: If provided, treat the mesh as a thin shell of
                this thickness (meters) instead of a solid volume. Useful for
                hollow objects.
        """
        if shell_thickness is not None and shell_thickness > 0:
            mass = self._shell_mass(shell_thickness)
            inertia = self._shell_inertia(shell_thickness)
        else:
            mass = self.mesh.volume * self.density
            inertia = self.mesh.moment_inertia * self.density

        com = self.mesh.center_mass
        return PhysicsProperties(
            mass=mass,
            center_of_mass=com,
            inertia=inertia,
            density=self.density,
        )

    def _shell_mass(self, thickness: float) -> float:
        """Approximate mass of a thin shell."""
        surface_area = self.mesh.area
        return surface_area * thickness * self.density

    def _shell_inertia(self, thickness: float) -> np.ndarray:
        """Approximate inertia of a thin shell using surface moment."""
        # Trimesh doesn't have a direct shell inertia; we approximate by
        # scaling the solid inertia by (shell_mass / solid_mass)
        solid_mass = self.mesh.volume * self.density
        shell_mass = self._shell_mass(thickness)
        return self.mesh.moment_inertia * self.density * (shell_mass / solid_mass)

    @staticmethod
    def from_point_cloud(
        points: np.ndarray,
        density: float = DEFAULT_DENSITY,
        voxel_size: float = 0.005,
    ) -> PhysicsProperties:
        """Crude physics estimate from a point cloud (voxelization).

        Not as accurate as mesh-based estimation, but works when only
        point-cloud data is available.
        """
        # Simple voxel-grid occupancy
        min_bound = points.min(axis=0)
        max_bound = points.max(axis=0)
        grid_shape = np.ceil((max_bound - min_bound) / voxel_size).astype(int)
        grid = np.zeros(grid_shape, dtype=bool)
        indices = np.floor((points - min_bound) / voxel_size).astype(int)
        indices = np.clip(indices, 0, grid_shape - 1)
        grid[tuple(indices.T)] = True

        volume = grid.sum() * (voxel_size**3)
        mass = volume * density

        # Approximate CoM from voxel centers
        voxel_centers = np.argwhere(grid) * voxel_size + min_bound + voxel_size / 2
        com = voxel_centers.mean(axis=0)

        # Approximate inertia: treat each voxel as a point mass
        rel = voxel_centers - com
        ixx = (rel[:, 1] ** 2 + rel[:, 2] ** 2).sum()
        iyy = (rel[:, 0] ** 2 + rel[:, 2] ** 2).sum()
        izz = (rel[:, 0] ** 2 + rel[:, 1] ** 2).sum()
        ixy = -(rel[:, 0] * rel[:, 1]).sum()
        ixz = -(rel[:, 0] * rel[:, 2]).sum()
        iyz = -(rel[:, 1] * rel[:, 2]).sum()
        inertia = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        inertia *= density * (voxel_size**3)

        return PhysicsProperties(
            mass=mass,
            center_of_mass=com,
            inertia=inertia,
            density=density,
        )
