"""Process and simplify meshes for simulation use."""

from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import trimesh


class MeshProcessor:
    """Prepare a mesh for MuJoCo simulation.

    Steps typically include:
      1. Center and scale to metric units (meters).
      2. Simplify / decimate to reduce face count.
      3. Generate convex decomposition for collision geometry.
    """

    def __init__(self, mesh: trimesh.Trimesh):
        self.mesh = mesh.copy()
        self.collision_meshes: List[trimesh.Trimesh] = []

    # ------------------------------------------------------------------ #
    # Basic cleanup
    # ------------------------------------------------------------------ #

    def center(self) -> "MeshProcessor":
        """Move mesh centroid to origin."""
        self.mesh.vertices -= self.mesh.centroid
        return self

    def scale_to_unit(self) -> "MeshProcessor":
        """Scale mesh so its longest bounding-box edge is 1.0."""
        extents = self.mesh.bounding_box.extents
        scale = 1.0 / max(extents)
        self.mesh.apply_scale(scale)
        return self

    def scale(self, factor: float) -> "MeshProcessor":
        """Apply a uniform scale factor."""
        self.mesh.apply_scale(factor)
        return self

    def merge_duplicate_vertices(self) -> "MeshProcessor":
        """Remove duplicate vertices and re-index faces."""
        self.mesh.merge_vertices()
        return self

    def remove_degenerate_faces(self) -> "MeshProcessor":
        """Remove zero-area faces."""
        self.mesh.remove_degenerate_faces()
        return self

    def fix_winding(self) -> "MeshProcessor":
        """Attempt to fix face winding for consistent normals."""
        self.mesh.fix_normals()
        return self

    # ------------------------------------------------------------------ #
    # Simplification
    # ------------------------------------------------------------------ #

    def simplify(self, target_faces: int = 2000) -> "MeshProcessor":
        """Decimate mesh to a target face count using quadratic decimation.

        Falls back gracefully if open3d is unavailable.
        """
        try:
            import open3d as o3d

            mesh_o3d = o3d.geometry.TriangleMesh(
                vertices=o3d.utility.Vector3dVector(self.mesh.vertices),
                triangles=o3d.utility.Vector3iVector(self.mesh.faces),
            )
            mesh_o3d = mesh_o3d.simplify_quadric_decimation(target_faces)
            self.mesh = trimesh.Trimesh(
                vertices=np.asarray(mesh_o3d.vertices),
                faces=np.asarray(mesh_o3d.triangles),
            )
        except Exception:
            # Fallback: trimesh has a primitive simplify option
            self.mesh = self.mesh.simplify_quadric_decimation(face_count=target_faces)
        return self

    # ------------------------------------------------------------------ #
    # Convex decomposition (collision geometry)
    # ------------------------------------------------------------------ #

    def convex_decomposition(
        self,
        max_convex_hulls: int = 4,
        resolution: int = 100_000,
    ) -> "MeshProcessor":
        """Decompose non-convex mesh into convex pieces for accurate collision.

        Uses V-HACD via the ``vhacdx`` package if available, otherwise falls
        back to a single convex hull.
        """
        try:
            import vhacdx

            # vhacdx works with a list of (vertices, indices) tuples
            mesh_in = vhacdx.Mesh(
                self.mesh.vertices.tolist(), self.mesh.faces.tolist()
            )
            params = vhacdx.Parameters()
            params.maxConvexHulls = max_convex_hulls
            params.resolution = resolution
            result = vhacdx.convex_decomposition(mesh_in, params)

            self.collision_meshes = [
                trimesh.Trimesh(vertices=np.array(r.vertices), faces=np.array(r.indices))
                for r in result
            ]
        except Exception:
            # Fallback: single convex hull
            self.collision_meshes = [self._convex_hull()]
        return self

    def _convex_hull(self) -> trimesh.Trimesh:
        """Return the convex hull of the current mesh."""
        return self.mesh.convex_hull

    # ------------------------------------------------------------------ #
    # Export
    # ------------------------------------------------------------------ #

    def export_visual(
        self, out_dir: Path, name: str = "visual"
    ) -> Path:
        """Save the visual mesh as STL."""
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"{name}.stl"
        self.mesh.export(path)
        return path

    def export_collision(
        self, out_dir: Path, name: str = "collision"
    ) -> List[Path]:
        """Save collision convex pieces as STL files."""
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        if not self.collision_meshes:
            self.convex_decomposition()
        paths = []
        for i, cm in enumerate(self.collision_meshes):
            path = out_dir / f"{name}_{i:02d}.stl"
            cm.export(path)
            paths.append(path)
        return paths
