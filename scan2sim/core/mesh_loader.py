"""Load and validate 3D scan data from various formats."""

from pathlib import Path
from typing import Union

import numpy as np
import open3d as o3d
import trimesh


class MeshLoadError(Exception):
    """Raised when mesh/scan loading fails."""


class ScanLoader:
    """Load point clouds and meshes from common 3D scan formats."""

    SUPPORTED_MESH = {".obj", ".stl", ".ply", ".glb", ".gltf"}
    SUPPORTED_CLOUD = {".ply", ".pcd", ".xyz", ".pts"}

    def __init__(self, path: Union[str, Path]):
        self.path = Path(path)
        if not self.path.exists():
            raise MeshLoadError(f"File not found: {self.path}")
        self.suffix = self.path.suffix.lower()

    def is_point_cloud(self) -> bool:
        """Return True if the file is a point cloud format."""
        return self.suffix in self.SUPPORTED_CLOUD and self.suffix not in {".obj", ".stl", ".glb", ".gltf"}

    def is_mesh(self) -> bool:
        """Return True if the file is a mesh format."""
        return self.suffix in self.SUPPORTED_MESH

    def load(self) -> Union[trimesh.Trimesh, o3d.geometry.PointCloud]:
        """Auto-detect and load the file."""
        if self.is_mesh():
            return self.load_mesh()
        if self.is_point_cloud():
            return self.load_point_cloud()
        raise MeshLoadError(f"Unsupported file format: {self.suffix}")

    def load_mesh(self) -> trimesh.Trimesh:
        """Load a mesh file using trimesh."""
        try:
            mesh = trimesh.load(self.path, force="mesh")
            if not isinstance(mesh, trimesh.Trimesh):
                raise MeshLoadError("Loaded geometry is not a triangle mesh.")
            return mesh
        except Exception as exc:
            raise MeshLoadError(f"Failed to load mesh: {exc}") from exc

    def load_point_cloud(self) -> o3d.geometry.PointCloud:
        """Load a point cloud file using Open3D."""
        try:
            pcd = o3d.io.read_point_cloud(str(self.path))
            if len(pcd.points) == 0:
                raise MeshLoadError("Point cloud is empty.")
            return pcd
        except Exception as exc:
            raise MeshLoadError(f"Failed to load point cloud: {exc}") from exc

    @staticmethod
    def point_cloud_to_mesh(
        pcd: o3d.geometry.PointCloud,
        method: str = "poisson",
        depth: int = 9,
    ) -> trimesh.Trimesh:
        """Convert a point cloud to a watertight mesh.

        Args:
            pcd: Input point cloud (should have normals).
            method: "poisson" or "alpha_shape".
            depth: Poisson reconstruction depth (higher = more detail).

        Returns:
            A trimesh.Trimesh object.
        """
        # Estimate normals if missing
        pcd.estimate_normals()
        pcd.orient_normals_consistent_tangent_plane(100)

        if method == "poisson":
            mesh_o3d, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
                pcd, depth=depth
            )
            # Filter low-density vertices (noisy reconstructions)
            densities = np.asarray(densities)
            vertices_to_remove = densities < np.quantile(densities, 0.05)
            mesh_o3d.remove_vertices_by_mask(vertices_to_remove)
        elif method == "alpha_shape":
            mesh_o3d = o3d.geometry.TriangleMesh.create_from_point_cloud_alpha_shape(
                pcd, alpha=0.03
            )
        else:
            raise ValueError(f"Unknown reconstruction method: {method}")

        # Convert to trimesh
        vertices = np.asarray(mesh_o3d.vertices)
        faces = np.asarray(mesh_o3d.triangles)
        if len(faces) == 0:
            raise MeshLoadError("Mesh reconstruction produced no faces.")
        return trimesh.Trimesh(vertices=vertices, faces=faces)
