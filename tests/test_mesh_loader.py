"""Tests for mesh_loader module."""

import numpy as np
import pytest
import trimesh

from scan2sim.core.mesh_loader import MeshLoadError, ScanLoader


def test_load_mesh(tmp_path):
    mesh = trimesh.creation.icosphere(subdivisions=2)
    path = tmp_path / "sphere.ply"
    mesh.export(path)

    loader = ScanLoader(path)
    loaded = loader.load_mesh()
    assert isinstance(loaded, trimesh.Trimesh)
    assert len(loaded.vertices) > 0


def test_load_missing_file():
    with pytest.raises(MeshLoadError):
        ScanLoader("/nonexistent/file.obj")


def test_point_cloud_to_mesh(tmp_path):
    # Create a synthetic point cloud of a sphere
    mesh = trimesh.creation.icosphere(subdivisions=3)
    pcd_path = tmp_path / "sphere_cloud.ply"
    mesh.export(pcd_path)  # trimesh can export PLY with vertices only

    loader = ScanLoader(pcd_path)
    pcd = loader.load_point_cloud()
    mesh_out = ScanLoader.point_cloud_to_mesh(pcd, method="poisson", depth=6)
    assert isinstance(mesh_out, trimesh.Trimesh)
    assert len(mesh_out.faces) > 0
