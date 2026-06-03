"""Tests for MJCF builder."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

from scan2sim.core.mjcf_builder import MJCFBuilder
from scan2sim.core.physics_props import PhysicsProperties


def test_build_mjcf(tmp_path):
    mesh = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    visual_path = tmp_path / "visual.stl"
    col_path = tmp_path / "collision_00.stl"
    mesh.export(visual_path)
    mesh.export(col_path)

    physics = PhysicsProperties(
        mass=0.5,
        center_of_mass=np.array([0.0, 0.0, 0.0]),
        inertia=np.eye(3) * 0.01,
        density=1000.0,
    )

    builder = MJCFBuilder("test_box")
    builder.add_mesh_assets([visual_path], [col_path])
    builder.set_physics(physics)

    tree = builder.build()
    root = tree.getroot()
    assert root.tag == "mujoco"
    assert root.get("model") == "test_box"

    # Check that body exists
    bodies = root.findall(".//body")
    assert any(b.get("name") == "test_box" for b in bodies)


def test_save_mjcf(tmp_path):
    mesh = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    visual_path = tmp_path / "visual.stl"
    col_path = tmp_path / "collision_00.stl"
    mesh.export(visual_path)
    mesh.export(col_path)

    physics = PhysicsProperties(
        mass=0.5,
        center_of_mass=np.array([0.0, 0.0, 0.0]),
        inertia=np.eye(3) * 0.01,
        density=1000.0,
    )

    builder = MJCFBuilder("test_box")
    builder.add_mesh_assets([visual_path], [col_path])
    builder.set_physics(physics)

    out = tmp_path / "model.xml"
    builder.build_and_save(out)
    assert out.exists()

    tree = ET.parse(out)
    assert tree.getroot().tag == "mujoco"
