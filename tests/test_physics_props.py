"""Tests for physics property estimation."""

import numpy as np
import trimesh

from scan2sim.core.physics_props import PhysicsEstimator


def test_estimate_solid_sphere():
    mesh = trimesh.creation.icosphere(subdivisions=3, radius=0.05)
    estimator = PhysicsEstimator(mesh, density=1000.0)
    props = estimator.estimate()

    # Volume of sphere = 4/3 * pi * r^3
    expected_mass = (4 / 3) * np.pi * (0.05**3) * 1000.0
    assert np.isclose(props.mass, expected_mass, rtol=0.05)
    assert props.center_of_mass.shape == (3,)
    assert props.inertia.shape == (3, 3)


def test_material_hint_lookup():
    mesh = trimesh.creation.box(extents=[0.1, 0.1, 0.1])
    estimator = PhysicsEstimator(mesh, material_hint="apple")
    assert estimator.density == 800.0


def test_point_cloud_estimate():
    points = np.random.randn(1000, 3) * 0.05
    props = PhysicsEstimator.from_point_cloud(points, density=1000.0, voxel_size=0.01)
    assert props.mass > 0
    assert props.center_of_mass.shape == (3,)
