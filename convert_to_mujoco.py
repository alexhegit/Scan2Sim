#!/usr/bin/env python3
"""Convert a scanned OBJ+texture to MuJoCo MJCF asset."""

import shutil
from pathlib import Path

import numpy as np
import trimesh


def convert_scan_to_mujoco(
    obj_path: Path,
    output_dir: Path,
    target_faces: int = 5000,
    density: float = 800.0,  # kg/m³ for apple
    unit_scale: float = 0.001,  # mm -> m
):
    """Convert scanned OBJ to MuJoCo-ready asset directory.

    Args:
        obj_path: Path to the .obj file (expects .mtl and texture in same dir).
        output_dir: Where to write the MJCF asset.
        target_faces: Target face count for visual mesh decimation.
        density: Material density in kg/m³.
        unit_scale: Scale factor to convert to meters.
    """
    obj_path = Path(obj_path)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = output_dir / "meshes"
    meshes_dir.mkdir(exist_ok=True)

    print(f"[1/6] Loading {obj_path.name} ...")
    mesh = trimesh.load(obj_path, force="mesh")
    print(f"      Vertices: {len(mesh.vertices)}, Faces: {len(mesh.faces)}")

    # ------------------------------------------------------------------
    # 2. Center and scale
    # ------------------------------------------------------------------
    print("[2/6] Centering and scaling to meters ...")
    mesh.vertices -= mesh.centroid  # center at origin
    mesh.apply_scale(unit_scale)    # mm -> m
    print(f"      New extents: {mesh.extents}")

    # ------------------------------------------------------------------
    # 3. Simplify visual mesh
    # ------------------------------------------------------------------
    print(f"[3/6] Simplifying to ~{target_faces} faces ...")
    if len(mesh.faces) > target_faces:
        mesh = mesh.simplify_quadric_decimation(face_count=target_faces)
        print(f"      Now: {len(mesh.vertices)} vertices, {len(mesh.faces)} faces")
    else:
        print("      Face count already below target, skipping.")

    # ------------------------------------------------------------------
    # 4. Generate collision geometry (convex hull)
    # ------------------------------------------------------------------
    print("[4/6] Generating convex hull for collision ...")
    collision_mesh = mesh.convex_hull
    print(f"      Collision: {len(collision_mesh.vertices)} vertices, {len(collision_mesh.faces)} faces")

    # ------------------------------------------------------------------
    # 5. Estimate physics properties
    # ------------------------------------------------------------------
    print("[5/6] Estimating physics properties ...")
    mass = mesh.volume * density
    com = mesh.center_mass
    inertia = mesh.moment_inertia * density
    diag = np.diag(inertia)
    print(f"      Mass: {mass:.4f} kg")
    print(f"      CoM:  {com}")
    print(f"      Inertia diagonal: {diag}")

    # ------------------------------------------------------------------
    # 6. Export meshes and MJCF
    # ------------------------------------------------------------------
    print("[6/6] Exporting MuJoCo asset ...")

    # Export visual mesh as OBJ (keeps UV + material reference)
    visual_path = meshes_dir / "visual.obj"
    mesh.export(visual_path)

    # Copy texture (convert jpg to png for MuJoCo compatibility)
    texture_src = obj_path.parent / "apple_0602_1.jpg"
    texture_dst = meshes_dir / "texture.png"
    if texture_src.exists():
        # Use ImageMagick convert if available
        import subprocess
        result = subprocess.run(
            ["convert", str(texture_src), str(texture_dst)],
            capture_output=True,
        )
        if result.returncode == 0:
            print(f"      Converted texture: {texture_dst.name}")
        else:
            # Fallback: copy as-is (will fail in MuJoCo viewer but keeps reference)
            shutil.copy2(texture_src, meshes_dir / "texture.jpg")
            print(f"      WARNING: Could not convert texture to PNG. MuJoCo may not display it.")

    # Export collision mesh as STL (no UV needed)
    collision_path = meshes_dir / "collision.stl"
    collision_mesh.export(collision_path)

    # Build MJCF XML
    model_name = output_dir.name
    mjcf_path = output_dir / f"{model_name}.xml"
    _build_mjcf(
        mjcf_path=mjcf_path,
        model_name=model_name,
        mass=mass,
        com=com,
        diag_inertia=diag,
    )

    print(f"\n✅ MuJoCo asset ready: {output_dir}/")
    print(f"   MJCF: {mjcf_path.name}")
    return mjcf_path


def _build_mjcf(
    mjcf_path: Path,
    model_name: str,
    mass: float,
    com: np.ndarray,
    diag_inertia: np.ndarray,
):
    """Write the MJCF XML file."""
    xml = f'''<?xml version="1.0" encoding="utf-8"?>
<mujoco model="{model_name}">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>

  <option timestep="0.002" gravity="0 0 -9.81"/>

  <asset>
    <!-- Sky / environment -->
    <texture name="skybox" type="skybox" builtin="gradient" rgb1="0.4 0.6 0.8" rgb2="0.9 0.9 0.95" width="512" height="512"/>
    <!-- Ground texture -->
    <texture name="grid" type="2d" builtin="checker" rgb1="0.9 0.9 0.9" rgb2="0.7 0.7 0.7" width="512" height="512"/>
    <material name="grid_mat" texture="grid" texrepeat="5 5" reflectance="0.1"/>
    <!-- Apple texture -->
    <texture name="apple_tex" type="2d" file="meshes/texture.png"/>
    <material name="apple_mat" texture="apple_tex" specular="0.3" shininess="0.3"/>
    <mesh name="visual_mesh" file="visual.obj"/>
    <mesh name="collision_mesh" file="collision.stl"/>
  </asset>

  <default>
    <geom condim="6" friction="0.8 0.02 0.01" solref="0.004 1"/>
  </default>

  <worldbody>
    <!-- Ground plane -->
    <light name="sun" pos="0 0 5" dir="0 0 -1" diffuse="0.8 0.8 0.8" specular="0.3 0.3 0.3"/>
    <light name="fill" pos="2 2 2" dir="-1 -1 -1" diffuse="0.3 0.3 0.3"/>
    <geom name="floor" type="plane" size="5 5 0.1" material="grid_mat"/>

    <!-- Apple -->
    <body name="{model_name}" pos="0 0 0.5">
      <freejoint/>
      <inertial
        pos="{com[0]:.8f} {com[1]:.8f} {com[2]:.8f}"
        mass="{mass:.6f}"
        diaginertia="{diag_inertia[0]:.8f} {diag_inertia[1]:.8f} {diag_inertia[2]:.8f}"
      />
      <!-- Visual geometry: textured mesh -->
      <geom
        name="visual"
        type="mesh"
        mesh="visual_mesh"
        material="apple_mat"
        contype="0"
        conaffinity="0"
        group="0"
      />
      <!-- Collision geometry: convex hull -->
      <geom
        name="collision"
        type="mesh"
        mesh="collision_mesh"
        group="3"
        rgba="0.8 0.3 0.3 0.3"
      />
    </body>
  </worldbody>
</mujoco>
'''
    mjcf_path.write_text(xml, encoding="utf-8")


if __name__ == "__main__":
    convert_scan_to_mujoco(
        obj_path=Path("assets/apple/apple_0602_1.obj"),
        output_dir=Path("assets/apple/mujoco"),
        target_faces=5000,
        density=800.0,
        unit_scale=0.001,
    )
