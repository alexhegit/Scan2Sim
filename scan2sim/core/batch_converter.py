"""Batch convert multiple scanned objects to MuJoCo assets."""

import shutil
import subprocess
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import trimesh


# Default density table (kg/m³) for common objects
# Users can override these via config
DEFAULT_DENSITIES = {
    "apple": 800.0,
    "orange": 900.0,
    "lemon": 950.0,
    "banana": 950.0,
    "galic": 600.0,
    "garlic": 600.0,
    "ginger": 1050.0,
    "teacup": 2300.0,  # ceramic
    "cup": 2300.0,
    "bowl": 2300.0,
    "plastic": 1200.0,
    "wood": 700.0,
    "metal": 2700.0,
}

# Default material color tints (rgba) to enhance scan textures
DEFAULT_COLORS = {
    "apple": [1.0, 0.7, 0.6, 1.0],
    "orange": [1.0, 0.6, 0.2, 1.0],
    "lemon": [1.0, 0.9, 0.3, 1.0],
    "banana": [1.0, 0.9, 0.4, 1.0],
    "galic": [1.0, 0.95, 0.9, 1.0],
    "garlic": [1.0, 0.95, 0.9, 1.0],
    "ginger": [1.0, 0.8, 0.5, 1.0],
    "teacup": [1.0, 1.0, 1.0, 1.0],
    "cup": [1.0, 1.0, 1.0, 1.0],
    "bowl": [1.0, 1.0, 1.0, 1.0],
}


def find_obj_files(source_dir: Path) -> List[Path]:
    """Find all .obj files in a directory (non-recursive)."""
    return sorted(source_dir.glob("*.obj"))


def find_texture_file(obj_path: Path) -> Optional[Path]:
    """Find the texture image associated with an OBJ file.

    Looks for .jpg or .png with the same base name.
    """
    base = obj_path.stem
    for ext in [".jpg", ".jpeg", ".png"]:
        tex = obj_path.with_suffix(ext)
        if tex.exists():
            return tex
    # Try pattern matching: base_name_*.jpg
    for candidate in obj_path.parent.glob(f"{base}*.jpg"):
        return candidate
    for candidate in obj_path.parent.glob(f"{base}*.png"):
        return candidate
    return None


def guess_object_name(obj_path: Path) -> str:
    """Guess object category from file or parent folder name."""
    # Try parent folder name first
    parent = obj_path.parent.name.lower()
    if parent:
        return parent
    # Fallback to file stem
    return obj_path.stem.split("_")[0].lower()


def get_density(object_name: str, override: Optional[float] = None) -> float:
    """Get density for an object, with optional override."""
    if override is not None:
        return override
    return DEFAULT_DENSITIES.get(object_name, 1000.0)


def get_color_tint(object_name: str, override: Optional[List[float]] = None) -> List[float]:
    """Get material color tint for an object, with optional override."""
    if override is not None:
        return override
    return DEFAULT_COLORS.get(object_name, [1.0, 1.0, 1.0, 1.0])


def convert_object(
    obj_path: Path,
    output_dir: Optional[Path] = None,
    density: Optional[float] = None,
    color_tint: Optional[List[float]] = None,
    unit_scale: float = 0.001,
    target_faces: Optional[int] = None,
    verbose: bool = True,
) -> Path:
    """Convert a single scanned OBJ to MuJoCo asset.

    Args:
        obj_path: Path to the .obj file.
        output_dir: Where to write output. Defaults to ./mjcf/{object_name}/.
        density: Material density in kg/m³. Auto-detected if None.
        color_tint: RGBA tint for material. Auto-detected if None.
        unit_scale: Scale factor for unit conversion (default 0.001 for mm→m).
        target_faces: Target face count for decimation. None = keep original.
        verbose: Print progress.

    Returns:
        Path to the generated MJCF file.
    """
    obj_path = Path(obj_path)
    if not obj_path.exists():
        raise FileNotFoundError(f"OBJ file not found: {obj_path}")

    object_name = guess_object_name(obj_path)
    if output_dir is None:
        output_dir = Path("mjcf") / object_name
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = output_dir / "meshes"
    meshes_dir.mkdir(exist_ok=True)

    density = get_density(object_name, density)
    color_tint = get_color_tint(object_name, color_tint)

    if verbose:
        print(f"\n[{'='*50}]")
        print(f"Converting: {obj_path.name}")
        print(f"  Object type: {object_name}")
        print(f"  Output: {output_dir}")
        print(f"  Density: {density} kg/m³")
        print(f"  Color tint: {color_tint}")

    # 1. Load mesh
    if verbose:
        print(f"\n[1/6] Loading mesh ...")
    mesh = trimesh.load(obj_path, force="mesh")
    if verbose:
        print(f"      Vertices: {len(mesh.vertices)}, Faces: {len(mesh.faces)}")

    # 2. Center and scale
    if verbose:
        print(f"[2/6] Centering and scaling (×{unit_scale}) ...")
    mesh.vertices -= mesh.centroid
    mesh.apply_scale(unit_scale)
    if verbose:
        print(f"      Extents: {mesh.extents}")

    # 3. Optional decimation
    if target_faces is not None and len(mesh.faces) > target_faces:
        if verbose:
            print(f"[3/6] Simplifying to ~{target_faces} faces ...")
        mesh = mesh.simplify_quadric_decimation(face_count=target_faces)
        if verbose:
            print(f"      Now: {len(mesh.vertices)} vertices, {len(mesh.faces)} faces")
    else:
        if verbose:
            print(f"[3/6] Skipping simplification (faces: {len(mesh.faces)})")

    # 4. Collision geometry (convex hull)
    if verbose:
        print(f"[4/6] Generating convex hull ...")
    collision_mesh = mesh.convex_hull
    
    # MuJoCo has a 200000 face limit for STL meshes
    MAX_FACES = 180000  # Leave some margin
    if len(collision_mesh.faces) > MAX_FACES:
        if verbose:
            print(f"      Collision too complex ({len(collision_mesh.faces)} faces), simplifying ...")
        collision_mesh = collision_mesh.simplify_quadric_decimation(face_count=MAX_FACES)
    
    if verbose:
        print(f"      Collision: {len(collision_mesh.vertices)} vertices, {len(collision_mesh.faces)} faces")

    # 5. Physics estimation
    if verbose:
        print(f"[5/6] Estimating physics ...")
    mass = mesh.volume * density
    com = mesh.center_mass
    inertia = mesh.moment_inertia * density
    diag = np.diag(inertia)
    if verbose:
        print(f"      Mass: {mass:.4f} kg")
        print(f"      CoM:  {com}")

    # 6. Export
    if verbose:
        print(f"[6/6] Exporting ...")

    # Visual mesh
    visual_path = meshes_dir / "visual.obj"
    mesh.export(visual_path)

    # Texture
    tex_src = find_texture_file(obj_path)
    tex_dst = meshes_dir / "texture.png"
    if tex_src is not None:
        if tex_src.suffix.lower() in [".jpg", ".jpeg"]:
            # Convert jpg to png
            result = subprocess.run(
                ["convert", str(tex_src), str(tex_dst)],
                capture_output=True,
            )
            if result.returncode != 0:
                shutil.copy2(tex_src, meshes_dir / "texture.jpg")
        else:
            shutil.copy2(tex_src, tex_dst)
        if verbose:
            print(f"      Texture: {tex_src.name} → texture.png")
    else:
        if verbose:
            print(f"      WARNING: No texture found")

    # Collision mesh
    collision_path = meshes_dir / "collision.stl"
    collision_mesh.export(collision_path)

    # MJCF
    mjcf_path = output_dir / f"{object_name}.xml"
    _build_mjcf(
        mjcf_path=mjcf_path,
        model_name=object_name,
        mass=mass,
        com=com,
        diag_inertia=diag,
        color_tint=color_tint,
    )

    if verbose:
        print(f"\n✅ Done: {mjcf_path}")

    return mjcf_path


def batch_convert(
    source_dir: Path,
    output_dir: Optional[Path] = None,
    density_overrides: Optional[Dict[str, float]] = None,
    color_overrides: Optional[Dict[str, List[float]]] = None,
    unit_scale: float = 0.001,
    target_faces: Optional[int] = None,
    verbose: bool = True,
) -> Dict[str, Path]:
    """Batch convert all OBJ files in subdirectories.

    Args:
        source_dir: Root directory containing object subfolders.
        output_dir: Root directory for generated assets. Defaults to ./mjcf.
        density_overrides: Dict of {object_name: density} overrides.
        color_overrides: Dict of {object_name: [r,g,b,a]} overrides.
        unit_scale: Unit conversion factor.
        target_faces: Target face count for simplification.
        verbose: Print progress.

    Returns:
        Tuple of (results dict, errors list)
        results: mapping object names to generated MJCF paths
        errors: list of (name, error_message) tuples
    """
    source_dir = Path(source_dir)
    output_dir = Path(output_dir) if output_dir else Path("mjcf")
    density_overrides = density_overrides or {}
    color_overrides = color_overrides or {}

    results = {}
    errors = []

    # Find all subdirectories containing .obj files
    obj_files = []
    for subdir in sorted(source_dir.iterdir()):
        if subdir.is_dir():
            objs = find_obj_files(subdir)
            if objs:
                obj_files.extend(objs)

    if not obj_files:
        if verbose:
            print(f"No .obj files found in {source_dir}")
        return results, errors

    if verbose:
        print(f"Found {len(obj_files)} objects to convert\n")

    for idx, obj_path in enumerate(obj_files, 1):
        obj_name = guess_object_name(obj_path)
        obj_output = output_dir / obj_name
        
        if verbose:
            print(f"[{idx}/{len(obj_files)}] Converting {obj_name} ...")
        
        try:
            mjcf = convert_object(
                obj_path=obj_path,
                output_dir=obj_output,
                density=density_overrides.get(obj_name),
                color_tint=color_overrides.get(obj_name),
                unit_scale=unit_scale,
                target_faces=target_faces,
                verbose=verbose,
            )
            results[obj_name] = mjcf
        except Exception as e:
            error_msg = str(e)
            errors.append((obj_name, error_msg))
            if verbose:
                print(f"  ❌ FAILED: {error_msg}")

    if verbose:
        print(f"\n{'='*50}")
        print(f"Batch complete: {len(results)}/{len(obj_files)} succeeded")
        if errors:
            print(f"Failed: {len(errors)}")

    return results, errors


def _build_mjcf(
    mjcf_path: Path,
    model_name: str,
    mass: float,
    com: np.ndarray,
    diag_inertia: np.ndarray,
    color_tint: List[float],
):
    """Write the MJCF XML file."""
    rgba_str = f"{color_tint[0]} {color_tint[1]} {color_tint[2]} {color_tint[3]}"
    xml = f'''<?xml version="1.0" encoding="utf-8"?>
<mujoco model="{model_name}">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>

  <option timestep="0.002" gravity="0 0 -9.81"/>

  <asset>
    <texture name="skybox" type="skybox" builtin="gradient" rgb1="0.4 0.6 0.8" rgb2="0.9 0.9 0.95" width="512" height="512"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.9 0.9 0.9" rgb2="0.7 0.7 0.7" width="512" height="512"/>
    <material name="grid_mat" texture="grid" texrepeat="5 5" reflectance="0.1"/>
    <texture name="obj_tex" type="2d" file="meshes/texture.png"/>
    <material name="obj_mat" texture="obj_tex" specular="0.1" shininess="0.1" emission="0.1" rgba="{rgba_str}"/>
    <mesh name="visual_mesh" file="visual.obj"/>
    <mesh name="collision_mesh" file="collision.stl"/>
  </asset>

  <default>
    <geom condim="6" friction="0.8 0.02 0.01" solref="0.004 1"/>
  </default>

  <worldbody>
    <light name="sun" pos="0 0 5" dir="0 0 -1" diffuse="0.8 0.8 0.8" specular="0.1 0.1 0.1" ambient="0.2 0.2 0.2"/>
    <light name="fill" pos="2 2 2" dir="-1 -1 -1" diffuse="0.3 0.3 0.3" ambient="0.1 0.1 0.1"/>
    <geom name="floor" type="plane" size="5 5 0.1" material="grid_mat"/>

    <body name="{model_name}" pos="0 0 {max(com[2] + 0.05, 0.08):.3f}">
      <freejoint/>
      <inertial
        pos="{com[0]:.8f} {com[1]:.8f} {com[2]:.8f}"
        mass="{mass:.6f}"
        diaginertia="{diag_inertia[0]:.8f} {diag_inertia[1]:.8f} {diag_inertia[2]:.8f}"
      />
      <geom
        name="visual"
        type="mesh"
        mesh="visual_mesh"
        material="obj_mat"
        contype="0"
        conaffinity="0"
        group="0"
      />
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
