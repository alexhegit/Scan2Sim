#!/usr/bin/env python3
"""Scan2Sim CLI — Convert 3D scans to MuJoCo simulation assets."""

import argparse
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Optional

import mujoco
import yaml

from scan2sim.core.batch_converter import (
    DEFAULT_COLORS,
    DEFAULT_DENSITIES,
    batch_convert,
    convert_object,
)


def _parse_color(color_str: str) -> List[float]:
    """Parse 'r,g,b' or 'r,g,b,a' string into list of floats."""
    parts = [float(x.strip()) for x in color_str.split(",")]
    if len(parts) == 3:
        parts.append(1.0)
    if len(parts) != 4:
        raise ValueError(f"Color must be 3 or 4 values, got: {color_str}")
    return parts


def _parse_override(override_str: str) -> tuple:
    """Parse 'name:value' into (name, value)."""
    if ":" not in override_str:
        raise ValueError(f"Override must be 'name:value', got: {override_str}")
    name, value = override_str.split(":", 1)
    return name.strip(), value.strip()


def _load_config(config_path: Path) -> Dict:
    """Load configuration from YAML file."""
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def _apply_config_overrides(
    density_overrides: Dict[str, float],
    color_overrides: Dict[str, List[float]],
    config: Dict,
) -> None:
    """Apply configuration file overrides."""
    if not config or "objects" not in config:
        return
    for name, params in config["objects"].items():
        if "density" in params:
            density_overrides[name] = float(params["density"])
        if "color" in params:
            color_overrides[name] = list(params["color"])


def cmd_batch(args):
    """Batch convert all scanned objects in a directory."""
    source_dir = Path(args.source)
    if not source_dir.exists():
        print(f"Error: Source directory not found: {source_dir}", file=sys.stderr)
        sys.exit(1)

    # Parse density overrides
    density_overrides = {}
    if args.density:
        for override in args.density:
            name, value = _parse_override(override)
            density_overrides[name] = float(value)

    # Parse color overrides
    color_overrides = {}
    if args.color:
        for override in args.color:
            name, value = _parse_override(override)
            color_overrides[name] = _parse_color(value)

    # Load config file overrides
    if args.config:
        config = _load_config(Path(args.config))
        _apply_config_overrides(density_overrides, color_overrides, config)

    # Dry run: preview only
    if args.dry_run:
        print("DRY RUN — No files will be written\n")
        print(f"Source: {source_dir}")
        print(f"Output: {args.output}")
        print(f"Scale: {args.scale}")
        print(f"Faces: {args.faces if args.faces else 'keep original'}")
        print(f"\nOverrides:")
        if density_overrides:
            for name, density in sorted(density_overrides.items()):
                print(f"  {name}: density={density}")
        if color_overrides:
            for name, color in sorted(color_overrides.items()):
                print(f"  {name}: color={color}")
        return 0

    results, errors = batch_convert(
        source_dir=source_dir,
        output_dir=Path(args.output),
        density_overrides=density_overrides,
        color_overrides=color_overrides,
        unit_scale=args.scale,
        target_faces=args.faces,
        verbose=not args.quiet,
    )

    if not args.quiet:
        print(f"\n{'='*60}")
        print(f"Generated {len(results)} assets:")
        for name, path in sorted(results.items()):
            print(f"  ✅ {name}: {path}")

        if errors:
            print(f"\n{'='*60}")
            print(f"FAILED ({len(errors)}):")
            for name, error in errors:
                print(f"  ❌ {name}: {error}")

        if results:
            example = list(results.keys())[0]
            print(f"\nTo view: scan2sim viewer {args.output}/{example}/{example}.xml")

    return 0 if not errors else 1


def cmd_list(_args):
    """List supported object types and their default parameters."""
    print("Supported object types:\n")
    print(f"{'Object':<15} {'Density (kg/m³)':<18} {'Color Tint (RGBA)':<30}")
    print("-" * 65)

    all_objects = sorted(set(DEFAULT_DENSITIES.keys()) | set(DEFAULT_COLORS.keys()))
    for obj in all_objects:
        density = DEFAULT_DENSITIES.get(obj, 1000.0)
        color = DEFAULT_COLORS.get(obj, [1.0, 1.0, 1.0, 1.0])
        color_str = f"[{', '.join(f'{c:.2f}' for c in color)}]"
        print(f"{obj:<15} {density:<18} {color_str:<30}")

    print(f"\n{'='*65}")
    print("Override examples:")
    print('  scan2sim batch --density apple:750 --color apple:1.0,0.6,0.5,1.0')
    print('  scan2sim batch --config config/objects.yaml')
    return 0


def cmd_validate(args):
    """Validate a MuJoCo MJCF asset."""
    mjcf_path = Path(args.mjcf)
    if not mjcf_path.exists():
        print(f"Error: File not found: {mjcf_path}", file=sys.stderr)
        sys.exit(1)

    try:
        model = mujoco.MjModel.from_xml_path(str(mjcf_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        model_name = model.names.decode().split("\x00")[0] if model.names else "N/A"
        print(f"✅ Valid MJCF: {mjcf_path}")
        print(f"   Model name: {model_name}")
        print(f"   Bodies: {model.nbody}")
        print(f"   Geoms: {model.ngeom}")
        print(f"   Meshes: {model.nmesh}")
        print(f"   Textures: {model.ntex}")
        print(f"   DOFs: {model.nv}")

        if model.nbody > 1:
            print(f"   Mass: {model.body_mass[1]:.4f} kg")

        return 0

    except Exception as e:
        print(f"❌ Invalid MJCF: {mjcf_path}")
        print(f"   Error: {e}", file=sys.stderr)
        return 1


def cmd_info(args):
    """Show detailed information about a MuJoCo asset."""
    mjcf_path = Path(args.mjcf)
    if not mjcf_path.exists():
        print(f"Error: File not found: {mjcf_path}", file=sys.stderr)
        sys.exit(1)

    try:
        model = mujoco.MjModel.from_xml_path(str(mjcf_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        model_name = model.names.decode().split("\x00")[0] if model.names else "N/A"
        print(f"Asset: {mjcf_path}")
        print(f"{'='*50}")

        # Model info
        print(f"\n[Model]")
        print(f"  Name: {model_name}")
        print(f"  Bodies: {model.nbody}")
        print(f"  Geoms: {model.ngeom}")
        print(f"  Meshes: {model.nmesh}")
        print(f"  Textures: {model.ntex}")
        print(f"  Lights: {model.nlight}")
        print(f"  DOFs: {model.nv}")

        # Body info (skip world body 0)
        if model.nbody > 1:
            body_id = 1
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
            print(f"\n[Body: {name}]")
            print(f"  Mass: {model.body_mass[body_id]:.6f} kg")
            print(f"  Inertial pos: [{model.body_ipos[body_id][0]:.6f}, {model.body_ipos[body_id][1]:.6f}, {model.body_ipos[body_id][2]:.6f}]")
            print(f"  Inertial inertia: [{model.body_inertia[body_id][0]:.8f}, {model.body_inertia[body_id][1]:.8f}, {model.body_inertia[body_id][2]:.8f}]")

            # Geom info
            print(f"\n[Geoms]")
            for i in range(model.ngeom):
                g_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i)
                g_type = model.geom_type[i]
                g_size = model.geom_size[i]
                print(f"  {g_name}: type={g_type}, size=[{g_size[0]:.4f}, {g_size[1]:.4f}, {g_size[2]:.4f}]")

            # Mesh info
            if model.nmesh > 0:
                print(f"\n[Meshes]")
                for i in range(model.nmesh):
                    m_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, i)
                    n_verts = model.mesh_vertnum[i]
                    n_faces = model.mesh_facenum[i]
                    print(f"  {m_name}: verts={n_verts}, faces={n_faces}")

        return 0

    except Exception as e:
        print(f"Error loading MJCF: {e}", file=sys.stderr)
        return 1


def cmd_convert(args):
    """Convert a single scanned OBJ file."""
    input_path = Path(args.input)
    if not input_path.exists():
        print(f"Error: Input file not found: {input_path}", file=sys.stderr)
        sys.exit(1)

    density = float(args.density) if args.density else None
    color = _parse_color(args.color) if args.color else None

    try:
        mjcf_path = convert_object(
            obj_path=input_path,
            output_dir=args.output,
            density=density,
            color_tint=color,
            unit_scale=args.scale,
            target_faces=args.faces,
            verbose=True,
        )
        print(f"\nAsset written to: {mjcf_path}")
        return 0
    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1


def cmd_viewer(args):
    """Launch MuJoCo viewer for an asset."""
    mjcf_path = Path(args.mjcf)
    if not mjcf_path.exists():
        print(f"Error: File not found: {mjcf_path}", file=sys.stderr)
        sys.exit(1)

    print(f"Launching MuJoCo viewer: {mjcf_path}")
    print("Controls: scroll=zoom, left-drag=rotate, right-drag=pan, space=pause")
    
    try:
        subprocess.run(
            [sys.executable, "-m", "mujoco.viewer", f"--mjcf={mjcf_path}"],
            check=True,
        )
        return 0
    except subprocess.CalledProcessError as e:
        print(f"Viewer exited with error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nViewer closed.")
        return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="scan2sim",
        description="Convert 3D scan data into MuJoCo simulation assets.",
    )
    parser.add_argument("--version", action="version", version="%(prog)s 0.1.0")

    subparsers = parser.add_subparsers(dest="command", help="Available commands")

    # --- batch ---
    batch_parser = subparsers.add_parser("batch", help="Batch convert all objects in a directory")
    batch_parser.add_argument("source", nargs="?", default="assets", help="Source directory (default: ./assets)")
    batch_parser.add_argument("--output", "-o", default="mjcf", help="Output directory (default: ./mjcf)")
    batch_parser.add_argument("--density", "-d", action="append", help="Override density: name:value")
    batch_parser.add_argument("--color", "-c", action="append", help="Override color: name:r,g,b,a")
    batch_parser.add_argument("--scale", "-s", type=float, default=0.001, help="Unit scale factor (default: 0.001)")
    batch_parser.add_argument("--faces", "-f", type=int, default=None, help="Target face count (default: keep original)")
    batch_parser.add_argument("--config", help="Load configuration from YAML file")
    batch_parser.add_argument("--dry-run", action="store_true", help="Preview conversion without writing files")
    batch_parser.add_argument("--quiet", "-q", action="store_true", help="Suppress output")
    batch_parser.set_defaults(func=cmd_batch)

    # --- convert ---
    convert_parser = subparsers.add_parser("convert", help="Convert a single OBJ file")
    convert_parser.add_argument("input", help="Input .obj file")
    convert_parser.add_argument("--output", "-o", default=None, help="Output directory (default: ./mjcf/{name})")
    convert_parser.add_argument("--density", "-d", default=None, help="Material density in kg/m³")
    convert_parser.add_argument("--color", "-c", default=None, help="Color tint as r,g,b,a")
    convert_parser.add_argument("--scale", "-s", type=float, default=0.001, help="Unit scale factor")
    convert_parser.add_argument("--faces", "-f", type=int, default=None, help="Target face count")
    convert_parser.set_defaults(func=cmd_convert)

    # --- list ---
    list_parser = subparsers.add_parser("list", help="List supported object types")
    list_parser.set_defaults(func=cmd_list)

    # --- validate ---
    validate_parser = subparsers.add_parser("validate", help="Validate a MuJoCo MJCF file")
    validate_parser.add_argument("mjcf", help="Path to MJCF file")
    validate_parser.set_defaults(func=cmd_validate)

    # --- info ---
    info_parser = subparsers.add_parser("info", help="Show asset information")
    info_parser.add_argument("mjcf", help="Path to MJCF file")
    info_parser.set_defaults(func=cmd_info)

    # --- viewer ---
    viewer_parser = subparsers.add_parser("viewer", help="Launch MuJoCo viewer")
    viewer_parser.add_argument("mjcf", help="Path to MJCF file")
    viewer_parser.set_defaults(func=cmd_viewer)

    args = parser.parse_args(argv)

    if args.command is None:
        parser.print_help()
        return 0

    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
