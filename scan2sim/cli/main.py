"""Command-line entry point for scan2sim."""

import argparse
import sys
from pathlib import Path

from scan2sim.core.pipeline import Scan2SimPipeline


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="scan2sim",
        description="Convert 3D scan data into MuJoCo simulation assets.",
    )
    parser.add_argument("input", type=Path, help="Input scan file (.ply, .obj, .stl, .pcd, ...)")
    parser.add_argument("output", type=Path, help="Output directory for the MJCF asset")
    parser.add_argument(
        "--material", "-m", default=None, help="Material hint for density (e.g. apple, plastic)"
    )
    parser.add_argument(
        "--faces", "-f", type=int, default=3000, help="Target face count for visual mesh"
    )
    parser.add_argument(
        "--hulls", "-H", type=int, default=4, help="Max convex hulls for collision"
    )
    parser.add_argument(
        "--scale", "-s", type=float, default=1.0, help="Unit scale factor (e.g. 0.001 for mm)"
    )
    parser.add_argument(
        "--shell", type=float, default=None, help="Treat as hollow shell with given thickness (m)"
    )

    args = parser.parse_args(argv)

    if not args.input.exists():
        print(f"Error: input file not found: {args.input}", file=sys.stderr)
        sys.exit(1)

    pipeline = Scan2SimPipeline()
    mjcf_path = pipeline.run(
        input_path=args.input,
        output_dir=args.output,
        material_hint=args.material,
        target_faces=args.faces,
        max_convex_hulls=args.hulls,
        unit_scale=args.scale,
        shell_thickness=args.shell,
    )
    print(f"MuJoCo asset written to: {mjcf_path}")


if __name__ == "__main__":
    main()
