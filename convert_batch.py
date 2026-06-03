#!/usr/bin/env python3
"""Batch convert all scanned objects to MuJoCo assets.

Usage:
    python convert_batch.py [assets_dir]

Arguments:
    assets_dir   Directory containing object subfolders (default: ./assets)

Output:
    Generated MJCF assets are written to ./mjcf/{object_name}/
"""

import sys
from pathlib import Path

from scan2sim.core.batch_converter import batch_convert


def main():
    # Source directory containing object subfolders
    source_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("assets")

    if not source_dir.exists():
        print(f"Error: Source directory not found: {source_dir}")
        print(f"Usage: python {sys.argv[0]} [assets_dir]")
        sys.exit(1)

    print(f"Scanning for objects in: {source_dir}")
    print(f"Output will be written to: ./mjcf/\n")

    # Optional: override densities or colors for specific objects
    density_overrides = {
        # "apple": 750,      # example override
    }
    color_overrides = {
        # "apple": [1.0, 0.6, 0.5, 1.0],  # example override
    }

    results = batch_convert(
        source_dir=source_dir,
        density_overrides=density_overrides,
        color_overrides=color_overrides,
        unit_scale=0.001,       # mm -> m
        target_faces=None,      # None = keep original mesh (preserve UV/texture)
        verbose=True,
    )

    print(f"\n{'='*60}")
    print(f"Generated {len(results)} assets in ./mjcf/:")
    for name, path in sorted(results.items()):
        print(f"  {name}: {path}")

    print(f"\nTo view an asset:")
    print(f"  python -m mujoco.viewer --mjcf=mjcf/apple/apple.xml")


if __name__ == "__main__":
    main()
