#!/usr/bin/env python3
"""Batch convert all scanned objects to MuJoCo assets."""

from pathlib import Path

from scan2sim.core.batch_converter import batch_convert

if __name__ == "__main__":
    # Source directory containing object subfolders
    source_dir = Path("/media/alex/MD4T/ws/3DAG/assets")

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

    print("\n=== Generated Assets ===")
    for name, path in sorted(results.items()):
        print(f"  {name}: {path}")
