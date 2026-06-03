# Scan2Sim — Agent Guide

## Project Overview

Scan2Sim converts 3D scan data (OBJ + texture) into MuJoCo simulation assets.

## Directory Structure

```
assets/          # Source scan data (.obj + .jpg + .mtl) — tracked in Git LFS
mjcf/            # Generated MuJoCo assets — gitignored, regenerable
scan2sim/        # Python package
├── cli/main.py  # CLI entry point with subcommands
└── core/        # Core modules
```

## Key Commands

```bash
# Batch convert
scan2sim batch

# With overrides
scan2sim batch --density apple:750 --color apple:1.0,0.5,0.3,1.0

# View asset
scan2sim viewer mjcf/apple/apple.xml

# Validate
scan2sim validate mjcf/apple/apple.xml
```

## Technology Stack

- Python 3.10+
- MuJoCo 3.x
- Trimesh
- NumPy
- PyYAML

## Notes for Agents

- `assets/` contains original scan data — do not modify
- `mjcf/` is generated output — can be deleted and recreated
- Large .obj files are tracked via Git LFS
- CLI uses argparse subcommands: batch, convert, list, validate, info, viewer
