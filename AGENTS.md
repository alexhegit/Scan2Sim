# Scan2Sim — Agent Guide

> This file is written for AI coding agents. It assumes zero prior knowledge of the project.

## Project Overview

**Scan2Sim** converts 3D scan data (point clouds / meshes) into [MuJoCo](https://mujoco.org/) simulation assets (MJCF + STL meshes).

- **Repository**: `https://github.com/alexhegit/Scan2Sim.git`
- **License**: MIT License (Copyright 2026 alexhegit)
- **Primary language**: Python 3.10+

## Technology Stack

- **MuJoCo** ≥ 3.0 — physics simulation engine
- **Open3D** — point cloud loading, Poisson reconstruction, decimation
- **Trimesh** — mesh I/O, convex hulls, volume/inertia computation
- **SciPy** — numerical utilities
- **vhacdx** (optional) — V-HACD convex decomposition for collision meshes
- **pytest** — testing
- **black / ruff** — formatting & linting

## Project Structure

```
Scan2Sim/
├── scan2sim/               # Main package
│   ├── core/               # Core processing modules
│   │   ├── mesh_loader.py      # Load .ply/.obj/.stl/.pcd/etc
│   │   ├── mesh_processor.py   # Center, scale, simplify, convex decomp
│   │   ├── physics_props.py    # Estimate mass, inertia, CoM
│   │   ├── mjcf_builder.py     # Generate MuJoCo MJCF XML
│   │   └── pipeline.py         # End-to-end orchestration
│   ├── cli/
│   │   └── main.py             # `scan2sim` command-line entry point
│   └── utils/              # Shared helpers (empty for now)
├── tests/                  # pytest test suite
├── examples/               # Sample data & output examples
│   ├── sample_scans/
│   └── output_assets/
├── pyproject.toml          # Project config, deps, tool settings
├── README.md
├── LICENSE
└── AGENTS.md               # This file
```

## Build and Test Commands

```bash
# Install in editable mode with all extras
pip install -e ".[dev,vhacd]"

# Run tests
pytest

# Format code
black scan2sim tests
ruff check scan2sim tests --fix

# CLI usage example
scan2sim examples/sample_scans/apple.ply examples/output_assets/apple_001 \
    --material apple --scale 0.001
```

## Code Style Guidelines

- **Line length**: 100 characters (black + ruff configured in `pyproject.toml`)
- **Type hints**: Use on public APIs; `Optional`, `Union`, `List` from `typing`
- **Docstrings**: Google-style for modules, classes, and public methods
- **Error handling**: Custom exceptions in each module (e.g., `MeshLoadError`)
- **NumPy style**: Prefer `np.ndarray` over raw lists for geometric data

## Testing Instructions

- Tests live in `tests/`
- Run with `pytest` from the repo root
- Use `tmp_path` fixture for file-based tests
- Mock heavy dependencies (Open3D, vhacdx) only if necessary; lightweight tests can use real libraries

## Security Considerations

- No secrets or credentials should be committed.
- `.gitignore` ignores build artifacts, virtual environments, and large data files.
- Keep example scan files small; do not commit multi-GB point clouds.

## Notes for Agents

- **Mesh units**: Many 3D scanners output in millimeters. Always apply `unit_scale` (e.g. `0.001`) when building MJCF so MuJoCo works in meters.
- **Coordinate frames**: MuJoCo uses Z-up, X-forward. If scans are Y-up, a rotation may be needed in `mjcf_builder.py`.
- **Collision geometry**: MuJoCo uses the convex hull of a mesh for collision by default. For concave objects (e.g., a cup), convex decomposition (V-HACD) is essential.
- **Hollow objects**: Use `shell_thickness` in `PhysicsEstimator` for thin-walled objects where solid-volume inertia would be wrong.
- When adding new file format support, update `ScanLoader.SUPPORTED_MESH` / `SUPPORTED_CLOUD` and add a test in `tests/test_mesh_loader.py`.
- When modifying the MJCF structure, update `README.md` examples and run `pytest tests/test_mjcf_builder.py`.
