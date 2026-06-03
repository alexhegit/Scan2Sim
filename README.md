# Scan2Sim

Convert 3D scan data (point clouds / meshes) into [MuJoCo](https://mujoco.org/) simulation assets.

## Overview

Scan2Sim takes raw 3D scan output — e.g. from a structured-light scanner, LiDAR, or photogrammetry — and produces a self-contained MuJoCo asset directory:

```
assets/apple_001/
├── apple_001.xml          # MJCF model file
└── meshes/
    ├── visual.stl         # Decimated visual mesh
    ├── collision_00.stl   # Convex decomposition pieces
    └── collision_01.stl
```

The pipeline handles:

1. **Loading** — `.ply`, `.obj`, `.stl`, `.pcd`, `.xyz`, `.glb`, etc.
2. **Mesh reconstruction** — Poisson or alpha-shape surface reconstruction from point clouds.
3. **Processing** — Centering, scaling, decimation, cleanup.
4. **Collision geometry** — Convex decomposition (V-HACD) for accurate contact.
5. **Physics estimation** — Mass, center of mass, and inertia from mesh volume + material density.
6. **MJCF generation** — Ready-to-load MuJoCo XML with separate visual / collision geoms.

## Quick Start

### Installation

```bash
# Clone the repo
git clone https://github.com/alexhegit/Scan2Sim.git
cd Scan2Sim

# Install in editable mode
pip install -e ".[dev,vhacd]"
```

### CLI Usage

```bash
# Convert a scanned apple (mesh in mm → scale by 0.001)
scan2sim scans/apple.ply assets/apple_001 --material apple --scale 0.001

# Convert a point cloud with Poisson reconstruction
scan2sim scans/apple_cloud.ply assets/apple_001 --material apple --scale 0.001 --faces 3000

# Hollow object (e.g. thin-walled ceramic cup)
scan2sim scans/cup.obj assets/cup_001 --material ceramic --shell 0.003
```

### Python API

```python
from scan2sim.core.pipeline import Scan2SimPipeline

pipeline = Scan2SimPipeline()
mjcf_path = pipeline.run(
    input_path="scans/apple.ply",
    output_dir="assets/apple_001",
    material_hint="apple",          # density lookup
    target_faces=3000,              # visual mesh decimation
    max_convex_hulls=4,             # collision decomposition
    unit_scale=0.001,               # mm → meters
)
print(f"Asset ready: {mjcf_path}")
```

### View in MuJoCo

```bash
python -m mujoco.viewer assets/apple_001/apple_001.xml
```

## Project Structure

```
scan2sim/
├── core/
│   ├── mesh_loader.py      # Load meshes & point clouds
│   ├── mesh_processor.py   # Simplify, decimate, convex decomposition
│   ├── physics_props.py    # Estimate mass, inertia, CoM
│   ├── mjcf_builder.py     # Generate MJCF XML
│   └── pipeline.py         # End-to-end orchestration
├── cli/
│   └── main.py             # Command-line interface
└── utils/                  # Shared helpers
```

## Dependencies

- **MuJoCo** ≥ 3.0
- **Open3D** — point cloud I/O & reconstruction
- **Trimesh** — mesh processing
- **SciPy** — numerical utilities
- **vhacdx** (optional) — convex decomposition

## License

MIT License — see [LICENSE](LICENSE).
