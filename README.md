# Scan2Sim

Convert 3D scan data (OBJ meshes with textures) into [MuJoCo](https://mujoco.org/) simulation assets.

## Overview

Scan2Sim takes raw 3D scanner output (e.g. from Revopoint, structured-light, or photogrammetry) and produces self-contained MuJoCo asset directories:

```
assets/apple/              # Original scan (kept as source)
├── apple_0602_1.obj
├── apple_0602_1.mtl
└── apple_0602_1.jpg

mjcf/apple/                # Generated MuJoCo asset
├── apple.xml              # MJCF model file
└── meshes/
    ├── visual.obj         # Visual mesh (centered, scaled)
    ├── collision.stl      # Convex hull for collision
    └── texture.png        # Converted texture
```

The pipeline handles:

1. **Loading** — `.obj` + `.mtl` + `.jpg`/`.png` textures
2. **Processing** — Centering, scaling (mm → m), cleanup
3. **Collision geometry** — Convex hull generation (with face-count limits)
4. **Physics estimation** — Mass, center of mass, and inertia from mesh volume + material density
5. **MJCF generation** — Ready-to-load MuJoCo XML with visual / collision geoms, lighting, and ground plane

## Quick Start

### Installation

```bash
# Clone the repo
git clone https://github.com/alexhegit/Scan2Sim.git
cd Scan2Sim

# Create virtual environment
python3 -m venv .venv
source .venv/bin/activate

# Install dependencies
pip install trimesh mujoco numpy pyyaml

# Optional: for image conversion (texture jpg → png)
# sudo apt install imagemagick
```

### Batch Convert All Scanned Objects

Place your scanned objects under `assets/` as subdirectories, each containing `.obj` + `.mtl` + `.jpg`:

```
assets/
├── apple/
│   ├── apple_0602_1.obj
│   ├── apple_0602_1.mtl
│   └── apple_0602_1.jpg
├── lemon/
│   ├── lemon_0529_1.obj
│   ├── lemon_0529_1.mtl
│   └── lemon_0529_1.jpg
└── ...
```

Run batch conversion:

```bash
# Using the CLI
scan2sim batch

# Or the simple script
python3 convert_batch.py
```

This will generate `mjcf/` subdirectories for each object with MJCF assets.

### View in MuJoCo

```bash
# Using the CLI viewer command
scan2sim viewer mjcf/apple/apple.xml

# Or directly with mujoco viewer
python -m mujoco.viewer --mjcf=mjcf/apple/apple.xml
```

**Viewer controls:**
- **Scroll** — zoom
- **Left drag** — rotate
- **Right drag** — pan
- **Double-click object** — focus
- **Space** — pause/run simulation

## CLI Commands

### `batch` — Batch Convert

```bash
# Convert all objects in assets/
scan2sim batch

# Custom source directory
scan2sim batch my_scans/

# Custom output directory
scan2sim batch --output output/

# Override density for specific objects
scan2sim batch --density apple:750 --density lemon:980

# Override color tint
scan2sim batch --color apple:1.0,0.5,0.3,1.0

# Load configuration from YAML file
scan2sim batch --config config/objects.yaml

# Preview without writing files
scan2sim batch --dry-run

# Quiet mode
scan2sim batch --quiet
```

### `convert` — Single File

```bash
scan2sim convert assets/apple/apple_0602_1.obj
scan2sim convert file.obj --density 900 --color 1.0,0.0,0.0,1.0
```

### `list` — Show Supported Types

```bash
scan2sim list
```

### `validate` — Check Asset

```bash
scan2sim validate mjcf/apple/apple.xml
```

### `info` — Asset Details

```bash
scan2sim info mjcf/apple/apple.xml
```

### `viewer` — Launch Viewer

```bash
scan2sim viewer mjcf/apple/apple.xml
```

## Configuration File

Create `config/objects.yaml`:

```yaml
objects:
  apple:
    density: 720
    color: [1.0, 0.5, 0.4, 1.0]
  lemon:
    density: 980
    color: [1.0, 0.9, 0.2, 1.0]
```

Then use it:

```bash
scan2sim batch --config config/objects.yaml
```

## Included Example Assets

| Object | Mass | Density | Notes |
|--------|------|---------|-------|
| 🍎 Apple | 0.186 kg | 800 kg/m³ | Red tint applied |
| 🧄 Garlic | 0.030 kg | 600 kg/m³ | White tint |
| 🫚 Ginger | 0.058 kg | 1050 kg/m³ | Yellow-brown tint |
| 🍋 Lemon | 0.132 kg | 950 kg/m³ | Yellow tint |
| 🍵 Teacup | 0.027 kg | 2300 kg/m³ | Ceramic, no tint |

All assets are ready to load in MuJoCo for physics simulation.

### Preview: Ginger in MuJoCo

Below is a screenshot of the scanned ginger loaded in MuJoCo with texture and physics:

![Ginger in MuJoCo](docs/images/ginger_preview.png)

*Generated from `mjcf/ginger/ginger.xml` — showing the textured visual mesh and convex hull collision geometry.*

## Customizing Physical Properties

The generated MJCF files are **plain-text XML** — you can edit them directly without re-running the conversion.

### Modify Mass

Edit the `<inertial>` element in the MJCF:

```xml
<body name="apple">
  <inertial
    pos="0.00004796 0.00042407 -0.00077494"
    mass="0.200000"        <!-- Change this -->
    diaginertia="0.00010025 0.00009929 0.00010263"
  />
</body>
```

### Modify Friction

Edit the `<geom>` or `<default>` element:

```xml
<default>
  <geom friction="0.8 0.02 0.01"/>  <!-- Change this -->
</default>
```

### Modify Color/Material

Edit the `<material>` element:

```xml
<material name="obj_mat" texture="obj_tex" rgba="1.0 0.7 0.6 1.0"/>
<!--                                    ^^^^ RGBA tint -->
```

### Re-generate with Custom Parameters

```bash
scan2sim batch --density apple:750 --color apple:1.0,0.6,0.5,1.0
```

## Project Structure

```
Scan2Sim/
├── assets/                 # Original scan data (source)
│   ├── apple/
│   ├── lemon/
│   └── ...
├── mjcf/                   # Generated assets (gitignored, regenerable)
│   ├── apple/
│   ├── lemon/
│   └── ...
├── scan2sim/
│   ├── cli/
│   │   └── main.py         # CLI entry point
│   └── core/
│       ├── batch_converter.py
│       ├── mesh_loader.py
│       ├── mesh_processor.py
│       ├── physics_props.py
│       ├── mjcf_builder.py
│       └── pipeline.py
├── convert_batch.py        # Simple batch script
└── README.md
```

## How It Works

1. **Auto-detect object type** from folder name (`apple/` → density 800, red tint)
2. **Load OBJ** with UV textures via trimesh
3. **Center & scale** to metric units (default: mm → m, scale=0.001)
4. **Generate convex hull** for collision geometry
5. **Estimate physics** from volume × density
6. **Export** visual mesh (OBJ), collision mesh (STL), texture (PNG), and MJCF (XML)

## Known Limitations

- **Texture saturation**: Scanner textures are often low-saturation due to uniform lighting. Use `rgba` material tint to enhance colors.
- **Mesh simplification**: UV-preserving simplification requires Open3D (not installed by default). Without it, original high-poly meshes are kept.
- **Convex hull collision**: Concave objects (e.g., teacup) use a single convex hull, which fills the interior. For accurate cup interiors, V-HACD convex decomposition is needed.

## Dependencies

- **MuJoCo** ≥ 3.0
- **Trimesh** — mesh processing
- **NumPy** — numerical utilities
- **PyYAML** — configuration file support
- **ImageMagick** — texture format conversion (optional, for jpg→png)

## License

MIT License — see [LICENSE](LICENSE).
