"""High-level pipeline: scan file → MuJoCo asset directory."""

from pathlib import Path
from typing import Optional

from scan2sim.core.mesh_loader import ScanLoader
from scan2sim.core.mesh_processor import MeshProcessor
from scan2sim.core.mjcf_builder import MJCFBuilder
from scan2sim.core.physics_props import PhysicsEstimator


class Scan2SimPipeline:
    """End-to-end conversion pipeline.

    Example::

        pipeline = Scan2SimPipeline()
        pipeline.run(
            input_path="scans/apple.ply",
            output_dir="assets/apple_001",
            material_hint="apple",
            target_faces=3000,
            max_convex_hulls=4,
        )
    """

    def run(
        self,
        input_path: Path,
        output_dir: Path,
        material_hint: Optional[str] = None,
        target_faces: int = 3000,
        max_convex_hulls: int = 4,
        unit_scale: float = 1.0,
        shell_thickness: Optional[float] = None,
    ) -> Path:
        """Execute the full pipeline.

        Args:
            input_path: Path to the scan file (.ply, .obj, .stl, .pcd, ...).
            output_dir: Directory where the MJCF and meshes will be written.
            material_hint: e.g. "apple", "plastic" — used for density lookup.
            target_faces: Target face count for visual mesh decimation.
            max_convex_hulls: Max convex pieces for collision decomposition.
            unit_scale: Scale factor if mesh units are not meters (e.g. 0.001 for mm).
            shell_thickness: If set, treat object as hollow shell of this thickness.

        Returns:
            Path to the generated MJCF file.
        """
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        mesh_dir = output_dir / "meshes"
        mesh_dir.mkdir(exist_ok=True)

        # 1. Load ---------------------------------------------------------
        loader = ScanLoader(input_path)
        data = loader.load()

        if isinstance(data, type(loader.load_point_cloud())):
            # Point cloud → mesh
            mesh = ScanLoader.point_cloud_to_mesh(data)
        else:
            mesh = data

        # 2. Process ------------------------------------------------------
        processor = MeshProcessor(mesh)
        processor.center().merge_duplicate_vertices().remove_degenerate_faces()
        if unit_scale != 1.0:
            processor.scale(unit_scale)
        processor.simplify(target_faces)
        processor.convex_decomposition(max_convex_hulls=max_convex_hulls)

        # 3. Physics ------------------------------------------------------
        estimator = PhysicsEstimator(
            processor.mesh, material_hint=material_hint
        )
        physics = estimator.estimate(shell_thickness=shell_thickness)

        # 4. Export meshes ------------------------------------------------
        visual_path = processor.export_visual(mesh_dir, name="visual")
        collision_paths = processor.export_collision(mesh_dir, name="collision")

        # 5. Build MJCF ---------------------------------------------------
        builder = MJCFBuilder(
            model_name=output_dir.name, unit_scale=1.0  # already scaled
        )
        builder.add_mesh_assets([visual_path.name], [p.name for p in collision_paths])
        builder.set_physics(physics)

        mjcf_path = output_dir / f"{output_dir.name}.xml"
        builder.build_and_save(mjcf_path)

        return mjcf_path
