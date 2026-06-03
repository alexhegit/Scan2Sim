"""Build MuJoCo MJCF XML files from processed meshes and physics properties."""

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import List, Optional

import numpy as np

from scan2sim.core.physics_props import PhysicsProperties


class MJCFBuilder:
    """Assemble a MuJoCo MJCF model for a single scanned object.

    Typical usage:
        builder = MJCFBuilder("apple_001")
        builder.add_mesh_assets([visual_path], [col_path_0, col_path_1, ...])
        builder.set_physics(physics_props)
        builder.build().write("apple_001/mjmodel.xml")
    """

    def __init__(self, model_name: str, unit_scale: float = 1.0):
        """
        Args:
            model_name: Name of the MuJoCo model.
            unit_scale: If the mesh was exported in mm, set to 0.001 to convert to meters.
        """
        self.model_name = model_name
        self.unit_scale = unit_scale
        self.visual_meshes: List[Path] = []
        self.collision_meshes: List[Path] = []
        self.physics: Optional[PhysicsProperties] = None

    def add_mesh_assets(
        self,
        visual: List[Path],
        collision: List[Path],
    ) -> "MJCFBuilder":
        """Register visual and collision mesh file paths (relative to MJCF)."""
        self.visual_meshes = [Path(p) for p in visual]
        self.collision_meshes = [Path(p) for p in collision]
        return self

    def set_physics(self, physics: PhysicsProperties) -> "MJCFBuilder":
        """Set the estimated physics properties."""
        self.physics = physics
        return self

    # ------------------------------------------------------------------ #
    # XML construction
    # ------------------------------------------------------------------ #

    def build(self) -> ET.ElementTree:
        """Construct the MJCF XML tree."""
        root = ET.Element("mujoco", model=self.model_name)

        # ---- compiler / default -----------------------------------------
        compiler = ET.SubElement(root, "compiler")
        compiler.set("angle", "radian")
        compiler.set("meshdir", ".")
        compiler.set("autolimits", "true")

        # Optional: coordinate transform if your scanner uses a different frame
        # MuJoCo: Z up, X forward. Many scanners: Y up or Z forward.
        # Default here assumes scanner already aligned; adjust if needed.
        default = ET.SubElement(root, "default")
        geom_default = ET.SubElement(default, "geom")
        geom_default.set("type", "mesh")
        geom_default.set("condim", "6")
        geom_default.set("friction", "0.8 0.02 0.01")
        geom_default.set("solref", "0.004 1")

        # ---- asset -------------------------------------------------------
        asset = ET.SubElement(root, "asset")
        for vm in self.visual_meshes:
            mesh = ET.SubElement(asset, "mesh")
            mesh.set("name", vm.stem)
            mesh.set("file", str(vm))
            if self.unit_scale != 1.0:
                mesh.set("scale", f"{self.unit_scale} {self.unit_scale} {self.unit_scale}")

        for cm in self.collision_meshes:
            mesh = ET.SubElement(asset, "mesh")
            mesh.set("name", cm.stem)
            mesh.set("file", str(cm))
            if self.unit_scale != 1.0:
                mesh.set("scale", f"{self.unit_scale} {self.unit_scale} {self.unit_scale}")

        # ---- worldbody ---------------------------------------------------
        worldbody = ET.SubElement(root, "worldbody")
        body = ET.SubElement(worldbody, "body")
        body.set("name", self.model_name)
        body.set("pos", "0 0 1")  # Drop from 1m height for fun

        # Inertial properties
        if self.physics is not None:
            inertial = ET.SubElement(body, "inertial")
            inertial.set("pos", _vec3(self.physics.center_of_mass))
            inertial.set("mass", f"{self.physics.mass:.6f}")
            diag = self.physics.inertia_diag()
            inertial.set(
                "diaginertia",
                f"{diag[0]:.8f} {diag[1]:.8f} {diag[2]:.8f}",
            )

        # Visual geoms
        for vm in self.visual_meshes:
            geom = ET.SubElement(body, "geom")
            geom.set("name", f"{vm.stem}_visual")
            geom.set("mesh", vm.stem)
            geom.set("contype", "0")   # No collision
            geom.set("conaffinity", "0")
            geom.set("group", "1")     # Visual group

        # Collision geoms
        for cm in self.collision_meshes:
            geom = ET.SubElement(body, "geom")
            geom.set("name", f"{cm.stem}_collision")
            geom.set("mesh", cm.stem)
            geom.set("group", "3")     # Collision group

        # Prettify
        self._indent(root)
        return ET.ElementTree(root)

    def build_and_save(self, output_path: Path) -> Path:
        """Build the tree and write to disk."""
        tree = self.build()
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        tree.write(output_path, encoding="utf-8", xml_declaration=True)
        return output_path

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #

    @staticmethod
    def _indent(elem, level=0):
        """Add pretty-print indentation to XML (Python 3.9+ has ET.indent)."""
        i = "\n" + level * "  "
        if len(elem):
            if not elem.text or not elem.text.strip():
                elem.text = i + "  "
            if not elem.tail or not elem.tail.strip():
                elem.tail = i
            for child in elem:
                MJCFBuilder._indent(child, level + 1)
            if not child.tail or not child.tail.strip():
                child.tail = i
        else:
            if level and (not elem.tail or not elem.tail.strip()):
                elem.tail = i


def _vec3(v: np.ndarray) -> str:
    """Format a 3-vector for XML."""
    return f"{v[0]:.6f} {v[1]:.6f} {v[2]:.6f}"
