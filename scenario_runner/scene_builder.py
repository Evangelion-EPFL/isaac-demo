"""Load the physical USD environment and validate its assets before running."""

from __future__ import annotations

from pathlib import Path
from typing import Any


class AssetDependencyError(RuntimeError):
    """Raised when a USD entry file exists but referenced content is absent."""


class WarehouseSceneBuilder:
    def __init__(self, usd_path: str, required_files: list[str] | None = None) -> None:
        self._usd_path = Path(usd_path)
        self._required_files = [Path(path) for path in (required_files or [])]

    def validate(self) -> None:
        if not self._usd_path.is_file():
            raise FileNotFoundError(
                f"Warehouse USD is unavailable: {self._usd_path}. "
                "Finish mounting/downloading the Isaac asset pack before running the scenario."
            )

        missing = [str(path) for path in self._required_files if not path.is_file()]
        if missing:
            raise FileNotFoundError(f"Required scenario assets are missing: {missing}")

    def dependency_report(self) -> dict[str, Any]:
        from pxr import UsdUtils

        layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(self._usd_path))
        unresolved_paths = sorted(str(path) for path in unresolved)
        return {
            "status": "PASS" if not unresolved_paths else "FAIL",
            "entry_usd": str(self._usd_path),
            "layers": len(layers),
            "resolved_assets": len(assets),
            "unresolved": len(unresolved_paths),
            "unresolved_sample": unresolved_paths[:50],
            "required_files": [str(path) for path in self._required_files],
        }

    def require_complete_dependencies(self) -> dict[str, Any]:
        report = self.dependency_report()
        if report["unresolved"]:
            raise AssetDependencyError(
                f"Warehouse asset pack is incomplete: unresolved={report['unresolved']}. "
                f"First missing asset: {report['unresolved_sample'][0]}"
            )
        return report

    def validate_core_prims(self, stage: Any, required_names: list[str]) -> None:
        available = {prim.GetName() for prim in stage.Traverse()}
        missing = [name for name in required_names if name not in available]
        if missing:
            raise AssetDependencyError(f"Core Warehouse prims are missing: {missing}")

    def load(self, simulation_app: object) -> None:
        import omni.usd
        from pxr import UsdGeom, UsdPhysics

        context = omni.usd.get_context()
        stage = context.get_stage()
        if stage is None:
            raise RuntimeError("Isaac Sim did not provide an initial USD stage")

        # Keep the stage lifecycle identical to the known-good Spot SDG script:
        # compose the warehouse as a reference instead of calling open_stage,
        # which is unstable in this Kit build when called from a running app.
        # The local geometry stage already owns a /World hierarchy. Compose it
        # as a sublayer so required prim names remain stable for validation.
        if self._usd_path.name == "warehouse_sdg_stage.usda":
            if str(self._usd_path) not in stage.GetRootLayer().subLayerPaths:
                stage.GetRootLayer().subLayerPaths.append(str(self._usd_path))
            if not stage.GetPrimAtPath("/physicsScene").IsValid():
                UsdPhysics.Scene.Define(stage, "/physicsScene")
            for _ in range(10):
                simulation_app.update()
            return

        UsdGeom.Xform.Define(stage, "/World")
        if not stage.GetPrimAtPath("/physicsScene").IsValid():
            UsdPhysics.Scene.Define(stage, "/physicsScene")
        warehouse = stage.GetPrimAtPath("/World/Warehouse")
        if not warehouse.IsValid():
            warehouse = stage.DefinePrim("/World/Warehouse", "Xform")
        warehouse.GetReferences().AddReference(str(self._usd_path))

        # Referenced layers resolve asynchronously; allow them to settle before
        # actor construction and core-prim validation.
        for _ in range(30):
            simulation_app.update()
        if context.get_stage() is None:
            raise RuntimeError(f"Warehouse reference did not compose: {self._usd_path}")
