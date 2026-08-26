"""Create a self-contained warehouse stage from USD primitives.

The downloaded full warehouse remains an optional high-fidelity environment. This
stage is intentionally dependency-free so SDG runs are reproducible while the
asset pack is still converging.
"""

from pathlib import Path

from isaacsim import SimulationApp

_APP = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


OUT = Path(__file__).resolve().parents[1] / "assets" / "warehouse_sdg_stage.usda"


def cube(stage, path, translation, size, color, collision=True):
    prim = UsdGeom.Cube.Define(stage, path)
    prim.CreateSizeAttr(1.0)
    prim.AddTranslateOp().Set(Gf.Vec3d(*translation))
    prim.AddScaleOp().Set(Gf.Vec3f(*size))
    prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collision:
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim


def build():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(OUT))
    stage.SetMetadata("metersPerUnit", 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/Warehouse")

    cube(stage, "/World/Warehouse/Floor", (-10.0, 1.0, -0.08), (30.0, 14.0, 0.16), (0.18, 0.20, 0.22))
    cube(stage, "/World/Warehouse/ReceivingDock", (-5.0, -4.5, 0.12), (5.0, 2.0, 0.24), (0.25, 0.30, 0.34))
    cube(stage, "/World/Warehouse/OutboundDock", (-4.0, 6.0, 0.12), (5.0, 2.0, 0.24), (0.25, 0.30, 0.34))

    # Two long rack banks form a realistic aisle for the inspection route.
    for bank_y in (-2.5, 4.5):
        for index, x in enumerate((-16.0, -11.0, -6.0)):
            base = f"/World/Warehouse/RackBank_{'A' if bank_y < 0 else 'B'}_{index}"
            cube(stage, f"{base}/PostL", (x - 1.7, bank_y, 1.5), (0.16, 0.35, 3.0), (0.08, 0.10, 0.12))
            cube(stage, f"{base}/PostR", (x + 1.7, bank_y, 1.5), (0.16, 0.35, 3.0), (0.08, 0.10, 0.12))
            for level, z in enumerate((0.45, 1.45, 2.45)):
                cube(stage, f"{base}/Shelf_{level}", (x, bank_y, z), (3.5, 0.45, 0.12), (0.35, 0.22, 0.08))
                for box_index in range(3):
                    cube(stage, f"{base}/Carton_{level}_{box_index}", (x - 1.1 + box_index * 1.1, bank_y, z + 0.35), (0.75, 0.65, 0.65), (0.55, 0.32, 0.12))

    # Pallets and inspection markers at business stations.
    for station, x, y in (("ReceivingPallet", -10.0, 0.0), ("WorkcellPallet", -14.0, 2.0)):
        cube(stage, f"/World/Warehouse/{station}", (x, y, 0.12), (2.2, 1.5, 0.24), (0.55, 0.36, 0.14))
        for row in range(2):
            for col in range(3):
                cube(stage, f"/World/Warehouse/{station}_Box_{row}_{col}", (x - 0.65 + col * 0.65, y - 0.4 + row * 0.8, 0.65), (0.55, 0.6, 1.0), (0.72, 0.42, 0.16))

    cube(stage, "/World/Warehouse/InspectionZone", (-14.0, 2.0, 0.015), (3.6, 3.0, 0.03), (0.12, 0.45, 0.28), collision=False)
    cube(stage, "/World/Warehouse/DispatchLane", (-4.0, 2.0, 0.02), (3.0, 2.5, 0.04), (0.10, 0.32, 0.58), collision=False)
    stage.GetRootLayer().Save()
    print(f"created {OUT}")


if __name__ == "__main__":
    try:
        build()
    finally:
        _APP.close()
