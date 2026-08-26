"""Small USD-only geometry helpers used by the fulfillment workcell.

The warehouse remains an authored USD reference. These helpers only create the
business-specific workcell overlays (conveyor, pallet and carton markers), so
the old inspection scene and NVIDIA asset layers stay untouched.
"""

from __future__ import annotations

from typing import Iterable


def cube(stage, path: str, size: tuple[float, float, float], position: Iterable[float], color):
    from pxr import Gf, UsdGeom, UsdPhysics

    prim = UsdGeom.Cube.Define(stage, path)
    prim.CreateSizeAttr().Set(1.0)
    xform = UsdGeom.XformCommonAPI(prim)
    xform.SetTranslate(Gf.Vec3d(*position))
    xform.SetScale(Gf.Vec3f(*size))
    prim.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim.GetPrim()


def cylinder(stage, path: str, radius: float, height: float, position, color, rotation=(0.0, 0.0, 0.0)):
    from pxr import Gf, UsdGeom, UsdPhysics

    prim = UsdGeom.Cylinder.Define(stage, path)
    prim.CreateRadiusAttr().Set(radius)
    prim.CreateHeightAttr().Set(height)
    xform = UsdGeom.XformCommonAPI(prim)
    xform.SetTranslate(Gf.Vec3d(*position))
    xform.SetRotate(Gf.Vec3f(*rotation), UsdGeom.XformCommonAPI.RotationOrderXYZ)
    prim.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim.GetPrim()


def set_pose(prim, position, yaw_degrees: float = 0.0) -> None:
    from pxr import Gf, UsdGeom

    UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(*position))
    UsdGeom.XformCommonAPI(prim).SetRotate(
        Gf.Vec3f(0.0, 0.0, float(yaw_degrees)), UsdGeom.XformCommonAPI.RotationOrderXYZ
    )


def set_rotation(prim, rotation_degrees) -> None:
    from pxr import Gf, UsdGeom

    UsdGeom.XformCommonAPI(prim).SetRotate(
        Gf.Vec3f(*[float(v) for v in rotation_degrees]), UsdGeom.XformCommonAPI.RotationOrderXYZ
    )


def add_reference(stage, usd_path: str, prim_path: str):
    from isaacsim.core.utils.stage import add_reference_to_stage

    return add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)
