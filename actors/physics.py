"""Physics-role helpers for business assets authored into the live USD stage."""

from __future__ import annotations

from typing import Any


def apply_static_collision(prim) -> int:
    """Apply collision shapes to a static asset's geometric descendants."""
    from pxr import Usd, UsdGeom, UsdPhysics

    count = 0
    for candidate in [prim, *Usd.PrimRange(prim)]:
        if not candidate.IsValid() or not candidate.IsA(UsdGeom.Gprim):
            continue
        if not candidate.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI.Apply(candidate)
        if candidate.IsA(UsdGeom.Mesh) and not candidate.HasAPI(UsdPhysics.MeshCollisionAPI):
            UsdPhysics.MeshCollisionAPI.Apply(candidate).CreateApproximationAttr().Set("convexHull")
        count += 1
    return count


def configure_dynamic_rigid_body(prim, mass_kg: float = 1.0) -> int:
    """Make an asset root dynamic while its meshes provide collision shapes."""
    from pxr import UsdPhysics

    collision_count = apply_static_collision(prim)
    body = UsdPhysics.RigidBodyAPI.Apply(prim)
    body.CreateKinematicEnabledAttr().Set(False)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr().Set(float(mass_kg))
    return collision_count


def configure_kinematic_rigid_body(prim) -> None:
    """Make a collision shape a fixed actor that can impose surface velocity."""
    from pxr import PhysxSchema, UsdPhysics

    UsdPhysics.CollisionAPI.Apply(prim)
    body = UsdPhysics.RigidBodyAPI.Apply(prim)
    body.CreateKinematicEnabledAttr().Set(True)
    if not prim.HasAPI(PhysxSchema.PhysxSurfaceVelocityAPI):
        PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)


def inventory(stage: Any) -> dict[str, Any]:
    """Return an auditable inventory of authored physics roles in this run."""
    from pxr import PhysxSchema, UsdPhysics

    counts = {
        "prims": 0,
        "collision_shapes": 0,
        "rigid_bodies": 0,
        "kinematic_rigid_bodies": 0,
        "dynamic_rigid_bodies": 0,
        "mass_bodies": 0,
        "surface_velocity_belts": 0,
        "articulation_roots": 0,
    }
    examples: dict[str, list[str]] = {key: [] for key in counts if key != "prims"}
    for prim in stage.Traverse():
        counts["prims"] += 1
        path = prim.GetPath().pathString
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            counts["collision_shapes"] += 1
            examples["collision_shapes"].append(path)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            counts["rigid_bodies"] += 1
            examples["rigid_bodies"].append(path)
            body = UsdPhysics.RigidBodyAPI(prim)
            if bool(body.GetKinematicEnabledAttr().Get()):
                counts["kinematic_rigid_bodies"] += 1
                examples["kinematic_rigid_bodies"].append(path)
            else:
                counts["dynamic_rigid_bodies"] += 1
                examples["dynamic_rigid_bodies"].append(path)
        if prim.HasAPI(UsdPhysics.MassAPI):
            counts["mass_bodies"] += 1
            examples["mass_bodies"].append(path)
        if prim.HasAPI(PhysxSchema.PhysxSurfaceVelocityAPI):
            counts["surface_velocity_belts"] += 1
            examples["surface_velocity_belts"].append(path)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            counts["articulation_roots"] += 1
            examples["articulation_roots"].append(path)
    return {
        "counts": counts,
        "examples": {key: values[:20] for key, values in examples.items()},
        "roles": {
            "static_environment": "CollisionAPI only",
            "conveyor_belt": "CollisionAPI + kinematic RigidBodyAPI + PhysxSurfaceVelocityAPI",
            "cartons": "CollisionAPI mesh shapes + dynamic RigidBodyAPI + MassAPI",
            "robots": "USD articulation roots and their authored joint drives",
        },
    }
