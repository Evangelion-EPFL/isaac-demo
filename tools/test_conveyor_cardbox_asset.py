"""Verify the production CardBox USD is a dynamic PhysX conveyor load."""

from __future__ import annotations

import json
import sys
from pathlib import Path


ROOT = Path("/workspace/warehouse_demo")
sys.path.insert(0, str(ROOT))
OUTPUT = ROOT / "output/conveyor_cardbox_physics_smoke"
CARDBOX_USD = "/assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd"


def _belt(stage):
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, "/World/Conveyor/Belt")
    cube.CreateSizeAttr().Set(1.0)
    xform = UsdGeom.XformCommonAPI(cube)
    xform.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.0))
    xform.SetScale(Gf.Vec3f(3.0, 1.0, 0.20))
    prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    body = UsdPhysics.RigidBodyAPI.Apply(prim)
    body.CreateKinematicEnabledAttr().Set(True)
    return prim


def _position(prim) -> list[float]:
    from pxr import UsdGeom

    value = UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation()
    return [float(value[0]), float(value[1]), float(value[2])]


def main() -> int:
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "renderer": "RaytracedLighting",
            "extra_args": ["--enable", "isaacsim.asset.gen.conveyor"],
        }
    )
    result: dict[str, object] = {"status": "FAILED", "cardbox_usd": CARDBOX_USD}
    try:
        import omni.timeline
        import omni.usd
        from pxr import Gf, UsdGeom, UsdPhysics
        from isaacsim.asset.gen.conveyor.impl.conveyor import create_conveyor_belt
        from isaacsim.core.utils.stage import add_reference_to_stage
        from actors.physics import configure_dynamic_rigid_body

        stage = omni.usd.get_context().get_stage()
        stage.DefinePrim("/World", "Xform")
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        belt = _belt(stage)
        carton = add_reference_to_stage(CARDBOX_USD, "/World/CardBox")
        UsdGeom.XformCommonAPI(carton).SetTranslate(Gf.Vec3d(-0.80, 0.0, 0.42))
        collision_shapes = configure_dynamic_rigid_body(carton, mass_kg=1.2)
        node = create_conveyor_belt(stage, belt, prim_name="ConveyorGraph")
        node.GetAttribute("inputs:direction").Set(Gf.Vec3f(1.0, 0.0, 0.0))
        velocity = node.GetParent().GetAttribute("graph:variable:Velocity")
        velocity.Set(0.35)
        for _ in range(16):
            app.update()
        initial = _position(carton)
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        for _ in range(150):
            app.update()
        final = _position(carton)
        timeline.stop()
        displacement = final[0] - initial[0]
        result.update(
            {
                "collision_shapes": collision_shapes,
                "initial_position": [round(v, 5) for v in initial],
                "final_position": [round(v, 5) for v in final],
                "x_displacement_m": round(displacement, 5),
                "graph_velocity_mps": float(velocity.Get()),
                "carton_schemas": list(carton.GetAppliedSchemas()),
            }
        )
        result["status"] = "PASS" if collision_shapes > 0 and displacement > 0.08 else "FAIL_NO_CARDBOX_TRANSPORT"
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        app.close()
    print(f"CONVEYOR_CARDBOX_PHYSICS={result['status']}")
    print(f"RESULT_PATH={OUTPUT / 'result.json'}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
