"""Verify a dynamic carton is transported by Isaac Sim's official conveyor graph."""

from __future__ import annotations

import json
from pathlib import Path


OUTPUT = Path("/workspace/warehouse_demo/output/conveyor_physics_smoke")


def _cube(stage, path: str, position, scale, dynamic: bool):
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr().Set(1.0)
    transform = UsdGeom.XformCommonAPI(cube)
    transform.SetTranslate(Gf.Vec3d(*position))
    transform.SetScale(Gf.Vec3f(*scale))
    prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    body = UsdPhysics.RigidBodyAPI.Apply(prim)
    body.CreateKinematicEnabledAttr().Set(not dynamic)
    if dynamic:
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(1.2)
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
    result: dict[str, object] = {"status": "FAILED"}
    try:
        import omni.timeline
        import omni.usd
        from pxr import Gf, UsdPhysics
        from isaacsim.asset.gen.conveyor.impl.conveyor import create_conveyor_belt

        stage = omni.usd.get_context().get_stage()
        stage.DefinePrim("/World", "Xform")
        UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        belt = _cube(stage, "/World/Conveyor/Belt", (0.0, 0.0, 0.0), (3.0, 1.0, 0.20), dynamic=False)
        carton = _cube(stage, "/World/Carton", (-0.80, 0.0, 0.34), (0.30, 0.30, 0.30), dynamic=True)
        node = create_conveyor_belt(stage, belt, prim_name="ConveyorGraph")
        node.GetAttribute("inputs:direction").Set(Gf.Vec3f(1.0, 0.0, 0.0))
        graph_velocity = node.GetParent().GetAttribute("graph:variable:Velocity")
        graph_velocity.Set(0.35)
        for _ in range(10):
            app.update()
        initial = _position(carton)
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        for _ in range(120):
            app.update()
        final = _position(carton)
        timeline.stop()
        displacement = final[0] - initial[0]
        result.update(
            {
                "initial_position": [round(v, 5) for v in initial],
                "final_position": [round(v, 5) for v in final],
                "x_displacement_m": round(displacement, 5),
                "graph_velocity_mps": float(graph_velocity.Get()),
                "belt_schemas": list(belt.GetAppliedSchemas()),
                "carton_schemas": list(carton.GetAppliedSchemas()),
            }
        )
        result["status"] = "PASS" if displacement > 0.08 else "FAIL_NO_PHYSICS_TRANSPORT"
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        app.close()
    print(f"CONVEYOR_PHYSICS={result['status']}")
    print(f"RESULT_PATH={OUTPUT / 'result.json'}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
