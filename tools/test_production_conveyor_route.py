"""Smoke-test the production conveyor geometry with one authored carton."""

from __future__ import annotations

import json
import sys
from pathlib import Path


ROOT = Path("/workspace/warehouse_demo")
sys.path.insert(0, str(ROOT))
OUTPUT = ROOT / "output/production_conveyor_route_smoke"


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
        from actors.box_actor import BoxActor
        from actors.conveyor_actor import ConveyorActor
        from pxr import UsdPhysics

        stage = omni.usd.get_context().get_stage()
        stage.DefinePrim("/World", "Xform")
        stage.DefinePrim("/World/Workcell", "Xform")
        UsdPhysics.Scene.Define(stage, "/physicsScene")
        conveyor = ConveyorActor(
            "conveyor_01",
            {
                "position": [-4.4, -0.1, 0.72],
                "length_m": 2.0,
                "width_m": 1.2,
                "speed_mps": 0.35,
                "pickup_zone": [-3.75, -0.1, 0.60],
                "use_official_graph": True,
            },
        )
        carton = BoxActor(
            "box_01",
            {
                "usd": "/assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd",
                "position": [-5.25, -0.1, 0.615],
                "pickup_position": [-3.75, -0.1, 0.615],
                "dynamic_physics": True,
                "mass_kg": 1.2,
            },
        )
        carton.bind_conveyor(conveyor)
        conveyor.initialize()
        carton.initialize()
        for _ in range(16):
            app.update()
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        conveyor.start()
        carton.start_conveyor()
        samples: list[list[float]] = []
        for index in range(300):
            app.update()
            conveyor.update(1.0 / 60.0, index / 60.0)
            carton.update(1.0 / 60.0, index / 60.0)
            if index % 15 == 0:
                samples.append([round(float(v), 5) for v in carton.position])
            if carton.entered_pickup:
                break
        timeline.stop()
        initial = samples[0]
        final = [round(float(v), 5) for v in carton.position]
        max_y_drift = max(abs(sample[1] - initial[1]) for sample in samples)
        max_z_drop = max(0.0, initial[2] - min(sample[2] for sample in samples))
        roller_mount = stage.GetPrimAtPath("/World/Workcell/Conveyor_01/RollerMount_0")
        roller = stage.GetPrimAtPath("/World/Workcell/Conveyor_01/RollerMount_0/Roller")
        result.update(
            {
                "initial_position": initial,
                "final_position": final,
                "x_displacement_m": round(final[0] - initial[0], 5),
                "max_y_drift_m": round(max_y_drift, 5),
                "max_z_drop_m": round(max_z_drop, 5),
                "entered_pickup": carton.entered_pickup,
                "belt_top_z": round(conveyor.belt_top_z, 5),
                "roller_mount_valid": roller_mount.IsValid(),
                "roller_valid": roller.IsValid(),
                "samples": samples,
            }
        )
        result["status"] = (
            "PASS"
            if carton.entered_pickup
            and final[0] - initial[0] > 1.20
            and max_y_drift < 0.08
            and max_z_drop < 0.05
            and roller_mount.IsValid()
            and roller.IsValid()
            else "FAIL_ROUTE_PHYSICS"
        )
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        app.close()
    print(f"PRODUCTION_CONVEYOR_ROUTE={result['status']}")
    print(f"RESULT_PATH={OUTPUT / 'result.json'}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
