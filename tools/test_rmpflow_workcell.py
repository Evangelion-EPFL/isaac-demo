"""Time the official UR10 RMPflow construction in the business workcell stage."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np


ROOT = Path("/workspace/warehouse_demo")
OUT = ROOT / "output/rmpflow_workcell_smoke"
UR10_USD = "/assets/Isaac/6.0/Isaac/Robots/UniversalRobots/ur10/ur10.usd"


def main() -> int:
    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": True,
        "renderer": "RaytracedLighting",
        "extra_args": ["--enable", "isaacsim.robot.manipulators.examples"],
    })
    result: dict[str, object] = {"status": "FAILED"}
    try:
        import omni.timeline
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.robot.manipulators import SingleManipulator
        from isaacsim.robot.manipulators.examples.universal_robots.controllers.pick_place_controller import PickPlaceController
        from isaacsim.robot.manipulators.grippers import SurfaceGripper
        from pxr import Gf, UsdGeom

        stage = omni.usd.get_context().get_stage()
        stage.GetRootLayer().subLayerPaths.append(str(ROOT / "assets/warehouse_sdg_stage.usda"))
        for _ in range(12):
            app.update()
        prim = add_reference_to_stage(UR10_USD, "/World/Workcell/Ur10_01")
        UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(-4.0, 0.85, 0.42))
        prim.GetVariantSet("Gripper").SetVariantSelection("Short_Suction")
        gripper = SurfaceGripper(
            end_effector_prim_path="/World/Workcell/Ur10_01/ee_link",
            surface_gripper_path="/World/Workcell/Ur10_01/ee_link/SurfaceGripper",
        )
        robot = SingleManipulator(
            prim_path="/World/Workcell/Ur10_01",
            name="workcell_ur10",
            end_effector_prim_path="/World/Workcell/Ur10_01/ee_link",
            gripper=gripper,
        )
        robot.set_joints_default_state(positions=np.array([-np.pi / 2] * 4 + [np.pi / 2, 0.0]))
        gripper.set_default_state(opened=True)
        world = World(stage_units_in_meters=1.0, physics_dt=0.002, rendering_dt=0.02)
        world.scene.add(robot)
        t_reset = time.perf_counter()
        world.reset()
        reset_seconds = time.perf_counter() - t_reset
        t_controller = time.perf_counter()
        controller = PickPlaceController(name="workcell_pick_place", gripper=gripper, robot_articulation=robot)
        controller_seconds = time.perf_counter() - t_controller
        world.play()
        action = controller.forward(
            picking_position=np.array([-3.62, -0.10, 0.60]),
            placing_position=np.array([-3.8, 1.8, 0.38]),
            current_joint_positions=np.asarray(robot.get_joint_positions(), dtype=np.float64),
            end_effector_offset=np.array([0.0, 0.0, 0.02]),
        )
        robot.get_articulation_controller().apply_action(action)
        result.update({
            "status": "PASS",
            "world_reset_seconds": round(reset_seconds, 3),
            "pick_place_constructor_seconds": round(controller_seconds, 3),
            "controller_event": int(controller.get_current_event()),
        })
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        OUT.mkdir(parents=True, exist_ok=True)
        (OUT / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        app.close()
    print(json.dumps(result, indent=2))
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
