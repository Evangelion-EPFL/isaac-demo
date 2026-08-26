"""Verify the official UR10 articulation drive without warehouse rendering.

This deliberately mirrors NVIDIA's ``ur10_pick_up.py`` setup.  It is a gate
for the business scenario: a visible UR10 USD is insufficient unless joint
state changes after an ``ArticulationController.apply_action`` call.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np


OUTPUT = Path("/workspace/warehouse_demo/output/ur10_articulation_smoke")
UR10_USD = "/assets/Isaac/6.0/Isaac/Robots/UniversalRobots/ur10/ur10.usd"


def main() -> int:
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "renderer": "RaytracedLighting",
            "extra_args": ["--enable", "isaacsim.robot.manipulators.examples"],
        }
    )
    result: dict[str, object] = {"status": "FAILED", "usd": UR10_USD}
    try:
        from isaacsim.core.api.objects import VisualCuboid
        from isaacsim.core.api.world import World
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.robot.manipulators import SingleManipulator
        from isaacsim.robot.manipulators.examples.universal_robots.controllers.pick_place_controller import (
            PickPlaceController,
        )
        from isaacsim.robot.manipulators.grippers import SurfaceGripper
        from pxr import Gf, UsdGeom

        world = World(stage_units_in_meters=1.0)
        prim = add_reference_to_stage(usd_path=UR10_USD, prim_path="/World/UR10")
        base = np.array([float(value) for value in os.environ.get("UR10_SMOKE_BASE", "0,0,0").split(",")])
        UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(*base))
        prim.GetVariantSet("Gripper").SetVariantSelection("Short_Suction")
        gripper = SurfaceGripper(
            end_effector_prim_path="/World/UR10/ee_link",
            surface_gripper_path="/World/UR10/ee_link/SurfaceGripper",
        )
        ur10 = world.scene.add(
            SingleManipulator(
                prim_path="/World/UR10",
                name="ur10_drive_smoke",
                end_effector_prim_path="/World/UR10/ee_link",
                gripper=gripper,
            )
        )
        home = np.array([-np.pi / 2, -np.pi / 2, -np.pi / 2, -np.pi / 2, np.pi / 2, 0.0])
        ur10.set_joints_default_state(positions=home)
        gripper.set_default_state(opened=True)
        cube = world.scene.add(
            VisualCuboid(
                prim_path="/World/PickCarton",
                name="pick_carton",
                position=base + np.array([0.30, 0.30, 0.15]),
                scale=np.array([0.10, 0.10, 0.10]),
                color=np.array([0.72, 0.39, 0.16]),
            )
        )
        for _ in range(12):
            app.update()
        world.reset()
        controller = PickPlaceController(name="ur10_drive_smoke_policy", gripper=gripper, robot_articulation=ur10)
        articulation = ur10.get_articulation_controller()
        world.play()
        initial = np.asarray(ur10.get_joint_positions(), dtype=np.float64)
        max_delta = 0.0
        event_trace: list[int] = []
        steps = int(os.environ.get("UR10_SMOKE_STEPS", "40"))
        for _ in range(steps):
            world.step(render=False)
            action = controller.forward(
                picking_position=cube.get_local_pose()[0],
                placing_position=base + np.array([0.70, 0.30, 0.10]),
                current_joint_positions=np.asarray(ur10.get_joint_positions(), dtype=np.float64),
                end_effector_offset=np.array([0.0, 0.0, 0.02]),
            )
            articulation.apply_action(action)
            current = np.asarray(ur10.get_joint_positions(), dtype=np.float64)
            max_delta = max(max_delta, float(np.max(np.abs(current - initial))))
            event = int(controller.get_current_event())
            if not event_trace or event != event_trace[-1]:
                event_trace.append(event)
        final = np.asarray(ur10.get_joint_positions(), dtype=np.float64)
        result.update(
            {
                "initial_joint_positions": initial.round(6).tolist(),
                "final_joint_positions": final.round(6).tolist(),
                "max_joint_delta_rad": round(max_delta, 6),
                "policy_events": event_trace,
                "controller_done": bool(controller.is_done()),
                "steps": steps,
            }
        )
        result["status"] = "PASS" if max_delta > 0.03 else "FAIL_NO_ARTICULATION_MOTION"
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        app.close()
    print(f"UR10_ARTICULATION_DRIVE={result['status']}")
    print(f"RESULT_PATH={OUTPUT / 'result.json'}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
