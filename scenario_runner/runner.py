"""Isaac Sim application lifecycle and the mission execution loop."""

from __future__ import annotations

import math
import json
import os
import shutil
import time
from pathlib import Path
from typing import Any

from recording.trajectory_recorder import TrajectoryRecorder
from recording.video_recorder import VideoRecorder
from scenario_runner.actor_manager import ActorManager
from scenario_runner.condition_manager import ConditionManager
from scenario_runner.config import load_scenario
from scenario_runner.event_manager import EventManager
from scenario_runner.metric_manager import MetricManager
from scenario_runner.scene_builder import WarehouseSceneBuilder
from scenario_runner.task_manager import TaskManager
from sensors.replicator_manager import ReplicatorManager


class ScenarioRunner:
    def __init__(self, scenario_path: Path, output_dir: Path | None, headless: bool) -> None:
        self.scenario_path = scenario_path.resolve()
        self.scenario = load_scenario(self.scenario_path)
        self.headless = headless
        self.output_dir = output_dir or self._default_output_dir()

    def _default_output_dir(self) -> Path:
        scenario_name = self.scenario["scenario"]["name"]
        stamp = time.strftime("%Y%m%d_%H%M%S")
        return self.scenario_path.parent.parent / "output" / f"{scenario_name}_{stamp}"

    def run(self) -> int:
        environment = dict(self.scenario["environment"])
        runtime_override = os.environ.get("WAREHOUSE_RUNTIME_USD")
        if runtime_override:
            environment["usd"] = runtime_override
        required_files = self.scenario.get("assets", {}).get("required_files", [])
        asset_policy = self.scenario.get("assets", {})
        scene_builder = WarehouseSceneBuilder(environment["usd"], required_files)
        scene_builder.validate()
        self.output_dir.mkdir(parents=True, exist_ok=False)
        shutil.copy2(self.scenario_path, self.output_dir / "scenario.yaml")
        if runtime_override:
            (self.output_dir / "runtime_environment.json").write_text(
                json.dumps(
                    {
                        "scenario_environment_usd": self.scenario["environment"]["usd"],
                        "runtime_usd_override": runtime_override,
                        "reason": "deterministic geometry render fallback; retain Full Warehouse as authored scenario",
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
        tree_manifest = {
            "type": "Sequence",
            "name": "MissionSequence",
            "children": [
                {
                    "type": "TaskLeaf",
                    "id": task["id"],
                    "task_type": task["type"],
                    "actor": task.get("actor"),
                    "business_zone": task.get("business_zone"),
                }
                for task in self.scenario.get("tasks", [])
            ],
        }
        (self.output_dir / "behavior_tree.json").write_text(
            json.dumps(tree_manifest, indent=2, ensure_ascii=True) + "\n", encoding="utf-8"
        )

        simulation = self.scenario.get("simulation", {})
        recording = self.scenario.get("recording", {})
        physics_dt = float(simulation.get("physics_dt", 0.002))
        app_dt = float(simulation.get("app_dt", 0.02))
        device = str(simulation.get("device", "cuda"))
        use_native_physics_device = bool(simulation.get("use_native_physics_device", False))
        max_duration_s = float(simulation.get("max_duration_seconds", 60.0))
        capture_hz = int(recording.get("capture_hz", 10))
        capture_period_s = 1.0 / capture_hz
        render_simulation = bool(simulation.get("render_simulation", True))
        # World.reset() is useful for binding the official manipulator views,
        # but the retained warehouse baseline uses SimulationApp.update() as
        # its stage driver. Keep those concerns independently configurable.
        use_world_step = bool(simulation.get("world_step", False))

        simulation_app = None

        from isaacsim import SimulationApp

        app_config = {
                "headless": self.headless,
                "renderer": simulation.get("renderer", "RaytracedLighting"),
                "width": recording.get("resolution", [1280, 720])[0],
                "height": recording.get("resolution", [1280, 720])[1],
        }
        if simulation.get("extra_args"):
            app_config["extra_args"] = list(simulation["extra_args"])
        simulation_app = SimulationApp(app_config)
        events = EventManager(self.output_dir / "events.jsonl")
        trajectory = TrajectoryRecorder(self.output_dir / "trajectory.csv")
        spot_spawn = self.scenario["actors"]["spot"]["spawn"]["position"]
        metrics = MetricManager(self.scenario["tasks"], spot_spawn)
        sensors: ReplicatorManager | None = None
        timeline = None
        world = None
        actors: ActorManager | None = None
        status, failure_reason, sim_time_s = "FAILED", "initialization failed", 0.0

        try:
            self._configure_simulation(physics_dt, app_dt, device, use_native_physics_device)
            asset_report = scene_builder.dependency_report()
            (self.output_dir / "assets_status.json").write_text(
                json.dumps(asset_report, indent=2, ensure_ascii=True) + "\n", encoding="utf-8"
            )
            if asset_report["unresolved"]:
                from scenario_runner.scene_builder import AssetDependencyError

                if not asset_policy.get("allow_unresolved", False):
                    raise AssetDependencyError(
                        f"Warehouse asset pack is incomplete: unresolved={asset_report['unresolved']}. "
                        f"First missing asset: {asset_report['unresolved_sample'][0]}"
                    )
                max_unresolved = int(asset_policy.get("max_unresolved", 0))
                if asset_report["unresolved"] > max_unresolved:
                    raise AssetDependencyError(
                        f"Partial asset policy limit exceeded: unresolved={asset_report['unresolved']} "
                        f"> max_unresolved={max_unresolved}"
                    )
                asset_report["status"] = "PARTIAL"
                (self.output_dir / "assets_status.json").write_text(
                    json.dumps(asset_report, indent=2, ensure_ascii=True) + "\n", encoding="utf-8"
                )
            scene_builder.load(simulation_app)
            import omni.usd

            # A physics scene must exist before assigning its fixed time step.
            # Setting the dt earlier lets SimulationManager manufacture a scene
            # detached from the composed runtime stage, which leaves conveyor
            # surface velocity and dynamic cartons inactive in this runner.
            self._configure_stage_physics(physics_dt)
            scene_builder.validate_core_prims(
                omni.usd.get_context().get_stage(), asset_policy.get("required_prims", [])
            )
            actors = ActorManager(
                self.scenario["actors"],
                device,
                spot_device=str(simulation.get("spot_device", device)),
            )
            actors.spawn_all()
            actors.initialize()
            from actors.physics import inventory

            (self.output_dir / "physics_inventory.json").write_text(
                json.dumps(inventory(omni.usd.get_context().get_stage()), indent=2, ensure_ascii=True) + "\n",
                encoding="utf-8",
            )
            if simulation.get("use_world_reset", False):
                world = self._reset_world_for_manipulators(simulation_app, physics_dt, app_dt, actors)
            self._register_policy_callbacks(actors)

            # Controller smoke scenarios can explicitly disable all image
            # products.  Avoid creating Replicator render products in that
            # case; this keeps a physics/RMPflow test focused and fast while
            # production scenarios still initialize every configured camera.
            capture_enabled = bool(
                recording.get("rgb", False)
                or recording.get("depth", False)
                or recording.get("semantic_segmentation", False)
                or recording.get("capture_roles")
                or recording.get("make_video", False)
            )
            if capture_enabled:
                sensors = ReplicatorManager(recording, self.output_dir)
                sensors.initialize()

            import omni.timeline

            timeline = omni.timeline.get_timeline_interface()
            timeline.play()
            warmup_steps = math.ceil(float(simulation.get("warmup_seconds", 2.0)) / app_dt)
            for _ in range(warmup_steps):
                if world is not None and use_world_step:
                    world.step(render=render_simulation)
                else:
                    simulation_app.update()

            events.emit(0.0, "SCENARIO_START", scenario=self.scenario["scenario"]["name"])
            task_manager = TaskManager(self.scenario["tasks"], actors, events, metrics)
            conditions = ConditionManager(self.scenario.get("failure", []), actors)
            next_capture_s = 0.0
            status, failure_reason = "RUNNING", None

            while status == "RUNNING":
                if world is not None and use_world_step:
                    world.step(render=render_simulation)
                else:
                    simulation_app.update()
                sim_time_s += app_dt
                if actors is not None:
                    actors.update(app_dt, sim_time_s)
                events.set_time(sim_time_s)
                task_manager.tick(sim_time_s, app_dt)

                spot = actors.get("spot")
                position, orientation = spot.pose()
                metrics.observe_pose(position, orientation, app_dt)

                failure_reason = conditions.failure_reason(sim_time_s)
                if failure_reason:
                    status = "FAILED"
                    events.emit(sim_time_s, "SCENARIO_FAILED", reason=failure_reason)
                    break
                if task_manager.is_failed:
                    status, failure_reason = "FAILED", f"behavior tree failed at task {task_manager.active_task_id}"
                    events.emit(sim_time_s, "SCENARIO_FAILED", reason=failure_reason)
                    break
                if sim_time_s >= max_duration_s:
                    status, failure_reason = "FAILED", f"runner timeout after {max_duration_s} seconds"
                    events.emit(sim_time_s, "SCENARIO_FAILED", reason=failure_reason)
                    break
                if task_manager.is_complete:
                    status = "SUCCESS"
                    events.emit(sim_time_s, "SCENARIO_SUCCESS")
                    break
                if sim_time_s + 1e-9 >= next_capture_s:
                    if sensors is not None:
                        sensors.capture(task_manager.active_task_id, actors)
                    trajectory.record(sim_time_s, position, orientation, task_manager.active_task_id)
                    next_capture_s += capture_period_s

        except Exception as exc:
            import traceback

            traceback.print_exc()
            status = "FAILED"
            failure_reason = f"{type(exc).__name__}: {exc}"
            events.emit(sim_time_s, "SCENARIO_FAILED", reason=failure_reason)
            print(f"[ERROR] {failure_reason}")
        finally:
            if timeline is not None:
                timeline.stop()
            if actors is not None:
                actors.close()
            if sensors is not None:
                sensors.close()
            trajectory.close()
            events.close()
            report = metrics.build_report(
                status, sim_time_s, failure_reason, self.scenario.get("evaluation", {})
            )
            MetricManager.write(self.output_dir / "scenario_result.json", report)
            if simulation_app is not None:
                simulation_app.close()
            if status == "SUCCESS" and recording.get("make_video", False):
                # Kit/Replicator can finish disk writes during app shutdown.
                # Encode only after close so the last RGB frame is present.
                made_video = VideoRecorder.assemble(self.output_dir, capture_hz)
                print(f"[VIDEO] {'created demo.mp4' if made_video else 'ffmpeg unavailable or no RGB frames'}")

        print(f"[RESULT] status={status} output={self.output_dir}")
        return 0 if status == "SUCCESS" else 1

    @staticmethod
    def _configure_simulation(
        physics_dt: float, app_dt: float, device: str, use_native_physics_device: bool
    ) -> None:
        import carb.settings
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.core.simulation_manager import SimulationManager

        carb.settings.get_settings().set("rtx/post/dlss/execMode", 2)
        if not use_native_physics_device:
            SimulationManager.set_physics_sim_device(device)
        RenderingManager.set_dt(app_dt)

    @staticmethod
    def _configure_stage_physics(physics_dt: float) -> None:
        """Bind the composed stage's sole PhysX scene before timeline playback."""
        import omni.usd
        from isaacsim.core.simulation_manager import SimulationManager

        stage = omni.usd.get_context().get_stage()
        scene_paths = [
            prim.GetPath().pathString
            for prim in stage.Traverse()
            if prim.GetTypeName() == "PhysicsScene"
        ]
        if scene_paths != ["/physicsScene"]:
            raise RuntimeError(
                "Expected exactly one runtime physics scene at /physicsScene; "
                f"found {scene_paths}"
            )
        SimulationManager.set_default_physics_scene("/physicsScene")
        SimulationManager.set_physics_dt(physics_dt, physics_scene="/physicsScene")
        configured_dt = SimulationManager.get_physics_dt("/physicsScene")
        print(f"[PHYSICS] scene=/physicsScene dt={configured_dt:.6f} device={SimulationManager.get_physics_sim_device()}")

    @staticmethod
    def _reset_world_for_manipulators(simulation_app: object, physics_dt: float, app_dt: float, actors: ActorManager):
        """Match NVIDIA's UR10 sample initialization before binding controllers."""
        from isaacsim.core.api import World

        # Let USD references and surface-gripper schemas settle before World
        # builds its articulation/tensor views. This is the order used by the
        # shipped UR10 pickup sample.
        for _ in range(12):
            simulation_app.update()
        world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=app_dt)
        for actor in actors.actors.values():
            robot = getattr(getattr(actor, "controller", None), "robot", None)
            if robot is not None:
                # SingleManipulator must be owned by World.scene before reset;
                # otherwise its tensor/articulation view is never initialized.
                world.scene.add(robot)
        world.reset()
        for actor in actors.actors.values():
            controller = getattr(actor, "controller", None)
            if controller is not None and hasattr(controller, "mark_world_runtime_initialized"):
                controller.mark_world_runtime_initialized()
        print("[PHYSICS] World.reset completed for manipulator initialization")
        return world

    @staticmethod
    def _register_policy_callbacks(actors: ActorManager) -> None:
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.simulation_manager.impl.isaac_events import IsaacEvents

        def on_physics_step(step_size: float, context: Any) -> None:
            for actor in actors.actors.values():
                if hasattr(actor, "policy_controller"):
                    actor.policy_controller.physics_step(step_size, context)

        SimulationManager.register_callback(on_physics_step, IsaacEvents.POST_PHYSICS_STEP)
