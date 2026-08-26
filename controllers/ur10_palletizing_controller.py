"""Adapter boundary for NVIDIA's UR10 manipulator stack.

The official ``SingleManipulator``/``SurfaceGripper`` objects are optional in
the minimal container. The adapter attempts that path first, and exposes a
kinematic mode when the UR10 USD or extension is not available. This keeps the
scenario executable while making the validation mode explicit.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np


class UR10PalletizingController:
    def __init__(self, name: str, definition: dict) -> None:
        self.name = name
        self.definition = definition
        self.mode = "uninitialized"
        self.robot = None
        self.gripper = None
        self._target = None
        self._place_target = None
        self._pick_position = None
        self._pick_place = None
        self._articulation_controller = None
        self._runtime_initialized = False
        self._initial_joint_positions: np.ndarray | None = None
        self.max_joint_delta_rad = 0.0
        self._forward_trace_printed = False
        self._world_runtime_initialized = False
        self._base_position = np.zeros(3, dtype=np.float64)
        self.end_effector_offset_z_m = float(definition.get("end_effector_offset_z_m", 0.02))

    def _asset_candidates(self) -> list[str]:
        explicit = self.definition.get("usd")
        return [
            str(explicit) if explicit else "",
            "/assets/Isaac/6.0/Isaac/Robots/UniversalRobots/ur10/ur10.usd",
            "/isaac-sim/exts/isaacsim.asset.transformer.rules/data/tests/ur10e/ur10e.usd",
        ]

    def initialize(self, stage, prim_path: str, position) -> None:
        from actors.geometry import add_reference

        asset = next((candidate for candidate in self._asset_candidates() if candidate and Path(candidate).is_file()), None)
        if asset is None:
            self.mode = "kinematic_fallback"
            return
        add_reference(stage, asset, prim_path)
        from actors.geometry import set_pose

        set_pose(stage.GetPrimAtPath(prim_path), position)
        self._base_position = np.asarray(position, dtype=np.float64)
        try:
            robot_prim = stage.GetPrimAtPath(prim_path)
            variants = robot_prim.GetVariantSet("Gripper") if robot_prim.IsValid() else None
            if variants and variants.IsValid():
                for preferred in ("Short_Suction", "short_suction", "ShortSuction"):
                    if preferred in variants.GetVariantNames():
                        variants.SetVariantSelection(preferred)
                        break
            from isaacsim.robot.manipulators import SingleManipulator
            from isaacsim.robot.manipulators.grippers import SurfaceGripper

            gripper = SurfaceGripper(
                end_effector_prim_path=f"{prim_path}/ee_link",
                surface_gripper_path=f"{prim_path}/ee_link/SurfaceGripper",
            )
            self.gripper = gripper
            self.robot = SingleManipulator(
                prim_path=prim_path,
                name=self.name,
                end_effector_prim_path=f"{prim_path}/ee_link",
                gripper=gripper,
            )
            # CUDA articulation views do not exist until World.reset(). The
            # legacy wrapper tries to coerce defaults to NumPy before that
            # point, so defer state assignment for GPU scenarios.
            from isaacsim.core.simulation_manager import SimulationManager

            if not SimulationManager.get_physics_sim_device().startswith("cuda"):
                self.robot.set_joints_default_state(positions=self._home_joint_positions())
                self.gripper.set_default_state(opened=True)
            self.mode = "isaac_single_manipulator_surface_gripper"
        except Exception as exc:
            print(f"[WARN] SurfaceGripper adapter unavailable: {exc}")
            self.mode = "usd_kinematic_adapter"

    def set_target(self, position) -> None:
        self._target = tuple(float(v) for v in position)
        self._place_target = self._target

    def set_transfer_clearance(self, clearance_m: float) -> None:
        """Raise the intermediate horizontal carry target above obstacles."""
        if self._target is None:
            return
        self._place_target = (
            self._target[0],
            self._target[1],
            self._target[2] + max(0.0, float(clearance_m)),
        )

    def reset_cycle(self, approach_height_m: float) -> None:
        if self._pick_place is not None:
            self._pick_place.reset(end_effector_initial_height=float(approach_height_m))

    @property
    def gripper_closed(self) -> bool:
        try:
            return bool(self.gripper is not None and self.gripper.is_closed())
        except Exception:
            return False

    def try_close_gripper(self) -> bool:
        if self.gripper is None:
            return False
        self.gripper.close()
        return self.gripper_closed

    def open_gripper(self) -> None:
        if self.gripper is not None:
            self.gripper.open()

    def initialize_runtime(self) -> None:
        """Bind PhysX articulation and the official UR10 pick/place policy."""
        if self.mode != "isaac_single_manipulator_surface_gripper" or self.robot is None:
            return
        if self._runtime_initialized:
            return
        if not self._world_runtime_initialized:
            self.robot.initialize()
        home = self._home_joint_positions()
        # This is the official UR10 pickup example's known, collision-free
        # configuration.  It also makes articulation-drive verification
        # meaningful: motion is measured relative to a defined joint state.
        if not self._world_runtime_initialized:
            self.robot.set_joints_default_state(positions=self._backend_joint_positions())
            self.robot.set_joint_positions(positions=home)
            self.gripper.set_default_state(opened=True)
            self.robot.post_reset()
        from isaacsim.robot.manipulators.examples.universal_robots.controllers.pick_place_controller import (
            PickPlaceController,
        )

        self._articulation_controller = self.robot.get_articulation_controller()
        # The NVIDIA UR10 example is a NumPy/SciPy controller.  Its constructor
        # asks the articulation for a world pose, while a CUDA PhysX view
        # returns torch tensors.  Convert only that constructor-time pose read
        # to host NumPy; the live articulation API remains untouched for the
        # rest of simulation and the Spot policy continues on its own backend.
        original_get_world_pose = self.robot.get_world_pose

        def get_world_pose_as_numpy():
            position, orientation = original_get_world_pose()
            return self._to_numpy(position), self._to_numpy(orientation)

        self.robot.get_world_pose = get_world_pose_as_numpy
        try:
            self._pick_place = PickPlaceController(
                name=f"{self.name}_pick_place",
                gripper=self.gripper,
                robot_articulation=self.robot,
            )
        finally:
            self.robot.get_world_pose = original_get_world_pose
        self._pick_place.reset()
        self._initial_joint_positions = home.copy()
        self._runtime_initialized = True

    def mark_world_runtime_initialized(self) -> None:
        """World.reset already built this manipulator's tensor/runtime views."""
        self._world_runtime_initialized = True
        # World.reset builds the articulation view from the USD root and can
        # leave a referenced robot at the origin. Re-apply the authored
        # workcell pose through the articulation API so the visual links,
        # PhysX body and controller share one world frame.
        if self.robot is not None:
            self.robot.set_world_pose(position=self._base_position)
        self.gripper.set_default_state(opened=True)

    @staticmethod
    def _home_joint_positions() -> np.ndarray:
        return np.array(
            [-np.pi / 2.0, -np.pi / 2.0, -np.pi / 2.0, -np.pi / 2.0, np.pi / 2.0, 0.0],
            dtype=np.float64,
        )

    def _backend_joint_positions(self):
        """Use the container expected by Isaac's active tensor backend."""
        from isaacsim.core.simulation_manager import SimulationManager

        home = self._home_joint_positions()
        if SimulationManager.get_physics_sim_device().startswith("cuda"):
            from isaacsim.core.deprecation_manager import import_module

            torch = import_module("torch")
            return torch.tensor(home, dtype=torch.float32, device="cuda:0")
        return home

    @staticmethod
    def _to_numpy(value):
        """Normalize Warp/Torch/NumPy tensor values for legacy RMPflow."""
        try:
            import warp as wp

            return wp.to_torch(value).detach().cpu().numpy()
        except Exception:
            pass
        if hasattr(value, "detach"):
            return value.detach().cpu().numpy()
        if hasattr(value, "numpy"):
            try:
                return value.numpy()
            except Exception:
                pass
        return np.asarray(value)

    @property
    def runtime_ready(self) -> bool:
        return self._runtime_initialized and self._pick_place is not None

    @property
    def controller_event(self) -> int:
        if self._pick_place is None:
            return -1
        return int(self._pick_place.get_current_event())

    def step_pick_place(self) -> bool:
        if not self.runtime_ready or self._pick_position is None or self._target is None:
            return False
        if not self._forward_trace_printed:
            print(f"[UR10_POLICY_TRACE] reading joint state pick={self._pick_position} place={self._target}")
        current = np.asarray(self._to_numpy(self.robot.get_joint_positions()), dtype=np.float64)
        if current.ndim > 1:
            current = current[0]
        if self._initial_joint_positions is not None and current.shape == self._initial_joint_positions.shape:
            self.max_joint_delta_rad = max(
                self.max_joint_delta_rad,
                float(np.max(np.abs(current - self._initial_joint_positions))),
            )
        if not self._forward_trace_printed:
            print(f"[UR10_POLICY_TRACE] forward current_joints={current.round(4).tolist()}")
        action = self._pick_place.forward(
            picking_position=np.asarray(self._pick_position, dtype=np.float64),
            placing_position=np.asarray(self._place_target or self._target, dtype=np.float64),
            current_joint_positions=current,
            end_effector_offset=np.array([0.0, 0.0, self.end_effector_offset_z_m]),
        )
        if not self._forward_trace_printed:
            self._forward_trace_printed = True
            print("[UR10_POLICY_TRACE] forward returned action")
        self._articulation_controller.apply_action(action)
        return bool(self._pick_place.is_done())

    def hold_end_effector_target(self, position) -> None:
        """Keep the current pick/place phase closed while RMPflow converges.

        NVIDIA's tutorial state machine advances phases by elapsed controller
        time. A production task must additionally gate suction close/open on
        measured Cartesian error, so this adapter reuses the exact RMPflow
        c-space controller without advancing the tutorial event counter.
        """
        if not self.runtime_ready:
            return
        from isaacsim.core.utils.rotations import euler_angles_to_quat

        target = np.asarray(position, dtype=np.float64).copy()
        target[2] += self.end_effector_offset_z_m
        action = self._pick_place._cspace_controller.forward(
            target_end_effector_position=target,
            target_end_effector_orientation=euler_angles_to_quat(np.array([0.0, np.pi / 2.0, 0.0])),
        )
        self._articulation_controller.apply_action(action)

    def close(self) -> None:
        return None
