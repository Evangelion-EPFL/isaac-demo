"""Adapter around Isaac Sim's SpotFlatTerrainPolicy.

The policy is responsible only for stable locomotion. This module deliberately
accepts body-frame velocity commands from the waypoint controller rather than
embedding mission decisions in the low-level policy callback.
"""

from __future__ import annotations

from typing import Any


class SpotPolicyController:
    def __init__(self, prim_path: str, position: tuple[float, float, float], device: str) -> None:
        from isaacsim.core.deprecation_manager import import_module
        import isaacsim.robot.policy.examples.robots.spot as spot_module

        asset_root = "/assets/Isaac/6.0"
        # Isaac Sim 6.0 probes the online default asset root unconditionally in
        # SpotFlatTerrainPolicy.__init__. Keep the official controller, but bind
        # that probe and every asset argument to the validated local asset tree.
        spot_module.get_assets_root_path = lambda: asset_root
        SpotFlatTerrainPolicy = spot_module.SpotFlatTerrainPolicy

        self._torch = import_module("torch")
        self._device = device
        # A zero command must exist before the first physics callback: the
        # simulator can invoke a policy callback during World/timeline setup.
        self._command = self._torch.zeros((3,), device=device, dtype=self._torch.float32)
        self._policy = SpotFlatTerrainPolicy(
            prim_path=prim_path,
            position=list(position),
            policy_path=f"{asset_root}/Isaac/Samples/Policies/Spot_Policies/spot_policy.pt",
            env_config_path=f"{asset_root}/Isaac/Samples/Policies/Spot_Policies/spot_env.yaml",
        )
        self._initialized = False
        self._active = False

    def activate(self) -> None:
        """Start policy inference when the mission dispatches Spot."""
        self._active = True

    def initialize(self) -> None:
        # The policy is initialized from the first POST_PHYSICS_STEP callback.
        # At that point PhysX has created its articulation state.
        return None

    def set_command(self, vx: float, vy: float, yaw_rate: float) -> None:
        device = self._device
        self._command = self._torch.tensor(
            [vx, vy, yaw_rate], device=device, dtype=self._torch.float32
        )

    def stop(self) -> None:
        self.set_command(0.0, 0.0, 0.0)

    def physics_step(self, dt: float, _: Any = None) -> None:
        if not self._active:
            return
        if not self._initialized:
            self._policy.initialize()
            self._initialized = True
            device = self._device
            self._command = self._torch.zeros((3,), device=device, dtype=self._torch.float32)
            return
        if self._command is None:
            device = self._device
            self._command = self._torch.zeros((3,), device=device, dtype=self._torch.float32)
        self._policy.forward(dt, self._command)

    def pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        positions, orientations = self._policy.robot.get_world_poses()
        position = tuple(float(value) for value in self._to_numpy(positions)[0])
        orientation = tuple(float(value) for value in self._to_numpy(orientations)[0])
        return position, orientation

    @staticmethod
    def _to_numpy(value):
        if hasattr(value, "detach"):
            return value.detach().cpu().numpy()
        if hasattr(value, "numpy"):
            try:
                return value.numpy()
            except Exception:
                pass
        return value
