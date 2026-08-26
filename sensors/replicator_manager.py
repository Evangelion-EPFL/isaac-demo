"""Multi-role Replicator capture for hero, workcell and Spot RGB views."""

from __future__ import annotations

from pathlib import Path
from typing import Any
from math import atan2, cos, sin

from rendering.camera_director import CameraDirector


class ReplicatorManager:
    def __init__(self, config: dict[str, Any], output_dir: Path) -> None:
        import omni.replicator.core as rep

        self._rep = rep
        self._config = config
        self._output_dir = output_dir
        self._roles: dict[str, dict[str, Any]] = {}
        self._director: CameraDirector | None = None
        self._spot_camera = None

    def initialize(self) -> None:
        rep = self._rep
        rep.orchestrator.set_capture_on_play(False)
        rep.functional.create.dome_light(intensity=1600, parent="/World", name="WarehouseSDGDomeLight")
        camera_cfg = self._config.get("camera", {})
        roles_cfg = self._config.get("roles", {})
        depth_roles = set(self._config.get("depth_roles", ["spot_front"]))
        capture_roles = set(self._config.get("capture_roles", ["hero", "workcell", "spot_front"]))
        roles = {
            "hero": {**camera_cfg, **roles_cfg.get("hero", {})},
            "workcell": {**camera_cfg, **roles_cfg.get("workcell", {})},
            "spot_front": {**camera_cfg, **roles_cfg.get("spot_front", {})},
        }
        for role, cfg in roles.items():
            parent = cfg.get("parent", "/World")
            camera = rep.functional.create.camera(
                position=tuple(cfg.get("position", camera_cfg.get("position", [0.0, -8.0, 5.0]))),
                look_at=tuple(cfg.get("look_at", camera_cfg.get("look_at", [0.0, 0.0, 0.8]))),
                focal_length=float(cfg.get("focal_length", 35.0)),
                clipping_range=(0.1, 250.0),
                parent=parent,
                name=f"Warehouse{role.title().replace('_', '')}Camera",
            )
            resolution = tuple(cfg.get("resolution", self._config.get("resolution", [1280, 720])))
            render_product = rep.create.render_product(camera, resolution, name=f"{role.title()}RenderProduct")
            role_dir = self._output_dir / f"{role}_rgb"
            role_dir.mkdir(parents=True, exist_ok=True)
            if role not in capture_roles:
                self._roles[role] = {"camera": camera, "render_product": render_product, "writer": None}
                continue
            backend = rep.backends.get("DiskBackend")
            backend.initialize(output_dir=str(role_dir))
            writer = rep.writers.get("BasicWriter")
            writer.initialize(
                backend=backend,
                rgb=bool(self._config.get("rgb", True)),
                distance_to_image_plane=bool(self._config.get("depth", True) and role in depth_roles),
                semantic_segmentation=bool(self._config.get("semantic_segmentation", False)),
                colorize_semantic_segmentation=False,
            )
            writer.attach(render_product)
            self._roles[role] = {"camera": camera, "render_product": render_product, "writer": writer}
            if role == "spot_front":
                self._spot_camera = camera
        self._director = CameraDirector(rep, self._roles["hero"]["camera"])

    def capture(self, active_task_id: str | None = None, actors: Any = None) -> None:
        if self._director is not None:
            self._director.update(active_task_id, actors)
        self._update_spot_camera(actors)
        self._rep.orchestrator.step(
            delta_time=0.0,
            rt_subframes=int(self._config.get("rt_subframes", 2)),
            pause_timeline=False,
            wait_for_render=True,
        )

    def _update_spot_camera(self, actors: Any) -> None:
        """Aim the onboard RGB sensor from the live Spot body pose.

        Replicator's ``look_at`` argument is authored once at camera creation;
        updating this world camera each capture keeps both translation and yaw
        coupled to the real policy-controlled robot.
        """
        if self._spot_camera is None or actors is None:
            return
        try:
            spot = actors.get("spot")
            (x, y, z), (qw, qx, qy, qz) = spot.pose()
            yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            # Spot's authored body forward is -X; waypoint yaw is expressed
            # in the world +X convention, so invert the planar direction for
            # the physical front camera.
            forward = (-cos(yaw), -sin(yaw))
            camera_position = (x + 0.30 * forward[0], y + 0.30 * forward[1], z + 0.48)
            look_at = (x + 2.0 * forward[0], y + 2.0 * forward[1], z + 0.28)
            self._rep.functional.modify.pose(
                self._spot_camera,
                position_value=camera_position,
                look_at_value=look_at,
                look_at_up_axis=(0, 0, 1),
            )
        except Exception as exc:
            if not getattr(self, "_spot_camera_warning", False):
                print(f"[WARN] Spot RGB camera follow unavailable: {exc}")
                self._spot_camera_warning = True

    def close(self) -> None:
        self._rep.orchestrator.wait_until_complete()
        for role in self._roles.values():
            if role["writer"] is not None:
                role["writer"].detach()
            role["render_product"].destroy()
        depth_root = self._output_dir / "depth"
        for role_name in self._roles:
            role_dir = self._output_dir / f"{role_name}_rgb"
            role_depth = depth_root / role_name
            depth_frames = sorted(role_dir.glob("distance_to_image_plane_*.npy"))
            if depth_frames:
                role_depth.mkdir(parents=True, exist_ok=True)
                for frame in depth_frames:
                    frame.replace(role_depth / frame.name)
