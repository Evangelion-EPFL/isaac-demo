"""Deterministic shot selection driven by the active ScenarioRunner task."""

from __future__ import annotations

from math import atan2, cos, sin


class CameraDirector:
    def __init__(self, rep, hero_camera) -> None:
        self._rep = rep
        self._hero_camera = hero_camera
        self._last_shot = None
        self._follow_position = None
        self._follow_look_at = None
        self.shots = {
            # Opening business shot: conveyor infeed, UR10 and pallet are all
            # readable before the camera moves into the pick/place coverage.
            "palletize_three_boxes": ((1.8, -7.5, 4.8), (-3.7, 0.5, 1.0)),
            "palletize_one_box": ((1.8, -7.5, 4.8), (-3.7, 0.5, 1.0)),
            "clear_workcell_edge": ((2.8, -4.5, 3.2), (-1.0, -0.3, 0.8)),
            "leave_workcell_safely": ((-4.5, -6.0, 3.8), (-2.0, -2.0, 0.8)),
            "navigate_receiving_aisle": ((-7.0, -6.0, 4.2), (-5.0, -2.0, 0.8)),
            "navigate_pallet_inspection": ((-7.0, -6.0, 4.3), (-1.8, 0.8, 0.8)),
            "inspect_pallet": ((-4.0, -4.5, 2.6), (-1.5, 0.8, 0.9)),
            "navigate_workcell_inspection": ((-7.5, -4.0, 3.5), (-4.0, 0.2, 0.8)),
            "inspect_workcell": ((-1.0, -4.8, 2.8), (-4.0, 0.2, 0.9)),
            "navigate_outbound_rack": ((-8.5, -2.5, 3.8), (-7.0, 1.0, 1.0)),
            "inspect_outbound_rack": ((-6.5, -3.5, 2.8), (-7.0, 1.0, 1.0)),
            "return_dispatch": ((-8.5, -8.0, 5.5), (-4.0, -1.0, 0.8)),
        }
        self.palletize_shots = {
            "infeed": ((0.8, -6.2, 3.8), (-4.1, 0.15, 0.85)),
            "approach": ((-1.35, -3.15, 2.25), (-3.78, -0.10, 1.02)),
            "grasp": ((-2.00, -2.25, 1.65), (-3.76, -0.10, 1.00)),
            "transfer": ((-1.25, -3.05, 2.45), (-3.95, 0.45, 1.18)),
            "place": ((-1.45, -2.10, 2.10), (-3.95, 1.12, 0.95)),
        }

    @staticmethod
    def _palletize_phase(actors) -> str:
        if actors is None:
            return "infeed"
        try:
            event = int(actors.get("ur10_01").controller.controller_event)
        except Exception:
            return "infeed"
        if event < 2:
            return "infeed"
        if event < 4:
            return "approach" if event < 3 else "grasp"
        if event < 7:
            return "transfer"
        return "place"

    def update(self, active_task_id, actors=None) -> None:
        shot_key = str(active_task_id)
        dynamic_follow = False
        if shot_key.startswith("palletize"):
            phase = self._palletize_phase(actors)
            shot_key = f"{shot_key}:{phase}"
            shot = self.palletize_shots[phase]
        elif actors is not None and active_task_id is not None:
            # After palletizing, keep the business hero view coupled to Spot's
            # measured PhysX pose. Fixed look-at points routinely lose the robot
            # as it traverses several warehouse aisles.
            shot = self._spot_follow_shot(actors)
            dynamic_follow = shot is not None
            if shot is None:
                shot = self.shots.get(active_task_id, self.shots["return_dispatch"])
        else:
            shot = self.shots.get(active_task_id, self.shots["return_dispatch"])
        if shot_key == self._last_shot and not dynamic_follow:
            return
        if shot_key != self._last_shot:
            print(f"[CAMERA_SHOT] task={active_task_id} shot={shot_key} position={shot[0]}")
            self._last_shot = shot_key
        position, look_at = shot
        self._rep.functional.modify.pose(
            self._hero_camera,
            position_value=position,
            look_at_value=look_at,
            look_at_up_axis=(0, 0, 1),
        )

    def _spot_follow_shot(self, actors):
        try:
            (x, y, z), (qw, qx, qy, qz) = actors.get("spot").pose()
        except Exception:
            return None

        yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        # The authored Spot body faces local -X. Offset the camera behind and
        # slightly to the side so the robot, aisle context and destination all
        # remain readable in a 16:9 hero frame.
        forward = (-cos(yaw), -sin(yaw))
        right = (-forward[1], forward[0])
        desired_position = (
            x - 4.8 * forward[0] + 1.8 * right[0],
            y - 4.8 * forward[1] + 1.8 * right[1],
            z + 2.80,
        )
        desired_look_at = (x + 0.15 * forward[0], y + 0.15 * forward[1], z + 0.05)
        if self._follow_position is None:
            self._follow_position = desired_position
            self._follow_look_at = desired_look_at
        else:
            alpha = 0.35
            self._follow_position = tuple(
                current + alpha * (desired - current)
                for current, desired in zip(self._follow_position, desired_position)
            )
            self._follow_look_at = tuple(
                current + alpha * (desired - current)
                for current, desired in zip(self._follow_look_at, desired_look_at)
            )
        return self._follow_position, self._follow_look_at
