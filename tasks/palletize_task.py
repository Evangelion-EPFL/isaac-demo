"""Finite, inspectable palletizing task with bounded retry semantics."""

from __future__ import annotations

from tasks.base_task import BaseTask


class PalletizeTask(BaseTask):
    task_type = "palletize"

    def on_enter(self) -> None:
        self.conveyor = self.actors.get(self.definition["source"])
        self.robot = self.actors.get(self.definition["actor"])
        self.pallet = self.actors.get(self.definition["destination"])
        names = self.definition.get("boxes")
        if names is None:
            names = [f"box_{index + 1:02d}" for index in range(int(self.definition.get("box_count", 1)))]
        self.boxes = [self.actors.get(name) for name in names]
        self.index = 0
        self.active_box = None
        self._waiting_for_zone = False
        self._started = False
        self._pick_success_emitted = False
        self._place_start_emitted = False
        self._gripper_closed_emitted = False
        self._completed = False
        self._retry_count = 0
        self.max_retry = int(self.definition.get("max_retry", 2))
        self.max_placement_error_m = float(self.definition.get("max_placement_error_m", 0.20))
        self._failure_reason: str | None = None
        self._last_progress_second = -1
        self.conveyor.start()
        if self.events:
            self.events.emit(
                0.0,
                "CONVEYOR_STARTED",
                actor=self.conveyor.name,
                mode="official_graph" if self.conveyor.official_graph else "deterministic_drive",
                speed_mps=self.conveyor.speed_mps,
                pickup_zone=list(self.conveyor.pickup_zone),
            )
        self._start_next_box()

    def _start_next_box(self) -> None:
        if self.index >= len(self.boxes):
            self._completed = True
            self.conveyor.stop()
            if self.events:
                self.events.emit(0.0, "PALLETIZED", actor=self.pallet.name, boxes=len(self.boxes))
            return
        self.active_box = self.boxes[self.index]
        # Reset the next carton to the infeed pose after the previous dynamic
        # release. This is the physical staging step a real conveyor feeder
        # performs and prevents cartons sharing a spawn pose from colliding
        # before their turn begins.
        self.active_box.position = list(self.active_box.spawn_position)
        if getattr(self.active_box, "_prim", None) is not None:
            from actors.geometry import set_pose

            set_pose(self.active_box._prim, self.active_box.position)
        self.active_box.start_conveyor()
        self._waiting_for_zone = True
        self._started = False
        self._pick_success_emitted = False
        self._place_start_emitted = False
        self._gripper_closed_emitted = False

    def tick(self, dt: float) -> None:
        if self._completed or self.active_box is None:
            return
        if self.events:
            second = int(self.events.current_time_s)
            if second != self._last_progress_second:
                self._last_progress_second = second
                self.events.emit(
                    0.0,
                    "CONVEYOR_CARTON_PROGRESS",
                    actor=self.active_box.name,
                    position=[round(float(v), 4) for v in self.active_box.position],
                    travel_m=round(float(self.active_box.conveyor_distance_m), 4),
                    state=self.active_box.state,
                )
        if self._waiting_for_zone:
            if not self.active_box.entered_pickup:
                return
            self._waiting_for_zone = False
            if self.events:
                self.events.emit(
                    0.0,
                    "BOX_ENTERED_PICKUP_ZONE",
                    actor=self.active_box.name,
                    zone="pickup_zone",
                    position=list(self.active_box.position),
                    travel_m=round(self.active_box.conveyor_distance_m, 4),
                    pickup_time_s=round(self.active_box.pickup_time_s or 0.0, 4),
                )
                self.events.emit(
                    0.0,
                    "BOX_ALIGNED_FOR_PICK",
                    actor=self.active_box.name,
                    position=list(self.active_box.position),
                )
            if not self._started:
                if self.events:
                    self.events.emit(0.0, "UR10_PICK_START", actor=self.robot.name, object=self.active_box.name)
                self.robot.begin_pick_place(self.active_box, self.pallet.next_slot(), duration=float(self.definition.get("cycle_seconds", 3.0)))
                self._started = True
            return
        if self.robot.grasped and not self._pick_success_emitted:
            if self.events and not self._gripper_closed_emitted:
                self._gripper_closed_emitted = True
                self.events.emit(
                    0.0,
                    "CONVEYOR_HANDOFF_TO_UR10",
                    actor=self.conveyor.name,
                    recipient=self.robot.name,
                    object=self.active_box.name,
                    pickup_reached_count=self.conveyor.pickup_reached_count,
                    handoff_count=self.conveyor.handoff_count,
                    handoff=self.conveyor.last_handoff,
                )
                self.events.emit(
                    0.0,
                    "UR10_GRIPPER_CLOSED",
                    actor=self.robot.name,
                    object=self.active_box.name,
                    grasp_error_m=self.robot.grasp_error_m,
                    dwell_seconds=self.robot.grasp_dwell_seconds,
                    motion_phase=self.robot.motion_phase,
                    conveyor_handoff=self.conveyor.last_handoff,
                )
            if not self.robot.grasp_dwell_complete:
                return
            self._pick_success_emitted = True
            if self.events:
                self.events.emit(
                    0.0,
                    "UR10_PICK_SUCCESS",
                    actor=self.robot.name,
                    object=self.active_box.name,
                    grasp_error_m=self.robot.grasp_error_m,
                    grasp_mode=self.robot.grasp_mode,
                    motion_phase=self.robot.motion_phase,
                )
        if self.robot.controller.controller_event >= 6 and not self._place_start_emitted:
            self._place_start_emitted = True
            if self.events:
                self.events.emit(
                    0.0,
                    "UR10_PLACE_START",
                    actor=self.robot.name,
                    object=self.active_box.name,
                    target=self.pallet.name,
                    motion_phase=self.robot.motion_phase,
                )
        if self.robot.complete:
            placement_error = self.active_box.placement_error_m
            on_pallet = self.pallet.contains_box_root(self.active_box.position)
            if self.active_box.physics_enabled and (
                placement_error is None or placement_error > self.max_placement_error_m or not on_pallet
            ):
                self._failure_reason = (
                    f"carton placement invalid: error={placement_error}, max={self.max_placement_error_m}, "
                    f"on_pallet={on_pallet}"
                )
                if self.events:
                    self.events.emit(
                        0.0,
                        "UR10_PLACE_FAILED",
                        actor=self.robot.name,
                        object=self.active_box.name,
                        placement_error_m=placement_error,
                        on_pallet=on_pallet,
                    )
                return
            if self.events:
                self.events.emit(
                    0.0,
                    "BOX_SETTLED_ON_PALLET",
                    actor=self.active_box.name,
                    position=list(self.active_box.position),
                    placement_error_m=placement_error,
                    on_pallet=on_pallet,
                )
                self.events.emit(
                    0.0,
                    "UR10_PLACE_SUCCESS",
                    actor=self.robot.name,
                    object=self.active_box.name,
                    target=self.pallet.name,
                    placement_error_m=placement_error,
                    release_error_m=self.robot.release_error_m,
                    grasp_mode=self.robot.grasp_mode,
                )
            self.pallet.mark_placed()
            self.index += 1
            self._start_next_box()

    def is_success(self) -> bool:
        return self._completed

    def is_failure(self) -> bool:
        return self._failure_reason is not None

    def on_exit(self) -> dict:
        return {
            "boxes_placed": self.pallet.placed_boxes,
            "robot_mode": self.robot.mode,
            "conveyor_mode": "official_graph" if self.conveyor.official_graph else "deterministic_drive",
            "conveyor_pickup_reached": self.conveyor.pickup_reached_count,
            "conveyor_handoffs": self.conveyor.handoff_count,
            "conveyor_belt_distance_m": round(float(self.conveyor.controller.state.belt_distance_m), 4),
            "conveyor_cartons_delivered": self.conveyor.controller.state.cartons_delivered,
        }
