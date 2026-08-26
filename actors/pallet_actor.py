"""Pallet and slot bookkeeping for the fulfillment workcell."""

from __future__ import annotations

from typing import Any

from actors.geometry import cube, set_pose


class PalletActor:
    def __init__(self, name: str, definition: dict[str, Any]) -> None:
        self.name = name
        self.definition = definition
        self.position = tuple(float(v) for v in definition.get("position", [-1.8, 0.8, 0.18]))
        self.slot_height = float(definition.get("slot_height_m", 0.46))
        self.deck_height = float(definition.get("deck_height_m", 0.18))
        self.deck_size = tuple(float(v) for v in definition.get("deck_size_m", [1.5, 1.2]))
        self.box_height = float(definition.get("box_height_m", 0.50))
        self.tabletop = bool(definition.get("tabletop", False))
        # PickPlaceController adds its own 2 cm end-effector offset. The
        # placing target itself is therefore the carton top, not a second
        # arbitrary clearance above it.
        self.gripper_clearance = float(definition.get("gripper_clearance_m", 0.0))
        self.placed_boxes = 0

    @property
    def path(self) -> str:
        return f"/World/Workcell/{self.name.title()}"

    def initialize(self) -> None:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        x, y, z = self.position
        root = stage.DefinePrim(self.path, "Xform")
        set_pose(root, (x, y, z))
        cube(
            stage,
            f"{self.path}/Deck",
            (self.deck_size[0], self.deck_size[1], self.deck_height),
            (0.0, 0.0, 0.0),
            (0.60, 0.32, 0.08),
        )
        if not self.tabletop:
            for index, dx in enumerate((-0.52, 0.0, 0.52)):
                cube(
                    stage,
                    f"{self.path}/Block_{index}",
                    (0.16, 1.05, 0.32),
                    (dx, 0.0, -0.24),
                    (0.43, 0.22, 0.06),
                )
        else:
            # On a workbench, full pallet feet would occupy the same volume as
            # the table. Three shallow slats retain a readable pallet surface
            # while every collision shape stays above the 0.395 m tabletop.
            slat_width = self.deck_size[0] * 0.28
            for index, dx in enumerate((-self.deck_size[0] * 0.32, 0.0, self.deck_size[0] * 0.32)):
                cube(
                    stage,
                    f"{self.path}/Slat_{index}",
                    (slat_width, self.deck_size[1] * 0.90, 0.04),
                    (dx, 0.0, self.deck_height * 0.5 + 0.02),
                    (0.48, 0.25, 0.06),
                )

    def next_slot(self) -> tuple[float, float, float]:
        index = self.placed_boxes
        column = index % 2
        row = index // 2
        # PickPlaceController receives the end-effector release pose. The
        # carton root settles one clearance above the pallet deck after the
        # suction constraint is released.
        slat_height = 0.04 if self.tabletop else 0.0
        box_root_z = self.position[2] + self.deck_height * 0.5 + slat_height + 0.01 + row * self.slot_height
        slot_x = self.position[0] if self.tabletop and index == 0 else self.position[0] - 0.32 + column * 0.64
        slot_y = self.position[1] if self.tabletop and index == 0 else self.position[1] - 0.20 + row * 0.40
        return (
            slot_x,
            slot_y,
            box_root_z + self.box_height + self.gripper_clearance,
        )

    def box_root_target(self, ee_target: tuple[float, float, float]) -> tuple[float, float, float]:
        return (float(ee_target[0]), float(ee_target[1]), float(ee_target[2] - self.box_height - self.gripper_clearance))

    def contains_box_root(self, position: tuple[float, float, float] | list[float]) -> bool:
        x, y, z = (float(v) for v in position)
        slat_height = 0.04 if self.tabletop else 0.0
        expected_z = self.position[2] + self.deck_height * 0.5 + slat_height + 0.01
        return (
            abs(x - self.position[0]) <= self.deck_size[0] * 0.46
            and abs(y - self.position[1]) <= self.deck_size[1] * 0.46
            and abs(z - expected_z) <= 0.10
        )

    def mark_placed(self) -> None:
        self.placed_boxes += 1

    def close(self) -> None:
        return None
