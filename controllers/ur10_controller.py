"""Phase-two adapter boundary for UR10 Cortex/RMPflow palletizing."""


class UR10Controller:
    def pick_and_place(self, object_path: str, target_path: str) -> None:
        raise NotImplementedError(
            "Connect this adapter to Isaac Sim's ur10_palletizing/Cortex example before enabling fulfillment tasks."
        )
