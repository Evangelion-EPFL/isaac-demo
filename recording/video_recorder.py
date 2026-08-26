"""Optional post-process conversion of Replicator RGB frames to MP4."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path


class VideoRecorder:
    @staticmethod
    def assemble(output_dir: Path, fps: int) -> bool:
        ffmpeg = shutil.which("ffmpeg")
        frame_dir = output_dir / "hero_rgb"
        if not frame_dir.is_dir():
            frame_dir = output_dir
        pattern = frame_dir / "rgb_%04d.png"
        if ffmpeg is None or not any(frame_dir.glob("rgb_*.png")):
            return False
        spot_dir = output_dir / "spot_front_rgb"
        spot_pattern = spot_dir / "rgb_%04d.png"
        workcell_dir = output_dir / "workcell_rgb"
        workcell_pattern = workcell_dir / "rgb_%04d.png"
        has_spot = spot_dir.is_dir() and any(spot_dir.glob("rgb_*.png"))
        has_workcell = workcell_dir.is_dir() and any(workcell_dir.glob("rgb_*.png"))
        output_fps = 30
        if has_spot:
            # Keep the broad hero shot as the primary narrative while making
            # the robot-mounted RGB stream visible in the same deliverable.
            # The inset is intentionally present during standby too: it makes
            # the camera role auditable, then shows motion during inspection.
            command = [
                ffmpeg, "-y", "-framerate", str(fps), "-i", str(pattern),
                "-framerate", str(fps), "-i", str(spot_pattern),
                "-filter_complex",
                "[0:v]scale=1920:1080[hero];[1:v]scale=512:288[spot];"
                "[hero][spot]overlay=W-w-40:H-h-40:format=auto",
                "-r", str(output_fps), "-pix_fmt", "yuv420p", str(output_dir / "demo.mp4"),
            ]
        else:
            command = [
                ffmpeg, "-y", "-framerate", str(fps), "-i", str(pattern),
                "-vf", "scale=1920:1080", "-r", str(output_fps),
                "-pix_fmt", "yuv420p", str(output_dir / "demo.mp4"),
            ]
        result = subprocess.run(command,
            check=False,
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            print(f"[WARN] hero video encode failed: {result.stderr[-500:]}")
            return False
        if spot_dir.is_dir() and any(spot_dir.glob("rgb_*.png")):
            subprocess.run(
                [
                    ffmpeg, "-y", "-framerate", str(fps), "-i", str(spot_pattern),
                    "-vf", "scale=1280:720", "-r", str(output_fps),
                    "-pix_fmt", "yuv420p", str(output_dir / "spot_front_rgb.mp4"),
                ],
                check=False,
                capture_output=True,
                text=True,
            )
        return True
