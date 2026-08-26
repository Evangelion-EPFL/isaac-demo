#!/usr/bin/env python3
"""Standalone Full Warehouse MDL/RTX material smoke test.

This intentionally has no dependency on the warehouse business demo. It loads
only the authored Full Warehouse USD, renders one RGB image, and records enough
material metadata to diagnose a red-frame failure without mutating any shader.
"""

from __future__ import annotations

import contextlib
import io
import math
import re
import sys
from pathlib import Path


WAREHOUSE_USD = Path("/assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/full_warehouse.usd")
OUTPUT_DIR = Path("/workspace/warehouse_demo/output/material_smoke")
IMAGE_PATH = OUTPUT_DIR / "warehouse_material_test.png"
LOG_PATH = OUTPUT_DIR / "material_smoke.log"


class Tee(io.TextIOBase):
    def __init__(self, *streams):
        self.streams = streams

    def write(self, text):
        for stream in self.streams:
            stream.write(text)
            stream.flush()
        return len(text)

    def flush(self):
        for stream in self.streams:
            stream.flush()

    def fileno(self):
        # Kit enables faulthandler during SimulationApp construction and
        # requires a real descriptor even when stdout/stderr are tee'd.
        return sys.__stdout__.fileno()

    def isatty(self):
        return sys.__stdout__.isatty()


def _look_at(eye, target):
    """Return XYZ Euler degrees for a camera looking down local -Z."""
    import numpy as np

    direction = np.asarray(target, dtype=float) - np.asarray(eye, dtype=float)
    distance_xy = max(1e-6, math.hypot(float(direction[0]), float(direction[1])))
    yaw = math.degrees(math.atan2(float(direction[1]), float(direction[0]))) - 90.0
    pitch = math.degrees(math.atan2(float(direction[2]), distance_xy))
    return (pitch, 0.0, yaw)


def _stage_bounds(stage):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    points = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Gprim):
            continue
        try:
            bound = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not bound.IsEmpty():
                points.extend([bound.GetMin(), bound.GetMax()])
        except Exception:
            continue
    if not points:
        return (-10.0, -10.0, 0.0), (10.0, 10.0, 5.0)
    minimum = tuple(min(float(point[i]) for point in points) for i in range(3))
    maximum = tuple(max(float(point[i]) for point in points) for i in range(3))
    return minimum, maximum


def _camera_from_stage(stage):
    from pxr import UsdGeom

    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Camera):
            return str(prim.GetPath()), "existing"
    return None, "created"


def _shader_inventory(stage):
    from pxr import UsdShade

    materials = []
    shaders = []
    for prim in stage.Traverse():
        if prim.IsA(UsdShade.Material):
            materials.append(prim)
        if not prim.IsA(UsdShade.Shader):
            continue
        shader = UsdShade.Shader(prim)
        implementation = shader.GetImplementationSourceAttr().Get()
        source = prim.GetAttribute("info:mdl:sourceAsset").Get()
        subidentifier = prim.GetAttribute("info:mdl:sourceAsset:subIdentifier").Get()
        if implementation == "sourceAsset" or source is not None or subidentifier is not None:
            shaders.append((prim, implementation, source, subidentifier))
    return materials, shaders


def _camera_pose(stage, camera_path):
    """Return the selected camera world translation and rotation."""
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(camera_path)
    if not prim or not prim.IsValid():
        return None
    xform = UsdGeom.Xformable(prim)
    matrix = xform.ComputeLocalToWorldTransform(UsdGeom.XformCache().GetTime())
    translation = matrix.ExtractTranslation()
    rotation = matrix.ExtractRotation().GetQuaternion()
    return {
        "position": tuple(round(float(v), 6) for v in translation),
        "quaternion": tuple(round(float(v), 6) for v in (
            rotation.GetReal(), rotation.GetImaginary()[0],
            rotation.GetImaginary()[1], rotation.GetImaginary()[2]
        )),
    }


def _source_exists(source):
    if source is None:
        return False
    source_string = str(source)
    if source_string.startswith("file:"):
        source_string = source_string[5:]
    return Path(source_string).is_file()


def run() -> int:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    if not WAREHOUSE_USD.is_file():
        print(f"WAREHOUSE_USD=FAIL missing {WAREHOUSE_USD}")
        return 2

    from isaacsim import SimulationApp

    simulation_app = SimulationApp({"headless": True, "renderer": "RaytracedLighting", "width": 1280, "height": 720})
    try:
        import carb.settings
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, UsdGeom

        settings = carb.settings.get_settings()
        settings.set("rtx/post/dlss/execMode", 2)
        context = omni.usd.get_context()
        print(f"WAREHOUSE_USD={WAREHOUSE_USD}")
        print("RENDERER=RaytracedLighting")
        print(f"OPEN_STAGE_REQUEST={context.open_stage(str(WAREHOUSE_USD))}")
        for index in range(60):
            simulation_app.update()
        stage = context.get_stage()
        if stage is None:
            raise RuntimeError("USD stage is None after 60 updates")

        minimum, maximum = _stage_bounds(stage)
        print(f"STAGE_BOUNDS_MIN={minimum}")
        print(f"STAGE_BOUNDS_MAX={maximum}")
        prim_count = sum(1 for _ in stage.Traverse())
        materials, shaders = _shader_inventory(stage)
        print(f"STAGE_PRIM_COUNT={prim_count}")
        print(f"MATERIAL_PRIM_COUNT={len(materials)}")
        print(f"MDL_SHADER_COUNT={len(shaders)}")

        existing_camera, camera_mode = _camera_from_stage(stage)
        if existing_camera:
            camera_path = existing_camera
            camera = camera_path
        else:
            center = ((minimum[0] + maximum[0]) * 0.5, (minimum[1] + maximum[1]) * 0.5, max(0.5, minimum[2] + 1.0))
            span = max(maximum[0] - minimum[0], maximum[1] - minimum[1], 10.0)
            eye = (center[0] + span * 0.62, center[1] - span * 0.62, center[2] + span * 0.48)
            camera = rep.functional.create.camera(
                position=eye,
                look_at=center,
                focal_length=36.0,
                clipping_range=(0.1, max(250.0, span * 4.0)),
                parent="/World",
                name="FullWarehouseMaterialSmokeCamera",
            )
            camera_path = "/World/FullWarehouseMaterialSmokeCamera"
            print(f"CREATED_CAMERA_EYE={eye}")
        print(f"CAMERA_MODE={camera_mode}")
        print(f"CAMERA_PATH={camera_path}")
        pose = _camera_pose(stage, camera_path)
        print(f"CAMERA_POSE={pose}")

        render_product = rep.create.render_product(camera, (1280, 720), name="FullWarehouseMaterialSmokeRenderProduct")
        print(f"RENDER_PATH={settings.get('/rtx/rendermode') or 'RaytracedLighting'}")
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach(render_product)
        # Let the material database, MDL translator and RTX Hydra scene settle
        # independently of the stage-open wait above.
        for _ in range(60):
            simulation_app.update()
        rep.orchestrator.step(delta_time=0.0, rt_subframes=16, pause_timeline=False, wait_for_render=True)
        rgb = annotator.get_data()
        if rgb is None:
            raise RuntimeError("RGB annotator returned None")
        import numpy as np

        array = np.asarray(rgb)
        if array.ndim == 3 and array.shape[-1] == 4:
            array = array[..., :3]
        from omni.replicator.core.functional import write_image

        write_image(path=str(IMAGE_PATH), data=array)
        channels = array.astype(np.float64) / (255.0 if array.dtype != np.float32 else 1.0)
        means = channels.reshape(-1, 3).mean(axis=0)
        minimum_rgb = channels.reshape(-1, 3).min(axis=0)
        maximum_rgb = channels.reshape(-1, 3).max(axis=0)
        print(f"RGB_SHAPE={tuple(array.shape)}")
        print(f"RGB_MEAN={tuple(round(float(v), 6) for v in means)}")
        print(f"RGB_MIN={tuple(round(float(v), 6) for v in minimum_rgb)}")
        print(f"RGB_MAX={tuple(round(float(v), 6) for v in maximum_rgb)}")
        print(f"R_MEAN={means[0]:.6f}")
        print(f"G_MEAN={means[1]:.6f}")
        print(f"B_MEAN={means[2]:.6f}")
        red_ratio = float(means[0] / max(means[1], means[2], 1e-6))
        red_fail = red_ratio > 1.35 and float(means[0] - max(means[1], means[2])) > 0.12
        print(f"RED_RATIO={red_ratio:.6f}")
        print(f"MATERIAL_RENDER={'FAIL_RED' if red_fail else 'PASS'}")
        print(f"IMAGE_PATH={IMAGE_PATH}")

        if red_fail:
            print("MDL_SHADER_DETAILS_BEGIN")
            for prim, implementation, source, subidentifier in shaders:
                print(
                    f"SHADER prim_path={prim.GetPath()} implementationSource={implementation} "
                    f"info:mdl:sourceAsset={source} info:mdl:sourceAsset:subIdentifier={subidentifier} "
                    f"source_exists={_source_exists(source)}"
                )
            print("MDL_SHADER_DETAILS_END")
        else:
            print("FULL_WAREHOUSE_MATERIAL_RENDER=PASS")
        annotator.detach()
        render_product.destroy()
        return 0 if not red_fail else 1
    finally:
        simulation_app.close()


def main() -> int:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    captured = io.StringIO()
    with LOG_PATH.open("w", encoding="utf-8") as log_stream:
        tee = Tee(sys.__stdout__, log_stream, captured)
        with contextlib.redirect_stdout(tee), contextlib.redirect_stderr(tee):
            status = run()
            print(f"SMOKE_EXIT_STATUS={status}")
        kit_logs = sorted(Path("/isaac-sim/kit/logs/Kit/Isaac-Sim Python/6.0").glob("kit_*.log"))
        python_text = captured.getvalue()
        native_text = kit_logs[-1].read_text(encoding="utf-8", errors="replace") if kit_logs else ""
        log_stream.write("\n===== PYTHON_SMOKE_OUTPUT =====\n" + python_text)
        log_stream.write("\n===== KIT_NATIVE_LOG =====\n" + native_text)
        log_stream.flush()
        text = LOG_PATH.read_text(encoding="utf-8", errors="replace")
        print("LOG_PATTERN_SUMMARY_BEGIN")
        for pattern in ("MDLC", "mdltranslator", "neuray", "Sdr", "Unable to resolve", "failed", "error", "material", "shader"):
            print(f"LOG_MATCH_{pattern.replace(' ', '_')}={len(re.findall(re.escape(pattern), text, flags=re.IGNORECASE))}")
        print("LOG_PATTERN_SUMMARY_END")
    return status


if __name__ == "__main__":
    raise SystemExit(main())
