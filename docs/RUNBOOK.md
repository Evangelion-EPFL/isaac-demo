# Runbook

## Preconditions

1. Container `d6faf995bcd8` is healthy.
2. `/assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/full_warehouse.usd` exists in the container.
3. `/assets/Isaac/6.0/Isaac/Robots/BostonDynamics/spot/spot.usd` and the Spot policy files exist.
4. `/home/cowa/isaac_demo` is mounted at `/workspace`.

Verify every referenced USD dependency without changing the container:

```bash
docker exec d6faf995bcd8 bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/check_assets.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

The production scenario requires `STATUS PASS unresolved=0`.

## Execute

```bash
docker exec -e ISAACSIM_ASSET_ROOT=/assets/Isaac/6.0 d6faf995bcd8 bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/run_scenario.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

If a run fails, inspect `events.jsonl` first, then `scenario_result.json`. A
successful run exits `0`, writes `status: SUCCESS`, and contains no
`SCENARIO_FAILED` event.

For the fulfillment run, the conveyor handoff is auditable in the event stream:
`BOX_ENTERED_PICKUP_ZONE` confirms measured belt transport,
`CONVEYOR_HANDOFF_TO_UR10` confirms the box was transferred after reaching the
pickup zone, and `UR10_GRIPPER_CLOSED` records the measured grasp error and
contact dwell before the lift.

## Output

```text
output/<scenario>_<timestamp>/
  scenario.yaml           exact configuration used
  assets_status.json      USD dependency preflight result
  events.jsonl            simulation-clock mission events
  trajectory.csv          pose and active task per capture
  scenario_result.json    evaluation metrics and status
  hero_rgb/rgb_*.png
  workcell_rgb/rgb_*.png
  spot_front_rgb/rgb_*.png
  spot_front_rgb.mp4
  demo.mp4
```

The production run uses `physics_dt=0.002` and Spot policy decimation `10`.
The legacy NVIDIA UR10 RMPflow adapter runs on the CPU physics backend; Spot's
pretrained policy remains on CUDA. The carton is a collision-enabled rigid body
on the conveyor and a kinematic suction load during controlled pick/place.

For a material-only Full Warehouse check (without Spot, UR10, or ScenarioRunner):

  /isaac-sim/python.sh tools/test_full_warehouse_render.py

The smoke test writes `output/material_smoke/warehouse_material_test.png` and
`material_smoke.log`, and reports `FULL_WAREHOUSE_MATERIAL_RENDER=PASS` when
the RGB channels are not abnormally red.

## Coordinate calibration

The current seven-waypoint route completed with 100% waypoint success in Full
Warehouse. Route or workcell changes should be made in the scenario YAML and
revalidated against `robot_fallen`, timeout and final-waypoint criteria.
