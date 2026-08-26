# Warehouse Mission Demo

A ScenarioRunner-style Isaac Sim 6.0 demonstration for autonomous warehouse
fulfillment and inspection. The production scenario loads NVIDIA Full Warehouse,
moves a rigid carton on a PhysX surface-velocity conveyor, executes UR10
RMPflow pick/place, dispatches Spot after `PALLETIZED`, and records three RGB
camera roles plus trajectory, events, behavior tree and evaluation metrics.

## Run

Check that the asset download is complete:

```bash
docker exec d6faf995bcd8 bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/check_assets.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

The current asset pack is complete and the check should report
`STATUS PASS unresolved=0`.

Run this from the host after the Isaac Sim container is healthy:

```bash
docker exec -e ISAACSIM_ASSET_ROOT=/assets/Isaac/6.0 d6faf995bcd8 bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/run_scenario.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

Use `--headless false` to observe the run in an interactive Isaac Sim session.
Outputs are written under `/workspace/warehouse_demo/output/<run-id>/`. Each
successful run contains `behavior_tree.json`, `events.jsonl`,
`scenario_result.json`, `trajectory.csv`, RGB frames, depth `.npy` frames, and
`demo.mp4`.

## Scope

The production behavior tree is:

```text
Conveyor transport -> UR10 RMPflow pick/place -> PALLETIZED
  -> Spot policy dispatch -> 7 navigation waypoints
  -> pallet/workcell/rack inspection -> return -> mission success
```

Run `scenarios/ur10_physx_pick_place_smoke.yaml` first when validating a new
GPU/driver image. It exercises the same conveyor, articulation drives, native
surface-gripper gate and single-carton placement without Replicator overhead.

See [Architecture](docs/ARCHITECTURE.md), [Runbook](docs/RUNBOOK.md), and the
[asset inventory](docs/ASSET_INVENTORY.md).
