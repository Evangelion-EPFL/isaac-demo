# Warehouse Mission Demo

> A scenario-driven NVIDIA Isaac Sim 6.0 warehouse simulation that closes the loop from conveyor-fed fulfillment to autonomous mobile inspection.

`warehouse_demo` models a compact warehouse workflow in a real USD/PhysX environment: a dynamic carton travels on a conveyor, a UR10 workcell palletizes it with a surface gripper, and a Boston Dynamics Spot robot is dispatched after the palletization event to inspect the pallet, workcell, and outbound rack. The mission is declared in YAML, executed as an inspectable behavior tree, and recorded as synchronized events, trajectory, camera output, and evaluation metrics.

## Demo

[![Warehouse fulfillment and inspection demo](docs/media/warehouse_demo_preview.gif)](output_demo/warehouse_fulfillment_inspection_graspfix_20260826_v4_delivery/demo.mp4)

<p align="center"><sub>Full 102-second mission compressed into a 12-second preview. Click the animation to open the complete MP4.</sub></p>

## Highlights

- **End-to-end warehouse mission** — conveyor transport, UR10 pick/place, event-driven Spot dispatch, route navigation, and multi-zone inspection.
- **Declarative scenarios** — business logic, actors, thresholds, failure conditions, and recording configuration live in YAML rather than robot-control code.
- **Behavior-tree execution** — a deterministic `Sequence` runs task leaves; `Selector`, `ParallelAll`, and `Condition` nodes are available for recovery and safety extensions.
- **Closed-loop control** — navigation tasks issue waypoints; the waypoint controller produces body-frame velocity commands; NVIDIA's Spot policy owns locomotion. UR10 uses the Isaac `SingleManipulator` / `SurfaceGripper` and pick-place stack.
- **Audit-ready outputs** — each run writes its effective scenario, asset preflight, behavior-tree snapshot, event timeline, trajectory, evaluation report, RGB captures, and optional MP4 video.

## Validated run

The checked-in production record is [`warehouse_fulfillment_inspection_graspfix_20260826_v4`](output_demo/warehouse_fulfillment_inspection_graspfix_20260826_v4/). It completed successfully against the declared evaluation contract.

| Metric | Result |
| --- | ---: |
| Mission status | `SUCCESS` |
| Tasks completed | 12 / 12 |
| Waypoints reached | 7 / 7 |
| Inspection completion | 100% (8.1 s dwell) |
| Mission duration | 102.65 s |
| Executed route length | 19.813 m |
| Minimum Spot height | 0.485 m |
| Maximum Spot tilt | 3.08° |
| Final waypoint error | 0.549 m |
| Evaluation criteria | 8 / 8 passed |

The corresponding deliverable video is available at [`demo.mp4`](output_demo/warehouse_fulfillment_inspection_graspfix_20260826_v4_delivery/demo.mp4); the run report is [`scenario_result.json`](output_demo/warehouse_fulfillment_inspection_graspfix_20260826_v4/scenario_result.json).

## Mission scenario

The main scenario is [`scenarios/warehouse_fulfillment_inspection.yaml`](scenarios/warehouse_fulfillment_inspection.yaml). It uses the NVIDIA Full Warehouse USD environment and declares the following production flow:

```text
Dynamic carton → PhysX conveyor pickup zone → UR10 grasp / lift / place
       → PALLETIZED event → Spot dispatch → safety staging
       → pallet inspection → workcell inspection → outbound-rack inspection
       → return to dispatch → mission success
```

| Stage | What happens | Evidence emitted |
| --- | --- | --- |
| Convey | A rigid carton moves on an official PhysX surface-velocity conveyor and stops in the pickup zone. | `CONVEYOR_STARTED`, `BOX_ENTERED_PICKUP_ZONE` |
| Palletize | UR10 validates end-effector proximity, closes the surface gripper after a contact dwell, lifts, transfers, releases, and checks placement error. | `CONVEYOR_HANDOFF_TO_UR10`, `UR10_GRIPPER_CLOSED`, `UR10_PLACE_SUCCESS`, `PALLETIZED` |
| Dispatch | Spot remains inactive until the business event `PALLETIZED` is received. | `SPOT_DISPATCHED` |
| Inspect | Spot clears the workcell, follows seven waypoint goals, and dwells at pallet, workcell, and outbound-rack inspection zones. | `TASK_STARTED`, `TASK_COMPLETED` |
| Evaluate | Task coverage, navigation coverage, duration, route efficiency, final error, height, and tilt are checked after shutdown. | `SCENARIO_SUCCESS`, `scenario_result.json` |

### Included scenarios

| Scenario | Purpose | Recommended use |
| --- | --- | --- |
| `warehouse_fulfillment_inspection.yaml` | Full production flow: conveyor → UR10 → Spot inspection with three camera roles. | End-to-end demo |
| `warehouse_inspection.yaml` | Spot-only route through receiving, pallet, workcell, and outbound zones. | Fast locomotion baseline |
| `warehouse_spot_route.yaml` | Seven-waypoint Spot route with hero-camera capture. | Route calibration |
| `ur10_physx_pick_place_smoke.yaml` | Strict single-carton PhysX conveyor and UR10 suction validation. | Validate robot/workcell stack first |
| `ur10_closed_loop_smoke.yaml` | Compact conveyor, UR10 articulation-drive, and pickup/place smoke test. | Controller integration check |
| `conveyor_cardbox_transport_smoke.yaml` | Official conveyor graph transports the production CardBox to pickup. | Conveyor-only check |
| `warehouse_fulfillment_inspection_proxy.yaml` | Three-box fulfillment and Spot inspection on a lightweight geometry proxy. | Iterate without the full warehouse asset |

## Architecture

```mermaid
flowchart LR
    YAML["Scenario YAML"] --> Runner["ScenarioRunner"]
    Runner --> Scene["WarehouseSceneBuilder\nUSD + asset validation"]
    Runner --> Actors["ActorManager"]
    Runner --> Tasks["TaskManager\nBehavior Tree"]
    Runner --> Safety["ConditionManager\ntimeout / robot-fallen"]
    Runner --> Capture["ReplicatorManager\ncameras + SDG"]
    Runner --> Evidence["EventManager + MetricManager\nTrajectoryRecorder"]

    Actors --> Conveyor["ConveyorActor\nPhysX surface velocity"]
    Actors --> UR10["UR10Actor\nSingleManipulator + SurfaceGripper"]
    Actors --> Spot["SpotActor\npretrained flat-terrain policy"]

    Tasks --> Work["Declarative task leaves"]
    Work --> Controllers["Controllers"]
    Controllers --> Conveyor
    Controllers --> UR10
    Controllers --> Spot

    Capture --> Artifacts["RGB / depth / video"]
    Evidence --> Artifacts2["events.jsonl / trajectory.csv\nscenario_result.json"]
```

### Design boundaries

| Directory | Responsibility |
| --- | --- |
| `scenarios/` | Mission narrative, actors, targets, limits, failure rules, and recording profile. |
| `scenario_runner/` | Isaac Sim lifecycle, scene construction, behavior-tree sequencing, conditions, events, and evaluation. |
| `tasks/` | Task lifecycle and task-specific completion criteria; no direct joint-level mission logic. |
| `controllers/` | Adapters from task intent to conveyor, UR10, and Spot control interfaces. |
| `actors/` | USD actors, physics setup, and controller ownership. |
| `sensors/` / `rendering/` | Camera roles, Replicator products, and replay composition. |
| `recording/` | Simulation-clock trajectory and video artifacts. |
| `tests/` | Pure-Python checks for configuration, behavior-tree semantics, controllers, and metrics. |

### Control cadence

| Layer | Cadence | Role |
| --- | ---: | --- |
| PhysX | 500 Hz (`dt=0.002 s`) | Rigid-body dynamics and robot physics. |
| Spot policy | 50 Hz (decimation 10) | Policy inference and stable joint targets. |
| Scenario/task loop | 20 Hz (`app_dt=0.05 s`) | Task ticks, safety conditions, event emission, and metrics. |
| Replicator capture | 10 Hz | RGB capture; video is assembled at 30 FPS. |

## Behavior tree

The production mission compiles the YAML `tasks` list into a deterministic `MissionSequence`. A leaf enters once, ticks until it reports success or failure, and emits `TASK_STARTED` / `TASK_COMPLETED` events around its lifecycle.

```mermaid
flowchart TD
    Root["Sequence: MissionSequence"] --> P["palletize_single_box\npalletize"]
    P --> Gate["dispatch_spot_after_palletized\nwait_event: PALLETIZED"]
    Gate --> Clear["clear_workcell_edge\nnavigate"]
    Clear --> Leave["leave_workcell_safely\nnavigate"]
    Leave --> PalletNav["navigate_pallet_inspection\nnavigate"]
    PalletNav --> PalletInspect["inspect_pallet\ninspect: 3 s"]
    PalletInspect --> Aisle["enter_inspection_aisle\nnavigate"]
    Aisle --> WorkcellNav["navigate_workcell_inspection\nnavigate"]
    WorkcellNav --> WorkcellInspect["inspect_workcell\ninspect: 3 s"]
    WorkcellInspect --> RackNav["navigate_outbound_rack\nnavigate"]
    RackNav --> RackInspect["inspect_outbound_rack\ninspect: 2 s"]
    RackInspect --> Return["return_dispatch\nnavigate"]
    Return --> Success["Mission success"]
```

The runtime also includes `SelectorNode`, `ParallelAllNode`, and `ConditionNode`. These permit obstacle-recovery branches, concurrent sensor checks, or additional guards to be added without embedding mission decisions in the Spot or UR10 controllers.

## Safety and evaluation contract

The scenario fails immediately if Spot falls below `0.25 m`, exceeds `60°` tilt, a task leaf fails, or the 360-second mission budget is reached. A completed tree only passes evaluation when all declared thresholds are satisfied:

| Criterion | Production threshold |
| --- | ---: |
| Task completion ratio | ≥ 1.0 |
| Waypoint success ratio | ≥ 1.0 |
| Inspection completion ratio | ≥ 1.0 |
| Route efficiency | ≥ 0.50 |
| Total duration | ≤ 360 s |
| Final waypoint error | ≤ 0.55 m |
| Robot minimum height | ≥ 0.25 m |
| Robot maximum tilt | ≤ 60° |

This distinction matters: a visually plausible video does not pass unless business tasks, navigation coverage, timing, route quality, and stability all satisfy the machine-readable contract.

## Quick start

### Prerequisites

- NVIDIA Isaac Sim **6.0** with compatible NVIDIA driver/GPU.
- Isaac asset pack mounted in the runtime. The production scenario expects the asset root at `/assets/Isaac/6.0` (or an equivalent path configured for your environment).
- Docker is optional but is the recommended reproducible execution path.

Install the small Python dependency into the Isaac Sim Python environment if it is not already present:

```bash
./python.sh -m pip install -r /workspace/warehouse_demo/requirements.txt
```

Before running the full mission, validate that every referenced asset resolves:

```bash
docker exec <isaac-sim-container> bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/check_assets.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

Expected result:

```text
STATUS PASS unresolved=0
```

Run the production scenario in headless mode:

```bash
docker exec -e ISAACSIM_ASSET_ROOT=/assets/Isaac/6.0 <isaac-sim-container> bash -lc \
  'cd /isaac-sim && ./python.sh /workspace/warehouse_demo/run_scenario.py \
  --scenario /workspace/warehouse_demo/scenarios/warehouse_fulfillment_inspection.yaml'
```

Add `--headless false` to observe the simulation interactively. For a first-time environment check, run `ur10_physx_pick_place_smoke.yaml` before the full mission.

## Run artifacts

Each execution creates an isolated directory under `output/<scenario>_<timestamp>/`:

```text
output/<run-id>/
├── scenario.yaml            # Exact scenario configuration used
├── assets_status.json       # USD dependency preflight
├── physics_inventory.json   # Runtime physics inventory
├── behavior_tree.json       # Declarative mission tree
├── events.jsonl             # Simulation-clock event timeline
├── trajectory.csv           # Pose and active task per capture
├── scenario_result.json     # Metrics, criteria, and final status
├── hero_rgb/                # Overview camera frames
├── workcell_rgb/            # Conveyor / UR10 camera frames
├── spot_front_rgb/          # Spot-forward camera frames
├── spot_front_rgb.mp4       # Onboard-view video
└── demo.mp4                 # Composed mission video
```

Camera roles are deliberately separated: **hero** presents the entire mission, **workcell** makes carton handoff and UR10 motion inspectable, and **spot_front** provides the mobile robot's forward inspection view.

## Project layout

```text
warehouse_demo/
├── actors/             # Conveyor, UR10, Spot, carton, pallet, and PhysX actors
├── controllers/        # Conveyor drive, UR10 palletizer, Spot policy, waypoint controller
├── scenarios/          # YAML mission definitions
├── scenario_runner/    # Runner, scene, behavior tree, conditions, metrics, events
├── sensors/            # Replicator and camera integrations
├── recording/          # Trajectory and video recorders
├── rendering/          # Camera direction and replay helpers
├── tests/              # Non-Isaac unit tests
├── docs/               # Architecture, runbook, and asset inventory
├── check_assets.py     # USD dependency preflight CLI
└── run_scenario.py     # Scenario execution CLI
```

## Extending the demo

1. Copy a YAML file in `scenarios/` and modify business targets, actors, limits, or recording roles.
2. Implement a task class in `tasks/` only when the new business behavior cannot be expressed with the existing task set (`navigate`, `inspect`, `palletize`, `conveyor_transport`, `wait`, `wait_event`).
3. Keep task sequencing in the behavior tree and actuator-specific code in `controllers/`.
4. Add evaluation criteria to the scenario and validate both `events.jsonl` and `scenario_result.json` after each run.

For lower-level detail, see [Architecture](docs/ARCHITECTURE.md), [Runbook](docs/RUNBOOK.md), and [Asset inventory](docs/ASSET_INVENTORY.md).

## Notes

- This repository contains code and scenario configuration; NVIDIA Isaac Sim, NVIDIA assets, and pretrained policy files must be obtained and used under their respective terms.
- The included `output_demo/` record is useful for review. For larger-scale development, keep raw RGB/depth outputs outside Git or use Git LFS / release assets to avoid an oversized repository.
