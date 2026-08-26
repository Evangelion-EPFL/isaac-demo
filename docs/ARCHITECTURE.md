# Architecture

## Runtime flow

```text
warehouse_fulfillment_inspection.yaml
          |
          v
ScenarioRunner -> WarehouseSceneBuilder -> Full Warehouse USD reference
          |
          +-> ActorManager -> SpotActor -> SpotFlatTerrainPolicy -> PhysX joints
          |
          +-> TaskManager -> MissionSequence behavior tree
          |                     |
          |                     +-> WaitLeaf / NavigateLeaf / InspectLeaf
          |                     |                         |
          |                     |                         v
          |                     |                   WaypointController -> [vx, vy, yaw_rate]
          |                     +-> Selector / ParallelAll / Condition nodes for recovery extensions
          |
          +-> ConditionManager -> timeout / robot-fallen
          |
          +-> ReplicatorManager -> RGB / depth / semantic frames
          |
          +-> EventManager + MetricManager + TrajectoryRecorder
                                |
                                v
                 events.jsonl, trajectory.csv, scenario_result.json, demo.mp4
```

## Control cadence

```text
PhysX:              500 Hz  (dt = 0.002 s)
Spot locomotion:     50 Hz  (policy decimation = 10)
Scenario task tick:  50 Hz  (app_dt = 0.020 s)
Replicator capture:  10 Hz  (configurable)
```

The mission layer never operates joints. `NavigateTask` sets a waypoint;
`WaypointController` converts pose error to body-frame velocity; the NVIDIA
Spot policy turns that command into stable joint targets.

## Responsibility boundaries

| Area | Responsibility | Must not contain |
| --- | --- | --- |
| `scenarios/` | Business narrative, actors, targets, limits | Isaac API calls |
| `scenario_runner/` | Lifecycle, sequencing, conditions, reports | Robot-specific behavior |
| `tasks/` | Task lifecycle and success criteria | Joint control |
| `controllers/` | Task-to-actuator adapters | Scenario sequencing |
| `actors/` | USD actor and controller ownership | Mission decisions |
| `sensors/` | Cameras and SDG writers | Task control |
| `recording/` | Reproducible artifacts | Simulation decisions |

## Evaluation contract

The first scenario reports:

- `task_completion_ratio`: completed tasks / declared tasks.
- `duration_s`: mission time after warm-up.
- `route_length_m`: XY path length sampled at capture rate.
- `planned_route_length_m` and `route_efficiency`: straight-line mission baseline versus executed path.
- `waypoint_success_ratio` and `inspection_completion_ratio`: business-task coverage.
- `average_speed_mps` and `max_speed_mps`: locomotion performance.
- `final_waypoint_error_m`: final navigation target error.
- `inspection_dwell_seconds`: time spent in declared inspection tasks.
- `min_robot_height_m` and `max_robot_tilt_degrees`: stability and fall indicators.

The event stream includes task start/completion and scenario success/failure.
It makes recorded video, data and business events align to the same simulation clock.

The behavior tree is deliberately inspectable. `behavior_tree.json` records the
declarative mission sequence, while `events.jsonl` records each leaf transition.
The runtime also provides Selector, ParallelAll, and Condition nodes for adding
obstacle recovery, safety guards, or concurrent sensor checks without changing
robot controllers.

The scenario's `evaluation` section converts these measurements into explicit
criteria. `scenario_result.json` contains each criterion's boolean outcome and
an overall `evaluation_passed`; a visually completed route cannot silently pass
if safety, inspection coverage, timing, or route-efficiency requirements fail.
