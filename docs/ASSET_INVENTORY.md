# Asset Inventory

## Available now

| Asset | Container path | Role |
| --- | --- | --- |
| Full Warehouse | `/assets/Isaac/6.0/Isaac/Environments/Simple_Warehouse/full_warehouse.usd` | Completed reference asset; validated separately |
| SDG runtime warehouse | `/workspace/warehouse_demo/assets/warehouse_sdg_stage.usda` | Deterministic geometry-only racks, pallets, cartons and zones |
| Spot USD | `/assets/Isaac/6.0/Isaac/Robots/BostonDynamics/spot/spot.usd` | Mobile inspection actor |
| Spot policy | `/assets/Isaac/6.0/Isaac/Samples/Policies/Spot_Policies/` | Pre-trained locomotion controller |
| Replicator | `/isaac-sim/exts/isaacsim.replicator.*` | RGB/depth/semantic SDG output |
| UR10/conveyor examples | Isaac Sim extensions and deprecated standalone examples | Phase-two implementation reference |

The current completed download has been verified with `check_assets.py`:
`STATUS PASS unresolved=0`. The runtime SDG scenario uses the local geometry
stage because the current RTX/MDL path renders the Full Warehouse with an
error-color frame even when its file dependencies are complete. This keeps the
business demo visually valid while retaining the official asset for a later
material-fidelity profile.

## First scenario asset dependencies

`warehouse_inspection.yaml` remains the lightweight Spot-only baseline. The
production fulfillment demo is `warehouse_fulfillment_inspection.yaml` and
also requires the UR10 asset. Neither scenario requires an external navigation
policy or a new locomotion training run.

## Phase-two dependencies

The fulfillment scenario additionally needs an approved UR10 asset/workcell,
the conveyor setup, objects with collider/semantic labels, and an adapter built
against the exact Isaac Sim 6 APIs installed in this container. Those are kept
outside the runnable first scenario so that an inspection demo cannot silently
claim that pick-and-place is operating when it is not.
