# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repository is

A ROS 2 Humble software stack for the SyncAI robot (G23 quadruped / AMR chassis):
sensor drivers, LIO odometry, a **non-lifecycle port of Navigation2**, and the
byobu session manager that brings them up. The operator-facing half — the
Temporal-backed task orchestration API and the console it serves — is two other
repositories, and what is left here is one side of a contract; see "Out of
tree".

Three things shape almost every decision here:

1. **No lifecycle nodes.** The nav2 servers (map server, costmap, planner,
   controller, BT navigator) were re-implemented as plain `rclcpp::Node`s.
   There is no lifecycle manager — every node comes up active. This means
   **startup order matters** and is handled by `sleep` offsets in the byobu
   session specs (`config/sessions/*.yaml`).
2. **Everything is namespaced by `robot_id`.** A single DDS domain can host
   several robots, so node namespaces, topics, and TF frames are all prefixed.
   See "The robot_id convention" below — this is the single most common source of
   mistakes when editing launch files or params.
3. **The operator API is not in this repo.** `syncai_backend` lives in
   `chungweeeei/SyncAI-Robot-Backend` and `syncai_frontend` in
   `chungweeeei/SyncAI-Robot-Frontend`. Every REST route, WebSocket and 409
   code named in this file is documentation of a *consumer* of this stack, not
   of code you can edit here — and changing a service, topic, message or
   map-directory layout the backend calls is a cross-repository change. See
   "Out of tree".

`README.md` covers clone/build/run from a user's perspective. This file covers
the conventions and gotchas you need to edit the code correctly. Every package
under `src/` also carries its own `README.md` with its parameter tables, topic
names, package-local gotchas and the history behind its values — read it before
editing that package, and update it in the same change when you move a
parameter or a topic. This file keeps the current state and the reasons that
constrain an edit; dated history belongs in the package READMEs and git log.

## Package map

### Navigation (C++, nav2 port)

```
NavigateToPose (nav2_msgs) / NavigateToGoal (syncai_common) /
NavigateThroughPoses (nav2_msgs) / NavigateThroughGoals (syncai_common, patrol)
                                   → syncai_task_runner   (BT navigator; behavior_trees/*.xml)
                                   │
   compute_path_to_pose / _through_poses│follow_path
                    ┌──────────────┴──────────────┐
                    ▼                              ▼
          syncai_global_planner                    syncai_controller
              (Octo3D)                        (MPPI / RPP 3D)
                    │                              │
                    └─────── syncai_costmap ──────┘
                       (global costmap: no layers, frames + TF only;
                        local costmap: terrain + inflation)
```

**The stack navigates on 3D maps only.** A map is `map/<name>/octomap.bt`;
`Octo3D` plans on it, MPPI follows on the local costmap's terrain layer, and
stairs are climbed in stair mode. The planner still owns a global costmap
object with no layers: it carries the frame, the TF buffer, the robot pose and
the callback group Octo3D's overlay runs on. MPPI's planar code path is what
an `Octo3D` path on one level floor takes (`pathHasHeight` is a z *span*
test). A map without `octomap.bt` cannot navigate: the backend's map switch
refuses it with `stack_not_ready`. Still open on robot01: stair climbing end
to end, and the MPPI tuning.

| Package | Role |
|---|---|
| `syncai_nav_core` | Header-only abstract plugin interfaces (port of `nav2_core`). `GlobalPlanner` adds `isPathValid()`, the planner's own validity test for the last plan (`Octo3D` answers on its dynamic overlay); **A planner fails by throwing** (2026-11) one of `exceptions.hpp`'s typed `PlannerException`s — nav2 Iron's names (`GoalOccupied`, `NoValidPathCouldBeFound`, …) plus this stack's (`MapNotLoaded`, `MapLoading`, `StartInKeepout`, `GoalInKeepout`, `GroundDisconnected`); `planner_server` maps each to the result's `error_code`. An empty path is still a failure, with no finer reason. The codes are the interface's, not this package's, so it does not depend on `syncai_common`. |
| `syncai_util` | Shared helper library: geometry, odometry window, `SimpleActionServer`, node / robot utils, `path_height.hpp` (`pathHasHeight` / `lookupGroundZ`), `path_progress.hpp` (`firstLocalMinimum` / `PathProgress`: the robot's **forward-only** place on a path that may pass back over itself — every nearest-pose search on a path uses it since 2026-11, because a patrol route's later leg lies on top of an earlier one), `path_cusps.hpp` (`findCusps` / `splitAtCusps`: where a path turns back on itself, and the legs the controller server drives it as, since forward-only progress only passes a U-turn's tip once the robot has been there; `PathProgress` itself passes a cusp the robot turned round at within 0.6 m, and the server's on the handover) and `StairMode`, the stair state machine both 3D-aware controllers run. A `SHARED` target, not header-only, so a change here rebuilds every nav package; it depends on `syncai_common`, so the interface checkout is needed to build anything above it. `test/test_stair_mode.cpp` is ROS-free through `configure()`'s callbacks; `test/test_path_progress.cpp` covers the progress on out-and-back, loop and two-floor routes, and past a U-turn's tip the robot turned round short of; `test/test_path_cusps.cpp` the cusps of out-and-back routes against corners, noise and a stair landing. |
| `syncai_common` | Shared msg / srv / action interfaces — **not in this repo** (see below). Every interface the backend calls is there, and every server of one is in this workspace: `StartMapping` / `SaveMaps` / `ResetMapping` / `MappingStatus` (`syncai_mapping`), `ResetLIO` (`syncai_pointlio`), `Relocalize` / `IsValid` / `AutoLocalize` / `ResetOdometry` (`syncai_localizer`), `SetRobotState` / `BeginTask` / `EndTask` (`syncai_robot_state`, 2026-11: the robot's state machine and the judge of a task's start). `LocalizationStatus` (2026-11) is the localizer's latched facts for that state machine, and `DriverStatus` / `DriverFault` (2026-12) `syncai_driver_manager`'s: the robot's own motion state, emergency stops and fault codes. `RefineMap` / `SavePoses` have no server (the fork's `hba_node` was removed). `NavigateToGoal` is `nav2_msgs/NavigateToPose` plus `error_code` / `error_msg` in the result (`FOLLOW_PATH_FAILED` 100, `PLAN_FAILED` 200, `DOCK_FAILED` 300, `UNKNOWN` 1 — nav2 Iron's ranges) and `number_of_replans` / `status_msg` (one English sentence of what the navigator is doing) in the feedback; `NavigateThroughGoals` (2026-11) is the same to `nav2_msgs/NavigateThroughPoses`. **`ComputePathToPose` / `ComputePathThroughPoses`** (2026-11) are nav2's planner actions, goals field for field, with `error_code` / `error_msg` in the result, served by `planner_server` **in place of** the nav2 types (the BT nodes of the same names are their only clients); their 201–224 — nav2 Iron / Jazzy's numbers where nav2 has the reason, 220 up this stack's own: `MAP_NOT_LOADED`, `MAP_LOADING`, `START_IN_KEEPOUT`, `GOAL_IN_KEEPOUT` 223, `DISCONNECTED` — are copied unchanged into both navigation results, one table written out in four `.action` files. **`TrackPose`** (2026-11) is the last metre of a charge, served by `controller_server` on `track_pose` and called only by the `TrackPose` BT node: follow a `PoseStamped` topic (or a TF frame) plus a fixed offset, with `target_filter_window` (the median of that many seconds of targets, for a tracked thing that stands still), its own 33x codes inside `DOCK_FAILED` (a single untransformable pose is dropped and counted in `poses_rejected`, never `TRANSFORM_FAILED` by itself; `TARGET_UNSTABLE` 338 when the window's targets scatter). `DockToPose` went from the interface with docking on 2026-11-12 (its 301–305 retired, never reused); `DOCK_FAILED` (300) stays in the navigation results, the code the unused gait nodes still map to. |
| `syncai_costmap` | Costmaps with layered plugins (core classes `Costmap` / `CostmapROS` / `CostmapPublisher` in `costmap.hpp` / `costmap_ros.hpp` / `costmap_publisher.hpp`; a stale `build/syncai_costmap_2d` + `install/syncai_costmap_2d` from the package's old name keeps old headers on the include path — delete it) — two layers, **`TerrainLayer`** and `InflationLayer`, both in the controller's local costmap; the planner's global costmap has **no layers** (`CostmapROS`'s default `plugins` is empty, `LayeredCostmap::updateMap()` returns at once and `isCurrent()` is true). `TerrainLayer` is a rolling 2.5D grid of the lidar's returns (`TerrainGrid`, ROS-free, `test/test_terrain_grid.cpp`) judged with Octo3D's `SurfaceMapParams`: each cell's ground is the 0.25 quantile of 10 s of returns (the MID360's −7° lower FOV never sees the floor within ~3.9 m, so the floor under the robot is remembered from further off); a return 0.1–0.6 m above it is an obstacle — for a cell with too few returns for a ground of its own, above the nearest known ground within `sparse_ground_radius` (0.4 m) that the robot can walk onto from its own cell (never over the path's seeds, which reach a stair's treads), else the robot's own, or a slope's just-seen cells read as a wall; a return more than 0.75 m (`body_clearance` + `max_ground_lift`) over its cell's lowest is overhead and never stored, or a stair's underside becomes the ground and boxes the robot in; a surface not reachable over ≤ 0.17 m steps is an island, a larger step a ledge or drop-off (a drop only once the floor below it has been seen, which the −7° FOV leaves in shadow for ~8× its depth past the edge — so a drop is mostly unseen locally and the global plan is what keeps the robot off it, README), a disc steeper than 20° a slope; a ramp and a kerb are free, and a **stair is lethal, with nothing opening it** — stair mode climbs without the costmap. **Ray clearing**: a sample is removed from its cell when a later ray passes within 0.05 m of its height, so a departed person leaves the ground estimate too; a sample at the cell's ground only by a ray passing *under* it, and nothing within `ray_clear_end_margin` (0.6 m) of a ray's end, where it grazes its own surface. Where no ray comes, `obstacle_memory` (2 s). The planner's `plan` seeds the reach flood and, since 2026-11-07, opens the layer's **corridor**: within `plan_radius` (0.4 m) of a pose the planner lays for the flat gait (every pose outside a stair-gait span of `plan_crossings`; with no word for the plan, none), the step and slope rules — the planner's own, re-run here on worse data, and until then re-walling every sill, kerb and short slope the planner laid until a waiver per kind was added — are not run, and the obstacle band starts at the plan's own height there (or the cell's, when higher). A stair-gait span stays lethal. A costmap clear drops the costs and keeps the returns. The layer is **not current once the newest cloud's stamp is older than `cloud_timeout`** (1 s; no cloud, its TF missing, or Point-LIO behind), judged when asked — `Layer::isCurrent()` is virtual here (2026-11); before, a dead cloud aged into an all-FREE costmap. |
| `syncai_global_planner` | `ComputePathToPose` / `ComputePathThroughPoses` action server, `syncai_common`'s twins since 2026-11 whose result carries the failure's `error_code` (each `Octo3D` failure is a typed `syncai_nav_core` exception the server maps) (package renamed from `syncai_planner`; the node `planner_server`, its actions / services / topics and the `planner` log directory kept their names — delete a stale `build/syncai_planner` + `install/syncai_planner`, or the old pluginlib names keep resolving to the stale `.so`). One planner, **`Octo3D`** (OctomapPlanner3D), so an empty `planner_id` falls back to it; the planner does not wait for the costmap. **`compute_path_through_poses`** (2026-11, the patrol route) plans through every waypoint in order with `GlobalPlanner::createPlanThroughPoses()`, which `Octo3D` overrides to plan leg by leg from the cell the leg before ended on — its `createPlan()` takes the start's height from TF, so the generic join planned an upstairs leg on the robot's floor; every pose faces the next and only the last waypoint's heading is kept. The last plan is re-sent on `plan` at 1 Hz, trimmed to start at the robot's forward-only place on it, because the BT plans only when the path is blocked or the goal changes; the task_runner calls `clear_plan` on a cancelled or succeeded navigation, and a failed one keeps its route up to show where it failed — until no navigation has planned or checked it (`is_path_valid`) for `plan_idle_clear_time` (30 s), when the planner drops it itself. `is_path_valid` is always answered by the planner that made the last plan (`GlobalPlanner::isPathValid()`; an unknown id answers blocked with a warning), handed the last plan from the robot's place on. **Forbidden zones are `Octo3D`'s own**, `map/<name>/keepout.json` beside the tree (vector polygons in the map frame, each with a z band naming its floor, so a site's storeys are told apart), rasterised onto the surface map as a `KeepoutMask` (core = the polygon's cells on the band's floor, dilated by `keepout.block_radius` 0.25 = `robot_radius`, costed beyond like a wall) that rides beside the dynamic overlay's mask in every `BlockedView`: the search, the shortcut and `is_path_valid` keep off a zone as off a person, the goal snap moves a goal out of a zone's ring (never off a person, see below), a stair link with a point in a core is **cut** (a zone over a stair foot forbids the stair), a start inside a core fails `start_in_keepout` and a goal point inside a polygon `goal_in_keepout` (2026-11, before the goal snap, which would move a goal up to 0.25 m inside an edge out of the zone and plan there), and `clear_overlay` leaves zones alone. Read with the tree at boot and on every `load_map`; `planner_server/Octo3D/load_keepout` (`nav2_msgs/LoadMap`, `""` = none) reloads an edited file without a rebuild (parse error keeps the current zones); a broken file beside a good tree loads the map without zones and logs an error. **`Octo3D`** (prototype) plans on `map/<name>/octomap.bt` (written by `syncai_mapping`'s `clean_map --octomap 1`; the launch derives the path from `[map] pcd`'s directory), and since 2026-10-29 also streams the `map.pcd` beside it once for each traversable cell's **measured floor** (the median of its points, so the step edges and kerbs read metric heights: a 12 cm kerb the 0.1 m voxels make one cell is a kerb, a slope's contour lines vanish; +0.1–0.6 s; no `map.pcd` = the voxels, as before). It reduces the tree once, in a background thread, to a multi-layer 2.5D surface map judged with the robot's geometry (`body_clearance` 0.6, `robot_radius` 0.25 = the costmap's inscribed radius, `max_step_height` 0.17, `max_slope_deg` 20 on a plane fitted only when the disc spans more than one step so a kerb is level, `footprint_min_support` 0.8 — up to 20 % of a disc may be never-observed gaps, paid in cost, since the lidar never sees some floor under the robot's own track — plus a hole-fill and a "voxel above must be observed free" rule against ceilings seen from below), and runs A\* over it: a path cannot leave the ground, climb a wall, cross a riser / kerb / drop-off or change floors except over a **stair link**. The start height comes from TF to `<robot_id>/pointlio_body` (the planar `map → base_link` has z = 0); a goal's z picks the floor (`goal_z_mode`). **Stair links** come from the map's `poses.txt`: a stretch of the mapping track leaving one large component (≥ 10 m²) for another ≥ 0.3 m higher or lower is a stair the robot walked — within one mapping run: a `sessions.json` beside it (a map made in several runs, `syncai_mapping`'s `resume_mapping`) says where each run begins, and since 2026-11 no stair or gap link is laid across a run's start (`readTrackRuns`; a file that does not fit the track is not used and logged as an error); since 2026-10-25 a stair the track never took is also **detected** off the surface map (`stair_detect`: rejected surfaces between two floors' edges, laid from a stand-in walk through their middle by the same straight / flights readers), and those are the only routes between floors. Since 2026-11-02 the track also lays **gap links** (`gap_links`): where it crossed, in ≤ 2.5 m, between two components of ≥ 2 m² (a room, not a floor) no more than `gap_max_rise` 0.3 m apart — a door sill the map lost, a short slope the slope rule refuses — a straight crossing with `kerb_lead` either side, **kerb**-kind within `max_step_height` and **ramp**-kind above, both the flat gait's; a walked climb above that onto anything under 10 m² is **refused** with a note (dp's 2F ledge the operator drove up by mistake). Every link carries `kind` / `gait()` / `evidence` / `rise` (`StairLink`), and planner_server publishes the plan's crossings on **`plan_crossings`** (`std_msgs/String` JSON, latched; format `syncai_util/plan_crossings.hpp`; `GlobalPlanner::planAnnotations()`): kind, gait and pose span per crossing, tied to the plan by stamp and pose count; also every **narrow passage** (kind `narrow`, since 2026-11-02: the floor between the walls either side narrower than `narrow_max_width` 0.85 m, the footprint's diagonal, with its `width` and axis `heading`, grown by `narrow_lead` for squaring up — dp's 2F lab door reads 0.65 m), sent `slow: true` — as is, since 2026-11-10, every gap link a route takes in the flat gait (`StairLink::slow()`: a doorway the footprint rule closed has no traversable cell for the narrow test to measure from). **Of a crossing the followers read two bits and nothing else (2026-11-07)**: its `gait` and `slow`; the kind, evidence, rise, width and heading are for the log and the CLI (`syncai_util/plan_crossings.hpp` has why: each kind the planner laid used to need a case in the stair mode and a waiver in the terrain layer). `StairMode` enters stair mode on a rise only within a **stair-gait** span (a ramp / sill / gentle step is walked on the flat policy; with no word for the plan, the rise alone, as before) and hands the `slow` spans to MPPI's `slow_linear_vel` cap; `TerrainLayer` reads where the stair-gait spans are (a plan pose within `plan_radius` and `plan_z_band` of one, so a pose a floor under a flight is not the stair's), and its corridor along the plan (`plan_radius` 0.4: the plan's own heights as the ground, the obstacle rule alone, no step or slope rule) ends there. A controller handed one **leg** of a cut plan matches the sidecar on the plan's stamp and count and shifts the spans (`Controller::setPlanLeg`); a route preview planned between a navigation's plan and the server's ask no longer evicts its crossings (`recent_crossings_`). Every judge of a route reads one height, the **measured floor** (`SurfaceMap::zFloor`: the route's poses, the kerb and gap links' points; the stair readers keep the voxel tops), and a walked rise at `stair_min_rise` or above is never a gap link. The three judgements of "is this a stair" (planner, stair mode, terrain layer) are one since 2026-11-02. The track says *where* it is; the geometry is read off the map: a single flight (≤ 8 m) is laid as a **row of straight links** across its width, so a route crosses square to the risers (`stairCrossing`); a switchback stairwell as **straight flights joined by explicit 90° landing corners** (`stair_flights`; `StairLink::turns` lists the corners for the controllers), a U's corners placed where the robot's own **`footprint`** (the local costmap's polygon, one value in both files since 2026-11-26; `""` = the old turn disc) swept over the landing's whole motion — off the flight, both turns with heading overshoot, the leg, onto the next — leaves the most room, and a landing short of it named in a startup note with each step's room (dp_1125's landings 2 / 3 are too shallow for the M20 to turn on wherever the corners go); anything else keeps the **walked link**, smoothed and centred in the well, with a startup note saying why. A floor sample on a crossing takes the walked cell's height, not the nearest surface (a dip there reads as a descent to stair mode). **Dynamic obstacles**: a map-frame overlay of `pointlio/body_cloud` (`dynamic_overlay.hpp`, ROS-free) marks every return 0.1–0.6 m above a **traversable** cell (walls' returns fall in the footprint ring and are never marked; returns within `dynamic.self_radius` 0.6 m are the robot's legs), ray-cleared to 3 m, forgotten after 30 s. A plan refuses cells within `dynamic.block_radius` 0.35 m of a mark (the start's disc exempt) and pays for the band beyond; **the goal a route ends on is never moved off a mark** (`SurfaceAStar::snapGoal()`, 2026-11): a goal cell within `block_radius` of one fails `goal_unavailable` → 206 `GOAL_OCCUPIED` — the 0.5 m `snap_xy_radius` used to move it round the obstacle (0.42 m on robot01, 2026-11-06) — while a patrol's pass-through waypoint still snaps round one. **The first plan after `clear_overlay` waits for a scan** (≤ `dynamic.transform_tolerance` + 0.2 s, only while scans arrive): the planner recovery's retry used to run ~1.5 ms after its clear on an empty overlay and plan through the obstacle on the goal, so 206 never ended the goal. Its TF message filter runs on the **global costmap's callback group** — the thread that takes `/tf`; a thread of its own wedged the planner's TF on robot01, and is why the layerless costmap object stays. `is_path_valid` is answered on this overlay (planner_server remembers the last plan's `planner_id`): the floor stretch the robot is on only, and always valid while it is on a stair, because a replan mid-flight snaps to the wrong floor. `planner_server/Octo3D/clear_overlay` (`nav2_msgs/ClearEntireCostmap`) drops the marks. `planner_server/Octo3D/load_map` (`nav2_msgs/LoadMap`) switches the tree (see "Out of tree"). A missing `octomap.bt` logs one error and every goal fails `map_not_loaded`. The core (`surface_map`, `surface_astar`, `path_postprocess`, `stair_links`, `dynamic_overlay`, `keepout_zones` — the last needs nlohmann-json) is ROS-free; `octomap_planner_3d_cli` runs it offline (`--stats`, `--check-poses`, `--dump-image`, `--plan`, `--dynamic`, `--keepout`, `--synthetic … --write-bt`), also standalone from `plugins/octomap_planner_3d/standalone/`, and `test/test_surface_map.cpp` covers it. |
| `syncai_controller` | `FollowPath` action server, owning the 4×4 m rolling local costmap. Two path controllers are loaded: **`FollowPath` is MPPI** (`syncai_mppi_controller`) and **`FollowPathRPP3D`** (`RegulatedPurePursuitController3D`, the A/B) is Regulated Pure Pursuit with 3D matching and the stair mode woven through `computeVelocityCommands()` — the only RPP. The goal's `controller_id` picks one; an empty id fails the goal. Both trees name `FollowPath`. On a path with heights, MPPI and RPP 3D match the robot in 3D (robot height = `<robot_id>/pointlio_body`'s z − `lidar_height`, since `base_link` is planar), and the server's goal check adds `goal_z_tolerance` (0.5 m). Both controllers' nearest-pose search is the first local minimum from the pruned front, and the server's `goal_reached_max_remaining_path` gate and feedback use `PathProgress` (2026-11): a patrol route runs a corridor out and back, or ends where it started. A path that **turns back on itself** is handed to the plugin **leg by leg** (each with its place in the plan, `Controller::setPlanLeg`, so the planner's `plan_crossings` spans still apply to it), cut at its cusps (`syncai_util/path_cusps.hpp`, `cusp_min_angle` 2.0 rad over `cusp_window` 0.4 m, one floor only): each leg ends on its cusp facing the next, the plugin's final rotation turns the robot there and the goal checker's acceptance hands over the next leg — MPPI handed an out-and-back whole stopped 0.84 m short of the tip for good (robot01, 2026-11-02), and forward-only progress only passes a tip the robot has been to. **Stair mode** (`syncai_util::StairMode`, declared under each plugin's name with the same values): where the path rises 0.3 m within 1 m, stop about `stair_standoff` (1.0 m; `stair_standoff_down` for a stair going down, −1 = the same, 2026-11-25) before the stair, `set_policy_mode` to HIMLOCO (`syncai_driver_manager` serves it), settle 3 s, climb at 0.5 m/s, and switch back once the path `stair_exit_ahead_dist` (3.5 m) ahead is level — so a U landing keeps the stair policy and it goes back only on the top floor; keep `stair_standoff` + `stair_enter_dist` under that. **Both climb blind**: no costmap or collision check from the hold before the stair to the hold past its top (no obstacle avoidance on stairs, decided). At a planner landing corner (`StairMode::findCorner()`) the robot stops 0.15 m before it and turns in place. A path going **down is walked backwards** (`stair_descend_backwards`; HIMLOCO descends facing the risers): `StairMode::slopeAhead()` reads the direction off the **global plan** `setPlan()` was given — never the local path, whose heights both controllers zero in the planar frame. Both clamp their own acceleration (no velocity smoother in the stack). MPPI's `wz_max` 0.65 and RPP 3D's `rotate_to_heading_angular_vel` 0.65 are one calibration with `syncai_driver_manager`'s velocity scales — change them together (MPPI's `vx_max` 0.80 matches RPP 3D's `desired_linear_vel`; unmeasured). While the local costmap is not current, `FollowPath` **stops the robot** (zero + controller reset, cancel honoured) and fails the goal after `failure_tolerance`, at least 1 s, without a valid command (2026-11; before, it waited unbounded with nothing published, and `driver_manager` has no `cmd_vel` watchdog). An empty `goal_checker_id` resolves to the **first** of `goal_checker_plugins`. A second action on the same lock (`CONTROLLER_BUSY` 336 when `follow_path` holds it), **`track_pose`** (`syncai_common/TrackPose`, 2026-11), is the last metre of a **charge**, which starts only in front of its first target (`dock_max_start_distance` 1.5 m / `dock_max_start_lateral` 0.3 m, the dock gate's names): every pose of a `PoseStamped` topic (the charger's tag, as `charge.xml` publishes it) is taken into odom **at its own stamp**, offset, and handed to **`Charging`** (`ApproachController`: holonomic, strafes onto the target's axis with the nose on the tag, floors owed in the body frame) through `setPlan()`; no path, costmap or progress checker. The target is held in **odom** so that it can be filtered (`TrackTargetFilter`: the median of the goal's `target_filter_window`) and so that a failing odometry shows: a pose the odometry has not reached is waited for (`track_transform_wait`) and dropped, never the end of the goal by itself; targets that scatter stop the robot and end the goal `TARGET_UNSTABLE`; a robot pose faster than `track_max_odom_speed` stops it (`FAILED_TO_CONTROL`). `ChargeBackOff` (2026-11-18) is the same plugin at RL's floors, and `staging_goal_checker` (wide) ends `charge.xml`'s back-off with either; `test_approach_law` holds it wider than both laws' rest. Its goal checker is **`charge_goal_checker`** (`ApproachGoalChecker`: along / lateral / yaw in the target's frame, held for `settle_time`, never latched), each tolerance wider than where `Charging` lets that axis rest — change the two blocks together, `test_approach_law` reads both; the target freezes inside those tolerances. README, "Tracking a pose". |
| `syncai_mppi_controller` | **Local obstacle avoidance**: nav2 Humble's `nav2_mppi_controller` (1.1.20) under renamed symbols as a `syncai_nav_core::Controller` plugin. It outputs `cmd_vel` directly; the optimal trajectory is on `local_plan`. Additions over upstream, each because the gait does not do what MPPI assumes: no lifecycle; an **acceleration clamp** (`max_linear_accel` 1.0 / `max_angular_accel` 3.2 — no smoother here); a **walking floor** (`walk_vx_min` 0.30, RL stands still below it); an **in-place turn floor** (`in_place_wz_min` 0.45 pre-scale, RL does not turn below it); a **final rotation** inside `xy_goal_tolerance` (`final_rotation_wz` 0.65, the optimizer skipped, because `GoalCritic` and `GoalAngleCritic` stalled it there); a **direct approach** inside `approach_dist` 0.5 m once the optimizer asks to stand (turn onto the goal, walk at `walk_vx_min`, checked against LETHAL footprints); **3D path matching** and **stair mode** (`climbStairs()` runs first in the cycle and on the flight skips the optimizer for a carrot law, `stair_linear_vel` 0.5 / `stair_lookahead_dist` 0.6, speed changes on an S-curve); the **critics' goal is the navigation goal** (`CriticData::goal`), nullopt until the pruned path reaches it, not the last pose of the pruned path, which a corner brings into `GoalCritic`'s range mid-path; the optimizer's failure is a `PlannerException`, so `failure_tolerance` applies, and so is every path-handler failure (a TF miss, a robot far off its path; `std::runtime_error` until 2026-11, which ended the goal at once); and a path point is blocked for `PathAlignCritic` / `PathFollowCritic` when the footprint on it touches LETHAL, not only the centre cell. `TwirlingCritic` (5.0) is on against left-right weaving. A span the planner marks `slow` on `plan_crossings` (a door narrower than the footprint's diagonal, and since 2026-11-10 every walked gap it takes in the flat gait) caps `vx_max` at `slow_linear_vel` (0.30, `slowSpeedLimit()`, 2026-11) — by the bit, not the crossing's kind. **TC-MPPI** (time-correlated sampling, Lee & Lee ICRA 2025, written from the paper) is an option, `noise_model: "time_correlated"`, off by default (`"iid"` = upstream): smooth candidates conditioned on the last commands sent, replacing the gamma term and the Savitzky-Golay filter; a runtime set rebuilds its priors through `onParametersChanged()` and keeps the warm start; the ROS-free core is `tools/time_correlated.hpp`, unmeasured on the robot. A path without heights takes none of the 3D code. `model_dt` must equal 1 / `controller_frequency`; a longer controller period throws from `initialize()` and takes the server down. Needs `libxtensor-dev` / `libxsimd-dev` (dev stage). |
| `syncai_behavior_tree` | BT engine + navigation BT nodes (port of `nav2_behavior_tree`), plus the gait nodes written for the dock trees (which went on 2026-11-12 with `DockToPose` and `ComputeBackOutPose`) and kept for `charge.xml`: `SetMotionKey` (client of `syncai_driver_manager`'s gait switch), `Wait` (a `StatefulActionNode` timer, preferred over BT.CPP's `Delay`) and `WaitForMotionState` (`SUCCESS` once `mode` `data[1]` equals the requested state — MPC is 5 — `FAILURE` after its timeout), `ComputeStagingPose` (a pose 1 m back along its yaw; with `facing_landmark` the pose is a tag: stage out along its yaw, facing it); the M20's charging nodes (2026-11-30): `StartCharge` (client of the robot's own `/CHARGE`, `drdds/srv/StdSrvInt32` — so this package needs `drdds`; driver_manager's UDP `start_charge` went, the M20 never answered it) and `WaitForDocking` (`SUCCESS` once the latched `charge_status` reads charging, `FAILURE` on the robot's own error, not-charging or give-up during the run; `docking_check.hpp`), and for leaving the dock `Undock` (`/CHARGE` `command: 0`), `WaitForUndocking` (`charge_status` back to idle) and the condition `IsDocked` (`charge_status` charging or on the contacts; never on a robot without the topic); and the G23's charging nodes (2026-11): `DetectLandmark` / `PublishLandmark` (one class polling `detect_landmark`, which decides which sightings are **trusted** — `min_consecutive` in a row, and an `ambiguous` one (ArUco's mirrored solution not ruled out) per the `ambiguous` port: `drop` (default) or `ignore_orientation`, its position kept and its face turned square to the camera by `faceLandmarkToSensor()` (`landmark_facing.hpp`, 2026-11-18: accepting both solutions made the docking target change side 131 times in 85 s on robot01) — and waits for the first one or publishes each once on `tracked_landmark`) and `TrackPose` (client of `track_pose`, planar offset ports, or since 2026-11-18 a fixed `target_pose` whose frame it follows — `charge.xml`'s back-off to its staging pose) and `WaitForCharging` (2026-11-18: `SUCCESS` once `battery_state` (`sensor_msgs/BatteryState`, driver_manager's, `CHARGING` = the pack's net current over 0.1 A) reads charging for `hold_time` in samples received after it started — at ≥ `full_percentage` anything but `DISCHARGING`, since a full pack's current tapers out — `FAILURE` after its timeout with the last sample; `charging_check.hpp`). No BT node reads an action's error-code constants; the node → code table is in `syncai_task_runner`. `BtActionNode` / `BtServiceNode` have `report_failure()`; `BtServiceNode::on_timeout()` is empty by default so `ClearEntireCostmap` stays silent. |
| `syncai_task_runner` | The BT navigator (there is no `syncai_bt_navigator`). Serves `nav2_msgs/NavigateToPose`, `syncai_common/action/NavigateToGoal` on `navigate_to_goal` and, since 2026-11, the patrol route (`patrol.xml`) twice: `nav2_msgs/NavigateThroughPoses` on `navigate_through_poses` and its twin `syncai_common/action/NavigateThroughGoals` on `navigate_through_goals` — one `PoseNavigator<ActionT>` template, four instantiations, one navigation at a time across all four. The nav2 actions stay until nothing sends them (rviz's `goal_pose` subscriber with `navigate_to_pose`). Failure reasons: BT action nodes write `failed_node` / `failure_msg` (and `failure_code`, the action result's own code) to the blackboard on abort, and `goalCompleted()` maps the node name to `PLAN_FAILED` / `FOLLOW_PATH_FAILED` / `DOCK_FAILED` / `UNKNOWN` — for the two planner nodes, the planner's own 2xx in place of 200 (2026-11); `status_msg` comes from `nav_status_msg`, written by the nodes at each turn of the tree. A goal preempted or rejected before the tree runs is ABORTED with an **empty** result (`error_code` NONE). Trees are selected per goal by `NavigateToGoal.behavior_tree` (bare name → `behavior_trees/models/<robot_model>/`, then `behavior_trees/`; absolute paths work), empty = `move.xml`; a tree that drives one robot's gait is only under `models/`, so another model's goal is rejected, never run on the wrong robot — `charge.xml` is `models/g23/charge.xml` and `models/m20/charge.xml` (`robot_model` is a read-only parameter the launch sets from the INI). **`patrol.xml`** (`navigate_through_poses`' default, `default_nav_through_poses_bt_xml`) is `move.xml` planning with `ComputePathThroughPoses` on `remaining_goals`: drive through every waypoint without stopping or turning, and finish at the last one like a MOVE (xy + heading). The navigator drops a waypoint from `remaining_goals` once the robot is within `waypoint_passed_radius` (1.0 m) of it on its floor (z within `waypoint_passed_z_tolerance` of the robot's ground, 2026-11), or once its place on the path is beyond where the path passes that waypoint (`waypoint_progress.hpp`: one the robot went by wide of the radius used to keep every later one in the list), never the last, so a replan starts from the next one, while `goals` (what `GlobalUpdatedGoal` watches) keeps the client's list; `navigate_through_poses`' result is Empty, `navigate_through_goals`' NavigateToGoal's. The move / charge trees are `Octo3D` + MPPI. **The M20's `charge.xml`** (2026-11-30; goal `pose` = the dock, yaw out of its front) = **tried twice** (a `RecoveryNode`): a fresh plan + the staging leg to 1.75 m in front of the dock, facing it → `Wait 2000` → `StartCharge` (the vendor's `/CHARGE`, `command: 1`; docked by hand on robot01 in ~30 s) → `WaitForDocking` (`charge_status`, the robot's own BasicStatus.Charge; `docking_check.hpp`; 90 s); then `WaitForCharging` (15 s). The robot docks itself, so no motion key and no back-off (how it leaves the dock is not known yet); the retry walks back to the staging pose, since a failed docking is mostly a poor start position, and does not check that the robot is still standing (no motion state is published); a robot already docked skips to the battery check. **A seated M20 ignores `cmd_vel`, so every M20 navigation undocks first**: `models/m20/move.xml` / `patrol.xml` are copies of the shared trees with an auto undock (`IsDocked` → `Undock` → `WaitForUndocking`, ~12 s, the robot left ~1.5 m out) in front — change them with the shared ones — and an empty `behavior_tree` resolves per model too (`selectBtFilename()`); `models/m20/undock.xml` is the undock alone. The shared trees do not hold it (a G23 has no `/CHARGE`); `Undock` / `StartCharge` wait for `/CHARGE` at their first tick, not at tree load, so a navigation off the charger does not need it. Every M20 tree starts with `DockStateSettled`, which fails the goal `DOCK_FAILED` while `charge_status` is 1 / 3 / 4 (entering, leaving the dock, docking error). **`move.xml`** clears `planner_server/Octo3D/clear_overlay` at every new goal and checks the path once a second against `is_path_valid` and replans only when it is blocked at the same spot for 10 s (`IsPathValid blocked_time`) or the goal changed — replanning at 1 Hz turned the robot back into blockers mid-detour; an `is_path_valid` timeout or a missing pose **keeps** the path. `FollowPath` gets four retries with a 60 s refill and there is no `Wait` recovery, so (retries + 1) × `failure_tolerance` (~16 s) is how long the robot waits for a blocker that closes the way — sized to outlast `blocked_time` so the replan comes first; change the two together. **`charge.xml`** (the G23's, 2026-11; goal `pose` = the charger's **tag** in the map, yaw out of its face) = the same staging structure to 1.4 m in front of the tag, facing it → `SetMotionKey 5` (MPC) → `WaitForMotionState 5` (5 s) → `Wait 3000` → `DetectLandmark` (detection starts only after the switch, 5 s) → `Parallel`(`PublishLandmark`, `TrackPose` with `Charging` / `charge_goal_checker`; both detection nodes `ambiguous="ignore_orientation"`, since every sighting from the staging pose is ambiguous) → `Wait 2000` (standing still: the goal check accepts a position while the gait is still stepping, and a lie-down sent then rolled robot01 over, 2026-11-18) → `SetMotionKey 2` + `Wait 4000` (lie down, 2026-11-12) → `WaitForCharging` (2 s of charging within 10 s, 2026-11-18; all three guesses), everything from the MPC switch on **tried twice** (a `RecoveryNode`, 2026-11-18): before the retry the robot goes back to `{staging_pose}` with `TrackPose target_pose` — still standing in MPC after a failed approach, with `Charging`; lying without charging, it stands up first (`SetMotionKey 0`, after which the gait controller is in RL; `WaitForMotionState 1`) and backs off in RL with `ChargeBackOff` (RL's floors, unmeasured backwards) — and the retry switches to MPC again; the charger's geometry is `TrackPose`'s `offset_x` in the tree (0.50 m since 2026-11-18, the derived 0.54 having left robot01 0.043 m short of the contacts; one run) and `Charging.view_distance` must equal it; failures are `DOCK_FAILED` with `track_pose`'s 33x in the detail; RL (`key 1`) restored on the final failure only while the blackboard's `charge_lie_down_sent` is false (set before the lie-down key, so never after a refused one); it ends **lying on the charger and charging**, and since `undock.xml` went (2026-11-12) no tree leaves it (STANDUP and a back-off are the caller's). `track_pose` is first waited for at the first charge goal. `bt_loop_duration: 50` ms ticks at 20 Hz and doubles as every BT node's per-tick spin budget (halved) — a latency knob, not just a rate. |

### Localization & sensing

| Package | Role |
|---|---|
| `syncai_pointlio` | **The LIO front end.** Point-LIO (output model) over the Livox `CustomMsg` + IMU (the G23), or the M20's vendor `PointCloud2` + IMU (`lidar_type: 1`; inputs are the `lidar_topic` / `imu_topic` parameters since 2026-11-24 — the launch sets the Livox's `/<robot_id>/livox/{lidar,imu}` before the model's file, and `m20.yaml` names the vendor's absolute `/LIDAR/POINTS_UDP` / `/IMU`; the lidar reader is best effort for every robot, since a reliable one never matches the M20's best-effort cloud; its per-point `timestamp` read since 2026-11-25 through `lidar_time_field`, and since the merged cloud's two lidars are often 100 ms apart in one message, cut into scans by time by `ScanMerger`, each handed to the filter once both lidars (told apart by `ring`, `lidar_source_*`) have passed its end, `lidar_merge_holdback` 0.12 s behind the newest point at the latest, and a lidar 0.5 s behind the other WARNed as down — README, "A cloud of two lidars"): node `pointlio_node` at `/<robot_id>/pointlio`, `lio_odom` / `body_cloud` / `world_cloud`, TF `<robot_id>/pointlio_odom → <robot_id>/pointlio_body`, and `reset` (`ResetLIO`). Every published cloud is **motion-compensated** into the body frame at the end-of-scan stamp (`MapBuilder::deskewToEndBody`); `body_cloud_dense` is the same scan at `dense_filter_num: 2`, published only while subscribed, for `syncai_mapping` — the filter still sees `lidar_filter_num: 6`. Consumers: `syncai_mapping` and `syncai_localizer` (through absolute names their launches inject), `lio_bridge`, both costmaps, the planner's overlay. Two-thread `MultiThreadedExecutor`: lidar / IMU subscriptions on their own callback group so the IMU reader never drops samples behind the timer, while the timer and `reset` share the default one, because `resetCB` takes no lock against the timer. Once the buffered scans span more than `max_lidar_backlog` (0.3 s) it **skips scans**, at most `max_lidar_skip` (2) in a row with their IMU still fused, rather than fall further behind for good — nothing downstream can see a late stamp, and a saturated CPU once left it minutes behind. Its own local map — what every scan point is matched against, never `map.pcd` — is an **`IVoxMap`**: 2 m hash grids, a nearest search over the point's grid and its 6 face neighbours, an LRU at 1 000 000 grids that is a memory bound and forgets nothing (what forgets, since 2026-12, is `map_forget_after`: a voxel no scan point has landed in for that long loses its point — 0 = off, the M20's 1800 s, unreplayed), all upstream Point-LIO's (`point-lio-with-grid-map`); `IVoxMap` is written here because faster-lio's iVox is GPL-2.0 and this package is MIT. Each `map_resolution` (0.2 m) voxel holds one point, the first (**first-wins**, upstream's rule), and **`IVoxMap` enforces it itself** from one set of occupied voxels for the whole map (since 2026-11-09; judged outside the map from the update's 5 nearest neighbours, as upstream does, a voxel took more points whenever its first was not among them, and over a 70 h run the map grew to 290 points per grid until the search's cost skipped scans); the first scan goes through it too, and the neighbour search stops at the update's √5 m gate. The voxel went 0.3 → 0.2 m with it, because one point per 0.3 m voxel matched worse than the leaky map had (README, "The local map"). Do not bring back FAST-LIO2's rule of keeping the point nearest each voxel's centre: kept over every scan ever inserted, that point walks off the surface over a night of laps (the package README has the divergences it is suspected of). First-wins keeps whatever the first look got wrong until a `reset`. Not yet replayed against a full night. Its launch is the one definition of the node's configuration; nothing `include()`s it. |
| `syncai_mapping` | **The mapping back end — not in this repo** (`chungweeeei/SyncAI-Robot-3D-Mapping`, C++, imported by `dependencies.repos`; edit it there, and keep its own `dependencies.repos` pins in step). Its parameter names were renamed there (`keyframe_delta_m`, `loop_gicp_max_corr_dist`, `map_clean_sparse_min_hits`, …); an old key is silently ignored. `pgo_node` at `/<robot_id>/pgo`: services `start_mapping` / `save_maps` / `reset_mapping`, topics `map_cloud` (rviz) / `map_cloud_file` (the notice the backend reads) / `mapping_status` (latched) / `loop_markers`, TF `map → <robot_id>/pointlio_odom` (identity while IDLE, so the console's live scan survives), and the `/dev/shm/syncai_pgo/<robot_id>` PCD hand-off. It comes up **IDLE** and banks nothing until `start_mapping` (`start_on_launch: true` for bag replay). 3-thread executor because `start_mapping` / `reset_mapping` block on the `ResetLIO` client, so `m_pgo_mutex` is load-bearing. Its `local_frame` must equal pointlio's `world_frame` (not adopted from the odom header). Loop edges are `small_gicp`-registered and planar (x / y / yaw), with fixed sigmas and a per-keyframe gravity prior — the fork's ICP lifted revisited corridors in z. `clean_map`, spawned by a successful `save_maps` with `save_patches`, **replaces `map.pcd`** minutes later without people and one-off returns (state in `map_clean.recipe.json`); it is a **detached process** (own session, nice 10, `oom_score_adj 500`, one per host by `flock`), so it survives the mode switch. `ros2 run syncai_mapping clean_map map/<name>` re-cleans by hand. Needs GTSAM, `small_gicp`, OctoMap and `nlohmann-json3-dev`. |
| `syncai_localizer` | **The relocalizer, nav session only.** Two-stage GICP (`small_gicp`, 0.25 m then 0.1 m) of `pointlio/body_cloud` against `[map] pcd`, broadcasting `map → <robot_id>/pointlio_odom` (frame adopted from the first odom header). **Its names are in the bare `/<robot_id>` namespace** — `/<robot_id>/localizer_node`, `/<robot_id>/relocalize`, `relocalize_check`, `initialpose`, `map_cloud`, `auto_localize`, `reset_odometry` — not `/<robot_id>/localizer/…`; the backend calls the bare names. Registration is motion-gated (`min_update_trans` / `max_update_interval` / `static_blend_alpha`) and capped at 5 Hz; the tuning history is in `params/localizer_params.yaml`. **No map is a state it runs in** (since 2026-10-29): with `[map] name:` empty (a robot with no map yet — every first deployment) or its `map.pcd` missing, the launch starts it with `map_path: ""` and no boot guess; it broadcasts the identity `map → <robot_id>/pointlio_odom` (as pgo_node does while IDLE, so the console's 3D view has a `map` frame for the live scan and the robot), latches an empty `map_cloud`, skips registration, and loads a map on `relocalize` without a restart. Until then the launch started nothing, which left no `map` frame at all. Three-thread executor: services + `initialpose` on their own group so a multi-second `loadMap` never gaps the TF (`ICPLocalizer::m_target_mutex` exists for that split), and a third because `reset_odometry` blocks on its `ResetLIO` client. `auto_localize` is the kidnap search (poses.txt keyframes × a yaw sweep, `GlobalLocalizer`, its own GICP pair); unlike `relocalize` it **blocks and its success is a result**, with deadlines on both halves. `reset_odometry` recovers a **diverged Point-LIO**: seed from a hint or the last *trusted* registration, pause intake, call `pointlio/reset`, gate on its `last_odom_time`, keep `map → body` continuous, converge, optionally fall back to the global search; `skip_seed` goes straight to the search after a full scan window (what the backend calls). Robot must be stationary. Each round's correction is applied **per direction** by localizability (`localizers/localizability.*`, from GICP's Hessian: a corridor's along-axis correction stays with Point-LIO), gated against the last accepted pose (`jump_gate.*`, 5-round streak cap), on the newest `track_accum_scans` scans; a guess is withdrawn after `guess_timeout_sec`; lost (`lost_backoff.after_rounds`, 25 non-converged rounds in a row) with no guess pending, it retries every `lost_backoff.interval` (1 s) instead of at 5 Hz, because each lost round is a capped-out rough stage and the CPU it burns is Point-LIO's; for the same reason the nav spec starts it at `nice -n 10`, so on a saturated CPU it yields to Point-LIO. Thresholds are first guesses, not replay-verified; `test/test_localizability.cpp`. The boot guess is the last trusted pose it saved (`config/state/<robot_id>/last_pose.json`, tmp + fsync + rename, written only once a guess has converged on the loaded map) when that file is for the same map, else `[initial_pose]`; the file carries the ground's z, so a robot shut down on 2F boots on 2F (README, "The last pose file"). **It reports facts, never a verdict** (2026-11): the latched `localization_status` (`syncai_common/LocalizationStatus`, published on a change) carries the loaded map, `relocalize_check`'s answer (`converged`) and `pose_epoch`, which changes on every map load and every guess queued (wherever `localize_success` is cleared; seeded from the wall clock so a restart never repeats a value). `syncai_robot_state` allows an operator's confirmation on `converged` and withdraws one on any other `pose_epoch`; a converged boot guess confirms nothing, and going lost withdraws nothing (README, "Localization status"). |
| `syncai_lio_bridge` | **The only odometry source — not in this repo** (`chungweeeei/SyncAI-LIO-Bridge`, Rust / rclrs; edit it there). Converts `map → pointlio_odom → pointlio_body` into `odom → base_link` TF + `/<robot_id>/odom` + the AMCL-style `map → odom` correction, all projected to 2D (x, y, yaw) so the planar nav stack never sees a tilted frame. Angular velocity from the gyro of the IMU Point-LIO's body is, by choice (its README has why). It does its own TF (rclrs has no `tf2_ros`). `lio_bridge.launch.py` sets every parameter inline but the two that are the **robot model's** (2026-11-25, its own `params/models/<robot_model>.yaml`, refusing a model with no file): `lidar_frame`, the URDF link that IMU is (G23 `lidar_top_imu`, M20 `imu`), and `imu_topic` (G23 `livox/imu`, M20 the vendor's absolute `/IMU`) — hard-coded for the G23 until then, which on an M20 left the node waiting for its extrinsic for good, with no odometry. |
| `syncai_bringup` | `bringup.launch.py` — robot_state_publisher over the model's URDF (`description/G23.urdf`; `M20.urdf` for `robot_model: m20`, whose fixed joints are its two cameras, `lidar_link` (identity: `/LIDAR/POINTS_UDP` is stamped with it, the merged cloud already in the body frame) copied from the vendor's `/tf_static` on 2026-11-24, and `imu` (0.0632, −0.0268, 0.0435), DEEP Robotics' MJCF `imu_site`, unmeasured on the robot) + the Livox driver, only for a model whose params have its block (the G23's `g23.yaml`; the M20 has none), + for the M20 `syncai_m20_joint_state` (`MODEL_JOINT_STATES`), so its legs are on `/tf`. The G23's URDF carries **`lidar_top`, the lidar itself** (the frame the driver stamps `livox/lidar` with) and under it **`lidar_top_imu`**, the lidar's IMU at `-t_il` from `syncai_pointlio`'s params — what Point-LIO's body frame physically is. `syncai_lio_bridge` / `syncai_robot_state` close their chains on that IMU's link, named per model in their own params (`lidar_frame`: the G23's `lidar_top_imu`; on the M20 `imu` for both); `camera_optical_frame` hangs off `lidar_top`. The fleet runs **MID360 and MID360s**: `[sensor.lidar] type` picks the JSON schema, and the driver's network JSON is **generated** per `robot_id` into `/tmp/syncai_bringup/` from `[sensor.lidar] ip` + `type` + `host_ip` (params) — the vendor JSON in the driver's share dir is not read. No camera node (see "Camera"). |

**Camera.** Exactly one process may hold the V4L2 device (the second opener
does not fail at `open()`; it dies at `S_FMT` with "Device or resource busy"
long after the pane has scrolled), and that process is `syncai_camera_feeder`,
started by the nav, mapping and calibration sessions (each its own
`camera_feeder` window; `switch_mode` never runs two sessions at once). Nothing
else in the stack opens the camera —
do not add a second opener (a `vizionsdk_ros2` node in `bringup.launch.py`
used to be one; what it learned about the hardware is in `syncai_bringup`'s
README). **One writer of its controls, too**: the feeder writes the ISP
controls at capture start and, while streaming, the exposure a caller asks for
through its `exposure_override_us` parameter (the ArUco detector, while it
looks for the dock's marker) — a second writer (`v4l2-ctl` by hand,
SyncAI-Robot-Charger's `camera_control.py`) is not seen by either and wins
until the next set. The camera is not configured in the instance INI.

### Hardware & system

| Package | Role |
|---|---|
| `syncai_driver_manager` | **UDP bridge to the gait controller — not in this repo** (`chungweeeei/SyncAI-Robot-Driver-Manager`, Rust / rclrs; edit it there). Sends `cmd_vel` with per-direction velocity scales (`scale_fwd` … `scale_turn_r`, ROS parameters in its `params/models/g23.yaml`; a runtime `set_speed_scale` override does not persist), serves `set_motion_key` / `set_policy_mode`, receives telemetry, and owns the safe-shutdown path (safety lock + lie down) — which has **zero call sites** today, so `safety_locked` / `RobotState.low_level_mode.safety_state` read `false` for want of a trigger, not because anything was checked. **Its robot model is its own params layer** (2026-11): the launch reads `[system] robot_model` and loads the package's `params/models/<robot_model>.yaml` after its shared `params/driver_manager_params.yaml` (only the sensor monitor's period and timeouts), and refuses a model with no file; `m20.yaml` drives the Lynx M20 over its own UDP protocol (`robot_protocol: m20`: stand, lie down and `cmd_vel` only, every other call `success: false`, none of the G23 topics published but `battery_state`, re-published from the vendor's `/BATTERY_DATA` (`drdds/msg/BatteryData`, its two packs combined; the same `sensor_msgs/BatteryState` and QoS as the G23's, so `syncai_robot_state` and `WaitForCharging` read either robot), so it needs `drdds` built on every robot), and only the robot's own parameters are declared. **What the M20 says of its own health is on the latched `driver_status`** (`syncai_common/DriverStatus`, 2026-12, M20 only): `MotionState` and `HES` out of its basic status report, the fault list of its abnormal status report (1002/3, each `errorCode` with the manual's name and a `WARNING` / `PROTECTION` severity) and `link_alive` (false after 3 s without a report), published on a change. The node judges and stops nothing on it — `syncai_robot_state` does; until then a soft emergency stop was one log line (robot01, 2026-12-01: a CHARGE ran on against a robot lying on the floor). Its sensor monitor's lidar topics are per model too — the M20's are the vendor's absolute `/LIDAR/POINTS_UDP` / `/IMU`. |
| `syncai_robot_state` | **Aggregates odom / battery / wifi / motor_states / `mode` / `safety_locked` / TF into `syncai_common/RobotState` — not in this repo** (`chungweeeei/SyncAI-Robot-State`, Rust / rclrs; edit it there). Runs at **1 Hz** (`publish_rate: 1.0` in its params). `RobotState.mode` polls `syncai_sys_manager`'s `get_mode` and reads `AUTO` until the first answer; Since 2026-11 it also **owns the robot's state machine** and is the one judge of whether a task may start: `state` rolls up ERROR (a task ended FAILED; latched) > UNINITIALIZED (no operator has confirmed the position — the boot state, and again after any change of `localization_status`'s `pose_epoch`) > RUNNING (a task `begin_task` accepted) > CHARGING > WARNING (battery < 20 %, cleared above 25 %) > IDLE, with `state_message` saying why. **ERROR has a second cause since 2026-12**: the robot's own controller, on `driver_status` (the model's `driver_status_topic`; the M20's, empty = not subscribed on a G23) — a soft or hard emergency stop or a `PROTECTION` fault latches it, the latch outlives the report (an M20 leaves a soft emergency stop by itself after 3 s), and `state_message` carries the code (`The robot reported a fault: soft emergency stop; 0x8211 CPU Usage Overload Protection. …`); a `WARNING` code is shown and latches nothing, and nothing acts on a lost link. It serves `set_robot_state` (the operator's switch: IDLE needs the localizer converged, either target releases ERROR — refused `FAULT_ACTIVE` while the controller still reports the fault), `begin_task` (refused `ERROR_LATCHED` for any task, `NOT_INITIALIZED` for one that drives on the map, `BUSY`) and `end_task` (FAILED latches ERROR). In memory only: a restart is UNINITIALIZED again, which is what a mode switch should do. `localization_valid` is still TF presence. A stale transform is never expired: `localization_valid` stays true once `map → base_link` has been seen. |
| `syncai_sys_manager` | Python. Five managers behind ROS services: wifi (`scan_wifi` / `connect_wifi`, `wifi_status` at 1 Hz from a cache refreshed every 5 s), mDNS (`avahi-publish <robot_id>.local`), conf (declares `robot_id`), monitor (host memory / disk to stdout at 1 Hz), and **node** (`NodeManager` — byobu session lifecycle, `switch_mode` / `get_mode` / `restart_mode`; see "Running the stack"). Also ships the host udev rules (`udev/99-syncai-devices.rules`). |
| `syncai_camera_feeder` | **The single opener of `/dev/syncai/camera0` — not in this repo** (`chungweeeei/SyncAI-Robot-Camera-Feeder`, Rust / rclrs + GStreamer; edit it there). One `v4l2src` (MJPEG 1280×720@60) teed, undecoded, into RTP/JPEG on `udp://127.0.0.1:5008` for the WebRTC worker and `image_raw/compressed` (30 Hz, SensorData QoS, frame `<robot_id>/camera_optical_frame`); it exits on any pipeline error and its launch respawns it. Its parameters are read-only but one, **`exposure_override_us`** (2026-11; microseconds, 0 = none): a set while streaming rewrites `v4l2src`'s `extra-controls` with the configured string and only the exposure changed (clamped to 100–16600 µs). `syncai_landmark_detection`'s ArUco detector is its caller; the override lasts until a set of 0 or this node's restart, and a failed write is not reported (check with `v4l2-ctl`). Needs the `dev` stage's `libgstreamer1.0-dev` / `libgstreamer-plugins-base1.0-dev`. |
| `syncai_landmark_detection` | **Finds a known landmark with the robot's own sensors — not in this repo** (`chungweeeei/SyncAI-Robot-Landmark-Detection`, C++; edit it there), for the last metre of a charge. The node `landmark_detector` serves `detect_landmark` (`syncai_common/DetectLandmark`) through pluginlib detector plugins (made like the planner's and controller's); ArUco is the first, reading `syncai_camera_feeder`'s `image_raw/compressed` + `camera_info` only while polled, so it never opens the camera. It only detects: no motion, no threshold on what it returns (`charge.xml`'s `DetectLandmark` / `PublishLandmark` nodes judge). **While awake it sets the camera's exposure through the feeder's `exposure_override_us`** (2026-11, `ArUco.exposure.*`): auto exposure meters the whole frame and burnt the dock's marker out (robot01, 2026-11-11), so the plugin steps through a ladder of exposures until the marker reads, steers the marker's own region to a target brightness, then **holds** that exposure for the approach (a change moves the corners `track_pose` steers on) and gives the camera back at standby — the console's picture is darker meanwhile. No feeder, or no answer, costs the adjustment with a warning, never a detection. A `NOT_DETECTED` carries the plugin's reason and is logged by the node (throttled). None of the exposure values is measured on the camera yet; SyncAI-Robot-Charger's `camera_control.py` writes the same controls and must not run beside it. The nav session starts it (its own `landmark_detector` window, 2026-11); the mapping session does not. Its CMake requires the `dev` stage's `libopencv-contrib-dev` (the aruco module). |
| `syncai_m20_joint_state` | **The Lynx M20's leg and wheel angles on `/tf`** (rclrs 0.8, in this tree, 2026-11-24): `m20_joint_state_node` turns the vendor's `/JOINTS_DATA_10HZ` (`drdds/msg/JointsData`, domain 0, absolute name; the vendor's 10 Hz copy of its ~190 Hz `/JOINTS_DATA`, which was read and thinned until 2026-11-24 — `joints_topic` names either) into `<robot_id>/joint_states` in `M20.urdf`'s joint names, which `robot_state_publisher` publishes as the 16 moving links. The conversion is the vendor's own (`raw × dir + offset` and its one-off ±360° start-up correction, transcribed from `sdk_deploy`'s `M20_sdk_deploy`; the vendor's MJCF has `M20.urdf`'s geometry and axes); `cargo test` holds a lying and a standing reading from robot01. Stamped with our clock (the vendor's is its computer's uptime); so the legs' TF is 10 Hz; `publish_rate` (20, `robot_state_publisher`'s own `publish_frequency`) caps only a faster `joints_topic`. Started by `bringup.launch.py`'s `MODEL_JOINT_STATES` for the M20 only, and named there rather than in `syncai_bringup`'s `package.xml`; it needs `drdds` (`scripts/sparse_import.sh`). |

**rclrs params files are keyed on a bare `/**`**, not the `/**/<node>` the rest
of this workspace uses: rclrs matches a key only when it is exactly `/**` or
the node's fully-qualified name, so a wildcard key silently matches nothing and
every parameter falls back to its code default.

### Out-of-tree packages and the Rust underlay

What `src/` holds: the `syncai_*` packages above plus `src/third-party/`. Seven
of those packages are not tracked here and are materialised back into `src/`
by `vcs import < dependencies.repos` (every entry on branch `dev`, over HTTPS):

| Package | Repo |
|---|---|
| `syncai_common` | `chungweeeei/SyncAI-Robot-Interface` |
| `syncai_mapping` | `chungweeeei/SyncAI-Robot-3D-Mapping` |
| `syncai_driver_manager` | `chungweeeei/SyncAI-Robot-Driver-Manager` |
| `syncai_robot_state` | `chungweeeei/SyncAI-Robot-State` |
| `syncai_lio_bridge` | `chungweeeei/SyncAI-LIO-Bridge` |
| `syncai_camera_feeder` | `chungweeeei/SyncAI-Robot-Camera-Feeder` |
| `syncai_landmark_detection` | `chungweeeei/SyncAI-Robot-Landmark-Detection` |

Each kept its package name, executables and launch file when it moved, so the
session specs did not change. Edit them in their own checkouts: a change made
in those directories is untracked, and the next `--force` import overwrites it.
The next package to move out gets an entry in `dependencies.repos` (and in
`scripts/build.sh`'s checkout table), not a new file.

**The four Rust packages build on an underlay baked into the image.** The
`rust-underlay` stage builds ros2-rust (`rclrs` from source,
`rosidl_generator_rs` and the standard interfaces rebuilt with Rust bindings)
into `/opt/ros2_rust_underlay`, with the three ros2-rust repos pinned to SHAs in
`ARG`s that must be bumped together. It exists because the Rust bindings are
generated only for interface packages built after the generator — the apt
copies ship none. `rclrs`'s and `rosidl_runtime_rs`'s `build.rs` are patched to
rerun on `AMENT_PREFIX_PATH` (upstream keeps stale link-search paths). It is
sourced between `/opt/ros/humble` and the workspace (`~/.bashrc`,
`scripts/build.sh`, robot01's `command:`), so its rebuilt `common_interfaces`
overlay the apt ones for the **whole** workspace, C++ included. A workspace
that once built those interface packages in `src/` keeps stale `build/` +
`install/` copies that shadow the underlay — delete them, or configure fails on
a missing `register_rs.cmake`. `tf2_msgs` needs no underlay: the apt package
already ships Rust bindings.

### Third-party (`src/third-party/`)

| Package | How it is managed |
|---|---|
| `behaviortree_cpp_v3` | Pinned to upstream tag `3.8.8`. Unmodified. |
| `direct_visual_lidar_calibration` | `koide3/direct_visual_lidar_calibration`, pinned to a main SHA. Targetless camera → lidar extrinsic calibration, run by hand on bags recorded in `CALIBRATION` mode. Has **git submodules**, so `third-party.repos` is imported `--recursive` (`scripts/build.sh` refuses a checkout without them). Needs Ceres 2.2 (jammy ships 2.0), Iridescence and `libgtsam_unstable` from the image's stages, plus `pcl_ros` / `cv_bridge` / `fmt` / glog / glfw from apt. Builds only against GTSAM 4.2. |
| `livox_ros_driver2`, `Livox-SDK2` | MID360 / MID360s driver |
| `small_gicp` | Pinned to upstream tag `v1.0.1`. Unmodified. The registration backend of `syncai_localizer` and `syncai_mapping`'s loop verification. Ships its own `package.xml` with `<build_type>cmake</build_type>`, so colcon builds it as a plain CMake package found by `find_package(small_gicp)`. |
| `vizionsdk-ros2` | TechNexion camera wrapper. **Nothing starts it**; it is still imported and built. Needs the closed-source VizionSDK `.deb`, which the `Dockerfile` downloads (`VIZIONSDK_VERSION`); there is no rosdep key for it. |
| `sdk_deploy` | DEEP Robotics' public SDK repo (BSD 3-Clause), pinned to a main SHA. **Not vcstool's**: it is in `third-party-sparse.repos` and arrives through `scripts/sparse_import.sh` (run by `scripts/sync.sh` and CI) as a partial clone with a sparse checkout of two of its seven packages, ~190 MB of ~810 MB: **`drdds`**, built — the message types of the M20's own stack (`/JOINTS_DATA` is `drdds/msg/JointsData`), which decode the robot's live topics, read by `syncai_m20_joint_state`, `syncai_driver_manager` (`/BATTERY_DATA`) and `syncai_behavior_tree` (`StartCharge`'s `/CHARGE`) — and **`M20_sdk_deploy`**, the vendor's RL deployment node, checked out but given a `COLCON_IGNORE` (it builds only with `-DBUILD_PLATFORM=arm`, for `colcon.meta` when it moves to `build:`). Every package directory there that the file's `build:` does not list gets one; `scripts/build.sh` re-applies them (`--markers-only`) before every build, so a whole checkout made by hand builds `drdds` alone too. |

All but `sdk_deploy` are checked out by vcstool from `third-party.repos`; bumping one is a
one-line `version:` edit there plus `vcs import --recursive < third-party.repos --force`.
The import target is the workspace root, not `src`: the keys already carry
`src/`. The FAST-LIO2 fork once imported at `src/third-party/FASTLIO2_ROS2` was
ported in-tree (`syncai_pointlio`, `syncai_mapping`, `syncai_localizer`,
`syncai_common`); a checkout left on disk still builds a duplicate `localizer`
package — delete it (`rm -rf src/third-party/FASTLIO2_ROS2 build/localizer
install/localizer`).

## The robot_id convention

Every launch file reads `[system] robot_id` from **`config/system.ini`** via a
`read_robot_id()` helper, falling back to `default_robot` with a warning. The
resolved value is used as the **node namespace**.

`config/system.ini` is tracked but **empty**. Per-robot identity comes from
`config/instances/robot.ini` (`robot01.ini` until 2026-10-28), which
docker-compose bind-mounts over `config/system.ini` inside the container — the
backend's compose mounts the same file, named by its `ROBOT_INSTANCE`
(default `robot` since 2026-10-28; a name with no file is mounted as an empty
directory, silently, so keep the two repos in step). That file has exactly four
sections: `[system]` (`robot_id`, and `robot_model` — see "The robot model"
below), `[map]` (`name`, plus the `pcd` path written
with configparser interpolation as `map/%(name)s/map.pcd`, so switching maps is
a one-line `name:` edit, and `name:` left **empty** means no map yet — the
first deployment's INI, on which AUTO still comes up (see "Facts about this
stack the backend depends on")) —
which is what the backend's map-switch route writes, in place, without
round-tripping the file through configparser. Nothing in this repo writes this
file; that it stays rewritable one line at a time is part of the contract with
the backend), `[initial_pose]` (only the localizer's fallback: its boot guess
is the last pose it saved, `config/state/<robot_id>/last_pose.json`, when that
file is for the same map — the INI is still never written here), and
`[sensor.lidar]` `ip` + `type` (`mid360` or
`mid360s`). The model is load-bearing: the JSON *section name* is what
Livox-SDK2 maps to a device type, so a wrong `type` yields no point cloud and no
error. A missing `type` warns and falls back to `mid360`.

The C++ packages' launch files use the relative path `config/system.ini`, which
works because **processes are expected to run with the workspace root as their
cwd** — the session specs start every pane there, and `colcon.meta` and
`ruff.toml` rely on the same assumption. `syncai_sys_manager` instead defaults
to the absolute `~/robot_ws/config/system.ini` (`SYNCAI_SYSTEM_INI` /
`system_config:=`) — and so does the backend, from its own container, which is
why that path is an interface too.

Three rules follow from namespacing:

- **Topics are written as relative names** in params YAML and in code
  (`map`, `scan`, `pointlio/body_cloud`), so they inherit the namespace
  automatically. Never hardcode `/<robot_id>/…` in a subscriber. There are
  **no** exceptions: an absolute, fleet-wide `/robot_state` was tried and
  reverted, because every per-robot consumer is scoped to exactly one robot.
- **TF frame names are NOT namespaced by ROS.** Launch files therefore override
  frame parameters explicitly (`robot_base_frame: <robot_id>/base_link`,
  `frame_id: <robot_id>/lidar_top` on the Livox driver). The values in the YAML are only fallbacks
  for running a node without its launch file. `global_frame` stays plain `map`.
- **Params files use `/**/<node_name>:` wildcard keys** (except the rclrs
  packages', see above), so the same file works at any namespace. When a
  process hosts more than one node (e.g. `planner_server` + its internal
  `global_costmap`), the launch `Node` must have **no `name=`** — a
  launch-level name remaps *both* nodes to the same name and the internal
  costmap silently loses all its parameters. Extra dicts passed to such a Node
  land under the `/**` wildcard and reach both nodes.

`use_sim_time` is set **only** in the params YAML, never in launch. A launch
override placed after the params file would silently win over the YAML value.

### The robot model

`[system] robot_model` (2026-11) says what *kind* of robot this is — `g23`, or
`m20` for DEEP Robotics' Lynx M20 — where `robot_id` says which one. A missing
key is read as `g23` with a warning (every INI before it is a G23's). Each of
the six in-tree launches loads, in order, a later file winning key by key:

```
<package>/params/<node>_params.yaml         factory params
<package>/params/models/<robot_model>.yaml  the model's differences (tracked)
config/params/<robot_id>/<node>.yaml        the runtime overlay (controller / planner)
{ frame overrides }
```

- **A model's files are in the packages** (2026-11-24; `config/models/<model>/`
  until then), beside the factory file each lays over, as
  `syncai_driver_manager` keeps its own. The launch reads the *installed*
  share, so a new model file needs a build of its package first
  (`--symlink-install` links per file); `model_params_file:=` names any file.
- **Nothing falls back.** Every model has a file in all six packages
  (`syncai_bringup`, `_pointlio`, `_localizer`, `_global_planner`,
  `_controller`, `_task_runner`), and a launch raises when the model's file is
  missing or does not parse — the opposite of the runtime overlay, which is skipped: another robot
  coming up on the G23's footprint and gait floors looks healthy and is not. A
  model that changes nothing for a node says so with a block that holds no
  key, which the launch does not hand to rcl.
- **The factory files are still the G23's**, so every package's
  `params/models/g23.yaml` holds no key — but `syncai_bringup`'s, which holds
  the whole `livox_lidar_publisher` block (the Livox is the G23's lidar;
  `model_nodes` in `model_keys.yaml`), and `syncai_pointlio`'s, which holds the
  seven sensor keys (`lidar_type`, `imu_acc_scale`, `lidar_min_range`,
  `satu_*`, `r_il` / `t_il`; `model_keys`, which every model's file must set,
  since the factory file has none of them) — and a key another model's file
  leaves out is inherited from the G23 silently. `config/models/model_keys.yaml` names that
  (`factory_model`), lists the keys another model must set, and the groups
  that must hold one value across files (`lidar_height` in five of them);
  `config/models/test_model_overlays.py` checks both, and that every key in a
  model file exists in the factory file. Those two and `config/models/README.md`
  stay in `config/models/`, because the rules span packages; what else is
  left there is DDS files (`config/models/<model>/fastdds.xml`). Moving the
  G23's own values out of the factory files into `g23.yaml` is a move of keys,
  not a launch change.
- **Every package has an `m20.yaml`** (2026-11-25), so `robot_model: m20`
  starts the nav session — on first values, for flat ground: the body's sizes
  from `M20.urdf` posed at robot01's standing joint reading (footprint
  0.82 × 0.48 m, `body_clearance` 0.8), `lidar_height` 0.60 (measured), the
  operator's limits (`vx_max` / `wz_max` 1.0, `max_step_height` 0.2), the gait
  floors at 0.1 (0 would also switch off MPPI's direct approach and back-out),
  a longer MPPI lookahead for the 0.82 m body on a 5 × 5 m local costmap
  (`time_steps` 34, `prune_distance` 2.5, the horizon at 1.0 m/s inside its
  half-width), and **stairs on for testing** (2026-11-25):
  `use_stair_mode: true` with the M20's own gait indices
  (`stair_policy_mode: 1` Stairs / `flat_policy_mode: 0` Basic, which its
  gait bridge switches on `set_policy_mode`), `Octo3D.stair_links: true`, and
  `stair_descend_backwards: false` (the M20 walks down forwards; the G23's
  `true` is HIMLOCO's); after the first stair runs on robot01 (2026-11-25)
  `stair_linear_vel` 0.7, `stair_exit_behind_dist` 1.2 (the 0.82 m body) and
  `stair_standoff_down` 1.5.
  Nothing has driven the robot; `config/models/m20/README.md` has what is
  measured and what is not.
- `bringup.launch.py` picks the URDF by model (`MODEL_URDF`; `urdf_file:=`
  still wins), and starts the Livox driver only when the model's params have
  a `livox_lidar_publisher` block (`g23.yaml` does; the M20's lidars are the
  vendor's, so `m20.yaml` does not and its bringup is `robot_state_publisher`
  alone).
- A params file is not everything that differs between models: a behavior
  tree that drives the gait is per model under
  `syncai_task_runner/behavior_trees/models/<robot_model>/` (`charge.xml`);
  the C++ defaults and the out-of-tree packages' params are the G23's for
  every robot today (the session specs' camera windows carry `models: [g23]`,
  compose's devices are `docker-compose.robots.<SYNCAI_ROBOT_MODEL>.yml`) —
  but `syncai_driver_manager`'s, `syncai_mapping`'s (`map_clean_min_range`,
  `map_clean_lidar_height`: 0.60 m on the M20, measured),
  `syncai_robot_state`'s (its six input topics, an empty one not subscribed, and
  `lidar_frame`) and `syncai_lio_bridge`'s (`lidar_frame`, `imu_topic`), which
  have the same per-model layer in their packages (and are not in
  `model_keys.yaml`).
  `config/models/README.md` has the list and the "change together" table.

## Build

**Builds run inside the robot container, not on the host** — and the container
is typically a live robot. Do not run `colcon build` automatically after editing;
leave building to the user unless they explicitly ask.

```bash
docker compose up -d            # infra + robot01 (docker-compose.yml `include`s the robots file)
docker compose exec robot01 bash
# inside, workspace is at /home/syncrobotic/robot_ws and is the cwd
colcon build --symlink-install
colcon build --packages-select syncai_global_planner
source install/setup.bash

# or from the host, in a throwaway container made from the same image:
docker compose -f docker-compose.build.yml run --rm build [colcon args...]
```

`docker-compose.build.yml` is **standalone** (own project `name:
syncai-build`, not `include`d) and its one service runs `scripts/build.sh` as
its *entrypoint*, so `run build --packages-select x` appends to
`colcon build --symlink-install` instead of replacing it. It is a **release
build** (`BUILD_TYPE`, default `Release`: `-DCMAKE_BUILD_TYPE` plus
`--cargo-args --release`; a plain `colcon build` leaves most packages
unoptimised), and an own `--cmake-args` / `--cargo-args` replaces those, so
repeat the build type in it. Same image as robot01 on purpose: the artefacts
land in the shared bind-mounted `build/` + `install/`. It therefore only
`rosdep check`s by default (`BUILD_ROSDEP=check`) — an apt install into a
throwaway container never reaches robot01, so a missing dep is a `Dockerfile`
change. The script restores the `livox_ros_driver2` `package.xml` when a
`vcs import` has deleted it, and refuses to start on an empty vcs checkout,
naming the `.repos` file to import per missing directory (a `dir:repos` table
of the seven third-party and seven first-party checkouts). The first-party checks
matter most: an absent `src/syncai_common` fails every package, but an absent
`syncai_mapping` / `_driver_manager` / `_robot_state` / `_lio_bridge` /
`_camera_feeder` / `_landmark_detection` fails *nothing* — colcon builds a
workspace with no way to save a map, no gait bridge, no `RobotState`, no
odometry, no camera and no charger detection. After
colcon it deletes the rclrs nodes' installed `share/<pkg>/rust/` source copy
together with its `rust_packages` index marker — a marker left without its
directory makes cargo fail every later Rust build. Its `build:` block
duplicates `x-robot-common` (compose `extends` would drag the devices / nvidia
runtime / X11 mounts along) — keep the two in sync.

Recreating a robot container wipes hand-installed build dependencies. Re-run
`rosdep install --from-paths src --ignore-src -r -y`; Sophus
(`syncai_pointlio`), GTSAM (`syncai_mapping`), Ceres and Iridescence
(`direct_visual_lidar_calibration`) are source builds that come from the
image's stages and are the only dependencies `rosdep` does not cover.

The `Dockerfile` is multi-stage, and every slow build is a stage that depends
only on `base`, so BuildKit runs them in parallel and no `dev` edit invalidates
them: `base` (ros-base + cyclonedds + uid-1000 user) → `deps-builder` →
`livox` / `gtsam` / `sophus` / `ceres` / `iridescence` (one library each,
installed with `DESTDIR=/out`; GTSAM is the slow one — keep these stages free of
anything that changes often); `base` → `rust-underlay`; `base` →
**`runtime-base`** (2026-11: what the built workspace needs to *run* — the
linked libraries by their runtime packages, GTSAM, the Rust underlay, byobu /
multilog / nmcli, the GStreamer plugins, the three `.bashrc` source lines) →
`dev` (runtime-base plus colcon, compilers, every `-dev` package, the Rust
toolchain, Node.js, the VizionSDK `.deb`, and the Livox / Sophus / Ceres /
Iridescence trees). **A package a node needs while running goes in
`runtime-base`, one only `colcon build` needs in `dev`**: a linked library put
in `dev` by mistake still runs on robot01 and then fails the release image's
build; something loaded at run time (a GStreamer element, a tool a node shells
out to) put in `dev` is caught only by `check_runtime.sh`'s list or on a robot.
Compose builds `target: dev`. There is **no rviz2** or
`pointcloud_to_laserscan` in the image (the robot has no display);
`ros-humble-map-msgs` is listed explicitly because those used to pull it in.
Most of `dev`'s largest layer is VTK + Qt5
regardless: `libpcl-dev` hard-Depends on them. `chmod -R a+w /opt/rust` runs
once, at the end of `rust-underlay` — a second walk duplicates the 516 MB
toolchain in another layer. `dev` is a pure ROS image: do not add a pip package
for a process that runs in another container.

### The release image

Two more stages make the image a robot runs **without a checkout** (2026-11;
arm64 only): `dev` → `builder` (`COPY src/`, `scripts/build.sh` with
`BUILD_SYMLINK=0`, skipping `direct_visual_lidar_calibration` and
`vizionsdk_ros2`; never shipped) and `runtime-base` → **`release`** (the
builder's `install/`, `config/sessions/`, `config/cyclonedds.xml` and the
M20's `config/models/m20/fastdds.xml`, a
`MANIFEST` of every checkout's SHA, and `deploy/` — the compose file,
`install.sh` and the templates for the host, carried in the image so they are
never another version). The path is still `/home/syncrobotic/robot_ws`: the
rclrs packages' ament hooks and every `setup.sh` bake the absolute install
prefix in. The stage checks itself and a failure fails the build:
`check_build.sh` (every package a Release build), `check_libs.sh` (`ldd` over
every ELF in `install/`), `check_runtime.sh` (what is reached by name: byobu,
multilog, nmcli, the feeder's GStreamer elements, `sys_manager` importing from
its bytecode-only install, every launch the session specs name, and the M20's
`rmw_fastrtps_cpp` / `drdds` / `syncai_m20_joint_state`, which the G23 smoke
test never loads). It is built
**only by `.github/workflows/release.yml`** (manual; weekly without a push),
which runs the smoke test inside it and pushes
`ghcr.io/<repo>:release-<YYYYMMDD-HHMM>` — the version is the build time, there
are no git tags. `scripts/release/save_bundle.sh` turns that into a directory
for a robot with no network, and `install.sh` from it installs, updates and
rolls back against `/opt/syncai`, the robot's data directory and the backend's
`ROBOT_WS`. `docs/release-deployment.md` is the procedure. What follows from it
when editing:

- **A session spec or `cyclonedds.xml` change ships with the image**, not with
  the host; `config/instances/`, `config/state/`, `config/params/`,
  `config/calibration/`, `map/` and `log/` are the host's and are mounted path
  by path (`docker-compose.release.yml`).
- **`docker-compose.release.robot.yml` duplicates robot01's service** from
  `docker-compose.robots.yml` (it cannot `include` a file the target does not
  have): a mount or environment variable added to one belongs in the other.
  The model's hardware is **not** duplicated: `docker-compose.release.yml`
  `include`s it with `docker-compose.robots.<SYNCAI_ROBOT_MODEL>.yml`, the
  same files development uses, shipped in `deploy/` — a new model's file goes
  in the Dockerfile's `deploy/` COPY too, and a new model's DDS file in its
  `config/` COPY. `install.sh` refuses `.env`'s `SYNCAI_ROBOT_MODEL` and the
  INI's `robot_model` disagreeing. It has postgres and temporal only, no
  pgadmin / temporal_ui.
- **The release build needs `scripts/sparse_import.sh`** (`drdds`, which
  `syncai_driver_manager` needs on every robot): `release.yml` runs it after
  the vcs imports, and `prepare.sh` does not count its untracked
  `COLCON_IGNORE`s as a dirty tree.
- **The backend reads three things from the host that are the image's**:
  `config/cyclonedds.xml` (and, on an M20, `config/models/m20/fastdds.xml`) and, read-only, `src/syncai_controller/params/` and
  `src/syncai_global_planner/params/` (the settings pages' factory defaults).
  `install.sh` copies them out of the image on every switch; moving or renaming
  either params directory is a cross-repository change, as before.
- **The smoke test runs in both images**, so it may use nothing from `src/` and
  no tool only `dev` has.
- A statement that the production stages could be recovered from git history
  stood here and in the `Dockerfile` until 2026-11. No revision ever held them.

`colcon.meta` at the workspace root carries per-package cmake args. colcon only
finds it because its `--metas` default is the relative `./colcon.meta` — same
cwd-is-the-workspace-root assumption as the launch files. Its only entry is
`livox_ros_driver2`, which needs `-DROS_EDITION=ROS2 -DDISTRO_ROS=humble`:
without it its `CMakeLists.txt` takes the pre-Humble branch and configure dies
with `NOTFOUND`. The flags live here because upstream only configures itself
through its own `build.sh`; the checkout stays pinned and unmodified.

**After every `vcs import` that touches `livox_ros_driver2`, regenerate its
`package.xml`** — the repo ships only `package_ROS1.xml` / `package_ROS2.xml`,
`build.sh` is what copies one into place, and `package.xml` is in that repo's
own `.gitignore`, so a re-import deletes it and every ament package in the
workspace fails to configure:

```bash
cp -f src/third-party/livox_ros_driver2/package_ROS2.xml \
      src/third-party/livox_ros_driver2/package.xml
```

`Livox-SDK2` deliberately has **no** `package.xml` — colcon picks it up as a
plain CMake package via `project(livox_sdk2)`. Adding one would turn it into an
ament package and require a build type and dependency list it does not have.

**Every colcon run prints an `ERROR` for `behaviortree_cpp_v3` — ignore it.**
It reads `Exception in package identification extension 'ament_cargo' in
'src/third-party/behaviortree_cpp_v3' … Only one <build_type> element is
permitted.` with a traceback, but nothing is broken: BT.CPP's `package.xml` has
two `<build_type>`s gated by `$ROS_VERSION` conditions, `colcon-ros-cargo`
0.2.0 reads them before evaluating the conditions, and colcon falls back to the
ROS identification and builds it normally. Upstream fixed it (PR #32) but has
not released it. Bump the pin (`COLCON_CARGO_PIP` in the `Dockerfile`) when a
0.2.1 / 0.3.0 ships, not to a git SHA — that `ARG` also feeds `rust-underlay`.
Do not edit BT.CPP's `package.xml` either: the next `vcs import --force`
reverts it.

## Running the stack

The stack comes up as a **byobu session, one per operating mode**, built by
`NodeManager` in
`src/syncai_sys_manager/syncai_sys_manager/managers/node_manager.py`. There is
no launcher script: a ROS node is the entrypoint, which is what lets the
operator console bring the stack up and switch modes remotely.

An operating mode **is** a session:

| `RobotMode` | Session spec | byobu session | Log subtree |
|---|---|---|---|
| `AUTO` = 2 (default) | `config/sessions/start_nav.yaml` | `syncai-dev` | `log/stack/<robot_id>/<name>/` |
| `MANUAL` = 1 | `config/sessions/start_mapping.yaml` | `syncai-mapping` | `log/stack/<robot_id>/mapping/<name>/` |
| `CALIBRATION` = 3 | `config/sessions/calib_lidar_camera.yaml` | `syncai-calib` | `log/stack/<robot_id>/calib/<name>/` |
| `MAINTENANCE` = 0 | — | none | — |

`MAINTENANCE` is not a mode you switch *into*; it is what `get_mode` reports when
no session exists. The live mode is never stored — it is derived on demand
from which session byobu actually has, so it stays correct across a `sys_manager`
restart and does not drift when someone builds or kills a session by hand.
`setup_session()` adopts a running session rather than rebuilding it, which is
what makes restarting `sys_manager` mid-mapping-run harmless.

`CALIBRATION` is bringup with the livox driver on `PointCloud2`
(`livox_xfer_format:=0`) plus the camera feeder, for recording lidar-camera
calibration bags — not even `driver_manager` or `robot_state`, so lie the
robot down before switching to it. It is a mode because it holds the same lidar
UDP ports and camera the other two do, and `switch_mode`'s kill-all-then-build
keeps them exclusive. The backend's mode route accepts `MANUAL` / `AUTO` only,
so it is a `ros2 service call`. The procedure is
`docs/lidar-camera-calibration.md`, with its tools in `scripts/calibration/`
and the `lidar-camera-calibration` skill under `.claude/skills/`.

Three services, namespaced under `robot_id`:

```bash
ros2 service call /<robot_id>/get_mode     syncai_common/srv/GetMode
ros2 service call /<robot_id>/switch_mode  syncai_common/srv/SwitchMode "{mode: 2}"
ros2 service call /<robot_id>/restart_mode syncai_common/srv/RestartMode "{}"
```

`switch_mode` kills *every* known session before building the target one, and
refuses to rebuild the mode that is already live — in `MANUAL` that would drop
an unsaved map, because `pgo_node` accumulates its keyframes in RAM and
`save_maps` is the only thing that serialises them. That is why **starting a
new map is not a mode switch**: `pgo/reset_mapping` does it in place. Rebuilding
the live session on purpose (a wedged stack) is `restart_mode`: refused in
`MAINTENANCE`, with two sessions up, and always in `MANUAL` (it cannot tell
whether the map was saved), so in practice it restarts `AUTO`. The backend does
not call it today. `sys_manager` itself runs **outside** the specs — it is the
robot container's main process (`command:` in `docker-compose.robots.yml`), so
`docker compose up -d robot01` brings the stack up on its own. Add it as a
window in a spec and `kill_session` would kill the pane it is running in.

The window list is **data**: `config/sessions/*.yaml` holds windows / panes /
commands / `sleep` offsets / `multilog` names, and `NodeManager` holds the byobu
plumbing. The schema is documented in the `NodeManager` docstring (`session`,
`select`, `windows[{name, cwd?, models?, panes[{cmd, sleep?, log?, enter?}]}]`;
a window with `models` runs only on those `[system] robot_model`s — the
camera windows are `[g23]`, so an M20 runs neither). `sleep`
is where the startup ordering lives. The nav session's windows, in order:
`bringup` → `localization` (pointlio + localizer) → `lio_bridge` → `plan_ctrl`
(planner + controller) → `task_runner` → `driver_manager` → `robot_state` →
`camera_feeder` → `landmark_detector`. There is no map server: the localizer
reads `map.pcd` and `Octo3D` reads `octomap.bt` (and `keepout.json`) straight
off disk.
Sessions are built **detached** — the caller is a ROS node with no TTY. Neither
spec has a backend, frontend or rviz2 window: the first two run in their own
containers (so a mode switch interrupts neither), and the robot has no display
(the workstation rviz config `config/rviz2/` went on 2026-10-28 unused; the
console shows the same topics).

The specs are counterparts, not variants. `start_nav.yaml` *localizes* against
an existing map — `syncai_localizer` loads one during construction, and with
none it only holds an identity `map` frame — so it cannot build the map it needs; `start_mapping.yaml` is the
other half: `bringup` → `lio` (`syncai_pointlio` + `syncai_mapping`) →
`driver_manager` → `robot_state` → `camera_feeder` (2026-10-28, so the
operator driving the run keeps the console's camera view), and deliberately
**no** localizer / lio_bridge / planner / controller / task_runner.
`robot_state` is there for its `mode` field alone — the console's mode chip
reads it to know the switch to `MANUAL` landed. Both specs set `select:` to
`bringup` because its log answers "is the lidar alive?".

Logs: multilog writes `current` plus gzipped rotations (16 MiB × 100, sized
for three days of the localizer at ~20 MiB/h; `n10` held ~8 h and lost the
first half of the 2026-10-30 incident). The cap is by size, not age, so a node
spamming warnings rotates its history out faster — copy the logs off before
recovering a robot. `log/` sits in the bind-mounted workspace, so it survives a
container recreate and a host reboot. There is no log-reading helper:

```bash
tail -f log/stack/<robot_id>/planner/current
zcat log/stack/<robot_id>/planner/@*.s | less
```

`ROS_LOG_DIR` points at a tmpfs (ephemeral); the byobu `pipe-pane` capture is
the persistent record. There is no keyboard-teleop window — a pane where a
stray keypress is a motion command; the console's teleop covers it, and with no
backend `teleop_twist_keyboard` remapped onto `/<robot_id>/cmd_vel` is the
fallback.

## Out of tree: the backend and the console

| Repo | What it does |
|---|---|
| `chungweeeei/SyncAI-Robot-Backend` | FastAPI + rclpy in one process on port **3000**: Temporal task orchestration, task templates and schedules, the map catalogue, TTS, bag recording, and the teleop / telemetry / point-cloud WebSockets. |
| `chungweeeei/SyncAI-Robot-Frontend` | Next.js console (dev server on 3001): dashboard with the 3D point cloud, `/mapping`, `/maps` + the map editor, `/recordings`, `/tasks`, `/settings`. Talks to the backend and to nothing else on the robot. |

Neither is imported, built or launched from here. The backend runs in its own
container on the robot, with host networking on DDS domain 1, and discovers the
nodes in `src/` over DDS. The infra it needs — postgres and temporal — is in
this repo's `docker-compose.yml`, because the robot is where it is deployed.

### What that means when editing this repo

**This stack's ROS surface is the backend's API, one layer down.** Renaming a
service, changing a message field, moving a file inside `map/<name>/` or
changing a node's namespace is a cross-repository change: say so in the commit
message and keep the old shape working until the backend has moved. The surface
it actually uses:

| Here | Used by the backend for |
|---|---|
| `syncai_common` msg/srv/action (`SyncAI-Robot-Interface`) | every call below — it builds against that repo, not this checkout |
| `robot_state` topic (`syncai_robot_state`) | the telemetry WebSocket and `GET /api/v1/robot/state`, whose `state` the console shows as the robot's state chip (2026-11), with `localization_converged` (the Confirm control may be pressed) and `state_message` — which since 2026-12 also carries a fault of the robot's own controller with its code, `state` then being ERROR with no task having failed |
| `begin_task` / `end_task` (`syncai_robot_state`, `syncai_common/BeginTask` / `EndTask`, 2026-11) | every task run's first and last activity, a schedule's included: a refusal fails the run at once (no `end_task`, no ERROR), an accepted run reports its outcome exactly once and FAILED latches ERROR. Fail closed — no answer is a failed run |
| `set_robot_state` (`syncai_robot_state`, `syncai_common/SetRobotState`, 2026-11) | `POST /api/v1/robot/state`, the console's Confirm / release control. The backend, not the node, refuses it while a job runs. Since 2026-12 it can answer `FAULT_ACTIVE` (3): the robot's controller still reports the fault that latched ERROR, and `message` names it |
| `switch_mode` / `get_mode` (`syncai_sys_manager`) | `POST /api/v1/robot/mode`; its gateway waits 45 s / 70 s for them |
| `scan_wifi` / `connect_wifi` / `wifi_status` (`syncai_sys_manager`) | the network router |
| `cmd_vel`, `set_motion_key` (`syncai_driver_manager`) | teleop WebSocket, STANDUP / LIEDOWN steps |
| `NavigateThroughGoals` (`syncai_common`) on `navigate_through_goals` (2026-11; `nav2_msgs/NavigateThroughPoses` on `navigate_through_poses` beside it, the backend's PATROL until it migrates) | the PATROL step: `poses` in order, each pose's z its floor, only the last one's heading used (intermediate ones are passed through without stopping); `behavior_tree` empty = `patrol.xml`; feedback `number_of_poses_remaining` / `distance_remaining` / `status_msg`; result `error_code` / `error_msg`, NavigateToGoal's table |
| `NavigateToPose` on `task_runner`, and `NavigateToGoal` on `navigate_to_goal` (the same, with `error_code` / `error_msg` and `status_msg`) | the MOVE step; the backend still sends the nav2 action, which stays until it has moved. The DOCK / UNDOCK steps (`behavior_tree: dock.xml` / `undock.xml`) went from both repos on 2026-11-12; a goal still naming either tree is ABORTED before it runs, `error_code` NONE — but on an M20, `undock.xml` is its own undock again (2026-11-30). On an M20 a MOVE / PATROL started on the charger leaves it first (auto undock; its failure is `DOCK_FAILED`) |
| `NavigateToGoal` with `behavior_tree: charge.xml` (2026-11) | nothing today; the CHARGE step when the backend has one. The name is the contract on every robot; the tree behind it is per robot model; what follows is the G23's (the M20's docks itself from 1 m in front of the dock through the vendor's `/CHARGE`, tried twice, `pose` = the dock, yaw out of its front; `syncai_task_runner`'s README, "Charging on an M20"). `pose` = the **charger's tag** in the map with its yaw pointing out of its face — what the console's Charger waypoint stores from Detect — not the pose the robot ends on. **Ends lying on the charger and charging** (the tree sends LIEDOWN itself since 2026-11-12, so a CHARGE needs no LIEDOWN step after it; since 2026-11-18 it also waits for `battery_state` to read charging, and tries a failed approach or a charge that did not start once more from the staging pose, standing the robot up for it; no tree leaves the charger since `undock.xml` went — STANDUP and a back-off are the caller's), every failure after the staging leg is `DOCK_FAILED` (300) with the second attempt's reason in `error_msg` (`track_pose`'s, or the battery's last sample); a robot left on the charger (lying, or standing after a refused lie-down) is never sent RL. Needs the nav session's `landmark_detector` window and the camera feeder |
| `relocalize`, `relocalize_check`, `initialpose` (`syncai_localizer`). **Bare names in the `/<robot_id>` namespace** — the prefixed `/<robot_id>/localizer/…` spelling cost the backend a `stack_not_ready` against a healthy stack | initial pose, and map switch |
| `map_server/load_map`, `filter_mask_server/load_map` | **no server in this stack.** The backend still calls them for a gridmap-only map, treats their absence as a 3D session and skips them, so such a map is refused with `stack_not_ready` and its keepout PUT answers `reloaded: false` |
| `planner_server/Octo3D/load_map` (`nav2_msgs/srv/LoadMap`) | the map switch: `map_url` = `map/<name>/octomap.bt` for a 3D map, `""` (unload) for a map without one — which the backend still sends, and after which every goal fails `PLAN_FAILED`. Blocks until the surface map is built (seconds; size the timeout) and its success is a result; a missing file is refused with the current map kept, any other failure leaves no map. Reads the new map's `keepout.json` itself |
| `planner_server/Octo3D/load_keepout` (`nav2_msgs/srv/LoadMap`) | nothing today; the reload of a 3D map's zones after the backend writes `map/<name>/keepout.json` (`map_url` = the file, `""` = none). Blocks for a plan in flight (≤ 2 s); `RESULT_MAP_DOES_NOT_EXIST` / `RESULT_INVALID_MAP_DATA` keep the current zones, `RESULT_UNDEFINED_FAILURE` = no 3D map loaded. The running path is re-judged by `is_path_valid` within 1 s, no `clear_plan` |
| `preview_path_to_pose` (`syncai_global_planner`, `syncai_common/ComputePathToPose`, 2026-11) | the console's route preview: the path `Octo3D` would plan from the robot to a goal, or the failure's `error_code` / `error_msg`. Never published on `plan` or kept as the last plan, so it cannot be drawn as the route being driven or disturb a running navigation's `is_path_valid` |
| `auto_localize` (`syncai_localizer`, bare name) | nothing today (the backend reaches the same search through `reset_odometry`'s `skip_seed`). Blocks up to its two deadlines (15 s) |
| `reset_odometry` (`syncai_localizer`, bare name) | `POST /api/v1/localization/auto`, with `skip_seed: true`: reset Point-LIO, then the global search — so finding a kidnapped robot always zeroes the odometry, and `odom → base_link` jumps to the origin once. Blocks up to 17 s (32 s with `global_fallback`, 27 s with `skip_seed`; the backend waits 40 s); the caller must have stopped the robot, nothing enforces it |
| `pgo/start_mapping`, `pgo/save_maps`, `pgo/reset_mapping`, `pgo/mapping_status`, `pgo/map_cloud_file` (`syncai_mapping`) | begin a run, save a map (which ends the run), start over mid-run, the run state (latched), the live merge (a PCD in the shared `/dev/shm/syncai_pgo/<robot_id>`, named by the notice — needs `ipc: host` on both containers; `pgo/map_cloud` is rviz-only) |
| `pointlio/body_cloud` (`syncai_pointlio`) | the live cloud WebSocket |
| `controller_server` / `planner_server` `get_parameters` / `set_parameters` (`syncai_controller`, `syncai_global_planner`), and **`config/params/<robot_id>/<node>.yaml`** | the controller and planner settings pages (2026-11): live sets, then the changed keys persisted to that overlay, which each node's launch loads after its factory params file (gitignored, the backend's to write; delete it to fall back). Which parameters, ranges and descriptions is the backend's schema; a renamed or moved parameter of either node is a cross-repository change. controller_server's own (undotted) parameters are refused while a goal runs; `Octo3D`'s build-time ones always are |
| `config/instances/robot.ini` (`[map] name`, `[initial_pose]`) | the only file in this repo the backend **writes**; its compose mounts it as `config/instances/${ROBOT_INSTANCE:-robot}.ini` |
| `map/<name>/` on disk | the map catalogue: `map.pcd`, `poses.txt`, `patches/`, `octomap.bt`, `map_clean.recipe.json`, for a map made in more than one mapping run `sessions.json` (where each run begins in `poses.txt`; `Octo3D` breaks the track there, so a tool that rewrites `poses.txt` must keep the two in step), and optionally the forbidden zones, **`keepout.json`** (`{"version": 1, "zones": [{"id", "points": [{"x", "y"}, …], "name"?, "z_min"?, "z_max"?}]}`, metres in the map frame, the optional z band naming the floor — `floor_z ± 0.5`, absent = every floor — `id` required and unique, no margin either; the full rules in `syncai_global_planner`'s README). It is the file the backend already writes for its zone editor (from which it also rasterises `keepout.yaml` + `keepout.pgm`, which nothing here reads), `points` shape, plus the three optional keys — so an editor file works on a 3D map, and the backend must keep `name` / `z_min` / `z_max` when its editor rewrites it. The stack writes nothing into a map directory (absent `keepout.json` = no zones); `gridmap.*` and `keepout.yaml` / `.pgm` there are the backend's own. The backend writes `keepout.json` only for maps with a gridmap today, not for 3D-only ones; `planner_server/Octo3D/load_keepout` is the reload path, and a map switch needs none, since `load_map` reads the new map's `keepout.json` itself |

**Facts about this stack the backend depends on.** These belong here because
they are properties of the nodes in `src/`, not of the backend:

- **`NavigateToGoal` ABORTED with `error_code` NONE is "superseded or not
  started", not a navigation failure.** A preempting goal aborts the old one
  with a default result (`SimpleActionServer::accept_pending_goal`), and a
  goal rejected before the tree runs (the other navigator busy, the
  `behavior_tree` file missing, or a server some tree's node needs missing at that tree's first goal) never
  reaches `goalCompleted()`. Only a tree that ran and failed
  carries `PLAN_FAILED` / `FOLLOW_PATH_FAILED` / `UNKNOWN`;
  CANCELED carries NONE too. The codes are never renumbered — switch on the
  hundreds. `NavigateThroughGoals` follows the same rules. Since 2026-11 a
  goal that arrives in the tick the tree finished is not a preempt (the old
  goal keeps its own result, the new one then runs from the start), and the
  old path finishing before the new goal's plan lands is not the new goal
  reached (`goal_generation`, `syncai_task_runner`'s README, "Preemption").
- **A planning failure says whether a retry can help** (2026-11). The planner's
  reason comes through as 201–224 (`syncai_common`'s `ComputePathToPose.action`
  documents each with "Retry"); the backend fails a step at once on the
  permanent ones (a goal inside a keepout zone, outside the map, no map, the
  robot inside a zone, disconnected ground) and retries the rest — a person on
  the goal is `GOAL_OCCUPIED` 206, never `GOAL_IN_KEEPOUT` 223, so the two
  must stay apart. **`GOAL_IN_KEEPOUT` is the goal *point* inside a zone's
  polygon** (on the floor an unblocked snap finds under it), checked before
  the goal snap; a goal outside the polygon but within its robot-radius ring
  is snapped clear of the ring and planned to, as before. **A goal with an
  obstacle on it (its cell within `dynamic.block_radius` 0.35 m of a mark)
  is `GOAL_OCCUPIED` 206, never moved round it** (2026-11): before, the
  0.5 m goal snap moved it beside the obstacle and the MOVE succeeded there,
  and the planner recovery's clear-and-retry planned through it, so a goal
  someone stood on neither failed nor arrived. Now the step fails after the
  backend's three attempts if the obstacle stays.
- **A robot is `UNINITIALIZED` until an operator confirms its position**
  (2026-11), and a navigation task is refused until then — a scheduled one
  too, which until then started on whatever pose the TF happened to carry
  (identity after boot, the previous map's correction after a switch). The
  confirmation is `syncai_robot_state`'s memory of the localizer's
  `pose_epoch`, so a map switch, a new initial pose, `auto_localize` and a
  restart of either node all withdraw it; a boot guess converging does not
  give one. A failed task latches `ERROR` for every task until the operator
  releases it, and so does a fault of the robot's own controller (2026-12: an
  emergency stop, a protection fault code; the M20's `driver_status`) — which
  latches under a running task too, and nothing stops that task for it: the
  backend does not read `state` while a job runs. None of it is in the action servers: a goal sent straight to
  `navigate_to_goal` (rviz, the CLI) is still accepted in any state, so the
  gate is only as wide as the callers that ask `begin_task`.
- **`relocalize` returning success is a receipt, not a result.** Registration
  runs async at 5 Hz with no deadline; `relocalize_check` is the only surface
  that reports the outcome. `RobotState.localization_valid` is TF-presence only
  and reads true against a map the robot was never localized in — do not "fix"
  it into a quality signal without a source for one.
- **`relocCB` takes the request's raw 6-DOF**, bypassing the `applyPlanarGuess`
  tilt correction that the `initialpose` path applies. A relocalize call must
  therefore be followed by an `initialpose` publish, or the tilted lidar mount
  leaves the localizer retrying a flat guess. This is why the backend's map
  switch does both, in that order.
- **The localizer opens its map during construction**; `Octo3D` reads `octomap.bt` and `map.pcd` at boot and on `load_map`. That is why
  the nav session cannot build the map it needs, and why the active map's
  directory cannot be renamed or deleted under them.
- **AUTO comes up with no map too** (`[map] name:` empty — the first
  deployment's INI). The localizer runs with an identity
  `map → <robot_id>/pointlio_odom` and an empty latched `map_cloud`; `Octo3D`
  fails every goal `map_not_loaded`. Nothing restarts when a map arrives: the
  backend's usual map switch (`relocalize` + `initialpose` +
  `Octo3D/load_map`) loads it in place. How the console renders "no map" from
  an empty `name:` is the backend's and frontend's.
- **No file inside a map directory names the map or holds an absolute path** —
  `poses.txt` lists bare patch basenames, the recipe and `keepout.json` have
  neither. That property is what makes a rename one
  `os.rename`; a future sidecar that embeds the path breaks it silently.
- **A mapping run is bracketed by `pgo/start_mapping` and `pgo/save_maps`;
  `pgo/reset_mapping` restarts one in place.** `pgo_node` comes up IDLE and
  banks nothing until Start; a successful save ends the run (keyframes freed,
  empty map published, `/dev/shm` cleared, IDLE again); the state is latched on
  `pgo/mapping_status` (IDLE / MAPPING / RESETTING). Start and reset run the
  same sequence from opposite preconditions (Start refused while MAPPING, reset
  and save while IDLE): pause intake, reset Point-LIO over `pointlio/reset`,
  rebuild the pose graph and drop everything at or before the boundary the
  front end reported — pausing first is the whole design, so the odometry
  discontinuity has nowhere to land. The only fallible step runs before
  anything is destroyed: there is no half-reset. **The robot must be
  stationary**, because Point-LIO re-runs a static, gravity-aligning IMU init,
  and one done in motion tilts the new map for its whole life with no error
  anywhere. Nothing enforces that, in either repo.
- **An empty map-cloud merge is a message, not a non-event** — pgo sends one
  from `reset_mapping`, `start_mapping` **and a successful `save_maps`** on both
  outputs (an empty PointCloud2, a `points: 0` notice), and a consumer that
  skips it keeps showing the old map. The save's is also what empties
  `/dev/shm/syncai_pgo/<robot_id>`; the backend never deletes those files.
- **`map.pcd` changes after `save_maps` returns.** It is the raw save until
  `map_clean.recipe.json` says `ok`, then `clean_map`'s copy (atomic rename; a
  reader that already has it open keeps the old file). Anything derived
  from it while the sidecar says `converting` was made from the raw map. A hard kill leaves it at
  `converting` with the raw map in place: age it out by `started_at`. The rerun
  is `ros2 run syncai_mapping clean_map map/<name>`, idempotent because it
  starts from `patches/`.
- **The live merge is a file, not a topic payload.** A large site's merge is
  16-45 MB, and CycloneDDS over UDP on `lo` cannot deliver that through the
  kernel's default 208 KB receive buffer — a BEST_EFFORT reader loses every
  sample. pgo writes it to `/dev/shm/syncai_pgo/<robot_id>/map_cloud_<seq>.pcd`
  (tmp + rename, newest two kept) and publishes a ~200 B JSON notice on
  `pgo/map_cloud_file` (RELIABLE, TRANSIENT_LOCAL). Both compose services run
  `ipc: host`; without it the notices arrive and every read is ENOENT.
- **`switch_mode` does not kill the backend** (it used to be a pane of the
  session). The backend's on-disk conversion status and its bag recording's
  process-group handling are now belt-and-braces rather than load-bearing — do
  not remove them from that repo on the strength of this alone.

### The robot mesh is still built from here

`scripts/urdf2glb.py` bakes `src/syncai_bringup/description/G23.urdf` into a GLB
the console loads as `public/models/g23.glb`; regenerate and hand it over after
editing the URDF. Two invariants are load-bearing on the console side — GLB node
names must equal URDF link names (the canvas looks links up by name to apply
joint angles) and coordinates stay ROS Z-up. This is the only reason the
`Dockerfile` still installs Node.js.

### Reading the route names in this file

Package READMEs and session specs still name REST routes (`POST /api/v1/maps`,
409 `map_active`, …) where that is the clearest way to say which operator action
reaches a given service. Treat them as pointers into the backend repo, not as
something to verify or edit here.

## Infrastructure

- **`docker-compose.yml`** — shared services: `postgres` (5432, bind-mounted to
  `./data/postgres`), `pgadmin` (5050), `temporal` (7233), `temporal_ui` (8081).
  **None of the four has a consumer in this repo** — they are the backend's —
  and they stay here because `docker compose up -d` on the robot has to bring
  them up. Moving them to the backend repo is a live decision, not a cleanup:
  it means moving `./data/postgres` with them.
- **`docker-compose.robots.yml`** — robot containers, pulled into
  `docker-compose.yml` via `include:` with
  `docker-compose.robots.<SYNCAI_ROBOT_MODEL>.yml` (`.env`, default `g23`;
  must equal the INI's `robot_model`) laid over it: the G23's file holds the
  devices, `device_cgroup_rules`, `group_add` and `/dev/syncai` below, the
  M20's nothing. One service, `robot01` (`network_mode:
  host`), with **no compose profile**: a plain `docker compose up -d` starts
  infra and robot together; to start infra alone, name the four services.
  Robot containers bind-mount the host D-Bus socket (so `nmcli` reaches the
  host NetworkManager — needs `apparmor=unconfined` + sudo) and the directory
  `/run/avahi-daemon` (so `libnss-mdns` resolves `*.local`; the directory,
  because a file bind mount goes stale when `avahi-daemon.socket` restarts),
  run with `runtime: nvidia` and `init: true` (tini as PID 1, to reap the
  `clean_map` a mode switch orphans), and pass through the cameras as
  `/dev/syncai/camera0` / `camera1` (udev symlinks keyed on serial, from
  `src/syncai_sys_manager/udev/99-syncai-devices.rules`) plus `/dev/snd`
  (`aplay` in here is how the speaker is diagnosed), with the host `video` /
  `audio` gids (`VIDEO_GID` / `AUDIO_GID`, default 44 / 29) and
  `device_cgroup_rules` for the video4linux (81) and ALSA (116) majors so a USB
  replug onto a new minor needs no recreate. X11 is passed through (the file
  header has the xauth-cookie recipe). `ROS_LOG_DIR` is a 128 MiB tmpfs. Under
  `network_mode: host` compose service names do not resolve: anything that
  talks to the infra uses `127.0.0.1` and the host-published ports.
- **`ROS_DOMAIN_ID` in compose is `${SYNCAI_ROS_DOMAIN_ID:-1}`, never
  `${ROS_DOMAIN_ID:-1}`.** Compose interpolation gives the invoking shell
  precedence over `.env`, and the Jetson host's `~/.bashrc` exports
  `ROS_DOMAIN_ID=69`, so an overridable default of that name silently resolved
  to 69 (it was a literal `"1"` until 2026-11). The flip side: anything started on the
  **host** (rviz2, `ros2` CLI) inherits 69 and will not see the containers
  until that export is changed.
- **CycloneDDS** is the RMW, configured by hand: `config/cyclonedds.xml` —
  loopback only (`lo`), `AllowMulticast=false`, one explicit unicast peer at
  `127.0.0.1`. It pins `<Domain Id="1">`, so the domain is **not** inherited
  from `ROS_DOMAIN_ID` — changing the compose env alone silently leaves DDS on
  domain 1 and nothing discovers anything. Change both. Gotchas that have
  bitten before: a single interface with `multicast=false` disables multicast
  **globally**; peer pings only use the top-priority interface; unicast
  `<Peers>` require the remote side to have `ParticipantIndex=auto`.
  **Which file is `SYNCAI_DDS_CONFIG` in `.env`** (2026-11; a path under
  `config/`, default `cyclonedds.xml`), for a host that needs other wiring —
  a model's own `config/models/<model>/cyclonedds.xml`. It is deliberately not
  derived from the INI's `robot_model`: `CYCLONEDDS_URI` is set when the
  container is made, and the recorder's and the backend's containers need the
  same file. The backend's compose still names `config/cyclonedds.xml` by its
  fixed path, so setting the variable is a cross-repository change.
  **The M20 runs Fast DDS** (2026-11): `SYNCAI_RMW=rmw_fastrtps_cpp`,
  `SYNCAI_DDS_CONFIG=models/m20/fastdds.xml`, `SYNCAI_ROS_DOMAIN_ID=0` — the
  vendor's domain, where `/LIDAR/POINTS_UDP` and `/IMU` arrive from the robot's
  other computers (Cyclone found their participants but never the lidar's
  writer). Compose hands `SYNCAI_DDS_CONFIG` to both `CYCLONEDDS_URI` and
  `FASTRTPS_DEFAULT_PROFILES_FILE`; each RMW reads its own. The profile
  whitelists `127.0.0.1` and the internal LAN's `10.21.31.120` by address
  (Fast DDS 2.6 has no interface names), which keeps DDS off Wi-Fi; UDP only.
  `rmw_fastrtps_cpp` is installed in `runtime-base`, not `base` (so the
  release image has it).
- tmpfs `mode:` in compose must be written as an octal literal (`0o1777`) — a
  bare `1777` is parsed as decimal.

## Conventions

- C++ formatting is pinned by `.clang-format` (ROS 2 style, 100 columns).
  Python is linted by the root `ruff.toml` (py310, rule set pinned on purpose
  so a ruff upgrade's growing defaults do not flood the editor); no package
  under `src/` carries its own ruff/pyproject config.
- Comments and docs are written in **English**, log strings included. Comments
  explain **why**, briefly: what a later edit could break, in two or three
  lines, at the place the constraint bites. A past bug, a rejected alternative
  and dated history go in the commit message; a fact that spans packages goes
  in the package README, once, not at every place it applies. Most files
  predate this rule (2026-11-29) and are much denser — trim what you touch
  rather than matching it. If a translation is
  ever added, a `*.zh-TW.md` sits beside an English file that stays the
  canonical copy; update both or delete the translation.
- `build/`, `install/`, `log/`, `data/`, `.env`, `record/` (hand-recorded
  rosbags), `/map/`, `/models/`, `/config/calibration/` (each robot's own
  camera intrinsics, made on the robot), `/config/state/` (per-robot runtime
  state: the localizer's `last_pose.json`), `/config/params/` (per-robot
  runtime parameter overlays the backend writes), `/dist/` (release bundles)
  and `/.release-manifest` are gitignored, as are the seven
  `dependencies.repos` checkouts and `src/syncai_backend/` (so a clone of the
  backend kept there for development can never be committed back in). `.env`
  holds secrets — never commit it.
- `scripts/`: `attach.sh` (host-side: attaches to whichever byobu session is
  live — the session name follows the mode), `sync.sh` (host-side, git only:
  `git pull` of the workspace plus a fast-forward of every `dependencies.repos`
  checkout on its pinned branch — a plain pull never touches them; a checkout
  on another branch is fetched only — and a checkout of every
  `third-party.repos` pin, with submodules and the livox `package.xml`; a
  third-party checkout on a branch away from its pin is left alone; then
  `sparse_import.sh`), `sparse_import.sh` (git only: the partial, sparse
  clones of `third-party-sparse.repos` at their pins, and a `COLCON_IGNORE` in
  every package there its `build:` does not list; `--markers-only` is what
  `build.sh` runs), `build.sh` (in-image, see Build),
  `urdf2glb.py` (see "Out of tree"), `calibration/` (camera intrinsics and
  lidar-camera extrinsic; `collect_board.py` / `snapshot.py` need rclpy, the
  rest only numpy + OpenCV + PyYAML and also run on the host), and `release/`
  (the release image's tooling, see "The release image": `prepare.sh` — CI,
  version + manifest, refuses a dirty tree; `check_build.sh` / `check_libs.sh`
  / `check_runtime.sh` — run inside the Dockerfile's builder and release
  stages; `save_bundle.sh` — a laptop, pulls a pushed image into a directory
  for an offline robot; `install.sh` — on the robot, and shipped inside the
  image, so editing it changes the *next* release's installer; `.env.example`
  and `robot.ini.example`, the two files a first install stops to have filled
  in). `skills-lock.json` is Claude Code tooling metadata, not stack config.
- `docs/` holds operating procedures (`lidar-camera-calibration.md`,
  `localizer-offline-replay.md`, `octomap-repair.md`,
  `release-deployment.md`) and dated records that
  are written once and not kept up to date: an incident
  (`pointlio-divergence-2026-11-09.md`) or how a set of values was measured
  (`m20-pointlio-calibration-2026-11.md`, the M20's Point-LIO extrinsic,
  saturation and decimation). A params file says what a value is and what
  changes with it; the bags and replays behind it go in such a record, not
  in the YAML. Plans that pass through `docs/` are deleted once done; git
  history has the old ones (and the former `doc/` design proposals).

## Tests

`syncai_sys_manager` has `test_wifi_manager.py`, `scripts/calibration/` has
`test_calib_common.py` (where a camera model folds back, on robot01's 2026-11-11 fits
and random lenses, and the outer-ring corner count; numpy + OpenCV only, so it runs on
the host too), and `config/models/` has `test_model_overlays.py` (what each robot
model's params files — `<package>/params/models/<model>.yaml` — hold, against the factory files and `model_keys.yaml`; PyYAML
only); the C++ packages have the
ament linter tests that come with the package templates (never enforced, and
they would fail) plus twenty gtests, all ROS-free but one: `syncai_global_planner`'s
`test_surface_map` (surface map, search, stair links and their footprint sweep, dynamic overlay),
`syncai_controller`'s `test_approach_law` (the charging approach in closed loop against a
robot with the gait's latency, its goal check, and the params file's checker-wider-than-the-law rule)
and `test_track_target_filter` (track_pose's median, spread and freeze),
`syncai_util`'s `test_stair_mode`, `test_path_progress`, `test_path_cusps` and `test_plan_crossings`, `syncai_mppi_controller`'s `test_utils` (`findClosestPathPt`), `test_parameters_handler` (on a plain rclcpp node) and `test_time_correlated` (TC-MPPI sampling), `syncai_costmap`'s `test_terrain_grid`,
`syncai_localizer`'s `test_localizability` and `test_last_pose_store`, `syncai_task_runner`'s
`test_waypoint_progress` (which waypoints of a patrol route are passed), `syncai_behavior_tree`'s `test_landmark_facing` (an ambiguous sighting's pose from its position) `test_charging_check` (when battery samples say charging) and `test_docking_check` (when an M20's `charge_status` says it docked, is docked, or left), and `syncai_pointlio`'s
`test_ivox_map` (the local map's search and eviction against a brute-force oracle), `test_scan_merger` (a lidar stream with per-point time cut into scans: the M20's merged cloud's shapes, late points, a restarted stream, the per-lidar wait and a lidar going down, and the configs its constructor refuses), `test_cloud_convert` (the two converters of a lidar message, on the message types alone: which raw points the filter's cloud and the dense one keep, what is dropped, per-point time and the source field) and
`test_fixed_gravity` (gravity held fixed, `satu_acc` against the IMU's clip and what `updateIMU` reports dropped; the LIO core
under `map_builder/` is a ROS-free static library the node and the tests link). CI does not run them; use
`colcon test`. `syncai_m20_joint_state` (Rust) has `cargo test` unit tests of its conversion (`src/conversion.rs`), run from its directory
after one `colcon build`. `syncai_mapping`'s gtests live in its own repo, and the backend's
pytest suite in that repo.

**CI** (`.github/workflows/ci.yml`) runs on every push to `main` / `dev` and
every PR. `lint` (bare runner): `ruff check`, and clang-format 14 over the C++
lines the push or PR *changed* — not whole files, because ~90 tracked C++ files
predate `.clang-format`; a wholesale reformat is its own commit, after which the
check can widen. `build` (an **arm64** runner, because the robot is a Jetson):
the `dev` image, pulled from `ghcr.io/<repo>:dev-<Dockerfile sha256>` and built
only when no run has built that Dockerfile yet; both `.repos` files imported;
`scripts/build.sh` through `docker-compose.build.yml`, compiling through
**ccache** (turned on by CMake's `CMAKE_<LANG>_COMPILER_LAUNCHER` environment
variables in the workflow only, so robot01's builds are unchanged; the cache
is in the Actions cache, saved by `main` / `dev` pushes only, one entry per
branch); `test_wifi_manager.py`, `test_calib_common.py` and
`test_model_overlays.py`;
then a **smoke test** (`.github/scripts/smoke_test.sh`): every pane of the three
session specs, started with their `sleep` offsets against a generated 5 × 5 m
fixture map (`robot_id: ci_smoke`, a pcd only), failed if any launch has exited
or logged a crash after 45 s — the check for a Release-only undefined symbol at
plugin load that a green build misses. The nav spec runs on a **3D-only
fixture** only (`map/ci_smoke_3d/`, an `octomap.bt` from
`octomap_planner_3d_cli --synthetic two_floors --write-bt`), switched to by rewriting the INI's
`name:` line in place, and must also show `Octo3D` building its surface map
and reading the fixture's `keepout.json` (one zone). `camera_feeder` is skipped
(no camera). The script refuses to run outside CI or against another INI,
because it starts `driver_manager` too. A change to the gtsam / sophus / livox /
rust-underlay stages rebuilds GTSAM and the underlay (most of an hour).

`.github/workflows/release.yml` is separate and never runs on a push: manual
(`workflow_dispatch`) to build, smoke-test and push the release image, and
weekly on a schedule to build and smoke-test without pushing — the only thing
that notices an ordinary commit breaking the non-symlink build or
`runtime-base`'s package list before a release is wanted. It reads `ci.yml`'s
BuildKit cache (`scope=robot-dev`) and writes none. See "The release image".

```bash
colcon test --packages-select <package_name>
colcon test-result --verbose
```
