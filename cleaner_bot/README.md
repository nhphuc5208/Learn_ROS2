# cleaner_bot: industrial floor-cleaning robot (ROS 2 Jazzy + Gazebo Harmonic + Nav2)

A 90 kg, 0.90 × 0.60 m scrubber/vacuum robot that cleans a 22 × 16 m warehouse on its own:
it plans back-and-forth lanes over the whole floor, drives them with Nav2, tracks the floor
it has actually cleaned, returns to its charging dock when the battery is low and resumes the job.

The factory patrol robot in `my_robot_description` / `my_robot_pkg` is untouched.

## Run

Use Cyclone DDS in **every** terminal (Fast DDS, the Jazzy default, sometimes hangs Nav2 bringup;
see Troubleshooting). Once: `sudo apt install ros-jazzy-rmw-cyclonedds-cpp` and
`echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc`.

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

# known map + AMCL (recommended: the whole floor is planned from the start)
ros2 launch cleaner_bot cleaner.launch.py \
    map:=$(ros2 pkg prefix cleaner_bot)/share/cleaner_bot/maps/warehouse.yaml

# unknown building: SLAM, the robot explores it alone, saves the map, then cleans it
ros2 launch cleaner_bot cleaner.launch.py explore:=true

ros2 service call /cleaner/start std_srvs/srv/Trigger           # plan + start the job
ros2 service call /cleaner/explore std_srvs/srv/Trigger         # explore (SLAM mode), then clean
ros2 topic echo /cleaner/status                                 # JSON: state, lane, coverage, battery
ros2 service call /cleaner/pause std_srvs/srv/SetBool "{data: true}"   # false = resume
ros2 service call /cleaner/dock  std_srvs/srv/Trigger           # abort, go home
ros2 service call /cleaner/recharge std_srvs/srv/Trigger        # go charge now, then resume the job
ros2 service call /cleaner/stop  std_srvs/srv/Trigger           # abort, stop where you are
ros2 param set /battery_sim level 15.0                          # test return-to-dock + resume
ros2 launch my_robot_description spawn_obstacle.launch.py world:=warehouse x:=0.5 y:=0.2  # surprise obstacle (world coords)
```

Options: `headless:=true` (no Gazebo GUI), `rviz:=false`, `auto_start:=true` (starts the job as soon as Nav2 is up), `explore:=true` (calls `/cleaner/explore` instead). Without `map:=` SLAM is used, and only floor the lidar has already seen gets planned: explore first.

**Exploration** (`cleaner_bot/exploration.py`): frontiers are free cells next to unknown ones. The
robot drives to the best reachable one (near and long first, goal ≥ `explore_clearance` from
obstacles, facing the unknown side), switches to the next as soon as the lidar has mapped it, and
blacklists frontiers it reached or could not reach. With none left the map is saved to
`~/cleaner_maps/explored.pgm/yaml` and the cleaning job starts (`explore_then_clean`). Warehouse
sim: 16-18 frontiers, ~2.5 min, 303 m² free floor found (ground truth 308 m²). Next time skip
exploring: `map:=$HOME/cleaner_maps/explored.yaml` (the map frame is the spawn pose in both modes).

In RViz: **Cleaning lanes** shows the plan (blue = to do, green = done, red = skipped) and
**Cleaned area** shows the floor the scrub deck has really passed over.

## Nodes

| Node | Does | Main topics / services |
|---|---|---|
| `cleaning_manager` | job state machine: (explore frontiers → save map →) plan → (transit → lane)* → dock; low battery → dock → charge → resume; lane blocked → detour and resume the lane behind the obstacle | `/cleaner/start\|explore\|pause\|recharge\|dock\|stop`, `/cleaner/status`, `/cleaner/tool_on`, `/coverage/plan_markers`, `/speed_limit` |
| `coverage_tracker` | marks map cells under the scrub deck while the tool is on | `/coverage/cleaned`, `/coverage/percent`, `/coverage/reset` |
| `floor_filter` | depth camera cloud → heights above the floor measured in each frame (the robot rocks up to ~5° on its casters, which made the far floor look like obstacles) | `/camera/points` → `/camera/points_leveled` |
| `battery_sim` | 24 V pack: drains with time, speed and tool; charges on the dock | `/battery_state` |

`cleaner_bot/coverage.py` is the planner (boustrophedon cell decomposition, numpy/scipy only, no
ROS). Tests: `python3 -m pytest src/cleaner_bot/test`.

Each lane is two Nav2 actions: `navigate_to_pose` to the lane start (the planner routes around
obstacles), then `follow_path` along the straight lane at `clean_speed`, so the robot really
sweeps the lane instead of letting the planner cut corners.

**Obstacles that are not in the map** (a pallet left in an aisle): when `follow_path` aborts or the
bumper hits, the lane is split in three: the part already swept (done, green), the blocked stretch
(skipped, red) and the rest of the lane behind the obstacle (pending, blue). The obstacle's extent
comes from `/global_costmap/costmap` (`coverage.find_bypass`); if the lidar does not see it (a low
object found by the bumper) `bypass_blind_skip` m are skipped. The rest of the lane is reached with
`navigate_to_pose`, which plans the detour. If that start is still unreachable (the lidar only sees
the near side of the obstacle), it is moved `trim_step` m further along, up to `max_trims` times.

## Obstacle sensing

| Sensor | Sees | Used by |
|---|---|---|
| 2D lidar on the roof (0.585 m above the floor, 360°) | anything that reaches 0.59 m: people, racks, loaded pallets, walls | AMCL, both costmaps, collision monitor |
| depth camera on the front (0.45 m up, pitched 0.55 rad down, 160×120, 10 Hz) | from ~0.25 m ahead of the bumper to ~3 m: anything ≥ 4 cm above the floor (empty pallets, lowered forks, cables) | both costmaps (3D `VoxelLayer`), collision monitor, via `floor_filter` |
| bumper (0.12-0.22 m) | contact | `cleaning_manager`: back up, detour |

Both costmaps are `VoxelLayer`s: in a 2D layer the lidar rays passing above a low obstacle would
clear it again. Test with a low box: `spawn_obstacle.launch.py world:=warehouse height:=0.15 ...`

## Files

```
cleaner_bot/
├── cleaner_bot/   coverage.py, exploration.py, cleaning_manager.py, coverage_tracker.py, battery_sim.py, floor_filter.py
├── urdf/          cleaner.urdf.xacro (body, wheels, casters, scrub deck, squeegee, bumper, sensors)
│                  cleaner_gazebo.xacro (DiffDrive, 360° lidar, bumper contact sensor, RGB-D camera, IMU)
├── worlds/        warehouse.sdf     ┐ both GENERATED by scripts/make_world.py from one list of
├── maps/          warehouse.pgm/yaml┘ boxes: edit BOXES there, re-run, colcon build
├── config/        cleaner.yaml, nav2_params.yaml (footprint, speeds), slam_params.yaml, bridge.yaml
├── launch/        cleaner.launch.py
└── rviz/          cleaner.rviz
```

## Tuning

| Parameter (config/cleaner.yaml) | Meaning |
|---|---|
| `clean_width`, `overlap` | lane spacing = clean_width − overlap. Keep clean_width equal to the URDF value |
| `clearance` | lane distance from obstacles. Must stay above the footprint's circumscribed radius (0.59 m): the robot turns in place at lane ends |
| `end_margin` | lanes stop this much earlier at both ends, extra room for the rectangle to turn around |
| `direction` | `x`, `y` or `auto` (fewer lanes) |
| `clean_speed` | m/s while scrubbing; transit uses Nav2's `vx_max` (0.7) |
| `low_battery` / `resume_battery` | % thresholds for going to the dock and coming back |
| `bypass_clearance` | an obstacle closer than this to the lane centre line blocks the lane |
| `bypass_margin` | resume this far after the (visible end of the) obstacle: turning radius + its unseen far side |
| `bypass_blind_skip` | lane skipped after a bumper hit the lidar cannot explain |
| `trim_step`, `max_trims` | an unreachable lane start is moved forward this much, this many times |
| `transit_timeout` | [s] a transit taking longer is cancelled (Nav2 recoveries can loop when wedged) |
| `explore_clearance` | exploration goals stay this far from obstacles |
| `explore_min_frontier` | shorter frontiers are ignored (noise, lidar rays through gaps) |
| `explore_size_weight` | frontier rank = distance − weight × length (higher = prefers big unknown areas) |
| `explore_timeout` | [s] per frontier goal |
| `explore_map_file`, `explore_then_clean` | where the explored map is saved; start cleaning afterwards |
| battery `*_pct_min` | default drain/charge rates are accelerated for demos |

## Troubleshooting

- Nav2 bringup hangs (`failed to send response to /map_server/change_state`, no `map` TF) after a
  launch was killed hard: stale Fast DDS ports. `pkill -9 -f /opt/ros; ros2 daemon stop; fastdds shm clean`
- Nav2 bringup hangs on a `change_state` call (`failed to send response ... client will not receive
  response`; ~1 launch in 3 with Fast DDS): Fast DDS service race under load. Use Cyclone DDS
  (`echo $RMW_IMPLEMENTATION` must print `rmw_cyclonedds_cpp`, in every terminal): 5/5 clean bringups.

- SLAM mode: lanes / frontier goals aborted with `Exception in transformPose: Lookup would require
  extrapolation into the future ... [odom] to frame [map]`, every ~30 s: slam_toolbox stops
  publishing map→odom for ~1 s now and then. `transform_timeout: 1.5` in `slam_params.yaml`
  (map→odom stamped 1.5 s ahead, like AMCL's `transform_tolerance`) covers it.

## Next steps

- Edge cleaning: a wall-following pass along the obstacles after the lanes (the lanes keep
  ~0.35 m away from walls because the rectangular body has to turn around at lane ends)
- Better cell ordering (shortest tour instead of greedy) to cut transit distance
- Zones: clean only a named area (polygon), keep-out zones (Nav2 Keepout Filter)
- Dirt/water tank levels with an "empty the tank" trip
- `opennav_docking` with a detected charger for precise docking
- Web dashboard (rosbridge): map, coverage, battery, start/stop buttons
