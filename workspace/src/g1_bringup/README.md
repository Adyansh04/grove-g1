# g1_bringup

The entry point for the G1 stack in simulation. `bringup.launch.py` stages one `unitree_mujoco` world
and the ros2_control stack. It then composes navigation, MoveIt, manipulation, perception and the VLA
grasp beside them as asked. `world_model.launch.py` runs canopy's world model on the G1's topics. The
package also holds the MJCF scenes, the simulator's sensor config and the apartment world.

There is no compiled code. The Python is one-shot or offline, well under 1 Hz, so not C++.

- `activate_arm` and `deactivate_arm` acquire and release the arms.
- `compare_truth.py` and `run_summary.py` analyse a finished exploration run.
- `tools/` builds the apartment on the host with mujoco, trimesh and scipy.

```mermaid
flowchart LR
    B["bringup.launch.py"]
    B --> S["sim.launch.py"]
    B -->|"mode:=mapping<br/>mode:=localization"| N["g1_navigation<br/>nav_stack.launch.py"]
    B -->|"moveit:=true"| MG["g1_moveit_config<br/>move_group.launch.py"]
    B -->|"manipulation:=true"| MA["g1_manipulation<br/>manipulation.launch.py"]
    B -->|"perception:=true"| P["g1_perception<br/>perception.launch.py"]
    B -->|"vla:=true"| V["g1_vla<br/>vla.launch.py"]
    B -->|"activate_arm:=true<br/>arms_at_sides:=true"| A["scripts/activate_arm"]
    B -->|"rviz:=true"| R["rviz.launch.py<br/>moveit_rviz.launch.py"]
    S --> C["control.launch.py"]
    S --> MJ["unitree_mujoco"]
    S -->|"sensors:=true"| SR["g1_sensor_relay<br/>odometry"]
```

## Launch files

| File | Purpose |
|---|---|
| `bringup.launch.py` | What an operator runs. Stages exactly one simulator and composes the optional stacks beside it. None of them starts a simulator of its own. |
| `sim.launch.py` | `unitree_mujoco` and `control.launch.py`, plus the sensor relay and odometry with `sensors:=true`. Checks the DDS environment first. Works standalone. |
| `control.launch.py` | `robot_state_publisher`, `ros2_control_node` and the spawners. Included by `sim.launch.py`, and run directly on the robot with `hardware:=true`. `joint_state_broadcaster` publishes all 29 body joints. |
| `robot_sensors.launch.py` | On the robot's Orin, beside `control.launch.py hardware:=true`: the head D435i (`config/robot_camera.yaml`) and the Mid360 odometry chain. `camera` and `lidar` (both `true`) turn each off. |
| `rviz.launch.py` | RViz on a caller-supplied config. |
| `activate_arm.launch.py`, `deactivate_arm.launch.py` | Run `scripts/activate_arm` and `scripts/deactivate_arm`. |
| `world_model.launch.py` | canopy's world model on the G1's topics. Arguments below. |

## Arguments

`bringup.launch.py`, stack and simulator:

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `none` | `none` is the simulator alone. `mapping` adds the scan pipeline and slam_toolbox. `localization` adds `map_server` and AMCL. |
| `nav` | `false` | Nav2 and the base-approach skill. Needs a map. `mode:=mapping` explores while building one. `mode:=localization` uses the committed one. |
| `moveit` | `false` | `move_group`, in any mode. Executing a plan still needs the arm acquired. |
| `activate_arm` | `false` | Run `activate_arm` automatically. Only with `moveit:=true`. |
| `arms_at_sides` | `false` | Hang the arms beside the thighs through `activate_arm --posture sides --no-hands`, for exploration. At zero the forearms point forward into both cameras' views, and a real detector maps the hands. Ignored when `activate_arm` runs. |
| `activate_arm_delay_s` | `25.0` | Seconds to wait before `activate_arm` or `arms_at_sides` runs. It then waits up to 60 s for the waist, arm and leg controllers, and 3 s more for the balance policy, before the arms move. |
| `rviz` | `false` | Open RViz for what is running. With `moveit:=true`: MoveIt's own window, plus one on `g1_navigation.rviz` if `nav:=true`. Without MoveIt: `g1_navigation.rviz` in the navigation modes, `g1_sensors.rviz` otherwise. |
| `visualization` | empty | Everything drawn only for RViz: the annotated camera image, ground truth, `/object_markers` and the grasp plan. Empty follows `rviz`. An RViz opened by hand later needs `true`. |
| `sensors` | `false` | LiDAR, IMU and camera, the relay and the `odom` to `base_footprint` chain. Forced on by the navigation modes, `manipulation` and `perception`. |
| `cameras` | empty | Which cameras render: `head` (manipulation's), `chest` (mapping's) or `head,chest`. Empty keeps the world's sensor config: the head camera alone. Mounts are in `g1_description`'s `config/cameras.yaml`. |
| `odometry` | `fast_lio` | What publishes `odom` to `base_footprint`: `fast_lio`, the LiDAR-inertial pipeline the robot runs, or `ground_truth`, the simulator's exact pose, for ruling the odometry out. |
| `world` | `navigation` | The scene, staged only with sensors on (otherwise a bare floor). Values are in the next table. |
| `props` | empty | The world's free bodies to keep, comma separated, such as `red_cube,red_cube_left`; the others are left out of the staged scene. Empty keeps them all. |
| `move_bodies` | empty | Bodies to shift in the staged scene before it starts, `name:dx,dy` in metres joined by `;`, such as `coffee_table_1:2.5,2.45`: a room rearranged between two runs. `name:dx,dy,dz` puts one onto something of another height. Empty moves nothing. |
| `actors` | empty | What walks through the world, by its name in `worlds/actors/`: `apartment_cart`, a cart pushed along the hallway and into the study, `apartment_person`, somebody who walks the same way, and `studio_person`, somebody at home in the kitchen. They wait while the robot stands right ahead of them. Each world has its own. |
| `contact_log` | empty | A file the simulator appends each hand contact (what it met, peak force) and each grasp (how centred) to, as JSON lines, for `g1_manipulation`'s `grasp_eval`. Contacts over 5 N with the table or the robot are printed either way. |
| `hand_model` | `G1_HAND_MODEL`, else `inspire` | The hands: `inspire`, Inspire's RH56DFQ, which the robot wears, or `dex3`, Unitree's Dex3-1. The simulator suites run with `dex3`, which they were tuned on. Picks the description, the simulator's robot model and the hand controllers' joints. With `inspire` the scenes are staged with the Inspire model, their grasp welds hang from its palm, and the simulator answers each hand's RS485 line on the pseudo-terminal `g1_description`'s `inspire_params.yaml` names. |
| `headless` | `true` | `false` shows the MuJoCo viewer. See the viewer note under Operating notes. |
| `pin_pelvis` | `false` | Weld the robot in place and freeze the legs instead of running the policy, to exercise the arms alone. `mode:=none` only. |
| `sim_start_delay_s` | empty | Seconds to delay the simulator. Empty means 2.0, or 4.0 when navigation or MoveIt starts alongside it. |

Values of `world`:

| Value | Scene |
|---|---|
| `navigation` | The four-room facility. |
| `perception` | An 8 by 8 m room of known geometry. |
| `manipulation` | One object on a pedestal at arm's length. |
| `tabletop` | Several objects on a pedestal. |
| `grasp_eval` | Eight shapes on a table, four in reach of each hand: a cube, a can, a ball, a turned tall box, a tuna can, a bottle, a small cube and an L-shaped block. For measuring grasps with `contact_log` and `g1_manipulation`'s `grasp_eval`. |
| `grasp_single` | `grasp_eval`'s eight shapes and the apartment's six props (a mug, a serum box, toys and figures), each in front of either hand (`<name>` on the right, `<name>_left` on the left), to stage one at a time with `props`. |
| `lio` | A walled room for scoring odometry. |
| `studio`, `apartment`, `home`, `warehouse`, `house_*` | Furnished buildings with a ground-truth file, see [worlds/README.md](worlds/README.md). |

Localization has a committed map for `navigation` and the furnished buildings only.

`bringup.launch.py`, manipulation, perception and VLA:

| Argument | Default | Meaning |
|---|---|---|
| `manipulation` | `false` | The pick and place servers and the object-pose source. Needs `moveit:=true`. |
| `object_source` | `sim_ground_truth` | Where `/objects` comes from: `sim_ground_truth`, or `hardware`, which refuses to configure. `perception:=true` overrides it. |
| `perception` | `false` | Detect objects from the camera instead of reading them from the simulator. Needs `manipulation:=true`. |
| `detector` | `mock` | `mock` cuts masks from simulator ground truth and needs no GPU. `vision` asks canopy's semantic server on the host, run with SAM 3.1. |
| `phrases` | `red block,blue block,green cylinder,blue sphere,yellow box,white cup,brown box` | Comma-separated objects the detector looks for. |
| `grounding` | `false` | Run the instruction grounder beside the detector. Needs the host vision server started with `--vlm`. |
| `mock_latency_s` | `0.0` | How far the mock detector's masks lag the camera. |
| `mock_rate_hz` | `10.0` | How often the mock detector answers. |
| `mock_margin_m` | `0.005` | How far past an object's box the mock's mask may spill. |
| `grasp_source` | `fixed_top_down` | `fixed_top_down`, or `generated`, which needs a `grasp_engine` that answers. |
| `grasp_engine` | `none` | `none`, `mock` (no GPU) or `graspgen` (GraspGenX in TensorRT, `graspgenx_inference`). |
| `grasp_offset` | empty: the hand's server YAML sets it | The grasp generator's gripper frame to this robot's grasp frame, xyz then rpy, measured for GraspGenX's Dex3. |
| `only_from_below` | `false` | Test aid: the mock generator offers only grasps from under the table, which the filter must refuse. |
| `vla` | `false` | The learned-grasp skill and its policy engine. Needs `manipulation:=true`. |
| `vla_engine` | `mock` | `mock` needs no model. `groot` talks to a policy server outside the container. |
| `vla_execution_mode` | `trajectory` | `trajectory`, or `servo`, which streams validated chunks through MoveIt Servo and starts a `servo_node`. |

The other launch files:

- `sim.launch.py` takes `headless`, `world`, `hand_model`, `sensors`, `cameras`, `odometry`, `pin_pelvis` and `sim_start_delay_s` (default `2.0`) with the meanings above. It also takes `rviz`, to open `g1_sensors.rviz` with sensors on.
- `rviz.launch.py` takes `rviz_config` (required) and `node_name` (`rviz2`).
- `control.launch.py` takes `pin_pelvis`, which `sim.launch.py` sets, and `controllers_overrides` (empty): a params file layered over `g1_controllers`' controller config. `sim.launch.py` passes it on for tests such as `test_emergency_freeze`.
- `control.launch.py` also takes `hardware` (`false`), `robot_address` (empty), `hands` (`true`) and `hand_model` (`inspire`), described in [Running on the robot](#running-on-the-robot). `hand_model:=inspire` layers `g1_controllers`' `lowcmd_controllers_inspire.yaml` on.

`world_model.launch.py` starts canopy with the G1's odometry and LiDAR topics and its own
`config/world_model.yaml`. Its arguments:

| Argument | Default | Meaning |
|---|---|---|
| `cameras` | `head` | Bringup's camera names. |
| `world_dir` | empty | Where to save and resume the world. Empty for neither. |
| `detector` | `false` | `detector:=true` starts canopy's detector per camera against the host semantic server. `detector:=mock` starts canopy_perception's mock per camera instead, with `config/mock_detector.yaml`, looking for every label in `worlds/<world>.truth.yaml` (`world`, default `apartment`). |
| `describe` | `false` | `describe:=true` names objects and types rooms through canopy_perception's describer. |
| `strategy` | empty | canopy's exploration strategy when a tree names none: `room_by_room` (canopy's default: the map closed at frontiers first, then one room after another), `two_pass`, `frontier` or `coverage`. |
| `pace` | empty | How often canopy looks: `auto`, closely while the robot explores and now and then while it works; `explore` or `routine` for one throughout. Empty keeps canopy's default, `auto`. |
| `mock_still_frames` | `false` | With `detector:=mock`, `true` has the mock answer the keyframes canopy asks about, as the real detector does, so that what it is asked for shows what the real one would cost. `false` masks the cameras' streams twice a second. |
| `lidar_mock_labels` | empty | Classes a LiDAR-like ground-truth stand-in reports to canopy as its `lidar_objects` source, comma-separated, such as `dining table,coffee table,bed,sofa,chair`: canopy_perception's `mock_observation_source`, which reports a labelled box only while at least `min_points` of the MID-360's returns lie in it (`config/lidar_mock.yaml`), so walls and the LiDAR's blind zone hide what a real one would miss. The cameras' detector still has to find everything else. Simulation only. |
| `canopy_params` | empty | A YAML over the G1's canopy values, for one run's settings. |
| `segmenter` | `false` | `segmenter:=true` starts canopy_perception's segmenter, a service that masks one camera's newest frame by a text prompt. It runs against canopy's semantic server started with SAM 3.1 (`./scripts/serve.sh canopy --detector sam3.1`), with `config/segmenter.yaml`. |
| `camera_transport` | `raw` | `compressed` has canopy read each camera's JPEG color and lossless PNG depth and decode them on this machine under `/decoded`, for a link too slow for raw images, such as WiFi to the robot. |
| `rviz` | `false` | `rviz:=true` opens `config/world_model.rviz`, canopy's view with the chest camera added. |

[docs/guides/world-model.md](../../../docs/guides/world-model.md) runs it with an exploration tree.

## Running in simulation

```bash
ros2 launch g1_bringup bringup.launch.py                                      # simulator only
ros2 launch g1_bringup bringup.launch.py mode:=mapping rviz:=true             # build a map
ros2 launch g1_bringup bringup.launch.py mode:=localization nav:=true moveit:=true
ros2 launch g1_bringup bringup.launch.py world:=manipulation pin_pelvis:=true \
  moveit:=true manipulation:=true activate_arm:=true activate_arm_delay_s:=40.0
ros2 launch g1_bringup bringup.launch.py --show-args                          # every argument
```

The [guides](../../../docs/guides/) cover each combination in full.

## Running on the robot

`control.launch.py hardware:=true` drives the physical G1. Run it on the robot's Orin, where
`scripts/robot/robot.sh` builds and runs the robot-side packages in their own image, detached from
the operator's session:

```bash
./scripts/robot/robot.sh start control           # control.launch.py hardware:=true, logs on the Orin
./scripts/robot/robot.sh start sensors           # robot_sensors.launch.py
./scripts/robot/robot.sh stop control            # Ctrl-C's release, then exits
./scripts/robot/robot.sh operator ros2 control list_controllers
```

Robot work runs on ROS domain 7 and has a Zenoh router on each machine. The Orin's container runs
one as its main process (`robot.sh up` starts it, port 7447). `robot.sh operator` starts the
operator's in the dev container, on loopback port 7448, and links it to the Orin's; the
operator's nodes connect to it alone. The simulator's router on the operator's machine stays off
that link, so its graph (domain 1) never meets the robot's. A new robot image needs
`robot.sh down` and `robot.sh up` to recreate the container.

The operator's machine reaches the Orin over the Ethernet cable or over the Orin's WiFi hotspot;
over WiFi, `world_model.launch.py camera_transport:=compressed` reads the head camera as JPEG color
and lossless PNG depth (`config/robot_camera.yaml`). The
[real-robot guide](../../../docs/guides/real-robot.md) covers the link, a whole session and the
Inspire hands.

- `hardware:=true` points the SDK at the robot's own DDS domain, releases Unitree's onboard
  controller (a robot reboot gives it back), layers `g1_controllers`'
  `lowcmd_controllers_hardware.yaml` on, and starts with every joint frozen where it hangs, waist yaw
  apart (below). The policy is loaded but inactive.
- `robot_address` is this machine's IPv4 address on the robot's network (`192.168.123.0/24`).
  The SDK's DDS is pinned to it, since a network interface that carries a second address would
  otherwise be bound by the wrong one.
- `hands:=false` leaves out the hand components and their controllers, for a robot without hands.
  `hand_model:=inspire` drives Inspire hands, one RS485 line each, instead of the Dex3.
- It refuses to start if `ROS_DOMAIN_ID` is the robot's own domain (on a DDS RMW, a ROS topic
  named `/lowcmd` would reach the motors), if the RMW is `rmw_cyclonedds_cpp` (a second
  CycloneDDS beside the SDK's corrupts the heap), or if `robot_address` is not an address of this
  machine.
- Stopping it (`robot.sh stop control`, or Ctrl-C) ramps the stiffness to zero over 0.5 s and
  disables the motors. The log line `motors released` confirms it. A standing robot then falls
  into its stand.

Start the robot hanging in its stand, feet on the ground. `robot.sh stand` trades the leg freeze
for the policy in one switch and blends the policy in from the held pose over 4 s. It first loads
the policy's controllers by hand, inactive, if a spawner hung on the Zenoh link at start and left
them out of `list_controllers`.

```bash
./scripts/robot/robot.sh stand
./scripts/robot/robot.sh arm acquire     # the arms to MoveIt's trajectory controller; `release` returns them
./scripts/robot/robot.sh release         # in its stand: arms and legs back to freeze, then stop everything
```

`release` asks first, since a robot that stands when control stops falls. `scripts/robot/demo.sh`
runs these from split panes ([the real-robot guide](../../../docs/guides/real-robot.md)).

`waist_yaw` is not the policy's. On the robot `waist_freeze_controller` turns it to 0 over 3 s as
control starts, from wherever the torso hangs, so the robot stands up straight; the waist moves by
itself then (`lowcmd_controllers_hardware.yaml`). In simulation it holds where it starts.

## Operating notes

- `sim.launch.py` refuses to start on `rmw_cyclonedds_cpp`, or unless `ROS_DOMAIN_ID=1` and `CYCLONEDDS_URI` names a config pinned to the `lo` interface. The container sets both. The [root README](../../../README.md) says why.
- With the viewer open (`headless:=false`), restart the simulator rather than resetting or reloading it.
  - Reset (Backspace) re-applies the startup welds, and nothing releases them again.
  - Reload with sensors on stops the sensors for good and can crash the simulator.
- `pin_pelvis` is not needed for the robot to stand. The simulator holds it up until the control stack drives every motor. Then it releases its startup weld and the policy balances.
- The `tabletop` and `manipulation` scenes spawn the arms held out, clear of the table. The fingers have contact geometry, and a hand spawned inside a prop throws it across the room.

## Arms and hands

```bash
ros2 launch g1_bringup activate_arm.launch.py
# FollowJointTrajectory goals: arm_trajectory_controller, left_hand_controller, right_hand_controller
ros2 launch g1_bringup deactivate_arm.launch.py
```

`activate_arm`:

1. Swaps `arm_freeze_controller` for `arm_trajectory_controller` in one switch, because a joint `G1LowCmdSystem` sees unclaimed is left unpowered ([g1_controllers](../g1_controllers/README.md) has the ownership table).
2. Activates each hand, component before controller, best-effort. The component is the one owning the joints its controller drives, so either hand model works. A missing hand logs a warning and leaves the arm usable.
3. Ramps both arms out to the sides over four seconds without planning, so MoveIt starts from a state out of collision with the octomap. If that move fails the script exits non-zero.

`--posture sides` hangs the arms beside the thighs instead. `--no-hands` leaves the hands alone.
`arms_at_sides` passes both.

`deactivate_arm` releases the hands, then swaps the freeze back in, again in one switch.

## Walking by hand

The policy balances the robot and takes `/cmd_vel` directly:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.35 -p turn:=0.6
```

Linear commands below about 0.15 m/s fall in the gait's deadband and do not move the robot. Do not
teleop while Nav2 or the base approach is driving. They publish `/cmd_vel` too.

## Packages included but not depended on

`bringup.launch.py` reaches `g1_navigation`, `g1_moveit_config`, `g1_manipulation`, `g1_perception`
and `g1_vla` by path lookup. `package.xml` declares none of them. Each already depends on
`g1_bringup`, directly or through another, so the reverse edge would be a colcon cycle.

- A package is looked up only when its argument asks for it.
- A missing one fails with the command that builds it.
- Each package's own tests catch a renamed launch file: `test_launch_threading` in `g1_navigation` and `g1_moveit_config`, the launch suites in the others.

## Configuration

| Path | Contents |
|---|---|
| `config/sim_sensors.yaml` | LiDAR, IMU and camera parameters read by the patched simulator (the cameras by name and MJCF camera, mounted from `g1_description`'s `config/cameras.yaml`). The bodies that publish ground-truth poses. The grasp weld for scenes that declare one. |
| `config/sim_sensors_<world>.yaml` | A furnished building's `sim_sensors.yaml`, tracking every prop. Generated. |
| `config/world_model.yaml` | The G1's values for canopy: the planner's radius, clearances, speeds and dwell time, and the approach standoff and margin. |
| `config/detector_sam3.yaml` | SAM 3.1 over canopy's `detector.yaml` for `world_model.launch.py detector:=true`: the segmentation service and the G1's 47 phrases (canopy's 34 plus what its lab holds). |
| `config/mock_detector.yaml` | The mock detector's rate (`mock_rate_hz: 2.0`) for `world_model.launch.py detector:=mock`. |
| `config/lidar_mock.yaml` | The LiDAR-like stand-in for `world_model.launch.py lidar_mock_labels:=`: the MID-360's frame, its reach (8 m), the returns a box needs (`min_points: 15`), noise and dropout. |
| `config/segmenter.yaml` | The segmenter's model server (canopy's, 5561), thresholds and timeouts for `world_model.launch.py segmenter:=true`. |
| `config/g1_sensors.rviz` | RViz without navigation. Fixed frame `odom`. |
| `config/world_model.rviz` | canopy's world-model view plus the chest camera's picture. |
| `mjcf/*.xml` | One scene per world and a pinned variant of each (`lio` and `apartment` have none), plus the flat, walk and pinned overlays. Staged next to the vendored model at launch and removed on shutdown. |
| `worlds/` | The furnished buildings' floor plans and ground truth. [worlds/README.md](worlds/README.md) says how they are generated. |
| `scripts/ask_world.py` | Asks canopy up to 50 questions about a furnished building and counts the right answers (see the [world model guide](../../../docs/guides/world-model.md)). |

Controller configuration lives in `g1_controllers/config/lowcmd_controllers.yaml`, which
`control.launch.py` loads.

## Tests

```bash
./scripts/manage.sh test g1_bringup         # what CI runs
./scripts/manage.sh test --sim g1_bringup   # the suites that need a simulator
```

| Test | Needs a simulator | Covers |
|---|---|---|
| `test_lidar_geometry` | yes | The LiDAR measures the room it is in. |
| `test_fastlio_odometry` | yes | FAST-LIO's `odom` against the simulator's pelvis pose, standing and walking. |
| `test_agile_walk` | yes | The AGILE policy stands the robot unpinned and walks and turns it on `/cmd_vel`, and the safety controller never latches. |
| `test_emergency_freeze` | yes | With its divergence limit tightened, the safety controller latches and hands the legs to `locomotion_freeze_controller`, taking the policy down in the same switch. Every leg joint stays claimed, and the arms and waist keep their owners. |
| `test_explore_apartment` | yes | canopy's acceptance run: explores the apartment on its committed map and scores rooms, camera coverage and objects against its ground truth. Tens of minutes. Needs the fetched assets. |
| `test_explore_apartment_mapping` | yes | The same from no map, with slam_toolbox building it. |
| `test_world_changes` | yes | Two runs of the apartment: canopy sees the coffee table and saves; the table, with what is on it, is moved 3.5 m (`move_bodies`); the second run resumes the world, sees the table at its new place, then its old place empty, and the table keeps its id with a `moved` event. About five minutes. |
| `xmllint` | no | Every XML file is valid, the MJCF scenes too, which MuJoCo's parser does not enforce. |
| `ruff_check_g1_bringup` | no | Lints the launch files, tests, scripts and tools. |

The simulator suites serialise on a shared resource lock, with a `sim_settle_gap` pause to let DDS
drain. MuJoCo syncs to CPU time while the policy runs on a wall timer, so on a loaded machine the
robot can topple. Re-run a failing suite alone before calling it a regression.

The LiDAR, FAST-LIO, AGILE and emergency suites live here rather than beside the code they exercise,
because those packages are dependencies of this one.

The explore tests take their options from the environment:

- `G1_EXPLORE_TEST_DETECTOR=semantic` uses the real models. Start canopy's servers first.
- `G1_EXPLORE_TEST_CAMERAS` (default `head,chest`) sets the cameras.
- `G1_EXPLORE_TEST_STRATEGY` sets canopy's exploration strategy (default `room_by_room`; `two_pass` walks every frontier before any camera viewpoint).
- `G1_EXPLORE_TEST_TARGET=mug` searches instead of exploring: the tree is g1_orchestration's `SearchFor` on canopy's `target_search`, and the objects are scored on the find alone.
- `G1_EXPLORE_TEST_EXPORT=1` makes the saved world, and a `run.yaml` of how it was made and what it scored, replace the one in `G1_EXPLORE_TEST_EXPORT_DIR`. That is a package, then a path in its source directory, by default `canopy/doc/apartment`. The export needs a `--symlink-install` build.

To re-run one suite, plainly or with options:

```bash
./scripts/manage.sh exec colcon test --packages-select g1_bringup --ctest-args -R test_agile_walk
./scripts/manage.sh exec env G1_EXPLORE_TEST_DETECTOR=semantic G1_EXPLORE_TEST_EXPORT=1 \
  colcon test --packages-select g1_bringup --ctest-args -R '^test_explore_apartment_mapping$'
```
