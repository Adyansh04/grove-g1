# g1_moveit_config

MoveIt 2 planning for the G1's two 7-DoF arms and its hands, Dex3 or Inspire RH56DFQ, layered on the
controllers the control stack already runs. `ament_cmake`. Configuration, launch files and two
adapters for `move_group`'s planning pipeline, which have an arm that sagged into a touch step out
of it before a plan; `move_group` and `servo_node` themselves are upstream.

```mermaid
flowchart LR
    JS["/joint_states<br/>body + fingers"] --> MG["move_group<br/>plan + collision check"]
    MG -- "FollowJointTrajectory" --> JTC["arm_trajectory_controller"]
    MG -- "FollowJointTrajectory" --> HC["left/right_hand_controller"]
    POL["balance policy<br/>legs + waist roll, pitch"] --> HW["G1LowCmdSystem"]
    JTC --> HW
    HC --> HH["G1Dex3System or G1InspireSystem<br/>(one per hand)"]
    HW -- "rt/lowcmd" --> SIM["unitree_mujoco<br/>(the robot on hardware)"]
    SIM -- "rt/lowstate" --> HW
    HH -- "rt/dex3/side/cmd or RS485" --> SIM
```

MoveIt adds no command path. It is another client of actions the controllers already serve, so the
arm channel and each hand's topic keep exactly one writer.

## Launch files

| File | Starts |
|---|---|
| `move_group.launch.py` | `move_group`, planning against the description `robot_state_publisher` loads. `hand_model` (`dex3` or `inspire`, default from `G1_HAND_MODEL`, else `dex3`) picks the hands in the description and the SRDF, and lays `config/moveit_hand_controllers_<hand>.yaml` over the Dex3's hand controllers. With `servo:=true` (default `false`) it also starts `servo_node`. Servo streams onto the controller `move_group` executes through, so do not run it during a planned motion. `bringup.launch.py` sets it with `vla_execution_mode:=servo`. Nothing sim-specific. |
| `moveit_sim.launch.py` | `g1_bringup`'s `sim.launch.py` plus `move_group`. Arguments: `headless` (`true`), `world` (`navigation`), `hand_model` (as above), `sensors` (`false`), `pin_pelvis` (`false`), `sim_start_delay_s` (`4.0`). |
| `moveit_rviz.launch.py` | RViz with the MotionPlanning panel on `both_arms`. Arguments: `rviz_config`, default `config/g1_moveit.rviz`, and `hand_model` (as above). |

## Config

| File | Holds |
|---|---|
| `g1.srdf.xacro` | Planning groups, end effectors, named poses, collision matrix. The hands' part follows the `hand_model` xacro argument; the arms' part is the same for both. |
| `kinematics.yaml` | `pick_ik` per arm, none for `both_arms`. |
| `joint_limits.yaml` | The velocity and acceleration limits trajectories are timed against. |
| `moveit_controllers.yaml` | The three `FollowJointTrajectory` controllers, and `moveit_manage_controllers: false`. The hand controllers' joints are the Dex3's. |
| `moveit_hand_controllers_inspire.yaml` | The hand controllers on the Inspire hand's six actuated joints, laid over the Dex3's with `hand_model:=inspire`. |
| `ompl_planning.yaml` | RRTConnect on the arm groups, and the adapters around it. Two are this package's own (`g1_start_from_touch`): an arm that sagged into a touch of the torso or a table, from where MoveIt plans nothing, first steps out of it, at 0.2 rad/s and by at most 0.04 rad a joint. One deeper in is left for MoveIt to refuse. |
| `sensors_3d.yaml` | `/livox/lidar` into a 25 mm octomap. |
| `servo.yaml` | MoveIt Servo on `both_arms`. Takes `control_msgs/JointJog` on `/servo_node/delta_joint_cmds` and `geometry_msgs/TwistStamped` on `/servo_node/delta_twist_cmds`, and streams to `/arm_trajectory_controller/joint_trajectory`. |

## Arm ownership

The hardware component leaves any unclaimed joint unpowered, so something always holds the arms:
`arm_freeze_controller` until the arm is acquired, then `arm_trajectory_controller`. The acquire
swaps the two in a single switch, so the arms are never unowned.
[`g1_controllers`](../g1_controllers/README.md) has the full ownership table.

The hands are separate components on their own SDK channels (`rt/dex3/<side>/{cmd,state}`).
`activate_arm` brings them up after the arm, best-effort. `G1Dex3System` refuses to activate without
hand state, so an absent hand stays inactive and the arm remains usable.

## Planning groups

| Group | Joints | Chain |
|---|---|---|
| `left_arm` | 7 | `torso_link` to `left_hand_palm_link` |
| `right_arm` | 7 | `torso_link` to `right_hand_palm_link` |
| `both_arms` | 14 | the two above, composed |
| `left_hand` | 7 | the Dex3 fingers, a tree rather than a chain |
| `right_hand` | 7 | as above |

`both_arms` is the only group that collision-checks one arm against the other and times a motion so
both hands arrive together. The per-arm groups stay because a 7-DoF search is far cheaper.

The hands are their own groups, never joints of an arm group, because a hand is a separate device
with its own topics and control authority. Each is its arm's `end_effector` (`left_gripper`,
`right_gripper`). This lets `attachObject` derive touch links and RViz offer the hand as the arm's
gripper. `test_robot_model` pins both.

The arm groups are rooted at `torso_link`, not `pelvis`. `waist_freeze_controller` owns waist yaw and
the balance policy owns waist roll and pitch. A group spanning them would plan motion nothing
executes.

The planning frame is `pelvis`, because the vendored URDF's floating base is commented out and the
SRDF declares no virtual joint. That is fine while the robot stands still to manipulate. Scene
objects fixed in `odom` would need a virtual joint.

## Named poses

Set a pose from the MotionPlanning panel's goal-state dropdown, or with
`move_group.setNamedTarget("tucked")`. Each arm pose exists for `left_arm`, `right_arm` and
`both_arms`.

| Pose | What it is |
|---|---|
| `home` | The arms' resting posture: nearly straight, angled forward, hands in front of the hips. |
| `zero` | Every arm joint at 0: upper arms down, forearms level and pointing forward, since the elbow's zero is a right angle. |
| `tucked` | Arms down, nearly straight, swung out clear of the hips. The posture to walk in. |
| `ready` | Hands forward of the hips, elbows slightly bent, clear of the torso. |
| `reach_front` | Hands out in front, just below shoulder height. |
| `carry` | Holds a picked object low beside the body, wrist flat. The in-place trees use it between pick and place. |

`test_robot_model` checks that:

- The three per-group copies agree.
- Every pose sits inside the joint limits.
- `tucked` and `carry` keep 0.20 rad of room before self-collision.

Arm posture disturbs the gait, so manipulate standing still and walk in `tucked`. Send named poses
one arm at a time. `both_arms` fails to execute them on this stack (see the
[navigation and arm planning guide](../../../docs/guides/navigation-and-moveit.md)).

The hands have three postures each, on `left_hand` and `right_hand`. For the Dex3:

| Pose | What it is |
|---|---|
| `open` | Every finger joint at 0: fingers straight, thumb mid-range. |
| `pinch_ready` | What a pick descends in: fingers open, thumb pulled back behind the object's near face. |
| `closed` | The thumb swung forward against the curled fingers, short of the end stops so both can press into an object. |

For the Inspire hand, whose group also holds its base and its six coupled joints:

| Pose | What it is |
|---|---|
| `open` | Fingers straight, the thumb turned to oppose them (rotation 1.3 rad) but not bent, so a close only bends. |
| `pinch_ready` | The same as `open`: the thumb cannot fold back further than straight. Its tip hangs 39 mm below the grasp frame. |
| `closed` | Fingers at 0.80 rad and the thumb bent 0.22 rad, stopping 4.7 mm short of thumb-to-finger contact in the simulator. Thumb tip to the index and middle tips: 137 mm at `open`, 12 mm at `closed`. |

At `open` the thumb reaches the table before the object does. Even retracted in `pinch_ready`, the
hand hangs 113 mm below the palm origin, 63 mm below the grasp frame. That is the clearance
`g1_manipulation`'s `min_grip_height_m` exists for (0.080 m by default; `g1_bringup` sets it per
world). [`g1_manipulation`](../g1_manipulation/README.md) describes how a pick and place uses the
postures.

`closed` leaves thumb abduction (`thumb_0`) at zero. Abducted, the thumb grazes the middle finger
late in the close. That stalls a finger in an empty hand and reads as a grasp to the grip check.

MoveIt's attachment is planner bookkeeping, not what carries the load. The fingers hold an object by
friction, with a simulator grasp weld as a stand-in in the navigation world
([pick and place guide](../../../docs/guides/pick-and-place.md)).

## Kinematics

`pick_ik` solves each arm. With 7 joints against a 6-DoF pose, the solver picks from a null space.
KDL's pseudo-inverse wanders it and clamps at joint limits. Swapping back is one line in
`config/kinematics.yaml`.

`both_arms` has no solver entry, on purpose. Chain solvers, `pick_ik` included, reject a group that
is not a chain. MoveIt instead routes a pose goal per hand through the per-arm solvers. It builds
that subgroup map only for groups with no solver of their own. An entry for `both_arms` silently
breaks its IK, and `test_moveit_config_drift` asserts there is none.

For two simultaneous Cartesian goals, call `setPoseTarget(pose, link)` once per hand.
`setPoseTargets` means something else: alternative goals for one link.

## Speed

`config/joint_limits.yaml` caps every arm joint at 0.8 rad/s and every finger at 2.0 rad/s. It also
adds the acceleration limits the URDF does not declare (2.0 rad/s^2 on the arms, 5.0 on the
fingers). Without them a plan succeeds with zero timestamps and fails only at execution.

The URDF's 22 to 37 rad/s are motor limits, not what the arm tracks. `arm_trajectory_controller`
claims position alone. The arm therefore runs on the component's `position_only_kp` (300 on the
shoulders and elbows, 150 on the wrists) with no gravity compensation. It falls behind a trajectory
timed against the motor, and the controller aborts on its goal-time tolerance.

The fingers have a real clamp. `G1Dex3System` slew-limits every finger at `max_joint_velocity_rad_s`
(3.0), so planning faster only stretches the motion until the goal-time tolerance trips.
`test_moveit_config_drift` keeps every finger limit under it. The body component has no such clamp,
deliberately. It would throttle the fast corrections the balance policy needs.

## Running

From the operator entry point:

```bash
ros2 launch g1_bringup bringup.launch.py moveit:=true pin_pelvis:=true rviz:=true
```

Or this package on its own (the integration tests launch `moveit_sim.launch.py`):

```bash
ros2 launch g1_moveit_config moveit_sim.launch.py pin_pelvis:=true
ros2 launch g1_moveit_config moveit_rviz.launch.py   # second shell, once the stack is up
```

`./scripts/demos/navigation-and-moveit.sh arm` launches `moveit:=true sensors:=true rviz:=true`. It
acquires the arm once the stack is up and stages the release command.

`move_group` will not plan until every joint it models has a state. `joint_state_broadcaster`
publishes all of them, body and fingers.

With Nav2 as well (`mode:=localization nav:=true moveit:=true rviz:=true`), `rviz:=true` opens two
windows: this package's for the arms, and `g1_navigation.rviz` for the map and costmaps. One
combined window segfaults rviz2 once Nav2 is running.

Planning works immediately. Execution waits until the arm is acquired with
`ros2 launch g1_bringup activate_arm.launch.py`. Release with `deactivate_arm.launch.py` on success
or failure alike. Until then the controller refuses the goal, which is intended.
`moveit_manage_controllers` is false, so MoveIt never activates anything itself.

## Seeing the world

`config/sensors_3d.yaml` feeds `/livox/lidar` into an octomap, so plans route around real obstacles.
It comes up with `sensors:=true`:

```bash
ros2 launch g1_moveit_config moveit_sim.launch.py sensors:=true pin_pelvis:=true world:=perception
```

The octomap is built in the planning frame, `pelvis`. `octomap_frame` is never read. That holds while
the pelvis is pinned or the robot stands still. A walking pelvis drags the voxel grid with it and the
map smears.

There is no time decay, so a voxel the sensor cannot currently see is never forgotten.
`/clear_octomap` (`std_srvs/Empty`) resets the map.

The robot's own links are filtered out of the cloud, padded by `padding_offset` (4 cm): at 2 cm a
finger's points, its pose a cloud behind, came back as a voxel on the finger, and every plan from
that hand failed at its start.

The updater reads the LiDAR, not the depth camera. `depth_image_proc`'s converter cannot receive the
camera relay's best-effort images.

## Collision matrix

The `disable_collisions` blocks in `config/g1.srdf.xacro` are not the Setup Assistant's. `collisions_updater`
does not finish on this model, because 38 of the URDF's 52 collision elements are full visual
meshes, about 525k triangles.

The block holds 56 pairs, none sampled:

- Links joined by a joint.
- Links touching at rest (from `/check_state_validity`).
- Each hand's thumb-over-wrist pair, which a closing hand always touches.

The Inspire hands' block holds the pairs joined by a joint, from `collisions_updater` without
sampling (no hand pair touches at rest), and each thumb tip against the index and middle tips.

Neither contains a cross-arm pair, because `both_arms` exists to collision-check one arm against the
other. `test_robot_model` asserts those stay enabled.

## Tests

| Test | Needs a simulator | Covers |
|---|---|---|
| `test_moveit_config_drift` | no | This package against `g1_controllers`' controller config and `g1_description`'s hand clamps, for both hand models. The hands' postures and the dual-arm group. The composite-group solver rule. The octomap sensor config. |
| `test_robot_model_dex3`, `test_robot_model_inspire` | no | Per hand model: the planning frame. No hand or waist joints in an arm group. The collision matrix's adjacent, cross-arm and thumb-to-fingertip pairs. The end effectors and the named poses, the hands' free of self-collision. |
| `test_start_from_touch` | no | The two adapters: an arm in a slight touch steps out of it, slowly and into nothing else; one pushed into something is left for MoveIt to refuse. |
| `test_launch_threading` | no | What `g1_bringup`'s `moveit:=true` branch stages, the RViz choice, and that a workspace without this package still launches. |
| `test_octomap_blocks_a_plan` | yes | The octomap fills from the LiDAR and MoveIt collision-checks against it: a reach into a mapped obstacle is rejected, with `<octomap>` named in the contact. |
| `test_moveit_lowcmd` | yes | MoveIt with the pelvis unpinned. Every motor claimed before the acquire. The freeze traded for the trajectory controller and back. Both arms moving without the balance policy losing the robot. Both hands activating. The left hand closing and opening through MoveIt. |

```bash
./scripts/manage.sh test g1_moveit_config
./scripts/manage.sh test --sim g1_moveit_config   # the suites that need a simulator
```

Untested: arm groups composing through a turned waist. Nothing stands the torso off-square, and
`waist_freeze_controller` latches the yaw the scene starts at, so a scene with a turned waist would
cover it.
