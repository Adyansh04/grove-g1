# g1_manipulation

Pick and place served as actions over MoveIt, and the node that decides where object poses come
from. `ament_cmake`, C++20.

```mermaid
flowchart LR
    REL["g1_sensor_relay<br/>(simulation only)"] -- "~/object_poses" --> SRC
    PER["g1_perception"] -- "object poses" --> SRC
    SRC["g1_object_pose_source<br/>lifecycle"] -- "/objects" --> SRV
    BT["g1_bt_executor"] -- "Pick, Place,<br/>SetArmPosture, MoveHand" --> SRV
    SRV["g1_manipulation_server"] -- "plan + execute" --> MG["move_group"]
    MG --> JTC["arm_trajectory_controller<br/>left/right_hand_controller"]
    JTC -- "/joint_states<br/>(position + effort)" --> SRV
```

The server adds no command path. It is a client of `move_group`. It takes no control authority
either. The arm and hands must be acquired before a goal executes. For a mission,
`g1_orchestration`'s executor holds them for the whole run.

## Nodes

| Node | Role |
|---|---|
| `g1_manipulation_server` | The `pick`, `place`, `set_arm_posture` and `move_hand` actions. One goal at a time across all four. Subscribes to `/objects` and `/joint_states`, reads TF, and calls `move_group` and its `/clear_octomap`, `/get_planning_scene` and `/apply_planning_scene` services. |
| `g1_object_pose_source` | Lifecycle node that republishes object poses on `/objects` in `odom`, from the configured source. It transforms them from the detector's frame through TF rather than relabelling them. It forwards the capture stamp, so a skill can judge how old a pose is. It configures and activates itself (`autostart`), so no launch event can leave it inactive. |

## Object poses

Skills read `/objects` (`vision_msgs/Detection3DArray` in `odom`, a pose and a box per object) and
never learn which source filled it. The source subscribes to one input topic:

| `object_source` | Input topic | Behaviour |
|---|---|---|
| `sim_ground_truth` | `/g1_sensor_relay/object_poses` | MuJoCo body poses carried out by `g1_sensor_relay`. Exact. |
| `perception` | `/g1_object_geometry/object_poses` | Poses measured by `g1_perception`. `bringup.launch.py perception:=true` selects it. |
| `hardware` | none | Refuses to configure: the robot has no detector of its own. It is the node's default, so a bring-up that names no source fails visibly. The launch file defaults to `sim_ground_truth`. |

The source's other parameters:

| Parameter | Value | Meaning |
|---|---|---|
| `source_frame_id` | `camera_color_optical_frame` | The frame the detector measures in. |
| `output_frame_id` | `odom` | Fixed, so collision objects do not move with the robot. |
| `publish_markers` | the `visualization` launch argument | `~/object_markers`, a box and label per object for RViz. |
| `transform_timeout_s` | 0.5 | How long a detection waits for its transform before it is dropped. Code default, not in the YAML. |

## Actions

| Action | Goal | Notes |
|---|---|---|
| `~/pick` | `object_id`, `arm` | The pose is read from `/objects` when the goal starts, falling back on a sighting under `sighting_memory_s` old. |
| `~/place` | `surface_object_id` or `pose`, `arm` | Prefer the surface: it is read from `/objects` and the object is stood on it. A `pose` is where the object ends up. Refused when the arm holds nothing. |
| `~/set_arm_posture` | `group`, `named_target` | A named SRDF pose of `left_arm`, `right_arm`, `both_arms`, `left_hand` or `right_hand`. |
| `~/move_hand` | `arm`, `target`, `offset`, `mode`, `speed` | The hand to a point (`reach`), or onto the line from the shoulder to it (`point`); a pointing hand that line leaves in front of the torso steps out to its own side by `move_hand_point_side_steps_m`, and a refusal names the other hand when the target is on its side. It faces whichever way gets it there with the least change of pose. Planned against the scene from where the arm is, at `move_hand_speed` of the usual speed, raised to end within `move_hand_max_s`. Refused past `move_hand_max_reach_m` from the shoulder. For pointing, and the gestures a taught skill makes. It never moves a hand's fingers. |

`Pick` and `Place` publish their phase as feedback and name it in the result on failure.

- A cancel starts no other motion: a step it cuts short ends the skill, and at most the hand leaves a descent straight up.
- A failed pick, or one cancelled before the hand closes, leaves the hand in `pinch_ready`, nothing attached and the collision exemptions restored. A retry from the behaviour tree starts clean.
- A pick cancelled once the hand has closed on the object keeps it. The hand stays shut, the object stays attached, nothing moves, and the result says which hand keeps what.
- A place that fails before the release leaves the object attached to the hand.

## How a pick runs

The steps follow the feedback phases.

1. `locating`: read the object, refuse it when it is wider than `max_grasp_width_m` across its narrower side, and add its box to the planning scene. A hand lower than `arm_clear_height_m` above the object's base lifts straight up first. A slab (`pick_support_*`) stands for the table under the object, its top `pick_support_margin_m` above the object's base until the descent, since the arm sags below its planned path. Then choose a grasp: for generated grasps up to `grasp_tries` of the best `max_grasp_candidates` that approach no steeper than `max_approach_tilt_deg`, not back at the robot (`min_approach_forward`), grip within `max_grip_offset_m` of the object's centre, and solve at the grasp with the wrist and the hand, at `pinch_ready` as it comes in, `grasp_surface_clearance_m` above the object's base, the closing fingers `grasp_closing_clearance_m` above it, and the hand clear of the other objects. Those seated as generated come first, then those backed off along their approach (up to `grasp_max_backoff_m`) to clear the table, and last those from whose pregrasp the arm was not found to follow the straight line in, its way clear of the table and the neighbours. With none usable the generator is asked again, up to `grasp_rounds` times; one that does not answer within `grasp_timeout_s` is not.
2. `pregrasp`: move the hand to `pinch_ready` and the arm to `approach_height_m` above the grasp, for a generated one in the posture from which it follows that line (the next generated grasp's pregrasp when MoveIt finds no way to one, and those of a new draw when it finds a way to none), then settle out the arm's gravity droop in clear air.
3. `approach`:
   - Re-read the object and follow a shift under `grasp_refresh_max_shift_m`.
   - Go to a staging point `reaim_clearance_m` above the grasp while the object is still in the scene, in a straight line, or planned where something blocks that.
   - Remove the object, lower the slab to the object's base, clear the octomap, exempt the hand from it and walk the last stretch as a straight line.
   - A miss backs straight up and retries from staging, up to `settle_attempts` more times, re-aiming for the arm's sag but never below the grasp. A hand that ends its line well above the grasp rests on something, and the pick is refused there. If it is still more than `max_grasp_offset_m` off, the pick is refused.
4. `grasp`: start outside the widest measured side and creep in `grip_search_step_m` at a time until the thumb opposes a finger. A joint counts as pressing when it stalls `grip_min_position_error_rad` short of its target, or `grip_min_error_share` of its own travel for a joint with a short close such as the Inspire thumb, while pushing `grip_min_effort_nm`. Then hold every finger at its stall plus `grip_hold_bias_rad`. If the grip check below passes, attach the object to the palm.
5. `lift`: straight up by `lift_height_m`. The held object stays exempt from the voxels it casts. Seen in the first frame after the lift without having risen half of `lift_height_m`, the object was left behind and the pick fails: a cradled object loads the fingers too little to tell.

## How a place runs

1. `preplace`: the target is the named surface from `/objects` (or a recent sighting) plus half its height and half the held object's, or the given `pose`. The hand keeps the hold the pick made, a generated side grasp or top-down: it moves by what brings the attached object's box to the target. Clear the octomap, exempt the hand and the held object, plan above the target and settle. Then re-aim, since reaching with a load moves the base: at a container's fresh pose, or at the spot on a table where it was chosen, which stays put in the `/objects` frame while the table's box, only the part in view, moves. Where the arm does not reach the spot in that hold, hand and object are turned together about the vertical, by as little as it takes.
2. `lower`: descend onto the target, stopping where every finger stays `place_finger_clearance_m` above the surface (the object drops the rest); a lowering that ends more than `max_place_offset_m` off fails with the object still held.
3. `release`: open to `pinch_ready` and detach.
4. `retreat`: back straight out. A released object seen again on `/objects` within `place_confirm_timeout_s` has to be inside the surface's footprint (or within `place_tolerance_m` of a `pose`); one not seen again counts as placed, unconfirmed, since the lowering ended on target.

## Grasp geometry

`{side}_hand_grasp_frame` is a link in `g1_description` at palm (0.090, ±0.050, 0), where the fingers
close, so pose goals are given for it directly.

- The right hand's fingers close toward palm +y and the left's toward -y. That is why `grasp_rpy` is a roll and the left hand mirrors it.
- A top grasp aims `grasp_depth_below_top_m` under the top face, but never lower than `min_grip_height_m` above the surface, because the thumb hangs 63 mm below the frame.
- The hand takes objects 20 to 75 mm across.
- The Inspire hand's frame sits at palm (0.160, ±0.072, 0.022), between its opposed thumb's tip and
  the index and middle tips. Its thumb hangs 39 mm below the frame, and it takes objects up to
  110 mm across.

```bash
ros2 run tf2_ros tf2_echo right_hand_palm_link right_hand_grasp_frame
```

## Measuring grasps in simulation

`grasp_eval` picks each object in turn, sets it back where it stood, and scores every grasp from
the simulator's contact monitor: the peak force on the table, on the robot and on the other objects,
how far the grip's contact centroid sits from the object's centre, and whether the object came up.
Under 2 N on the table passes as a touch, over 5 N (the Inspire finger is rated 4 N) fails. It saves
the joints and objects when the hand has closed and after the lift; `g1_bringup`'s
`tools/render_grasp.py` draws them.

```bash
ros2 launch g1_bringup bringup.launch.py world:=grasp_eval moveit:=true manipulation:=true \
  pin_pelvis:=true odometry:=ground_truth activate_arm:=true activate_arm_delay_s:=40.0 \
  contact_log:=/root/data/grasp-eval/contacts.jsonl
ros2 run g1_manipulation grasp_eval --contact-log /root/data/grasp-eval/contacts.jsonl \
  --out /root/data/grasp-eval/run1
```

## Grip check

The hand controller has no goal tolerances, so a blocked finger reports success. `grip_check.hpp`
reads a grip from `/joint_states` instead. A finger presses when it is at least
`grip_min_position_error_rad` short of its target and pushes at least `grip_min_effort_nm`.

- A joint the close does not move, the same in `open` and `closed` (the Dex3's thumb roll, the
  Inspire thumb's rotation), says nothing about a grip and is left out.
- After the close, the thumb must press with another finger, or the pick fails.
- After the lift, the result is only logged. A cradled object loads the fingers too little to tell held from dropped.

## Where a grasp comes from

`grasp_source` chooses:

- `fixed_top_down` (default) descends on the object's centre with the hand at `grasp_rpy`.
- `generated` asks the grasp service (`grasp_service`) and takes the best candidate that passes `min_grasp_score`, `max_approach_tilt_deg` and inverse kinematics. It stages `approach_standoff_m` back along its own approach axis. The grasps come at their image's time and reach the planning frame through `world_frame`, past the body's sway since.

There is no fallback between them. With `visualization:=true` every pick draws its candidates and
choice on `~/grasp_plan`.

## Configuration

`config/g1_manipulation_server.yaml` holds every server parameter the launch file does not set,
explained in comments. `config/g1_object_pose_source.yaml` holds the source's frames.
`manipulation.launch.py` takes the values that depend on the launch as arguments:

| Argument | Default | Meaning |
|---|---|---|
| `object_source` | `sim_ground_truth` | See above. |
| `object_timeout_ms` | 1000.0 | How old a pose may be. Bringup passes 8000 with perception. |
| `min_grip_height_m` | 0.080 | Lowest grip above the surface. Bringup passes 0.035 for the navigation world, whose ball sits where the thumb hangs past the desk edge. |
| `hand_model` | `G1_HAND_MODEL`, else `inspire` | The hands: the model the skills plan against, and `config/g1_manipulation_server_<hand>.yaml` laid over the Dex3's parameters: the Inspire hand's spans, grip thresholds and grasp depth. |
| `grasp_source` | `fixed_top_down` | See above. |
| `generated_grasp_arms` | `[right]` | The arms a `generated` source serves; GraspGenX describes the right Dex3 only, so the left still grasps from the object's box. |
| `max_grasp_width_m` | 0.090 | The widest object a hand closes round; a wider one is refused before the arm moves. |
| `scene_object_padding_m` | 0.02 | Added to each side of the object's planning-scene box (not its height): the measured box runs short and the arm lags its plan. |
| `grasp_offset` | empty: the hand's server YAML sets it | Sets `graspgen_to_grasp_frame_xyz_rpy`: generator gripper frame to grasp frame, xyz then rpy, measured for GraspGenX's Dex3 (see [the open-vocabulary guide](../../../docs/guides/open-vocabulary-grasping.md)). |
| `visualization` | false | Markers and `~/grasp_plan`. |

Tunables can be changed with `ros2 param set` between goals. A set during a goal is refused.
`velocity_scaling`, `grasp_rpy`, `grasp_source`, `grasp_service`, `publish_markers`,
`graspgen_to_grasp_frame_xyz_rpy`, `world_frame`, the `move_hand_*_shoulder` links and
`move_hand_point_side_steps_m` are read-only.

## Running

```bash
ros2 launch g1_bringup bringup.launch.py moveit:=true manipulation:=true pin_pelvis:=true \
  world:=manipulation odometry:=ground_truth activate_arm:=true activate_arm_delay_s:=40.0

ros2 action send_goal /g1_manipulation_server/pick g1_msgs/action/Pick \
  "{object_id: red_block, arm: right}" --feedback
```

`manipulation:=true` needs `moveit:=true` and turns `sensors:=true` on, since ground truth leaves the
simulator over the relay. `./scripts/demos/pick-and-place.sh in-place` runs this launch with the tree
that drives it. The [pick and place guide](../../../docs/guides/pick-and-place.md) covers the
missions.

## Tests

| Test | Simulator | Covers |
|---|---|---|
| `test_object_pose_source_node` | no | Source selection, the hardware refusal, frame verification, stamp passthrough, silence until activated. |
| `test_grasp_geometry` | no | Arm resolution, the grasp goal's position and mirrored orientation, and where a pointing hand goes. |
| `test_grasp_filter` | no | Approach tilt and the gripper offset for generated grasps. |
| `test_grip_check` | no | What counts as a finger pressing, and when the hand is holding. |
| `test_hand_contact` | no | The allowed-collision-matrix edit behind the hand's contact exemptions. |
| `test_generated_grasp_pick` | yes | A generated grasp: refused from under the table, refused for an unknown object, and picked when usable. |
| `test_pick_place` | yes | The acceptance gate: the block is lifted and held, placed back, and a grasp aimed above it is reported as a miss. |

```bash
./scripts/manage.sh test g1_manipulation
# The simulator suites need every g1_ package built, since bringup finds them by path:
./scripts/manage.sh test --sim g1_manipulation
```

## On hardware

The grip check, the grasp frame, the settle and re-aim loops and the object-size window carry over
unchanged. They are properties of the Dex3 and the arm, and `tau_est` arrives the same way.

The simulator-only parts live in the model: the finger contact parameters, the pinned scenes' solver
options, and the navigation world's grasp weld.
