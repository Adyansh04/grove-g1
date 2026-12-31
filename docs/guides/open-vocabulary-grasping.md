# Open-vocabulary perception

Name an object in plain text and get its 3D pose, with no dataset and no training. It works in two
halves:

1. SAM 3.1, in TensorRT beside the stack, turns an RGB frame plus a list of noun phrases into one
   mask per object.
2. `g1_perception`, in the container, lifts those masks into the object poses the manipulation
   skills consume.

A vision-language model can turn an instruction into phrases, and GraspGenX proposes grasps.

`./scripts/demos/open-vocabulary-grasping.sh <mock|vision|gsam2|graspgen|grounding>` tears down any
stack left running, then opens a section's commands at once, in split panes of tilix (a window each
in another terminal). `stop` ends it, and `--print` lists the commands instead. Arguments after the
section, such as `rviz:=false`, go to the bringup launch.

Host commands run from the repository root. `ros2` commands run in a container shell, opened with
`./scripts/manage.sh exec`, as in the other guides.

## Running it in the stack

The stand-in detector cuts masks out of simulator ground truth, so everything below the mask runs
without a GPU or a server:

```bash
ros2 launch g1_bringup bringup.launch.py world:=tabletop pin_pelvis:=true \
  odometry:=ground_truth moveit:=true manipulation:=true perception:=true detector:=mock
```

With the real model, once it is exported ([below](#the-detector)):

```bash
ros2 launch g1_bringup bringup.launch.py world:=tabletop pin_pelvis:=true \
  odometry:=ground_truth moveit:=true manipulation:=true perception:=true detector:=vision \
  phrases:="red block,white cylinder"
```

Name things as they look: SAM 3.1 reads the words. The tabletop's `white_cup` is a plain white
cylinder, so "white cup" finds nothing, where Grounded SAM 2 would take it anyway; the same goes
for colours ("red mug" is never a yellow one).

`perception:=true` makes the object-pose source take measured poses instead of the simulator's. It
also raises how old a pose the skills accept from 1 s to 8 s, because a detector looks once a second
at most and the slowest answer in seconds. Each phrase costs time, so ask only for what the task
needs; the mission trees narrow the list themselves.

Objects arrive on `/objects` as `<phrase>_<index>`, such as `red_block_0`. The bare phrase,
`red_block`, is an alias for the first object seen alone under that phrase, held until its track
retires. It is withheld from any frame where that object is unseen or another object with the same
phrase is in view, so it never jumps between objects.

## Watching it in RViz

`rviz:=true` opens MoveIt's window with these displays, and starts what feeds them:

| Display | Topic | Shows |
|---|---|---|
| Perception image | `/g1_perception_visualizer/annotated_image` | The frame each detection was cut from: masks tinted per object, fitted boxes, `id score` labels. An instance the geometry rejected reads `unmeasured` and has no box. |
| Object poses | `/object_markers` | What the skills act on: a box and a label per object. |
| Ground truth | `/g1_perception_visualizer/ground_truth` | The simulator's own boxes, each labelled with how far the perceived object is from it. |
| Grasp plan | `/g1_manipulation_server/grasp_plan` | During a pick, every candidate weighed and the grasp taken. |

The switch behind all four is `visualization`, which follows `rviz`. `visualization:=false` keeps
them off with RViz open, and then none of their nodes or publishers exist.

## The detector

SAM 3.1 runs in C++ with TensorRT in the stack: `detector:=vision` starts sam3_inference's node
beside canopy's detector, which asks it through its `segment_objects` service. It needs SAM 3.1's
image detector exported once as ONNX graphs into `data/models/sam3`
([sam3_inference's README](../../workspace/src/sam3_inference/sam3_inference/README.md); the
checkpoint is gated, so first request access at https://huggingface.co/facebook/sam3.1). On its
first start on a GPU it builds TensorRT engines from them, in about two minutes, and loads them in
about a second after that.

The engines take about 2.2 GB of VRAM on top of the simulator's. On an RTX 5080 a request takes
about 42 ms with one phrase, 55 ms with six and 132 ms with 34. Checked against Meta's PyTorch SAM
3.1 on the same frames of the grasping table, every instance matched at a mean mask IoU of 0.999 and
scores within 0.015 of each other. Run it on frames from a new scene before trusting the detector
there.

## The protocol of the host servers

The vision server and canopy's semantic server, either of which can
[stand in for SAM 3.1](#swapping-the-model), speak msgpack, with `msgpack_numpy` for the arrays,
over a ZeroMQ REQ/REP socket, the same shape the GR00T policy server uses. A request is
`{"endpoint": <name>, "data": {...}}`.

| Endpoint | Data | Reply |
|---|---|---|
| `ping` | nothing | `status`, `backend`, `device` |
| `segment` | `image` uint8 (H, W, 3), `phrases`, optional `box_threshold` and `text_threshold` | `model`, `elapsed_ms`, `instances` |
| `ground` (vision server only) | `image`, `instruction`; needs `--vlm` | `phrases`, `target`, `points`, `model`, `elapsed_ms` |

Both servers answer `segment` in this shape, so either can stand behind the detector.

Each instance carries `label` (the phrase it was asked for, not the model's own wording), `score`,
`roi` as `[x, y, width, height]`, and `mask`, a uint8 crop of that rectangle holding 0 or 255.

Any failure comes back as `{"error": "..."}`. A missing reply would strand the client's REQ
socket, so the server answers even when it cannot do the work.

## Swapping the model

Every host server answers `segment` with the same instance masks, and `detector:=server` asks the
one on 5561 instead of SAM 3.1's service, so nothing else in the ROS workspace changes with the
model. Grounding DINO with SAM 2.1 runs in grove-g1's vision server (`./scripts/setup-vision.sh`,
then `./scripts/serve.sh vision`, on 5560); the `gsam2` variant runs it on 5561.
`./scripts/serve.sh canopy --detector yoloe` serves YOLOE-26 there instead.

How they compare on 88 close-ups of the apartment's small objects, rendered from the G1's cameras,
and live in the tabletop world:

| | SAM 3.1 | Grounding DINO + SAM 2.1 | YOLOE-26 |
|---|---|---|---|
| Found by name: precision, recall (threshold) | 1.00, 0.83 (0.4) | 0.93, 0.88 (0.4) | 1.00, 0.66 (0.3) |
| Mask IoU | 0.98 | 0.97 | 0.88 |
| "red mug" asked of a yellow one | refused, every time | matched, every time | matched 3 % |
| Time a request, GPU memory | 42 ms with one phrase, 132 ms with 34, 2.2 GB | 0.74 s, 3.2 GB | 23 ms, 1 GB |
| Live: detections a second (at most 1, `detect_rate_hz`), pose error | 1.0, 2 mm | 0.4, 2.2 mm | |

SAM 3.1 is the default for its masks, for reading a description and for its speed; Grounded SAM 2 is
as good on a bare name. YOLOE wants `box_threshold` 0.3 and misses a third of the
objects close up, but it is fast enough to run on every frame.

## Grasps

https://github.com/user-attachments/assets/fe4872c0-13f7-4e54-b7cd-ce4491fd95c1

*The toy robot, picked by its description with a generated grasp and put down on another table.*

[GraspGenX](https://github.com/NVlabs/GraspGenX) turns the points of one object into
six-degree-of-freedom grasps for the robot's hand, with no CAD model of anything. Its model
conditions on a gripper's sweep volume, the space the fingers fill open and half closed, so it
works for a hand it never trained on. It is given the hand's own, from GraspGenX's `inspire_hand`
description or, with `hand_model:=dex3`, its `unitree_g1` one (`g1_perception`'s
`config/graspgenx_<hand>.yaml`).

It runs in TensorRT beside the stack, as SAM 3.1 does: 250 scored grasps take about 6 ms on an RTX
5080 and 0.7 GB of its memory. Its model is exported once, on the host:
[graspgenx_inference](../../workspace/src/graspgenx_inference/graspgenx_inference/README.md#model)
lists the commands. Then ask for candidates:

```bash
ros2 launch g1_bringup bringup.launch.py world:=tabletop pin_pelvis:=true \
  odometry:=ground_truth moveit:=true manipulation:=true perception:=true \
  detector:=mock grasp_engine:=graspgen
```

```bash
ros2 service call /g1_grasp_engine/generate_grasps g1_msgs/srv/GenerateGrasps \
  "{object_id: red_block_0, hand: right}"
```

That call only returns candidates; the arm side filters and executes them. Add
`grasp_source:=generated activate_arm:=true activate_arm_delay_s:=40.0 rviz:=true` to the launch
and, once it prints `activation complete`, send a pick:

```bash
ros2 action send_goal /g1_manipulation_server/pick g1_msgs/action/Pick \
  "{object_id: red_block, arm: right}" --feedback
```

`grasp_plan` then draws each candidate as an arrow along its approach: green for the one taken, red
for too tilted, orange for out of reach.

`grasp_engine:=mock` answers the same service from `/objects` alone, with three sensible grasps for
the Dex3 (`hand_model:=dex3`) and one reaching up through the table, so the filtering can be tested
without a GPU.

### The one calibration

GraspGenX returns poses of its own gripper frame, where +z is the approach and the fingers close
along x. That frame is not a link of this robot, so `grasp_offset` maps it onto
`right_hand_grasp_frame`. The Inspire hand's comes from the two descriptions' URDFs
(`g1_manipulation`'s `config/g1_manipulation_server_inspire.yaml`). The Dex3's,
`[0, 0, 0.07, π/2, 0, π]`, puts the generator's fingertip point, 7 cm along its approach, on the
grasp frame, with the palm's axes from GraspGenX's own Dex3 description: the tabletop block is
picked with three fingers pressing. GraspGenX describes an
older Dex3 than this robot's (its palm origin and finger spacing differ), so the fingertip point
is the part to match rather than the palm. To check it again, run a pick against a known object:
`grasp_plan` draws the candidates in the generator's frame and the goal's axes after the offset.

The left Inspire hand is the right one's mirror image, so it takes the right hand's grasps found
in the mirrored scene. With the Dex3, left-hand requests are refused rather than mirrored: a
mirrored sweep volume is a different gripper.

## Instructions

A detector takes a noun phrase. Turning "pick up the mug to the left of the bowl" into one is a
different job, and a vision-language model does it, in the vision server. Beside SAM 3.1 it needs
no segmentation model of its own, and in bfloat16 it takes about 4.5 GB, where float32's 8.5 GB
and SAM 3.1's 2.2 GB leave the simulator little of a 12 GB GPU:

```bash
./scripts/serve.sh vision --backend none --vlm Qwen/Qwen3-VL-2B-Instruct --dtype bfloat16
```

The model loads on the first grounding request rather than at startup. Then run the grounder
beside the detector:

```bash
ros2 launch g1_bringup bringup.launch.py world:=tabletop pin_pelvis:=true \
  odometry:=ground_truth moveit:=true manipulation:=true perception:=true \
  detector:=vision grounding:=true
```

```bash
ros2 service call /ground_instruction g1_msgs/srv/GroundInstruction \
  "{instruction: 'pick up the red block next to the white cylinder'}"
```

The answer holds the phrases, the one the instruction is about, and image points where the model
could give them. The grounder writes the phrases onto the detector, so look for the target on
`/objects` a second or two later, after one detection pass.
