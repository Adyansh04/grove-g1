![Grove-G1](docs/media/banner.svg)

# Grove-G1

[![CI](https://github.com/Adyansh04/grove-g1/actions/workflows/ci.yml/badge.svg)](https://github.com/Adyansh04/grove-g1/actions/workflows/ci.yml)
[![License: BSD-3-Clause](https://img.shields.io/badge/license-BSD--3--Clause-blue.svg)](LICENSE)

An autonomy stack for the [Unitree G1](https://www.unitree.com/g1) humanoid, built on ROS 2 Lyrical
and developed in simulation first. The simulator, `unitree_mujoco`, speaks the same DDS channels as
the robot, so the hardware interface, navigation and control code run unchanged on the real G1:
moving over is a change of DDS domain and network interface.

Two companion projects, checked out here as submodules, complete it:
[canopy](https://github.com/Adyansh04/canopy), the world model, and
[NervROS](https://github.com/Adyansh04/nervros), an agent you talk to.

The earlier Humble line, where Unitree's own leg controller walks the robot and this stack only
adds the arms, lives on the
[`humble-unitree`](https://github.com/Adyansh04/grove-g1/tree/humble-unitree) branch.

[See it work](#see-it-work) · [What is inside](#what-is-inside) · [Architecture](#architecture) ·
[Quick start](#quick-start) · [Guides](#guides) · [Packages](#packages) ·
[Development](#development) · [Tests](#tests)

## See it work

### On the real G1

https://github.com/user-attachments/assets/ebe96eb2-2a23-461e-9b45-3257a3db3dda

*slam_toolbox maps the lab on FAST-LIO odometry, Nav2 walks the real G1 to goals on that map, and
MoveIt moves both arms. A phone films the robot beside the RViz views.*

https://github.com/user-attachments/assets/edcfee73-0cc6-4302-b754-59355ed0ff46

*canopy explores the lab on the real G1 by itself, at 6x: the robot walks from viewpoint to viewpoint
while canopy builds the rooms and SAM 3.1 finds objects in the head camera's frames, shown beside
RViz.*

[The real-robot guide](docs/guides/real-robot.md) has the steps, from the robot image to a session.

The clips below are from the simulator.

### Ask for something

NervROS turns a sentence into a plan you approve. SAM 3.1 finds the thing by its words, GraspGenX
proposes the grasps, MoveIt moves the arm, and each step is checked before the next begins.

https://github.com/user-attachments/assets/fe4872c0-13f7-4e54-b7cd-ce4491fd95c1

*"Pick up the orange toy robot from the office desk with your right hand and put it on the dining
table."*

### Have it follow you

https://github.com/user-attachments/assets/da516a05-9c61-43f1-afcf-b785c3a6b6ee

*"Follow me", past a storage room it was told to stay out of. Walks are sped up.*

### Let it explore

https://github.com/user-attachments/assets/ea1e355c-df28-4d11-b519-77a570908792

*A home it has never seen: canopy cuts the rooms from the growing map, names them, and boxes the
objects both cameras find.*

### See what was moved

https://github.com/user-attachments/assets/007d0ea6-ef87-49ac-98a2-713f37eed6a5

*A patrol finds the dining table at a new place and takes what stood on it to have gone along, until
the cameras have checked.*

### Without the agent

| Navigation with Nav2 | Arm planning with MoveIt | Pick and place |
|---|---|---|
| ![Nav2 demo](docs/media/grove_nav2_demo.gif) | ![MoveIt demo](docs/media/grove_moveit_demo.gif) | ![Pick and place demo](docs/media/grove_pick_place_demo.gif) |

More clips are in [canopy's README](https://github.com/Adyansh04/canopy#see-it-work) and
[NervROS's guide](https://github.com/Adyansh04/nervros/blob/main/docs/guide.md), which shows most
uses in a clip each.

## What is inside

| Part | What it does |
|---|---|
| Walking | A learned locomotion policy walks and balances the robot. It runs at 50 Hz as a `ros2_control` controller and drives the legs and waist over `rt/lowcmd`. The arms belong to a controller of their own, so MoveIt moves them while the policy keeps the robot up. |
| Navigation | SLAM Toolbox maps a building, AMCL localizes on the saved map, and Nav2 walks to a goal, around keep-out zones or along marked lanes. Odometry comes from FAST-LIO2 on the Mid360 LiDAR. |
| Manipulation | MoveIt plans for either arm or both against a live octomap from the LiDAR. Each hand is a planning group with named postures: the Inspire RH56DFQ by default, or the Dex3-1. Pick and place are actions, and a BehaviorTree.CPP tree strings them together with navigation. |
| Perception | SAM 3.1 segments objects named in plain text, and the aligned depth image places them in 3D. GraspGenX proposes grasps for things nobody modelled. Both run in C++ on TensorRT. |
| World model | [canopy](https://github.com/Adyansh04/canopy) keeps the rooms, the objects in them and what the cameras have seen on the SLAM map, so missions name their targets ("the dustbin in the office") instead of carrying coordinates. It tells what was moved, taken away or put down since a patrol. |
| Agent | [NervROS](https://github.com/Adyansh04/nervros) looks through the cameras, asks canopy where things are, and turns what you ask into missions you approve. It asks where only you know, keeps the rules you give it, and remembers what was done and seen. |
| Missions | `nervros_executor` checks NervROS's missions and runs them with the same skills as the hand-written trees. It pauses and resumes them, checks each step as it ends, and lets a step use what an earlier one found. |
| Learned grasping | A vision-language-action policy (GR00T N1.7) proposes arm motion, and each action chunk is checked against the planning scene before it runs. The pipeline works end to end, but the pretrained policy does not grasp yet: that needs demonstrations recorded on this robot. |

## Architecture

![Grove-G1 architecture](docs/media/architecture.svg)

You talk to NervROS on the host. It plans with the robot's skills and hands each mission to
`nervros_executor`, which ticks the same leaves as the demos' trees. On the robot, the simulator
becomes the physical G1 and the LiDAR front end becomes `livox_ros_driver2`. Everything above the
DDS rail stays the same. Two rules shape the design, and both hold in simulation too:

- Only the hardware component writes `rt/lowcmd`. Each joint belongs to exactly one controller,
  and a joint no controller claims is unpowered, so owning a joint is what makes it hold.
- Commanding `rt/lowcmd` means owning balance. There is no onboard controller underneath to catch
  a mistake.

## Packages

| Package | What it does |
|---|---|
| [`g1_bringup`](workspace/src/g1_bringup) | The entry point: launch files, scenes and config that compose everything below. |
| [`g1_description`](workspace/src/g1_description) | The G1 URDF and its `ros2_control` xacro wrapper. |
| [`g1_hardware_interface`](workspace/src/g1_hardware_interface) | `ros2_control` plugin that owns all 29 body motors over `rt/lowcmd`. |
| [`g1_hand_interface`](workspace/src/g1_hand_interface) | `ros2_control` plugin for one Dex3-1 hand, on the hand's own SDK channels. |
| [`g1_inspire_hand`](workspace/src/g1_inspire_hand) | `ros2_control` plugin for one Inspire RH56DFQ hand, over RS485 on the robot or the simulator's pseudo-terminal. |
| [`g1_controllers`](workspace/src/g1_controllers) | The locomotion policy, its chained safety controller and the freeze controllers. |
| [`g1_state_estimation`](workspace/src/g1_state_estimation) | Odometry (`odom` to `base_footprint`) and the TF chain Nav2 needs. |
| [`g1_sensor_relay`](workspace/src/g1_sensor_relay) | The LiDAR, cameras, IMU and object poses sampled inside the simulator. |
| [`g1_navigation`](workspace/src/g1_navigation) | SLAM Toolbox mapping, AMCL localization and Nav2, with the keepout filter NervROS's zones feed (`keepout:=true`). |
| [`g1_locomotion`](workspace/src/g1_locomotion) | Walks the base into arm's reach of a measured object, and back out. |
| [`g1_moveit_config`](workspace/src/g1_moveit_config) | MoveIt: arm and hand planning groups, kinematics, the octomap. |
| [`g1_manipulation`](workspace/src/g1_manipulation) | Pick and place as actions, and the object poses behind them. |
| [`g1_perception`](workspace/src/g1_perception) | Objects named in text, measured from the camera, plus grasp generation and instruction grounding. |
| [`g1_vla`](workspace/src/g1_vla) | Learned grasping: a policy's action chunks, checked against the planning scene before they run. |
| [`g1_orchestration`](workspace/src/g1_orchestration) | The behaviour trees that turn navigation and manipulation into missions, and `nervros_executor`, which checks and runs NervROS's, pauses and resumes them, and hands one step's result to the next. |
| [`g1_msgs`](workspace/src/g1_msgs) | The stack's own actions, services and messages. |
| [`sam3_inference`](workspace/src/sam3_inference/sam3_inference), [`graspgenx_inference`](workspace/src/graspgenx_inference/graspgenx_inference) | SAM 3.1's masks and GraspGenX's grasps as ROS 2 services, in C++ on TensorRT ([`tensorrt_engine`](workspace/src/tensorrt_engine)). Neither depends on the G1. |

### canopy and NervROS

Two parts are their own repositories, checked out as submodules. Neither knows about the G1: the
G1's side of each lives here.

| Project | What it is | In this repository |
|---|---|---|
| [canopy](https://github.com/Adyansh04/canopy) | The world model: it explores a building until its cameras have seen every room, keeps the rooms, objects and camera coverage on the SLAM map, and has a map editor. | `workspace/src/canopy`; the G1's topics and values in `g1_bringup/launch/world_model.launch.py` |
| [NervROS](https://github.com/Adyansh04/nervros) | A Rust agent you talk to, in a desktop app or a terminal: it looks through the cameras, asks canopy where things are, and turns requests into missions you approve. It runs on the host. | `workspace/src/nervros`; the G1's profile in `g1_bringup/config/nervros/`, its executor in `g1_orchestration` |

## Quick start

You need Docker Engine with Compose v2, the NVIDIA driver and the NVIDIA Container Toolkit on the
host. The GUI demos need an X11 desktop session; `manage.sh start` lets the container use it. The
NervROS demo also builds NervROS on the host, which needs ROS 2 Lyrical and Rust there:
[NervROS's README](workspace/src/nervros/README.md#quick-start) lists what to install.

```bash
git clone --recurse-submodules https://github.com/Adyansh04/grove-g1.git
cd grove-g1
cp .env.example .env
./scripts/manage.sh start
./scripts/manage.sh build
```

- The first `start` pulls the dev image CI publishes, `ghcr.io/adyansh04/grove-g1-dev` (about
  10 GB), tagged by what it is built from (`./scripts/dev-image-tag.sh`). It builds the image
  from the Dockerfile instead only when the Dockerfile was changed and CI has not built it yet.
- The apartment that the world-model and NervROS demos use needs its meshes once, about 0.4 GB:
  run `./scripts/setup-world-assets.sh` on the host.
- In an existing clone, `git submodule update --init` fetches the submodules, and
  `git config submodule.recurse true` makes `git pull` keep them in step.
- Third-party code the stack changes lives in forks, on their `grove` branches:
  `livox_ros_driver2` and `fast_lio_humanoid` in `workspace/src`, and the simulator,
  `unitree_mujoco`, in `workspace/vendor`.

Then pick a demo from the guides below, and run its launcher, such as
`./scripts/demos/pick-and-place.sh in-place`.

## Guides

Each guide explains what runs and why, and each launcher opens its commands at once.

| Guide | What it covers | Launcher |
|---|---|---|
| [Navigation and arm planning](docs/guides/navigation-and-moveit.md) | Mapping, localization, Nav2 goals, and MoveIt planning against the LiDAR octomap. | `navigation-and-moveit.sh` |
| [Pick and place](docs/guides/pick-and-place.md) | The manipulation skills and the behaviour trees that sequence them with navigation. | `pick-and-place.sh` |
| [Learned grasping](docs/guides/learned-grasping.md) | A vision-language-action policy behind the planning-scene gate. Runs; does not grasp yet. | `learned-grasping.sh` |
| [Open-vocabulary perception](docs/guides/open-vocabulary-grasping.md) | Objects named in text and measured in 3D, generated grasps, and instructions turned into phrases. | `open-vocabulary-grasping.sh` |
| [Exploring and asking what is where](docs/guides/world-model.md) | canopy exploring an apartment, a home, a warehouse or another of nine buildings: its rooms, its objects, finding one thing, and what has changed. | `world-model.sh` |
| [Talking to the robot with NervROS](docs/guides/nervros.md) | An agent you chat with: it looks, finds things, fixes the world model, runs missions you approve (pick and place included), keeps the robot out of zones you name, and watches the robot for you. | `nervros.sh` |
| [Running on the real G1](docs/guides/real-robot.md) | The robot image on the Orin, the link over the cable or WiFi, a session from stand to release, the Inspire hands, recording and safety. | `robot/demo.sh` |
| [Checking the map by hand](workspace/src/canopy/editor/doc/guide.md) | canopy's map editor: what to check in a saved world and how to fix it. | `world-model.sh editor` |

The launchers live in `scripts/demos/`, the real G1's in `scripts/robot/`. Run one without arguments
to list its variants. A launcher:

- tears down any stack left running,
- opens each command in a pane of one tilix window (or a window each in another terminal),
- makes commands that need the stack wait for it,
- checks, before it opens RViz or the simulator's viewer, that the container can reach your
  display, and prints the `xhost` fix if it cannot.

`stop` ends the demo. `ros2 launch g1_bringup bringup.launch.py --show-args` lists bringup's own
arguments with their descriptions. The launch files it includes declare more, such as `keepout`
(`ros2 launch g1_navigation nav2.launch.py --show-args`) and `map` (`localization.launch.py`).

## Development

Development happens in the dev container: Docker Compose runs it, and
`.devcontainer/devcontainer.json` adds VS Code on top (`Dev Containers: Reopen in Container`).

```bash
./scripts/manage.sh start | stop | restart | recreate | logs
./scripts/manage.sh exec [command]          # a shell in /root/workspace, sourced; or one command
./scripts/manage.sh build [package...]      # colcon with the dev flags, capped to spare memory
./scripts/manage.sh test [--sim] [package...]
./scripts/manage.sh format | lint           # clang-format and ruff over our sources
```

| Setting | Value |
|---|---|
| ROS distro | Lyrical, pinned in `.env`. The [`jazzy`](https://github.com/Adyansh04/grove-g1/tree/jazzy) branch keeps the stack on ROS 2 Jazzy. |
| Middleware | `rmw_zenoh_cpp`, image-wide; the container's main process is its Zenoh router. The Unitree SDK carries its own CycloneDDS, pinned to loopback, and ROS must not load a second one. |
| `ROS_DOMAIN_ID` | 1 |
| C++ | C++20 on GCC 15.2 |
| Paths | `/root/workspace` (this repo's `workspace/`), `/root/data` (shared data) |

The container runs privileged, on the host network, with `/dev` mounted: DDS discovery between the
simulator and the ROS graph runs over loopback, and device access has to work. Project
dependencies go in `.devcontainer/Dockerfile`, followed by `./scripts/manage.sh recreate`.

The real G1 is driven from its own Orin, not from this container. The Orin runs the control loop
and the sensor drivers in `robot/Dockerfile`'s image, which `scripts/robot/robot.sh` builds here,
loads onto the Orin over the robot's Ethernet and runs there; the
[real-robot guide](docs/guides/real-robot.md) has the steps. Robot work runs on ROS domain 7
through Zenoh routers of its own (`robot.sh operator` opens it here), apart from the simulator's
domain 1 and router. Only the hardware component reaches the robot's own DDS domain, pinned to the
address given as `robot_address`. `sim.launch.py` refuses to start unless `CYCLONEDDS_URI` pins
loopback, so the simulator cannot come up pointed at a robot.

## Tests

```bash
./scripts/manage.sh test
./scripts/manage.sh test --sim [package...]
```

The first runs what CI runs: every test of our packages and canopy's that needs no simulator, lint
included. `--sim` runs only the suites that start a simulator, one package at a time, after
`./scripts/clean-stack.sh` has cleared any stack left running. Several stacks on one DDS graph are
the usual cause of failures that pass on a clean rerun. Each package README says which of its tests
need the simulator.

CI builds the workspace and runs the non-simulator tests on every pull request and every push to
`main`, in the image from `.github/ci.Dockerfile`. The simulator suites stay local: on a shared
runner they measure the runner rather than the stack, so run them before merging anything they
cover. CI also builds the dev image whenever its inputs change and publishes it on GHCR, which
`manage.sh start` pulls.

## Repository layout

```
.devcontainer/     the dev image
docs/              one guide per demo, and the README's media
scripts/           the container, stack teardown, host model servers and demo launchers
servers/           grove-g1's host-side model servers
workspace/src/     ROS 2 packages, and the canopy, NervROS, Livox and FAST-LIO submodules
workspace/vendor/  the simulator, our unitree_mujoco fork
```

[scripts/README.md](scripts/README.md) lists what each script does.
