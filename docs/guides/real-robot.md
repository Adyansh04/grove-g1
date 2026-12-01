# Running on the real G1

The same stack that runs in simulation drives the physical Unitree G1. The robot's Orin runs
control and the sensors in an image of their own; this machine runs navigation, MoveIt, canopy and
RViz in the development container and reaches the robot over Ethernet or WiFi. The demos below ran
on the robot in November 2026, over the cable; the WiFi link was measured with the robot's sensors
streaming.

- [What ran on the robot](#what-ran-on-the-robot)
- [How the stack splits](#how-the-stack-splits)
- [The robot image](#the-robot-image)
- [The link to the robot](#the-link-to-the-robot)
- [A session](#a-session)
- [Recording](#recording)
- [The Inspire hands](#the-inspire-hands)
- [Safety](#safety)
- [Troubleshooting](#troubleshooting)

## What ran on the robot

https://github.com/user-attachments/assets/ebe96eb2-2a23-461e-9b45-3257a3db3dda

*Mapping, then navigation and arm planning: slam_toolbox maps the lab on FAST-LIO odometry, Nav2
walks the G1 to goals on that map, and MoveIt moves both arms. A phone films the robot beside the
RViz views.*

https://github.com/user-attachments/assets/edcfee73-0cc6-4302-b754-59355ed0ff46

*canopy explores the lab on the real G1 by itself, at 6x: the robot walks from viewpoint to viewpoint
while canopy builds the rooms and SAM 3.1 finds objects in the head camera's frames, shown beside
RViz.*

- **Navigation and MoveIt** (12 Nov): `demo.sh mapping`, then `demo.sh navigate`, the first video.
- **Exploration with canopy** (14 Nov): `demo.sh explore` walked the G1 through the lab on its
  own, viewpoint after viewpoint, while canopy built rooms and SAM 3.1 found objects in the head
  camera's still frames, the second video.
- **The Inspire hands** (20 Nov): both RH56DFQ hands answered on the robot's wrist lines, were
  calibrated, and followed trajectories from their controllers through `g1_inspire_hand`, the same
  driver the simulator's hands use ([below](#the-inspire-hands)).

## How the stack splits

| Where | What runs | Started by |
|---|---|---|
| The G1's Orin (arm64, Jetson) | `control.launch.py hardware:=true`: the hardware component on `rt/lowcmd`, the AGILE balance policy and the freeze controllers. `robot_sensors.launch.py`: the head D435i, the Mid360 and FAST-LIO. The robot's Zenoh router. | `scripts/robot/robot.sh` |
| This machine, in the dev container | Nav2 and slam_toolbox, MoveIt, canopy with SAM 3.1, RViz, the exploration tree, the bags | `scripts/robot/demo.sh` |

Robot work runs on ROS domain 7, through a Zenoh router on each side: the Orin's container runs
one as its main process (port 7447), and `robot.sh operator` starts this machine's on loopback
port 7448 and links it to the Orin's. One copy of each robot topic crosses the link, and the
simulator's graph (domain 1) never meets the robot's. Only the hardware component speaks the
robot's own DDS, on the Orin's address on the robot's LAN.

## The robot image

`robot/Dockerfile` holds what the Orin runs: ros2_control, rmw_zenoh, the RealSense and Livox
drivers, PCL and the unitree_sdk2 dependencies. It holds no grove-g1 code: the robot-side packages
are copied onto the Orin and built there, inside the image. The Orin has no internet, so the image
is built here for arm64 under QEMU and shipped over the cable:

```bash
./scripts/robot/robot.sh image     # build robot/Dockerfile for arm64 here
./scripts/robot/robot.sh load      # ship it into the Orin's Docker
./scripts/robot/robot.sh sync      # copy the robot-side packages to ~/grove-g1 on the Orin
./scripts/robot/robot.sh build     # colcon build them there, in the image
./scripts/robot/robot.sh up        # the runtime container, privileged for USB, router as main process
```

`up` needs a real-time budget for containers on the Orin, set once: `"cpu-rt-runtime": 950000` in
its `/etc/docker/daemon.json`, then a Docker restart. A new image needs `down` and `up`.

## The link to the robot

Over the cable this machine reaches the Orin at `192.168.123.164`. Over WiFi it joins the Orin's
own hotspot and keeps its internet on a second WiFi adapter. Each `robot.sh` command and each demo
tells the link from the route to the Orin:

| | Ethernet | WiFi (5 GHz, 20 MHz) |
|---|---|---|
| Measured TCP throughput | 914 Mbit/s up, 904 down | 99 up, 113 down |
| Round trip | 0.25 ms | 2.3 ms |
| Head camera to this machine | raw, 185 Mbit/s | JPEG color and lossless PNG depth, 20 Mbit/s, decoded here |
| `check` tests | 1000 Mbit/s on the link | signal at -67 dBm or better |
| `guard` stops | the exploration and the bag below 1 Gbit/s | the exploration after three unanswered pings |

Over WiFi the camera's full 15 Hz arrives 11 to 27 ms later than on the Orin; the whole
exploration needs about 50 Mbit/s. Large files (images, bags) still go over the cable.

To set WiFi up once: on the Orin (`./scripts/robot/robot.sh ssh`) start the hotspot on its
built-in WiFi 6, choosing a password:

```bash
nmcli device wifi hotspot ifname wlan1 con-name G1-link ssid G1-link band a channel 149 password "<password>"
```

On this machine, join it with the card that stays on 5 GHz, so that it never takes the default
route (the internet stays on the other adapter):

```bash
nmcli connection add type wifi ifname wlo1 con-name G1-link ssid G1-link ipv4.never-default yes ipv6.method ignore wifi-sec.key-mgmt wpa-psk
nmcli --ask connection up G1-link
```

Then give the Orin's WiFi address to every command: `G1_ROBOT=unitree@10.42.0.1`. The Orin's
host key is checked against its LAN address on either link.

## A session

Start with the robot hanging in its stand, feet on the ground.

1. `./scripts/robot/robot.sh check`: the link, the Orin's clock, the dev container, the display
   for RViz, 40 GB of disk for bags, and the head camera on USB 2 or 3. Each demo runs it first.
2. Open a demo. It starts the robot's side (its container, control, the sensors, control's log)
   and the panes for this machine's side, which wait for what they need:

   ```bash
   ./scripts/robot/demo.sh mapping
   ./scripts/robot/demo.sh navigate map:=/root/data/maps/<name>.yaml
   G1_ROBOT=unitree@10.42.0.1 ./scripts/robot/demo.sh explore
   ```

3. Press Enter in the `stand` pane: the legs go from their freeze to the policy, blended in over
   4 s. Take the stand away once the robot stands by itself.
4. Run the demo:
   - `mapping`: walk the robot round with the teleop pane, then press Enter in `save map`
     (`data/maps/map_<date>_<time>`). The scan sees legs, so set the specks left by people who
     walked beside it to free (254) in the `.pgm` before navigating on it.
   - `navigate`: give the start with 2D Pose Estimate, send goals with 2D Goal Pose, and press
     Enter in `arm` to hand the arms to MoveIt.
   - `explore`: press Enter in `bag`, in `robot bag` over WiFi, then in `explore`.
5. End: Ctrl-C the exploration, put the robot back in its stand, stop this machine's panes and
   release the robot. `release` asks first, returns the arms and legs to their freezes and
   releases the motors:

   ```bash
   ./scripts/robot/demo.sh stop
   ./scripts/robot/robot.sh release
   ```

`robot.sh` also switches pieces by hand: `stand`, `arm acquire|release`, `start|stop|log
control|sensors`, and `operator <command>` for any ROS command on the robot's domain.

## Recording

`demo.sh explore` records two bags, each started with Enter:

- `bag`, on this machine (`data/bags/`): canopy's rooms and objects, the map, Nav2, the LiDAR and
  the camera (raw over the cable, compressed over WiFi).
- `robot bag`, on the Orin over WiFi (`~/grove-g1/bags/`, about 1 GB a minute): the raw color and
  aligned depth, the LiDAR and FAST-LIO, for videos at full quality. `robot.sh bag [name]` records
  one at any time; copy it off over the cable afterwards.

## The Inspire hands

Each RH56DFQ hand speaks RS485 (Inspire's EB 90 frames, 115200 baud, slave 1) on its wrist line,
which ends on the Orin's built-in four-port FTDI adapter: the left hand on `/dev/ttyUSB1`, the
right on `/dev/ttyUSB2`. The hands need their 24 V supply connected; a green light shows they have
it. `g1_inspire_hand` drives them as a `ros2_control` system, one per hand, with six actuated
joints each ([its README](../../workspace/src/g1_inspire_hand/README.md)).

On the robot, `g1_inspire_hand` controlled both hands through `ros2_control`:

- both hands answered every read on their wrist lines, with no error flags;
- the hand's own force-sensor calibration zeroed readings of up to 2.5 kg at rest, which would
  otherwise stop a finger from closing (it moves the whole hand through its range, fast);
- each finger followed its trajectory controller, the driver clamped commands beyond the joint's
  range, and RViz showed the model's fingers where the real ones were.

Start control with the hands: `./scripts/robot/robot.sh start control hands:=true`.

## Safety

- Only the hardware component writes `rt/lowcmd`. Every joint belongs to one controller at a
  time, and a joint no controller holds is unpowered.
- The policy takes the legs only through `stand`, blended in from the held pose. Stopping control
  ramps the stiffness to zero over 0.5 s, so release only with the robot in its stand.
- The policy's controller stops the walk 0.5 s after the last `/cmd_vel`. To halt the robot, cut
  the link: pull the cable, or over WiFi run `nmcli connection down G1-link`. It stays standing.
- The arms move only after `arm acquire`; a stop never opens a hand.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| Panes wait on the robot's topics after an Orin reboot or a link drop | The operator's router kept a stale route: `./scripts/robot/robot.sh router`. |
| `check` fails the camera, or the camera's topics stop; the Orin's kernel logs `error -71` | The head camera's USB cable is loose; at 12M it streams nothing. Reseat it until it enumerates at 480M or more; the driver picks it up again. |
| The cable runs at 100 Mbit/s | A strained cable renegotiates down and the camera fills it. Reseat or swap it. |
| The legs hang limp after `stand`, with no error logged | The motors have no power: check the battery and the e-stop. Waist yaw, which control turns to 0 as it starts, shows whether the motors obey. |
| MoveIt does not plan | Its model includes the hands and needs every joint's state: run control with the hands, powered (`start control hands:=true`). |
