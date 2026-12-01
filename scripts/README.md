# scripts

Host-side scripts, run from the repository root. `demos/` runs in simulation; `robot/` drives the
real G1 ([docs/guides/real-robot.md](../docs/guides/real-robot.md)).

## Simulation and development

| Script | What it does |
|---|---|
| `manage.sh` | Runs the dev container and the everyday commands inside it: `start`, `stop`, `restart`, `recreate`, `logs`, `exec`, `build`, `test [--sim]`, `format`, `lint`. |
| `clean-stack.sh` | Tears down whatever stack is running, host or container, and exits non-zero unless the ROS graph is empty. Run it between launches. |
| `demos/*.sh` | One launcher per guide in [`docs/guides/`](../docs/guides). Opens a demo's commands in split panes. `stop` ends it. |
| `serve.sh` | Starts a model server on the host: `groot` (5555), `graspgen` (5556), `vision` (5560) or `canopy` (5561). |
| `setup-groot.sh`, `setup-vision.sh`, `setup-graspgen.sh` | Installs the matching model server on the host. All three are optional: every simulator test runs on the mock engine, detector or grasp source instead. |
| `setup-world-assets.sh` | Fetches the apartment world's meshes and textures into `workspace/assets/`. Only `world:=apartment` needs them. |
| `lib/panes.sh` | Shared by the demo launchers: argument parsing, the pane layout, and waiting for the stack. |

## The real G1

| Script | What it does |
|---|---|
| `robot/robot.sh` | The robot's side, on the G1's Orin, which needs no internet: `image` builds `robot/Dockerfile` for arm64 here and `load` ships it, `sync` and `build` ship and build the robot-side packages, `up`/`down` manage the container, whose main process is the robot's Zenoh router, `start`/`stop`/`log` run `control` (takes the motors) or `sensors` detached there, `stand`, `arm acquire|release` and `release` switch the robot's controllers and end a session, `bag` records on the Orin, and `operator` opens this machine's ROS on the robot's domain (7) through a router of its own linked to the Orin's. `check` is the preflight, `guard` watches the link, `link` says whether it is the cable or WiFi, and `router` restarts the operator's router. |
| `robot/demo.sh` | The real G1's demos in split panes: `mapping`, `navigate` (Nav2 and MoveIt) and `explore` (canopy with SAM 3.1). `stop` ends the panes here. |
