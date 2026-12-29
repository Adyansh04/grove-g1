# graspgenx_inference

[GraspGenX](https://github.com/NVlabs/GraspGenX)'s grasps in C++ with TensorRT, served as a ROS 2
service: the points of one object in, scored six-degree-of-freedom gripper poses out. The model
needs no CAD model of the object, and knows the gripper only by the box its fingers sweep, so any
gripper can be configured. It depends on no grove-g1 or canopy package: this folder can move to a
repository of its own with `graspgenx_inference_msgs` and `tensorrt_engine` beside it.

## Node

`graspgenx` (component `graspgenx_inference::GraspGenXNode`, executable `graspgenx_node`) answers
`propose_grasps` (`graspgenx_inference_msgs/srv/ProposeGrasps`). A request carries the object's
points alone, in a frame with z up. The model samples 200 grasps around them by diffusion, adds 50
from above on the object's bounding box, and scores them all. The answer holds the poses of the
gripper's base in the frame of the points (x: the direction the fingers close along, z: the
approach), best first.

On an RTX 5080 a request takes about 6 ms, 4 of them on the GPU, and the model 0.7 GB of its memory.
On 79 clouds of tabletop objects the grasps scoring over 0.5 are as many as those of GraspGenX's
Python server (127 and 129 an object), and as like them as two runs of that server are to each
other; it takes 124 ms and 3.8 GB.

## Parameters

In `config/graspgenx.yaml`. The ones worth knowing:

| Parameter | Meaning |
|---|---|
| `gripper.*` | The gripper's measures, a Robotiq 2F-85's by default. A robot's own go in a file laid over this one: the launch argument `gripper`. |
| `diffusion_grasps`, `top_down_grasps` | How many grasps are sampled and proposed. Another number builds two engines again, in a few seconds. |
| `model_dir` | The exported model. Engines are built from it into its `engines/` on the first start on a GPU (about a minute). |
| `idle_unload_s` | Frees the model after this long without a request; 0 keeps it loaded. |

GraspGenX's [gripper descriptions](https://huggingface.co/datasets/adithyamurali/gripper_descriptions)
list the measures of known grippers, in each one's `config.json`: `sweep_volume` (`extents`, `offset`,
`extents2`, `offset2`) and `fingertip`. For another gripper, measure the box between its fingers when
open and half open, and the distance from its base to the fingertips.

## Model

The model is exported once, on the host, from GraspGenX's released checkpoints and with its own
tools, in a virtualenv of its own. No GPU is needed:

```bash
git clone https://github.com/NVlabs/GraspGenX.git ~/ref/GraspGenX
git -C ~/ref/GraspGenX checkout 16349a5c5d5cea1da6c3b0541d60c8312f0b0db6
uv venv --python 3.12 ~/.local/share/graspgenx-export
VIRTUAL_ENV=~/.local/share/graspgenx-export uv pip install \
    --extra-index-url https://download.pytorch.org/whl/cpu torch==2.9.1+cpu \
    addict diffusers omegaconf onnx onnxscript scipy trimesh
~/.local/share/graspgenx-export/bin/python \
    workspace/src/graspgenx_inference/graspgenx_inference/scripts/export_graspgenx.py \
    --graspgenx ~/ref/GraspGenX --out data/models/graspgenx
```

The first run fetches the checkpoints into the checkout (3 GB, with git-lfs). The checkout and the
virtualenv can be deleted afterwards.

## Build requirements

CUDA 13 and TensorRT 11, and NVIDIA's C++ runtime for the model (`libgraspgenx_runtime`), which the
dev image builds from GraspGenX's `cpp_runtime` at the commit above. Without them the package builds
no node.

## Running

```bash
ros2 launch graspgenx_inference graspgenx.launch.py
```

`g1_perception` starts it with the G1's hand and asks it for grasps on a tracked object
(`grasp_engine:=graspgen`).

`check_grasp_planner` proposes grasps on a small block, for a manual check on a GPU: that they are
poses, best first, the same for one seed and others for another. It prints how long one takes. From
`/root/workspace` in the container:

```bash
build/graspgenx_inference/check_grasp_planner /root/data/models/graspgenx
```

## Credits

- GraspGenX, NVIDIA, https://github.com/NVlabs/GraspGenX, Apache-2.0: the model, its export tools
  and its C++ runtime.
- Its checkpoints, https://huggingface.co/adithyamurali/GraspGenXModel.
