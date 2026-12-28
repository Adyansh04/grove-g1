# sam3_inference

SAM 3.1 open-vocabulary instance segmentation in C++ with TensorRT, served as a ROS 2 service:
an image and a list of phrases in, one mask per instance out. It depends on no grove-g1 or canopy
package, so this folder (with `sam3_inference_msgs` beside it) can move to a repository of its
own.

## Node

`sam3_segmentation` (component `sam3_inference::Sam3SegmentationNode`, executable
`sam3_segmentation_node`) answers `segment_objects` (`sam3_inference_msgs/srv/SegmentObjects`).
A request carries the image, or leaves it empty to take the newest frame of `image_topic`, and the
phrases; the answer holds each instance's phrase, score, box and `mono8` mask cropped to the box,
phrases in request order and the best first within each.

SAM 3.1's image detector runs as four TensorRT engines: the image encoder once per request, the
text encoder once per new phrase (its features stay on the GPU), the detector once per batch of
phrases, and the mask decoder only for the phrases that found something. They take about 2.2 GB of
GPU memory. Median times on an RTX 5080, for an 848 x 480 image:

| Phrases | Whole request | Image encoder | Detector | Masks |
|---|---|---|---|---|
| 1 | 42 ms | 36 ms | 3 ms | under 1 ms |
| 6 | 55 ms | 36 ms | 14 ms | under 1 ms |
| 34 | 132 ms | 36 ms | 84 ms | 3 ms |

## Parameters

In `config/sam3_segmentation.yaml`. The ones worth knowing:

| Parameter | Meaning |
|---|---|
| `model_dir` | The ONNX graphs from `scripts/export_sam3.py`. |
| `engine_dir` | Where engines are built from the graphs on the first start on a GPU (a minute or two), and again when a graph or the TensorRT version changes. |
| `precision` | The graphs' precision, as in their file names: `fp16` unless the export was told otherwise. |
| `phrases_at_once` | Phrases the detector takes in one run. Each costs about 70 MB of GPU memory; past four they get no cheaper. |
| `min_score` | Instances under it are left out; a request's own `min_score` overrides it. |
| `idle_unload_s` | Frees the engines after this long without a request; 0 keeps them loaded. |

## Models

The graphs are exported once, on the host, from Meta's SAM 3.1 checkpoint (gated on Hugging Face:
request access at https://huggingface.co/facebook/sam3.1 and sign in with `hf auth login`). The
export needs torch and Meta's `sam3` package in a virtualenv of its own:

```bash
uv venv --python 3.12 ~/.local/share/sam3-export
VIRTUAL_ENV=~/.local/share/sam3-export uv pip install torch==2.9.0 onnx onnxruntime \
    huggingface_hub timm iopath einops psutil pycocotools "setuptools<81" \
    "sam3 @ git+https://github.com/facebookresearch/sam3.git@2345a4ad109ac29c569da749c91d84f10dc08c40"
~/.local/share/sam3-export/bin/hf download facebook/sam3.1 sam3.1_multiplex.pt --local-dir data/models
~/.local/share/sam3-export/bin/python workspace/src/sam3_inference/sam3_inference/scripts/export_sam3.py \
    --checkpoint data/models/sam3.1_multiplex.pt --out data/models/sam3
```

The graphs are fp16: a GeForce GPU sums fp16 products at twice the rate of bf16 ones, and on 202
rendered frames the instances found are the same. With `--image` and `--precision fp32` the script
compares the graphs with Meta's own forward pass (scores agree to 1e-6).

The tokenizer reads CLIP's BPE vocabulary, which ships in `resources/`.

## Build requirements

CUDA 13 and TensorRT 11 (`libnvinfer-dev`, `libnvonnxparsers-dev`), which the dev image installs
from NVIDIA's apt repository. Without them only the CPU parts (tokenizer, request checks, mask
cut-out) and their tests build. TensorRT 10, as on JetPack 6, builds the graphs as strongly typed networks.

## Running

```bash
ros2 launch sam3_inference sam3_segmentation.launch.py
ros2 service call /segment_objects sam3_inference_msgs/srv/SegmentObjects "{prompts: ['red cube']}"
```

The second call needs `image_topic` set, since it sends no image of its own.

## Tests

```bash
./scripts/manage.sh test sam3_inference
```

runs the tests of the tokenizer, the request checks and the mask cut-out, which need no GPU;
grove-g1's CI runs them too. `./scripts/manage.sh format` and `lint` cover its formatting, but not
grove-g1's clang-tidy rule, a test of grove-g1's own CMake, which this package stays free of.
`check_sam3_engine` runs the engines on one image for a manual check on a GPU:

```bash
check_sam3_engine data/models/sam3 workspace/src/sam3_inference/sam3_inference/resources/bpe_simple_vocab_16e6.txt.gz frame.png "red cube"
```

## Credits

- SAM 3.1, Meta AI, https://github.com/facebookresearch/sam3, under the SAM License
  (`resources/SAM_LICENSE`).
- CLIP's BPE vocabulary, OpenAI, https://github.com/openai/CLIP, MIT (`resources/CLIP_LICENSE`).
