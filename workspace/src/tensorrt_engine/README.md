# tensorrt_engine

What the C++ packages that run a model with TensorRT share, so that each holds only its own model.
It depends on no grove-g1 or canopy package. `sam3_inference` and `graspgenx_inference` use it.

| Header | Gives |
|---|---|
| `engine.hpp` | `loadEngine` and `ensureEngine`: an engine from its ONNX graph, built when it is missing or its graph, GPU, TensorRT version or sizes changed. What it was built from is recorded beside it, in `<engine>.source`. |
| `cuda.hpp` | GPU and page-locked host memory, streams and events that free themselves, and `checkCuda`, which turns a failed call into an exception naming the call and its place. |
| `cuda_failure.hpp` | That exception, without CUDA's headers. A node ends its process after one: apart from running out of memory, a CUDA error stays for the life of the process. |
| `lazy_model.hpp` | `LazyModel`: a model that loads when it is first asked for, is freed while idle, and does not repeat a load that has just failed. |
| `served_model.hpp` | `ServedModel`: such a model in a node (target `tensorrt_engine_node`): loaded at the node's start, answers a failed request in words, and ends the process after a CUDA error that stays, for launch to start a clean one. |

An `EngineSource` names the graph and the engine. A graph may leave the first axis of some inputs
open: `fixed` gives such an input one size at build time, `max_batch` lets the engine take any size
from 1 to it.

## Build requirements

CUDA 13 and TensorRT 11 (`libnvinfer-dev`, `libnvonnxparsers-dev`), which the dev image installs
from NVIDIA's apt repository. TensorRT 10, as on JetPack 6, builds the graphs as strongly typed
networks. Without CUDA and TensorRT only the headers that need neither can be used
(`cuda_failure.hpp`, `lazy_model.hpp`, `served_model.hpp`), and `tensorrt_engine_WITH_CUDA` tells
the packages that find this one.

## Tests

```bash
./scripts/manage.sh test tensorrt_engine
```

runs `LazyModel`'s and `ServedModel`'s tests, which need no GPU.
