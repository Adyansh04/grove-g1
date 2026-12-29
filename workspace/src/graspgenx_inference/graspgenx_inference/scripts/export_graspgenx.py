"""Exports GraspGenX's released checkpoints for graspgenx_inference: ONNX graphs and raw weights.

Run in a venv of its own beside a checkout of GraspGenX (the package README lists both); not in the
robot's image, and without a GPU:

    python export_graspgenx.py --graspgenx ~/ref/GraspGenX --out data/models/graspgenx

which writes ``onnx/`` and ``weights/``. The denoiser and the scorer are left open in the number of
grasps, so the node's parameters choose it, and the gripper is an input, so any gripper can be asked
for. The networks are folded into graphs by the checkout's own tools (``cpp_runtime/tools``).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import torch
from torch import nn

#: Most grasps the diffusion can start from: rows of the exported Sobol sequence.
MAX_DIFFUSION_GRASPS = 1024


class GripperEncoders(nn.Module):
    """A gripper's sweep volume [1, 12] -> its features for the generator and the discriminator.

    Args:
        model: The GraspGenX model, both networks.
    """

    def __init__(self, model: nn.Module) -> None:
        super().__init__()
        self.generator = model.grasp_generator.gripper_encoder
        self.discriminator = model.grasp_discriminator.gripper_encoder

    def forward(self, sweep_volume: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return the two features, [1, 512] each."""
        return self.generator(sweep_volume), self.discriminator(sweep_volume)


def export(
    module: nn.Module,
    inputs: dict[str, torch.Tensor],
    outputs: list[str],
    path: Path,
    per_grasp: str | None = None,
) -> None:
    """Traces a module to ONNX (opset 18).

    Args:
        module: The module to trace.
        inputs: Example inputs by name.
        outputs: Names of the graph's outputs.
        path: The .onnx file to write.
        per_grasp: The input whose first axis is a number of grasps left open.
    """
    grasps = torch.export.Dim("grasps", min=1, max=4096)
    shapes = tuple({0: grasps} if name == per_grasp else None for name in inputs)
    with torch.inference_mode():
        torch.onnx.export(
            module.eval(),
            tuple(inputs.values()),
            path,
            input_names=list(inputs),
            output_names=outputs,
            opset_version=18,
            dynamo=True,
            external_data=False,
            dynamic_shapes=shapes if per_grasp else None,
        )
    print(f"wrote {path} ({path.stat().st_size / 1e6:.1f} MB)", flush=True)


def main() -> None:
    """Parse the arguments and export everything the node loads."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--graspgenx", type=Path, required=True, help="a checkout of GraspGenX")
    parser.add_argument(
        "--checkpoints", type=Path, help="holds gen/ and dis/; default the checkout's own"
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    checkout = args.graspgenx.expanduser()
    release = args.checkpoints or checkout / "ext/graspgenx_checkpoints/release"
    onnx, weights = args.out / "onnx", args.out / "weights"
    onnx.mkdir(parents=True, exist_ok=True)

    sys.path[:0] = [str(checkout), str(checkout / "cpp_runtime/tools")]
    import export_onnx
    import export_ptv3_encoders
    import export_runtime_weights
    from artifact_tools import normal_sobol_samples

    model, _ = export_onnx.load_model(release)
    export(
        GripperEncoders(model),
        {"sweep_volume": torch.zeros(1, 12)},
        ["generator_embedding", "discriminator_embedding"],
        onnx / "gripper_encoder.onnx",
    )
    export(
        export_onnx.ScorerCoreGraph(model.grasp_discriminator),
        {
            "canonical_rt": torch.randn(8, 6),
            "object_embedding": torch.randn(1, 512),
            "gripper_embedding": torch.randn(1, 512),
        },
        ["logits", "grasp_confidence"],
        onnx / "scorer.onnx",
        per_grasp="canonical_rt",
    )
    export(
        export_onnx.FoldedDenoiserCore(model.grasp_generator.diffusion_head).half(),
        {
            "sample_embedding": torch.randn(8, 512, dtype=torch.float16),
            "conditioning_projection": torch.randn(1, 2048, dtype=torch.float16),
        },
        ["prediction_hidden"],
        onnx / "denoiser.onnx",
        per_grasp="sample_embedding",
    )
    # The checkout's tools fold the model in place, so each loads its own.
    for tool, folder in ((export_ptv3_encoders, onnx), (export_runtime_weights, weights)):
        sys.argv = ["", "--release-root", str(release), "--output-dir", str(folder)]
        tool.main()
    # The start of a Sobol sequence is the same whatever its length: the node takes what it needs.
    samples = normal_sobol_samples(MAX_DIFFUSION_GRASPS).half()
    (weights / "sobol_initial_sample.bin").write_bytes(samples.contiguous().numpy().tobytes())
    print(f"exported to {args.out}")


if __name__ == "__main__":
    main()
