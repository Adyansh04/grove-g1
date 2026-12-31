"""Exports SAM 3.1's image detector to four ONNX graphs.

- ``sam3_image_encoder``: an image to all that its phrases share;
- ``sam3_text_encoder``: one phrase to its text features;
- ``sam3_detector``: a batch of phrases to their best queries' scores and mask embeddings;
- ``sam3_mask_decoder``: one phrase's queries to their masks.

Run with the Python of a venv that has torch and Meta's ``sam3`` package (not in the robot's image):

    python export_sam3.py --checkpoint sam3.1_multiplex.pt --out <dir>

which writes ``sam3_<part>.<precision>.onnx``; sam3_inference's ``precision`` names the ones it
loads. With ``--image test.png --prompts cup chair`` it checks the four parts against Meta's own
forward pass, and each graph of an fp32 export against PyTorch with ONNX Runtime on the CPU.
"""

from __future__ import annotations

import argparse
import gzip
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
import torch
from sam3.model import vitdet
from sam3.model.box_ops import box_cxcywh_to_xyxy
from sam3.model.data_misc import FindStage
from sam3.model.model_misc import gen_sineembed_for_position, inverse_sigmoid
from sam3.model_builder import build_sam3_image_model
from torch import nn
from torch.nn import functional

INPUT_SIZE_PX = 1008
CONTEXT_LENGTH = 32
# Side of the coarsest feature level, which the phrases are matched on.
GRID = INPUT_SIZE_PX // 14
# Best queries the detector hands out (of 200).
TOP_K = 16
IMAGE_OUTPUTS = ["image_tokens", "geometry_token", "mask_level1", "mask_level0"]
TEXT_OUTPUTS = ["language_mask", "language_features"]
DETECTOR_OUTPUTS = ["scores", "boxes", "mask_embeds", "pixel_features"]
PARTS = ("image_encoder", "text_encoder", "detector", "mask_decoder")
PRECISIONS = {"fp32": torch.float32, "bf16": torch.bfloat16, "fp16": torch.float16}


def patch_for_export(model: nn.Module, precision: str) -> None:
    """Replaces the ops ONNX cannot express: complex RoPE, the fused MLP, flash attention.

    Args:
        model: The SAM 3 image model, patched in place.
        precision: The precision the graphs are traced in, a key of PRECISIONS.
    """

    def mlp_forward(self: Any, x: torch.Tensor) -> torch.Tensor:
        return self.drop2(self.fc2(self.norm(self.drop1(self.act(self.fc1(x))))))

    vitdet.Mlp.forward = mlp_forward
    for module in model.backbone.vision_backbone.modules():
        if precision == "bf16" and isinstance(module, nn.ConvTranspose2d):
            # TensorRT has no bf16 transposed convolution; the neck's upsampling stays in fp32.
            def deconv_forward(x: torch.Tensor, conv: nn.ConvTranspose2d = module) -> torch.Tensor:
                with torch.autocast("cuda", enabled=False):
                    return nn.ConvTranspose2d.forward(conv, x.float())

            module.forward = deconv_forward
    for module in model.modules():
        if hasattr(module, "use_fa3"):
            module.use_fa3 = False
        if isinstance(module, vitdet.Attention) and module.use_rope and not module.use_ve_rope:
            if not module.use_rope_real:
                module.register_buffer("freqs_cis_real", module.freqs_cis.real.contiguous())
                module.register_buffer("freqs_cis_imag", module.freqs_cis.imag.contiguous())
                module.use_rope_real = True


def to_tokens(feature_map: torch.Tensor) -> torch.Tensor:
    """Feature map [B, C, H, W] -> tokens [B, H * W, C]."""
    return feature_map.flatten(2).transpose(1, 2)


class ImageEncoder(nn.Module):
    """RGB image [1, 1008, 1008, 3], uint8 -> all that the image's phrases share.

    Args:
        model: The patched SAM 3 image model.
        positions: Position encoding of the coarsest level's tokens, [1, GRID * GRID, 256].
    """

    def __init__(self, model: nn.Module, positions: torch.Tensor) -> None:
        super().__init__()
        self.backbone = model.backbone
        self.geometry = model.geometry_encoder
        self.fusion = model.transformer.encoder.layers[0]
        self.mask_convs = model.segmentation_head.pixel_decoder.conv_layers
        self.register_buffer("positions", positions)

    def forward(self, image: torch.Tensor) -> tuple[torch.Tensor, ...]:
        """Return the image tokens, the geometry token and the mask decoder's two image levels."""
        # In this order: TensorRT does not transpose uint8.
        pixels = image.float().permute(0, 3, 1, 2) / 127.5 - 1.0
        fpn0, fpn1, fpn2 = self.backbone.forward_image(pixels)["backbone_fpn"]
        tokens = to_tokens(fpn2)
        # The fusion encoder's first self-attention comes before any text.
        normed = self.fusion.norm1(tokens)
        keys = normed + self.positions
        fused = tokens + self.fusion.self_attn(keys, keys, value=normed)[0]
        # The mask decoder convolves (image level + upsampled phrase features): by linearity the
        # image's part, bias included, is the same for every phrase.
        level1, level0 = self.mask_convs[0](fpn1), self.mask_convs[1](fpn0)
        return fused, self.geometry_token(tokens), level1, level0

    def geometry_token(self, tokens: torch.Tensor) -> torch.Tensor:
        """The geometry encoder without boxes or points: its CLS token, having read the image."""
        token = self.geometry.cls_embed.weight.view(1, 1, -1)
        token = self.geometry.norm(self.geometry.final_proj(token))
        memory, positions = tokens.transpose(0, 1), self.positions.transpose(0, 1)
        for layer in self.geometry.encode:
            token = layer(tgt=token, memory=memory, pos=positions)
        return self.geometry.encode_norm(token)


class TextEncoder(nn.Module):
    """Token ids [B, 32] -> padding mask [B, 32] (true where empty), features [B, 32, 256].

    Args:
        model: The patched SAM 3 image model.
    """

    def __init__(self, model: nn.Module) -> None:
        super().__init__()
        self.text = model.backbone.language_backbone

    def forward(self, tokens: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return the padding mask and the text features."""
        _, memory = self.text.encoder(tokens)
        return tokens == 0, self.text.resizer(memory)


class Detector(nn.Module):
    """What the phrases share and B phrases' text features -> their TOP_K best queries each.

    Args:
        model: The patched SAM 3 image model.
        positions: Position encoding of the coarsest level's tokens, [1, GRID * GRID, 256].
    """

    def __init__(self, model: nn.Module, positions: torch.Tensor) -> None:
        super().__init__()
        self.layers = model.transformer.encoder.layers
        self.decoder = model.transformer.decoder
        self.scoring = model.dot_prod_scoring
        self.masks = model.segmentation_head
        self.register_buffer("positions", positions)
        self.register_buffer("cells", torch.arange(GRID, device=positions.device) / GRID)

    def forward(
        self,
        image_tokens: torch.Tensor,
        geometry_token: torch.Tensor,
        language_mask: torch.Tensor,
        language_features: torch.Tensor,
    ) -> tuple[torch.Tensor, ...]:
        """Return scores [B, K], boxes [B, K, 4], mask embeddings [B, K, 256] and pixel features.

        The scores are best first, the boxes normalised centre, width and height, and the pixel
        features ([B, 256, GRID, GRID]) the image as each phrase's masks are read from it.
        """
        phrases = language_features.shape[0]
        prompt = torch.cat([language_features, geometry_token.expand(phrases, -1, -1)], dim=1)
        padding = torch.cat([language_mask, language_mask.new_zeros(phrases, 1)], dim=1)
        tokens = self.after_self_attention(image_tokens.expand(phrases, -1, -1), prompt, padding)
        for layer in self.layers[1:]:
            tokens = layer(
                tgt=tokens,
                memory=prompt,
                memory_key_padding_mask=padding,
                query_pos=self.positions,
            )

        memory, prompt = tokens.transpose(0, 1), prompt.transpose(0, 1)
        queries, boxes, presence = self.decode(memory, prompt, padding)
        logits = self.scoring(queries.unsqueeze(0), prompt, padding)[0].squeeze(-1)
        scores, best = torch.topk(logits.float().sigmoid() * presence.float().sigmoid(), TOP_K)
        boxes = boxes.gather(1, best[..., None].expand(-1, -1, 4))
        queries = queries.gather(1, best[..., None].expand(-1, -1, queries.shape[-1]))

        attended = self.masks.cross_attend_prompt(
            query=self.masks.cross_attn_norm(memory),
            key=prompt,
            value=prompt,
            key_padding_mask=padding,
        )[0]
        pixels = (memory + attended).permute(1, 2, 0).unflatten(2, (GRID, GRID))
        return scores, boxes, self.masks.mask_predictor.mask_embed(queries), pixels

    def after_self_attention(
        self, tokens: torch.Tensor, prompt: torch.Tensor, padding: torch.Tensor
    ) -> torch.Tensor:
        """The fusion encoder's first layer from its cross-attention to the text on."""
        layer = self.layers[0]
        attended = layer.cross_attn_image(
            query=layer.norm2(tokens), key=prompt, value=prompt, key_padding_mask=padding
        )[0]
        tokens = tokens + attended
        return tokens + layer.linear2(layer.activation(layer.linear1(layer.norm3(tokens))))

    def decode(
        self, memory: torch.Tensor, prompt: torch.Tensor, padding: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """The decoder's layers, without the heads only training reads.

        Returns:
            The queries' states [B, Q, 256], their boxes [B, Q, 4] and the presence logit [B, 1].
        """
        decoder = self.decoder
        phrases = memory.shape[1]
        boxes = decoder.reference_points.weight.sigmoid().unsqueeze(1).expand(-1, phrases, -1)
        # The presence token goes first, with no position and no box of its own.
        states = torch.cat([decoder.presence_token.weight, decoder.query_embed.weight])
        states = states.unsqueeze(1).expand(-1, phrases, -1)
        for layer in decoder.layers:
            places = decoder.ref_point_head(gen_sineembed_for_position(boxes, decoder.d_model))
            states, _ = layer(
                tgt=states,
                tgt_query_pos=functional.pad(places, (0, 0, 0, 0, 1, 0)),
                memory=memory,
                memory_pos=self.positions.transpose(0, 1),
                memory_text=prompt,
                text_attention_mask=padding,
                cross_attn_mask=self.box_bias(boxes.transpose(0, 1)),
            )
            queries = decoder.norm(states[1:])
            boxes = (inverse_sigmoid(boxes) + decoder.bbox_embed(queries)).sigmoid()
        presence = decoder.presence_token_head(decoder.presence_token_out_norm(states[0]))
        return queries.transpose(0, 1), boxes.transpose(0, 1), presence

    def box_bias(self, boxes: torch.Tensor) -> torch.Tensor:
        """The bias of the attention to the image, from where each token lies to each query's box.

        Built from its two axes in the layout the attention reads, [B * heads, 1 + Q, GRID * GRID],
        so that the whole of it is written once.
        """
        left, top, right, bottom = box_cxcywh_to_xyxy(boxes).unbind(-1)
        rows = self.side_bias(self.decoder.boxRPB_embed_y, top, bottom)
        columns = self.side_bias(self.decoder.boxRPB_embed_x, left, right)
        return (rows.unsqueeze(-1) + columns.unsqueeze(-2)).flatten(3).flatten(0, 1)

    def side_bias(self, embed: nn.Module, low: torch.Tensor, high: torch.Tensor) -> torch.Tensor:
        """One axis' part of the bias, [B, heads, 1 + Q, GRID], zero for the presence token."""
        offsets = torch.stack([self.cells - side[..., None] for side in (low, high)], dim=-1) * 8.0
        offsets = offsets.sign() * torch.log2(offsets.abs() + 1.0) / 3.0
        return functional.pad(embed(offsets).permute(0, 3, 1, 2), (0, 0, 1, 0))


class MaskDecoder(nn.Module):
    """One phrase's pixel features and mask embeddings -> its queries' mask logits.

    Args:
        model: The patched SAM 3 image model.
    """

    def __init__(self, model: nn.Module) -> None:
        super().__init__()
        self.pixel_decoder = model.segmentation_head.pixel_decoder
        self.project = model.segmentation_head.instance_seg_head

    def forward(
        self,
        mask_level1: torch.Tensor,
        mask_level0: torch.Tensor,
        pixel_features: torch.Tensor,
        mask_embeds: torch.Tensor,
    ) -> torch.Tensor:
        """Return the mask logits, [1, K, 4 * GRID, 4 * GRID] fp32."""
        x = pixel_features
        decoder = self.pixel_decoder
        for image_part, conv, norm in zip(
            (mask_level1, mask_level0), decoder.conv_layers, decoder.norms, strict=False
        ):
            x = functional.interpolate(x, scale_factor=2.0, mode="nearest")
            x = functional.relu(norm(image_part + functional.conv2d(x, conv.weight, padding=1)))
        return torch.einsum("bqc,bchw->bqhw", mask_embeds, self.project(x)).float()


def tokenize(model: nn.Module, prompts: list[str]) -> torch.Tensor:
    """Token ids of the prompts from the model's own tokenizer, [B, 32] int64."""
    return model.backbone.language_backbone.tokenizer(prompts, context_length=CONTEXT_LENGTH)


def load_image(path: Path) -> torch.Tensor:
    """Image file -> [1, 1008, 1008, 3] uint8, stretched as Sam3Processor does it."""
    # Only the --image check needs these.
    from PIL import Image
    from torchvision.transforms import v2

    image = v2.functional.to_image(Image.open(path).convert("RGB"))
    image = v2.functional.resize(image, [INPUT_SIZE_PX, INPUT_SIZE_PX])
    return image.permute(1, 2, 0).unsqueeze(0)


def export(
    module: nn.Module,
    args: tuple,
    path: Path,
    inputs: list[str],
    outputs: list[str],
    batched: tuple[str, ...] = (),
) -> None:
    """Traces one module to ONNX (opset 18), weights in an external data file.

    Args:
        module: The module to trace.
        args: Example inputs for the trace.
        path: The .onnx file to write.
        inputs: Names of the graph's inputs.
        outputs: Names of the graph's outputs.
        batched: Those of them whose first axis is a number of phrases left open.
    """
    t0 = time.perf_counter()
    torch.onnx.export(
        module,
        args,
        str(path),
        input_names=inputs,
        output_names=outputs,
        dynamic_axes={name: {0: "phrases"} for name in batched},
        opset_version=18,
        do_constant_folding=True,
        dynamo=False,
        external_data=True,
    )
    print(f"exported {path.name} in {time.perf_counter() - t0:.0f} s", flush=True)


def report(name: str, value: np.ndarray, reference: np.ndarray) -> None:
    """Prints the largest error of an output against its reference."""
    error = np.abs(value.astype(np.float32) - reference.astype(np.float32)).max()
    scale = np.abs(reference).max() + 1e-9
    print(f"  {name} {value.shape}: max abs {error:.3e}, rel {error / scale:.3e}")


def compare_with_meta(
    model: nn.Module, image: torch.Tensor, text: tuple, scores: torch.Tensor, masks: torch.Tensor
) -> None:
    """Prints how far the four parts are from the sam3 package's own forward pass.

    Args:
        model: The SAM 3 image model.
        image: The image the parts ran on, [1, 1008, 1008, 3] uint8.
        text: The padding mask and features of the phrases.
        scores: The detector's scores, [B, K].
        masks: The mask decoder's logits for every phrase, [B, K, H, W].
    """
    mask, features = text
    phrases = mask.shape[0]
    backbone_out = model.backbone.forward_image(image.permute(0, 3, 1, 2).float() / 127.5 - 1.0)
    backbone_out |= {"language_features": features.transpose(0, 1), "language_mask": mask}
    out = model.forward_grounding(
        backbone_out=backbone_out,
        find_input=FindStage(
            img_ids=torch.zeros(phrases, device="cuda", dtype=torch.long),
            text_ids=torch.arange(phrases, device="cuda"),
            input_boxes=None,
            input_boxes_mask=None,
            input_boxes_label=None,
            input_points=None,
            input_points_mask=None,
        ),
        geometric_prompt=model._get_dummy_prompt(phrases),
        find_target=None,
    )
    joint = out["pred_logits"].sigmoid().squeeze(-1) * out["presence_logit_dec"].sigmoid()
    best_scores, best = torch.topk(joint, TOP_K)
    best_masks = out["pred_masks"].gather(
        1, best[..., None, None].expand(-1, -1, *out["pred_masks"].shape[-2:])
    )
    print("the parts against sam3's own forward pass:")
    report("scores", scores.float().cpu().numpy(), best_scores.float().cpu().numpy())
    # Queries of no object may tie and swap; those that count keep their order.
    found = best_scores > 0.1
    if found.any():
        report("masks", masks[found].float().cpu().numpy(), best_masks[found].float().cpu().numpy())
        print("  scores above 0.1:", best_scores[found].float().tolist())


def compare_with_onnx(path: Path, feeds: dict[str, torch.Tensor], reference: tuple) -> None:
    """Runs a graph in ONNX Runtime (CPU) and prints the largest error per output.

    Args:
        path: The exported graph.
        feeds: Inputs by name; those the graph does not take are left out.
        reference: PyTorch's outputs, in the graph's output order.
    """
    # Only the --image check needs ONNX Runtime.
    import onnxruntime as ort

    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    used = [i.name for i in session.get_inputs()]
    t0 = time.perf_counter()
    results = session.run(None, {k: feeds[k].cpu().numpy() for k in used})
    print(f"{path.name}: inputs {used}, ONNX Runtime {time.perf_counter() - t0:.1f} s")
    for value, wanted, meta in zip(results, reference, session.get_outputs(), strict=True):
        report(meta.name, value, wanted.float().cpu().numpy())


def main() -> None:
    """Parse the arguments, export the chosen graphs and optionally check them."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--image", type=Path)
    parser.add_argument("--prompts", nargs="+", default=["cup", "chair"])
    parser.add_argument("--parts", nargs="+", choices=PARTS, default=list(PARTS))
    parser.add_argument(
        "--precision",
        choices=list(PRECISIONS),
        default="fp16",
        help="fp16 is the fastest: GeForce GPUs run bf16's sums at half its rate",
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    model = build_sam3_image_model(checkpoint_path=str(args.checkpoint), load_from_HF=False)
    model = model.float().eval()
    # sam3 turns TF32 on, which would blur the fp32 checks.
    torch.backends.cuda.matmul.allow_tf32 = torch.backends.cudnn.allow_tf32 = False
    patch_for_export(model, args.precision)

    bpe = Path(sys.modules["sam3"].__file__).parent / "assets" / "bpe_simple_vocab_16e6.txt.gz"
    (args.out / "bpe_simple_vocab_16e6.txt").write_bytes(gzip.decompress(bpe.read_bytes()))

    image = (
        load_image(args.image).cuda()
        if args.image
        else torch.zeros(1, INPUT_SIZE_PX, INPUT_SIZE_PX, 3, dtype=torch.uint8, device="cuda")
    )
    # Two or more, so that no axis of the trace is mistaken for a constant 1.
    prompts = args.prompts if len(args.prompts) > 1 else args.prompts * 2
    tokens = tokenize(model, prompts).cuda()
    print("tokens", tokens.tolist())

    def precision() -> Any:
        dtype = PRECISIONS[args.precision]
        return torch.autocast("cuda", dtype, enabled=dtype != torch.float32)

    with torch.inference_mode(), precision():
        grid = torch.zeros(1, 256, GRID, GRID, device="cuda")
        positions = to_tokens(model.backbone.vision_backbone.position_encoding(grid)).float()
    # A plain tensor: one made in inference mode cannot be traced.
    positions = torch.tensor(positions.tolist(), device="cuda")
    image_encoder = ImageEncoder(model, positions)
    text_encoder, detector = TextEncoder(model), Detector(model, positions)
    mask_decoder = MaskDecoder(model)

    with torch.inference_mode(), precision():
        shared = image_encoder(image)
        text = text_encoder(tokens)
        found = detector(*shared[:2], *text)
        masks = torch.cat(
            [
                mask_decoder(*shared[2:], found[3][i : i + 1], found[2][i : i + 1])
                for i in range(len(prompts))
            ]
        )
        if args.image:
            compare_with_meta(model, image, text, found[0], masks)
    paths = {part: args.out / f"sam3_{part}.{args.precision}.onnx" for part in PARTS}
    graphs = {
        "image_encoder": (image_encoder, (image,), ["image"], IMAGE_OUTPUTS, ()),
        "text_encoder": (text_encoder, (tokens[:1],), ["tokens"], TEXT_OUTPUTS, ()),
        "detector": (
            detector,
            (*shared[:2], *text),
            IMAGE_OUTPUTS[:2] + TEXT_OUTPUTS,
            DETECTOR_OUTPUTS,
            (*TEXT_OUTPUTS, *DETECTOR_OUTPUTS),
        ),
        "mask_decoder": (
            mask_decoder,
            (*shared[2:], found[3][:1], found[2][:1]),
            [*IMAGE_OUTPUTS[2:], "pixel_features", "mask_embeds"],
            ["mask_logits"],
            (),
        ),
    }
    with torch.no_grad(), precision():
        for part in args.parts:
            module, example, inputs, outputs, batched = graphs[part]
            export(module, example, paths[part], inputs, outputs, batched)
    if not args.image:
        return
    if args.precision != "fp32":
        print("ONNX Runtime check skipped: it is for fp32 graphs")
        return
    feeds = {
        "image": image,
        "tokens": tokens[:1],
        **dict(zip(IMAGE_OUTPUTS, shared, strict=True)),
        **dict(zip(TEXT_OUTPUTS, text, strict=True)),
    }
    references = {
        "image_encoder": shared,
        "text_encoder": tuple(t[:1] for t in text),
        "detector": found,
        "mask_decoder": (masks[:1],),
    }
    for part in args.parts:
        if part == "mask_decoder":
            feeds |= {"pixel_features": found[3][:1], "mask_embeds": found[2][:1]}
        compare_with_onnx(paths[part], feeds, references[part])


if __name__ == "__main__":
    main()
