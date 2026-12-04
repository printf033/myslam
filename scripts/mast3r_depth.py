#!/usr/bin/env python3
"""Export dense depth maps for a TUM VI / mav0 sequence with MASt3R.

This feeds the "dense reconstruction" panel of myslam's replay window. The C++
side is a sparse feature VIO: it has no depth map at all, so there is nothing
to visualise beyond a few hundred landmarks. MASt3R supplies the dense
geometry; this script writes it to disk and the replayer reads it back.

Two-stage by design (same shape as ``mast3r_intrinsics.py``)
------------------------------------------------------------
Running MASt3R *inside* the replay loop would be wrong here: a frame pair takes
~0.38 s on a 3090, while the camera runs at 20 Hz (0.05 s). Anything synchronous
would either stall the estimator or silently drop frames. So:

  1. this script consumes keyframe images and writes one depth map per pair;
  2. the replayer, on a second pass, overlays those maps on the window.

The maps are *not* fed back into the estimator. They are visualisation only.
Keeping that boundary sharp means a stale or missing depth map can never change
a single pose estimate.

Output layout
-------------
    <out>/index.csv          ts_usec,image_name,depth_png,conf_mean
                             (ts_usec is relative to the sequence's first frame)
    <out>/depth/<name>.png   16-bit, millimetres, 0 = invalid
    <out>/meta.json          intrinsics + provenance

16-bit millimetres is chosen over float32 because OpenCV reads it natively
(``cv::IMREAD_UNCHANGED`` -> CV_16U) and 0.5 mm quantisation is far below
MASt3R's own metric accuracy. Float images would need a custom loader for no
visible gain.

Scale: MASt3R's pointmaps are metric *up to* a per-pair alignment. A single
pair anchored on frame A gives depth in A's scale, not in the VIO's world
scale. The C++ side therefore renders these maps as an *appearance* panel
(depth colormap) rather than regressing them into the map. Aligning dense
depth to the VIO frame is a separate problem and is not attempted here.

Usage:
    python scripts/mast3r_depth.py \
        --sequence /path/to/mav0 \
        --output /tmp/dense_depth \
        --stride 20 --max-pairs 40

Run it inside an env that has CUDA torch, e.g. ``conda run -n mast3r``.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export MASt3R dense depth for a mav0 sequence")
    parser.add_argument("--sequence", default="", help="mav0 root (contains cam0/data.csv)")
    parser.add_argument("--image-dir", default="", help="generic image folder (alternative to --sequence)")
    parser.add_argument(
        "--timestamps",
        default="",
        help="optional ns timestamps file, one per line, for --image-dir (relative to the first line)",
    )
    parser.add_argument("--fps", type=float, default=0.0, help="with --image-dir and no --timestamps: assume this frame rate")
    parser.add_argument("--output", required=True, help="output directory")
    parser.add_argument("--stride", type=int, default=20, help="sample every N-th camera frame")
    parser.add_argument(
        "--start-frame",
        type=int,
        default=0,
        help="first frame index to sample (use the replay startFrame so the export covers the played range)",
    )
    parser.add_argument("--max-pairs", type=int, default=0, help="stop after N pairs (0 = no limit)")
    parser.add_argument(
        "--weights",
        default="",
        help="MASt3R checkpoint; MAST3R_WEIGHTS is also honoured",
    )
    parser.add_argument("--size", type=int, default=512, help="MASt3R input size")
    parser.add_argument("--batch", type=int, default=1, help="pairs per forward pass")
    return parser.parse_args(argv)


def load_models(size: int):
    """Import MASt3R lazily so --help stays usable without the heavy stack."""
    here = Path(__file__).resolve().parent
    repo = here.parent / "thirdparty" / "mast3r"
    dust3r_repo = repo / "dust3r"
    if not (dust3r_repo / "dust3r").is_dir():
        raise SystemExit(
            f"dust3r submodule missing under {dust3r_repo}\n"
            "run: git submodule update --init --recursive thirdparty/mast3r"
        )
    for path in (str(repo), str(dust3r_repo)):
        if path not in sys.path:
            sys.path.insert(0, path)

    import torch  # noqa: PLC0415
    from dust3r.image_pairs import make_pairs  # noqa: PLC0415
    from dust3r.inference import inference  # noqa: PLC0415
    from dust3r.utils.image import load_images  # noqa: PLC0415
    from mast3r.model import AsymmetricMASt3R  # noqa: PLC0415

    return torch, make_pairs, inference, load_images, AsymmetricMASt3R


def default_weights() -> Path:
    import os  # noqa: PLC0415

    env = os.environ.get("MAST3R_WEIGHTS", "")
    if env:
        return Path(env).expanduser()
    candidates = [
        Path("/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth"),
        Path(__file__).resolve().parent.parent
        / "thirdparty"
        / "mast3r"
        / "checkpoints"
        / "MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise SystemExit("MASt3R weights not found; pass --weights or set MAST3R_WEIGHTS")


def normalise_to_8bit(path: Path) -> "Image.Image":
    """Convert a TUM VI 16-bit grayscale PNG to an 8-bit RGB image.

    This is not cosmetic. ``PIL.Image.convert("RGB")`` on an ``I;16`` image
    clips every value above 255, so a 16-bit frame becomes a pure-white
    rectangle -- MASt3R then "reconstructs" a 6 cm blob because it has no
    texture to work with. Percentile stretching (1st..99th) keeps the dynamic
    range that a raw ``>> 8`` would crush.

    Non-16-bit inputs are returned unchanged.
    """
    from PIL import Image  # noqa: PLC0415

    with Image.open(path) as raw:
        if raw.mode not in ("I;16", "I;16B", "I;16L", "I", "F"):
            return raw.convert("RGB")
        arr = np.array(raw, dtype=np.float32)

    finite = arr[np.isfinite(arr)]
    if finite.size == 0:
        return Image.new("RGB", raw.size, (0, 0, 0))
    lo = float(np.percentile(finite, 1.0))
    hi = float(np.percentile(finite, 99.0))
    if not (hi > lo):
        lo, hi = float(finite.min()), float(finite.max())
    scale = 255.0 / max(hi - lo, 1e-6)
    stretched = np.clip((arr - lo) * scale, 0.0, 255.0)
    stretched[~np.isfinite(arr)] = 0.0
    return Image.fromarray(stretched.astype(np.uint8), mode="L").convert("RGB")


def read_plain_images(directory: Path) -> list[Path]:
    """Sorted image list from a plain folder (SubT cam_0/, generic captures)."""
    if not directory.is_dir():
        raise SystemExit(f"not a directory: {directory}")
    allowed = {".png", ".jpg", ".jpeg"}
    images = sorted(
        (p for p in directory.iterdir() if p.is_file() and p.suffix.lower() in allowed),
        key=lambda p: (len(p.stem), p.stem) if p.stem.isdigit() else (10**9, p.name),
    )
    if not images:
        raise SystemExit(f"no images under {directory}")
    return images


def read_ns_timestamps(path: Path, count: int) -> list[int]:
    """Read a ns-timestamp file (SubT timestamps.txt), rebased to the first line."""
    values: list[int] = []
    with path.open() as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            try:
                values.append(int(line.split()[0]))
            except ValueError:
                continue
    if not values:
        raise SystemExit(f"no timestamps parsed from {path}")
    origin = min(values)
    if len(values) < count:
        raise SystemExit(f"{path} has {len(values)} stamps for {count} images")
    return [(v - origin) // 1000 for v in values[:count]]


def read_mav0_images(sequence: Path) -> list[Path]:
    """Read cam0/data.csv (timestamp_ns,filename) into an ordered path list."""
    csv_path = sequence / "cam0" / "data.csv"
    if not csv_path.is_file():
        raise SystemExit(f"missing {csv_path}")
    data_dir = sequence / "cam0" / "data"
    out: list[Path] = []
    with csv_path.open() as handle:
        for row in csv.reader(handle):
            if not row or row[0].startswith("#"):
                continue
            path = data_dir / row[1]
            if path.is_file():
                out.append(path)
    if not out:
        raise SystemExit(f"no images listed in {csv_path}")
    return out


def to_millimetres(depth: np.ndarray, cap_mm: float = 65535.0) -> np.ndarray:
    """Convert float metres to uint16 millimetres; non-finite and <=0 become 0."""
    finite = np.isfinite(depth) & (depth > 0.0)
    mm = np.zeros(depth.shape, dtype=np.float32)
    mm[finite] = depth[finite] * 1000.0
    # Clipping rather than dropping: a saturated far point is still better than
    # a hole, and the colormap clamps anyway.
    np.clip(mm, 0.0, cap_mm, out=mm)
    return mm.astype(np.uint16)


def resize_depth_nearest(depth: np.ndarray, width: int, height: int) -> np.ndarray:
    """Nearest-neighbour resize without pulling in cv2/ffmpeg."""
    src_h, src_w = depth.shape
    ys = (np.arange(height) * src_h // height).clip(0, src_h - 1)
    xs = (np.arange(width) * src_w // width).clip(0, src_w - 1)
    return depth[ys][:, xs]


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    torch, make_pairs, inference, load_images, AsymmetricMASt3R = load_models(args.size)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    if device != "cuda":
        print("[warn] CUDA unavailable; MASt3R will be slow (minutes per pair)", file=sys.stderr)

    if not args.sequence and not args.image_dir:
        raise SystemExit("either --sequence (mav0) or --image-dir must be given")
    sequence = Path(args.sequence).expanduser().resolve() if args.sequence else Path()
    output = Path(args.output).expanduser().resolve()
    depth_dir = output / "depth"
    depth_dir.mkdir(parents=True, exist_ok=True)

    if args.image_dir:
        images = read_plain_images(Path(args.image_dir).expanduser().resolve())
        if args.timestamps:
            # 通用目录模式：时间戳文件（纳秒，相对首行），与 C++ 侧 cameraTime 同基准
            rel_usec = read_ns_timestamps(Path(args.timestamps).expanduser(), len(images))
        elif args.fps > 0.0:
            rel_usec = [int(round(i * 1e6 / args.fps)) for i in range(len(images))]
        else:
            raise SystemExit("--image-dir needs --timestamps or --fps so the panel can align in time")
        image_usec: dict[Path, int] = {path: rel_usec[i] for i, path in enumerate(images)}
    else:
        images = read_mav0_images(sequence)
        image_usec = {}
    sampled = images[max(0, args.start_frame) :: max(1, args.stride)]
    pairs = list(zip(sampled[:-1], sampled[1:]))
    if args.max_pairs > 0:
        pairs = pairs[: args.max_pairs]
    if not pairs:
        raise SystemExit("no image pairs to process (sequence too short or stride too large)")

    print(f"[info] sequence {sequence}")
    print(
        f"[info] {len(images)} frames, sampling every {args.stride} from frame {max(0, args.start_frame)} "
        f"-> {len(pairs)} pairs"
    )
    print(f"[info] device {device}")

    weights = Path(args.weights).expanduser() if args.weights else default_weights()
    t0 = time.time()
    model = AsymmetricMASt3R.from_pretrained(str(weights)).to(device).eval()
    model.eval()
    torch.set_grad_enabled(False)
    print(f"[info] model loaded in {time.time() - t0:.1f}s from {weights}")

    from PIL import Image  # noqa: PLC0415

    # 回放器用的是「相对序列首帧」的秒数，不是 mav0 文件名里的绝对纳秒。
    # 两边基准必须一致，否则深度面板会一直显示 stale。
    first_ns = int(images[0].stem) if images[0].stem.isdigit() else 0
    # （通用目录模式下 image_usec 非空，first_ns 不参与计算）

    rows: list[dict] = []
    original_size: tuple[int, int] | None = None
    t_start = time.time()
    # MASt3R consumes 8-bit RGB. TUM VI ships 16-bit grayscale, so every frame
    # is normalised once into this scratch dir and the pairs are built from it.
    staged_dir = output / "_staged"
    staged_dir.mkdir(parents=True, exist_ok=True)

    for idx, (path_a, path_b) in enumerate(pairs):
        t_pair = time.time()
        staged: list[str] = []
        for src in (path_a, path_b):
            dst = staged_dir / f"{src.stem}.png"
            if not dst.is_file():
                normalise_to_8bit(src).save(dst)
            staged.append(str(dst))
        imgs = load_images(staged, size=args.size, verbose=False)
        if original_size is None:
            with Image.open(path_b) as probe:
                original_size = probe.size  # (w, h)

        feed = make_pairs(imgs, scene_graph="complete")
        result = inference(feed, model, device=device, batch_size=args.batch, verbose=False)
        # pred1 属于 batch 的 view1。make_pairs(complete) 会先追加 (b, a) 再追加
        # (a, b)（symmetrize），所以 view1 是 **b**：下面按 b 取点图、按 b 命名
        # 文件、按 b 记时间戳，三者必须一致。
        # （已实测：view1[0].instance == '1'，即 path_b。）
        pred = result["pred1"]  # frame B, predicted in its own camera frame

        # (H', W', 3)，活在 **B 自己的相机系**下（dust3r 的 get_pred_pts3d 注释：
        # "pts3d from my camera"）。C++ 侧因此把这个尺度当作「该深度图所属
        # 帧的相机系」，与锚点帧的选择对齐 —— 两边若不一致，尺度比会系统性偏移。
        pts3d = pred["pts3d"][0].detach().float().cpu().numpy()  # (H', W', 3) in B's camera frame
        conf = pred["conf"][0].detach().float().cpu().numpy()
        depth = pts3d[..., 2]

        # resize back to the source resolution so the C++ overlay lines up with
        # the raw image panel without a second transform
        width, height = original_size
        depth_mm = to_millimetres(depth)
        depth_mm = resize_depth_nearest(depth_mm, width, height)

        name = path_b.stem
        depth_png = depth_dir / f"{name}.png"
        Image.fromarray(depth_mm).save(depth_png)

        # 相对首帧的微秒：与 C++ 回放器的 cameraTime 同一基准
        if image_usec:
            ts_usec = image_usec.get(path_b, -1)
        else:
            ts_usec = (int(name) - first_ns) // 1000 if name.isdigit() else -1
        rows.append(
            {
                "ts_usec": ts_usec,
                "image": path_b.name,
                "depth": depth_png.name,
                "conf_mean": float(np.mean(conf[np.isfinite(conf)])) if np.isfinite(conf).any() else 0.0,
            }
        )

        if (idx + 1) % 5 == 0 or idx == len(pairs) - 1:
            elapsed = time.time() - t_start
            rate = (idx + 1) / max(elapsed, 1e-9)
            print(
                f"[info] {idx + 1}/{len(pairs)} pairs  "
                f"{time.time() - t_pair:.2f}s/pair  {rate:.2f} pair/s",
                flush=True,
            )

    index_path = output / "index.csv"
    with index_path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=["ts_usec", "image", "depth", "conf_mean"])
        writer.writeheader()
        writer.writerows(rows)

    meta = {
        "source": "MASt3R",
        "weights": str(weights),
        "sequence": str(sequence) if str(sequence) != "." else str(Path(args.image_dir).expanduser().resolve()),
        "stride": args.stride,
        "pairs": len(rows),
        "depth_encoding": "uint16 millimetres, 0 = invalid",
        "source_width": original_size[0] if original_size else 0,
        "source_height": original_size[1] if original_size else 0,
        "device": device,
        "note": (
            "Depth is metric up to a per-pair scale. Intended for the visualisation "
            "panel only; it is never fed back into the estimator."
        ),
    }
    (output / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")

    print(f"[done] {len(rows)} depth maps -> {output}")
    print(f"[done] index: {index_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
