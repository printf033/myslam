#!/usr/bin/env python3
"""TUM VI room1 → MASt3R 可消费的透视图像 + 层叠度量实验。

两个阶段：
  1. prepare : equidistant 鱼眼 → 虚拟针孔（pinholeScale），存 8bit RGB
  2. measure : 跑 MASt3R，算「跨视角深度分歧」= 层叠厚度的直接度量

层叠度量为什么这样定义
----------------------
MASt3R 给每个视角一张 dense 点云（世界系）和一组相机位姿。若几何是自洽的，
把视角 i 的点云转到视角 j 的相机系后，其深度应当等于 j 自己预测的深度。
二者之差沿视线方向的分布，就是「同一块表面被建成了多厚」。
这个量**不需要真值**，因此在任意数据上可算，可以作为论文的自监督硬指标。
"""
import argparse
import os
import sys

import numpy as np


def prepare(args):
    import cv2

    # TUM VI cam0 官方标定（config/tum_vi.lua）
    fx, fy = 190.97847715128717, 190.9733070521226
    cx, cy = 254.93170605935475, 256.8974428996504
    k1, k2, k3, k4 = (0.0034823894022493434, 0.0007150348452162257,
                      -0.0020532361418706202, 0.00020293673591811182)
    s = args.pinhole_scale
    fpx, fpy = fx * s, fy * s
    W = H = 512
    cxp, cyp = W / 2.0, H / 2.0

    # 虚拟针孔像素 -> 原始鱼眼像素 的采样表
    xs = (np.arange(W, dtype=np.float64) - cxp) / fpx
    ys = (np.arange(H, dtype=np.float64) - cyp) / fpy
    gx, gy = np.meshgrid(xs, ys)
    r = np.hypot(gx, gy)
    theta = np.arctan(r)
    t2 = theta * theta
    theta_d = theta * (1 + k1 * t2 + k2 * t2**2 + k3 * t2**3 + k4 * t2**4)
    safe = np.where(r > 1e-12, r, 1.0)
    mx = fx * theta_d * gx / safe + cx
    my = fy * theta_d * gy / safe + cy
    mx = np.where(r > 1e-12, mx, cx).astype(np.float32)
    my = np.where(r > 1e-12, my, cy).astype(np.float32)

    src = os.path.join(args.tumvi, "mav0", "cam0", "data")
    names = sorted(os.listdir(src))
    sel = names[args.start: args.start + args.count]
    outdir = args.out
    os.makedirs(outdir, exist_ok=True)

    for n in sel:
        im = cv2.imread(os.path.join(src, n), cv2.IMREAD_UNCHANGED)
        if im is None:
            continue
        # 16bit -> 8bit，按 99.5 分位拉伸（TUM VI 有少量过曝点会压暗整幅）
        f = im.astype(np.float32)
        hi = np.percentile(f, 99.5)
        if hi <= 0:
            hi = float(f.max()) or 1.0
        g8 = np.clip(f / hi * 255.0, 0, 255).astype(np.uint8)
        und = cv2.remap(g8, mx, my, interpolation=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        rgb = cv2.cvtColor(und, cv2.COLOR_GRAY2BGR)
        cv2.imwrite(os.path.join(outdir, n.replace(".png", ".jpg")), rgb,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])

    print(f"[prepare] {len(sel)} frames -> {outdir}  (f'={fpx:.2f}, theta_max={np.degrees(np.arctan(cxp/fpx)):.1f} deg)")
    print(f"[prepare] first={sel[0]}  last={sel[-1]}")


def measure(args):
    import torch
    import mast3r.utils.path_to_dust3r  # noqa: F401
    from mast3r.model import AsymmetricMASt3R
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_numpy

    imgs_paths = sorted(
        os.path.join(args.images, f) for f in os.listdir(args.images) if f.endswith(".jpg"))
    print(f"[measure] {len(imgs_paths)} images")

    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()
    imgs = load_images(imgs_paths, size=512, verbose=False)
    pairs = make_pairs(imgs, scene_graph=args.scene_graph, prefilter=None, symmetrize=True)
    print(f"[measure] {len(pairs)} pairs ({args.scene_graph})")

    cache = os.path.join(args.out, "cache")
    os.makedirs(cache, exist_ok=True)
    scene = sparse_global_alignment(
        imgs_paths, pairs, cache, model, subsample=8, desc_conf="desc_conf",
        kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=False,
        lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True, matching_conf_thr=5.0)

    cams = to_numpy(scene.get_im_poses())          # cam2world, (N,4,4)
    K = to_numpy(scene.get_intrinsics()) if hasattr(scene, "get_intrinsics") else None
    pts3d, depthmaps, confs = scene.get_dense_pts3d(clean_depth=True)
    pts = [to_numpy(p) for p in pts3d]
    cnf = [to_numpy(c) for c in confs]

    focals = to_numpy(scene.get_focals())
    pps = to_numpy(scene.get_principal_points())

    H = W = None
    dep, dep_out = [], []
    for d, cc in zip(depthmaps, confs):
        a = to_numpy(d)
        h, w = to_numpy(cc).shape[-2:]
        H, W = h, w
        dep.append(a.reshape(h, w) if a.ndim == 1 else a)
    pts = [to_numpy(p).reshape(H, W, 3) if to_numpy(p).ndim == 2 else to_numpy(p) for p in pts3d]
    cnf = [to_numpy(c).reshape(H, W) if to_numpy(c).ndim == 1 else to_numpy(c) for c in confs]

    def to_cam(i, j):
        """视角 i 的点云转到视角 j 相机系"""
        T_j = cams[j]
        R, t = T_j[:3, :3], T_j[:3, 3]
        P = pts[i].reshape(-1, 3)
        return (P - t) @ R          # world -> cam_j, 因为 R 是 cam->world

    rows = []
    for i in range(len(pts)):
        for j in range(len(pts)):
            if i == j:
                continue
            Pj = to_cam(i, j)
            Z = Pj[:, 2]
            valid = Z > 0.05
            if valid.sum() < 500:
                continue
            f, (cx_, cy_) = focals[j], pps[j]
            U = f * Pj[:, 0] / np.where(valid, Z, 1) + cx_
            V = f * Pj[:, 1] / np.where(valid, Z, 1) + cy_
            ui, vi = np.round(U).astype(int), np.round(V).astype(int)
            inb = valid & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            if inb.sum() < 500:
                continue
            ui, vi = ui[inb], vi[inb]
            z_pred = Z[inb]
            z_own = dep[j][vi, ui]
            c_j = cnf[j][vi, ui]
            c_i = cnf[i].reshape(-1)[inb]
            good = (z_own > 0.05) & (c_j > args.min_conf) & (c_i > args.min_conf)
            if good.sum() < 300:
                continue
            # 相对深度分歧：层叠厚度 / 距离（无量纲，可跨场景比较）
            rel = (z_pred[good] - z_own[good]) / z_own[good]
            rows.append(dict(i=i, j=j, n=int(good.sum()),
                             med=np.median(rel), p90=np.percentile(np.abs(rel), 90),
                             mad=np.median(np.abs(rel - np.median(rel)))))

    print("\n=== 跨视角深度分歧（层叠厚度，相对量）===")
    print(f"{'i':>3} {'j':>3} {'n':>7} {'median':>9} {'P90|.|':>9} {'MAD':>9}")
    for r in rows:
        print(f"{r['i']:>3} {r['j']:>3} {r['n']:>7} {r['med']:>9.4f} {r['p90']:>9.4f} {r['mad']:>9.4f}")

    if rows:
        med = np.array([r["med"] for r in rows])
        p90 = np.array([r["p90"] for r in rows])
        print(f"\n[汇总] pairs={len(rows)}  median-of-medians={np.median(med):.4f}"
              f"  mean-P90|.|={p90.mean():.4f}")
        # 基线越大越准？按相机中心距离排序看趋势
        C = cams[:, :3, 3]
        print("\n=== 基线 vs 层叠 ===")
        print(f"{'i':>3} {'j':>3} {'baseline':>9} {'median':>9}")
        for r in sorted(rows, key=lambda r: np.linalg.norm(C[r['i']] - C[r['j']])):
            b = np.linalg.norm(C[r["i"]] - C[r["j"]])
            print(f"{r['i']:>3} {r['j']:>3} {b:>9.4f} {r['med']:>9.4f}")

    np.savez(os.path.join(args.out, "stack_metric.npz"),
             cams=cams, focals=focals, pps=pps, rows=np.array(rows, dtype=object))
    print(f"\n[out] {os.path.join(args.out,'stack_metric.npz')}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stage", choices=["prepare", "measure"])
    ap.add_argument("--tumvi", default="/home/aaa/schoolwork/data/tumvi/dataset-room1_512_16")
    ap.add_argument("--out", default="/tmp/gs/tumvi_run")
    ap.add_argument("--images", default="/tmp/gs/tumvi_run/frames")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--start", type=int, default=200)
    ap.add_argument("--count", type=int, default=10)
    ap.add_argument("--pinhole_scale", type=float, default=0.5)
    ap.add_argument("--scene_graph", default="complete")
    ap.add_argument("--min_conf", type=float, default=3.0)
    args = ap.parse_args()

    if args.stage == "prepare":
        prepare(args)
    else:
        measure(args)


if __name__ == "__main__":
    main()
