#!/usr/bin/env python3
"""跨模型验证：LingBot-Map（流式 SOTA）与 MASt3R 的层叠对照。

为什么用 LingBot-Map 验证
-------------------------
它是**本身就做流式**的前馈重建模型，且专门设计了 trajectory memory 与
long-range drift correction。如果连它也有跨视角层叠，说明「层叠是增量拼接的病」
这个结论不依赖具体模型；如果它没有，则说明层叠可被架构解决，方向要调整。

度量与 stream_vs_global.py 完全一致（跨视角相对深度分歧），
以便与 MASt3R 的数字直接可比。
"""
import argparse
import os
import sys

import numpy as np


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S, D = src - mu_s, dst - mu_d
    C = D.T @ S / len(src)
    U, d, Vt = np.linalg.svd(C)
    F = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        F[-1, -1] = -1
    R = U @ F @ Vt
    var = (S ** 2).sum() / len(src)
    s = np.trace(np.diag(d) @ F) / var if var > 0 else 1.0
    return s, R, mu_d - s * R @ mu_s


def stack_stats(cams, pts, cnf, focals, pps, min_conf=1.0, group_of=None):
    """跨视角相对深度分歧。与 MASt3R 脚本同一定义，便于横比。"""
    H, W = pts[0].shape[:2]
    recs = []
    for i in range(len(pts)):
        for j in range(len(pts)):
            if i == j:
                continue
            R, c = cams[j][:3, :3], cams[j][:3, 3]
            Pc_j = (pts[j].reshape(-1, 3) - c) @ R
            depth_j = Pc_j[:, 2].reshape(H, W)
            Pi = (pts[i].reshape(-1, 3) - c) @ R
            Z = Pi[:, 2]
            ok = Z > 0.05
            if ok.sum() < 500:
                continue
            f = focals[j]
            cx_, cy_ = pps[j]
            U = f * Pi[:, 0] / np.where(ok, Z, 1) + cx_
            V = f * Pi[:, 1] / np.where(ok, Z, 1) + cy_
            ui, vi = np.round(U).astype(int), np.round(V).astype(int)
            inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            if inb.sum() < 500:
                continue
            ui, vi = ui[inb], vi[inb]
            z_pred = Pi[inb, 2]
            z_own = depth_j[vi, ui]
            good = (z_own > 0.05) & (cnf[j][vi, ui] > min_conf) & (cnf[i].reshape(-1)[inb] > min_conf)
            if good.sum() < 300:
                continue
            r = (z_pred[good] - z_own[good]) / z_own[good]
            g = "all" if group_of is None else ("same" if group_of[i] == group_of[j] else "cross")
            recs.append(dict(i=i, j=j, n=int(good.sum()), grp=g,
                             base=float(np.linalg.norm(cams[i][:3, 3] - cams[j][:3, 3])),
                             mu=float(r.mean()), med=float(np.median(r)),
                             med_abs=float(np.median(np.abs(r))),
                             vol1=float((np.abs(r) > 0.01).mean()),
                             vol2=float((np.abs(r) > 0.02).mean()),
                             vol5=float((np.abs(r) > 0.05).mean()),
                             vol10=float((np.abs(r) > 0.10).mean())))
    return recs


def summarize(name, recs):
    if not recs:
        print(f"\n[{name}] 无有效 pair")
        return None
    med = np.array([abs(r["med"]) for r in recs])
    mabs = np.array([r.get("med_abs", abs(r["med"])) for r in recs])
    print(f"\n{'='*74}\n[{name}]  pairs={len(recs)}")
    print(f"  median(|r|) 均值 : {mabs.mean():.5f}   (中位 {np.median(mabs):.5f}, max {mabs.max():.5f})   <- 典型层叠厚度")
    print(f"  |signed med| 均值 : {med.mean():.5f}                                        <- 系统性偏置")
    print(f"  vol |r|>2% 均值 : {np.mean([r['vol2'] for r in recs]):.4f}")
    print(f"  vol |r|>5% 均值 : {np.mean([r['vol5'] for r in recs]):.4f}")
    print(f"  vol |r|>10%均值 : {np.mean([r['vol10'] for r in recs]):.4f}")
    return dict(n=len(recs), med_mean=float(med.mean()), med_max=float(med.max()),
                mabs_mean=float(mabs.mean()), mabs_max=float(mabs.max()),
                vol2=float(np.mean([r['vol2'] for r in recs])),
                vol5=float(np.mean([r['vol5'] for r in recs])),
                vol10=float(np.mean([r['vol10'] for r in recs])), recs=recs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="/tmp/gs/tumvi_run/frames")
    ap.add_argument("--model", default="/home/aaa/schoolwork/checkpoints/lingbot-map/lingbot-map-long.pt")
    ap.add_argument("--out", default="/tmp/gs/lingbot")
    ap.add_argument("--image_size", type=int, default=518)
    ap.add_argument("--keyframe_interval", type=int, default=1)
    ap.add_argument("--mode", default="streaming", choices=["streaming", "windowed"])
    ap.add_argument("--window_size", type=int, default=16)
    ap.add_argument("--overlap_size", type=int, default=8)
    args = ap.parse_args()

    import torch
    sys.path.insert(0, "/home/aaa/schoolwork/lingbot-map")
    from lingbot_map.utils.load_fn import load_and_preprocess_images
    import demo as lbdemo

    paths = sorted(os.path.join(args.images, f) for f in os.listdir(args.images) if f.endswith(".jpg"))
    print(f"[data] {len(paths)} frames")

    old_argv = sys.argv
    sys.argv = ["demo.py"]
    try:
        model = lbdemo.load_model(argparse.Namespace(
            model_path=args.model, mode=args.mode,
            image_size=args.image_size, patch_size=14,
            num_scale_frames=8, kv_cache_sliding_window=64,
            camera_num_iterations=4,
            enable_3d_rope=True, use_sdpa=False, max_frame_num=1024), torch.device("cuda"))
    finally:
        sys.argv = old_argv

    images = load_and_preprocess_images(paths, mode="crop", image_size=args.image_size,
                                        patch_size=14).to("cuda")
    print(f"[data] tensor {tuple(images.shape)}")

    dtype = torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    with torch.no_grad(), torch.amp.autocast("cuda", dtype=dtype):
        if args.mode == "streaming":
            pred = model.inference_streaming(images, keyframe_interval=args.keyframe_interval)
        else:
            pred = model.inference_windowed(images, window_size=args.window_size,
                                            overlap_size=args.overlap_size)
    print(f"[pred] keys: {list(pred.keys())}")

    from lingbot_map.utils.pose_enc import pose_encoding_to_extri_intri
    from lingbot_map.utils.geometry import closed_form_inverse_se3_general

    ext, intri = pose_encoding_to_extri_intri(pred["pose_enc"], images.shape[-2:])
    E = torch.zeros((*ext.shape[:-2], 4, 4), device=ext.device, dtype=ext.dtype)
    E[..., :3, :4] = ext
    E[..., 3, 3] = 1.0
    E = closed_form_inverse_se3_general(E)[..., :3, :4]
    cams = E[0].float().cpu().numpy() if E.dim() == 4 else E.float().cpu().numpy()
    K = intri[0].float().cpu().numpy() if intri.dim() == 4 else intri.float().cpu().numpy()
    # LinguBot 只给相机系 depth + conf，世界点需自己反投影
    # depth 实测形状 (1,S,H,W,1)；conf 为 (1,S,H,W)。batch=1 故直接 squeeze 到 (S,H,W)
    dep = pred["depth"].squeeze()
    while dep.dim() > 3:
        dep = dep[0]
    cf = pred.get("depth_conf")
    if cf is None:
        cf = pred.get("world_points_conf")
    if cf is not None:
        cf = cf.squeeze()
        while cf.dim() > 3:
            cf = cf[0]
    dep = dep.float().cpu().numpy()
    cf = cf.float().cpu().numpy() if cf is not None else np.ones_like(dep)
    S, Hd, Wd = dep.shape
    print(f"[pred] depth {dep.shape}  extrinsic {cams.shape}  intrinsic {K.shape}")

    # 每个视角：depth -> 相机系点 -> 世界点
    wp = np.zeros((S, Hd, Wd, 3), dtype=np.float32)
    vv, uu = np.mgrid[0:Hd, 0:Wd]
    for k in range(S):
        fx_, fy_ = K[k][0, 0], K[k][1, 1]
        cx_, cy_ = K[k][0, 2], K[k][1, 2]
        z = dep[k]
        Xc = (uu - cx_) / fx_ * z
        Yc = (vv - cy_) / fy_ * z
        Pc = np.stack([Xc, Yc, z], -1).reshape(-1, 3)
        R, t = cams[k][:3, :3], cams[k][:3, 3]
        wp[k] = (Pc @ R.T + t).reshape(Hd, Wd, 3)
    print(f"[pred] world points {wp.shape}  conf min={cf.min():.3f} "
          f"med={np.median(cf):.3f} p90={np.percentile(cf,90):.3f} max={cf.max():.3f}")


    focals = np.array([K[i][0, 0] for i in range(len(K))])
    pps = np.array([K[i][:2, 2] for i in range(len(K))])
    # world_points 可能带 batch 维度残留
    pts = [wp[i] for i in range(len(wp))]
    cnf = [cf[i] for i in range(len(cf))]

    thr = args.min_conf if hasattr(args, "min_conf") else 1.0
    recs = stack_stats(cams, pts, cnf, focals, pps, min_conf=thr)
    res = summarize(f"LingBot-Map/{args.mode}", recs)

    os.makedirs(args.out, exist_ok=True)
    np.savez(os.path.join(args.out, f"lingbot_{args.mode}.npz"),
             cams=cams, focals=focals, pps=pps,
             recs=np.array(recs, dtype=object) if recs else np.array([]))
    print(f"\n[out] {args.out}/lingbot_{args.mode}.npz")


if __name__ == "__main__":
    main()
