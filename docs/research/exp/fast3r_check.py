#!/usr/bin/env python3
"""Fast3R（VGGT 系，CVPR 2025）跨模型验证。

Fast3R 是「一次前向处理 1000+ 图像」的批处理模型，代表与 MASt3R global 同类
的**全局批处理**范式。用它检验层叠度量是否与具体模型无关。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, "/home/aaa/schoolwork/fast3r")


def stack_stats(cams, pts, cnf, focals, pps, min_conf=1.0):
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
            recs.append(dict(i=i, j=j, n=int(good.sum()),
                             base=float(np.linalg.norm(cams[i][:3, 3] - cams[j][:3, 3])),
                             mu=float(r.mean()), med=float(np.median(r)),
                             med_abs=float(np.median(np.abs(r))),
                             vol2=float((np.abs(r) > 0.02).mean()),
                             vol5=float((np.abs(r) > 0.05).mean()),
                             vol10=float((np.abs(r) > 0.10).mean())))
    return recs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="/tmp/gs/tumvi_run/frames")
    ap.add_argument("--ckpt", default="/home/aaa/schoolwork/checkpoints/fast3r")
    ap.add_argument("--out", default="/tmp/gs/fast3r")
    ap.add_argument("--size", type=int, default=512)
    ap.add_argument("--min_conf", type=float, default=1.0)
    args = ap.parse_args()

    import torch
    from fast3r.dust3r.inference_multiview import inference
    from fast3r.dust3r.utils.image import load_images
    from fast3r.dust3r.utils.device import to_numpy
    from fast3r.utils.checkpoint_utils import load_model

    paths = sorted(os.path.join(args.images, f) for f in os.listdir(args.images) if f.endswith(".jpg"))
    print(f"[data] {len(paths)} frames")

    model, _lit = load_model(args.ckpt, device=torch.device("cuda"))
    model.eval()
    imgs = load_images(paths, size=args.size, verbose=False)
    print(f"[data] {len(imgs)} views, img {tuple(imgs[0]['img'].shape)}")

    out = inference(imgs, model, torch.device("cuda"), dtype=torch.float32, verbose=False)
    if isinstance(out, tuple):
        out = out[0]
    if isinstance(out, list):
        out = out[0]
    print(f"[pred] type: {type(out).__name__}")
    preds = out["preds"] if isinstance(out, dict) and "preds" in out else out
    print(f"[pred] keys: {list(preds.keys()) if isinstance(preds, dict) else type(preds)}")

    # Fast3R 不给位姿，但给了同一批像素在两个坐标系的点：
    #   pts3d_local[i]          : 视角 i 相机系
    #   pts3d_in_other_view[i]  : 视角 0 系（即世界系）
    # 用 Umeyama 从这对点反推每个视角的 c2w。
    def umeyama(src, dst):
        mu_s, mu_d = src.mean(0), dst.mean(0)
        S, D = src - mu_s, dst - mu_d
        Cv = D.T @ S / len(src)
        U, dd, Vt = np.linalg.svd(Cv)
        F = np.eye(3)
        if np.linalg.det(U) * np.linalg.det(Vt) < 0:
            F[-1, -1] = -1
        R = U @ F @ Vt
        var = (S ** 2).sum() / len(src)
        sc = np.trace(np.diag(dd) @ F) / var if var > 0 else 1.0
        return sc, R, mu_d - sc * R @ mu_s

    # preds 是长度 = 视角数的 list，每个元素是该视角的 dict
    if isinstance(preds, list):
        W3 = np.stack([np.squeeze(to_numpy(p_["pts3d_in_other_view"])) for p_ in preds])
        L3 = np.stack([np.squeeze(to_numpy(p_["pts3d_local"])) for p_ in preds])
        Cf = np.stack([np.squeeze(to_numpy(p_["conf"])) for p_ in preds])
    else:
        W3 = to_numpy(preds["pts3d_in_other_view"])
        L3 = to_numpy(preds["pts3d_local"])
        Cf = to_numpy(preds["conf"])
    print(f"[raw] W3 {np.asarray(W3).shape} L3 {np.asarray(L3).shape} conf {np.asarray(Cf).shape}")

    print(f"[pred] world {W3.shape}  local {L3.shape}  conf {Cf.shape}")

    S_, H_, W_ = W3.shape[:3]
    cams = np.zeros((S_, 4, 4))
    focals = np.zeros(S_)
    pps = np.tile(np.array([W_ / 2.0, H_ / 2.0]), (S_, 1))
    vv, uu = np.mgrid[0:H_, 0:W_]
    for k in range(S_):
        a = L3[k].reshape(-1, 3)
        b = W3[k].reshape(-1, 3)
        m = np.isfinite(a).all(1) & np.isfinite(b).all(1) & (Cf[k].reshape(-1) > args.min_conf)
        s_k, R, t = umeyama(a[m], b[m])
        cams[k][:3, :3] = R * s_k
        cams[k][:3, 3] = t
        cams[k][3, 3] = 1.0
        # 从 local 点反推 focal：x = (u-cx)/f*z
        zz = a[m][:, 2]
        ok = np.abs(zz) > 1e-6
        fx_est = (uu.reshape(-1)[m][ok] - W_ / 2.0) * zz[ok] / a[m][ok, 0]
        focals[k] = float(np.nanmedian(np.abs(fx_est)))
    print(f"[pred] 反推 focal 中位 {np.median(focals):.2f}   "
          f"cam0 中心 {np.round(cams[0][:3,3],4)}  camN 中心 {np.round(cams[-1][:3,3],4)}")

    P = W3
    C = cams

    recs = stack_stats(C, [P[i] for i in range(len(P))],
                       [Cf[i] for i in range(len(P))], focals, pps, args.min_conf)
    if not recs:
        print("[warn] 无有效 pair")
        return
    mabs = np.array([r["med_abs"] for r in recs])
    print(f"\n{'='*72}\n[Fast3R]  pairs={len(recs)}")
    print(f"  median(|r|) 均值 : {mabs.mean():.5f}   (中位 {np.median(mabs):.5f}, max {mabs.max():.5f})")
    print(f"  |signed med| 均值 : {np.mean([abs(r['med']) for r in recs]):.5f}")
    print(f"  vol |r|>2%  : {np.mean([r['vol2'] for r in recs]):.4f}")
    print(f"  vol |r|>5%  : {np.mean([r['vol5'] for r in recs]):.4f}")
    print(f"  vol |r|>10% : {np.mean([r['vol10'] for r in recs]):.4f}")

    os.makedirs(args.out, exist_ok=True)
    np.savez(os.path.join(args.out, "fast3r.npz"), cams=C, focals=focals, pps=pps,
             recs=np.array(recs, dtype=object))
    print(f"[out] {args.out}/fast3r.npz")


if __name__ == "__main__":
    main()
