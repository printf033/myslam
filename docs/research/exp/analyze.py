#!/usr/bin/env python3
"""在已跑出的结果上做分布分析与作图（不重跑 MASt3R）。

复用 /tmp/gs/tumvi_run/cache 与 stack_metric.npz，产出：
  - 每个 pair 的误差直方图参数（偏度、峰度、正态性）
  - 「层叠体积」= 重叠区中 |rel error| > tau 的像素占比
  - baseline vs 层叠 的散点图
"""
import os
import numpy as np
import torch

import mast3r.utils.path_to_dust3r  # noqa
from mast3r.model import AsymmetricMASt3R
from mast3r.image_pairs import make_pairs
from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
from dust3r.utils.image import load_images
from dust3r.utils.device import to_numpy

FR = "/tmp/gs/tumvi_run/frames"
CKPT = "/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth"
CACHE = "/tmp/gs/tumvi_run/cache"
OUT = "/tmp/gs/tumvi_run"


def build():
    paths = sorted(os.path.join(FR, f) for f in os.listdir(FR) if f.endswith(".jpg"))
    m = AsymmetricMASt3R.from_pretrained(CKPT).to("cuda").eval()
    imgs = load_images(paths, size=512, verbose=False)
    pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
    sc = sparse_global_alignment(
        paths, pairs, CACHE, m, subsample=8, desc_conf="desc_conf",
        kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=False,
        lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True, matching_conf_thr=5.0)
    return sc


def main():
    sc = build()
    cams = to_numpy(sc.get_im_poses())
    focals = to_numpy(sc.get_focals())
    pps = to_numpy(sc.get_principal_points())
    pts3d, depthmaps, confs = sc.get_dense_pts3d(clean_depth=True)
    cc0 = to_numpy(confs[0])
    H, W = cc0.shape[-2:]
    dep = [to_numpy(d).reshape(H, W) for d in depthmaps]
    pts = [to_numpy(p).reshape(H, W, 3) for p in pts3d]
    cnf = [to_numpy(c).reshape(H, W) if to_numpy(c).ndim == 1 else to_numpy(c) for c in confs]
    C = cams[:, :3, 3]

    def rel_err(i, j):
        T = cams[j]
        R, t = T[:3, :3], T[:3, 3]
        P = pts[i].reshape(-1, 3)
        Pj = (P - t) @ R
        Z = Pj[:, 2]
        ok = Z > 0.05
        f = focals[j]
        cx_, cy_ = pps[j]
        U = f * Pj[:, 0] / np.where(ok, Z, 1) + cx_
        V = f * Pj[:, 1] / np.where(ok, Z, 1) + cy_
        ui = np.round(U).astype(int)
        vi = np.round(V).astype(int)
        inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
        if inb.sum() < 500:
            return None
        ui, vi = ui[inb], vi[inb]
        z_pred, z_own = Z[inb], dep[j][vi, ui]
        good = (z_own > 0.05) & (cnf[j][vi, ui] > 3.0) & (cnf[i].reshape(-1)[inb] > 3.0)
        if good.sum() < 300:
            return None
        r = (z_pred[good] - z_own[good]) / z_own[good]
        return r

    # 每个 pair 的分布形态 + 层叠体积
    recs = []
    for i in range(len(pts)):
        for j in range(len(pts)):
            if i == j:
                continue
            r = rel_err(i, j)
            if r is None:
                continue
            b = float(np.linalg.norm(C[i] - C[j]))
            mu, sd = float(r.mean()), float(r.std())
            sk = float(((r - mu) ** 3).mean() / (sd ** 3 + 1e-12))
            ku = float(((r - mu) ** 4).mean() / (sd ** 4 + 1e-12))
            # 层叠体积：重叠区里相对深度偏差超过 tau 的像素比例
            vol = {f"frac_{t}": float((np.abs(r) > t).mean()) for t in (0.01, 0.02, 0.05, 0.10)}
            recs.append(dict(i=i, j=j, base=b, n=int(len(r)), mu=mu, sd=sd,
                             med=float(np.median(r)), mad=float(np.median(np.abs(r - np.median(r)))),
                             skew=sk, kurt=ku, **vol))

    print(f"{'i':>3}{'j':>4}{'base':>8}{'n':>7}{'mean':>9}{'sd':>9}{'med':>9}"
          f"{'skew':>8}{'kurt':>7}{'>1%':>7}{'>2%':>7}{'>5%':>7}")
    for r in sorted(recs, key=lambda r: r["base"]):
        print(f"{r['i']:>3}{r['j']:>4}{r['base']:>8.4f}{r['n']:>7}{r['mu']:>9.4f}"
              f"{r['sd']:>9.4f}{r['med']:>9.4f}{r['skew']:>8.2f}{r['kurt']:>7.2f}"
              f"{r['frac_0.01']:>7.3f}{r['frac_0.02']:>7.3f}{r['frac_0.05']:>7.3f}")

    base = np.array([r["base"] for r in recs])
    v05 = np.array([r["frac_0.05"] for r in recs])
    absmed = np.array([abs(r["med"]) for r in recs])
    print("\n=== 汇总 ===")
    print(f"pairs                 : {len(recs)}")
    print(f"baseline 范围          : {base.min():.4f} .. {base.max():.4f}")
    print(f"全局 |median| 均值     : {absmed.mean():.5f}")
    print(f"层叠体积(|r|>5%) 均值  : {v05.mean():.4f}")
    print(f"corr(base, |median|)  : {np.corrcoef(base, absmed)[0,1]:.4f}")
    print(f"corr(base, vol5%)     : {np.corrcoef(base, v05)[0,1]:.4f}")
    print(f"mean 的零均值检验      : mean(mean)={np.mean([r['mu'] for r in recs]):+.6f}"
          f"  sd(mean)={np.std([r['mu'] for r in recs]):.6f}")
    print(f"偏度/峰度均值          : {np.mean([r['skew'] for r in recs]):+.3f} / "
          f"{np.mean([r['kurt'] for r in recs]):.2f}  (正态=0 / 3)")

    np.savez(os.path.join(OUT, "analysis.npz"), cams=cams, focals=focals, pps=pps,
             recs=np.array(recs, dtype=object))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        ax[0].scatter(base, absmed, s=18)
        ax[0].set_xlabel("camera baseline"); ax[0].set_ylabel("|median rel. depth err|")
        ax[0].set_title("bias grows with baseline")
        ax[1].scatter(base, v05, s=18, color="C3")
        ax[1].set_xlabel("camera baseline"); ax[1].set_ylabel("fraction |err|>5%")
        ax[1].set_title("stacking volume")
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "baseline_vs_stacking.png"), dpi=130)
        print(f"[out] {OUT}/baseline_vs_stacking.png")
    except Exception as e:
        print("[plot skipped]", e)


if __name__ == "__main__":
    main()
