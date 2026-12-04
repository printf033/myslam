#!/usr/bin/env python3
"""重建效果可视化：点云 + 相机轨迹 + 层叠热图。

产出三张图（PNG，无需 GUI）：
  1. 点云侧视图：batch vs stream 并排，肉眼可见"多层墙"
  2. 层叠热图：把视角 i 的点投到视角 j，按 |相对深度误差| 上色
  3. 跨视角误差分布直方图

用法：
  python viz_recon.py --run /tmp/gs/sweep/w04_1500 --tag w04_1500
"""
import argparse
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401


def load_run(run, tag):
    out = {}
    for mode in ("global", "stream"):
        p = os.path.join(run, f"{mode}_poses.npz")
        if os.path.exists(p):
            out[mode] = dict(np.load(p, allow_pickle=True))
    return out


def err_map(cams, pts, cnf, focals, pps, i, j, min_conf=1.0):
    """视角 i 的点投到 j，返回 (H,W) 的相对深度误差图 + 覆盖 mask"""
    H, W = pts[0].shape[:2]
    R, c = cams[j][:3, :3], cams[j][:3, 3]
    dj = ((pts[j].reshape(-1, 3) - c) @ R)[:, 2].reshape(H, W)
    Pi = (pts[i].reshape(-1, 3) - c) @ R
    Z = Pi[:, 2]
    ok = Z > 0.05
    f = focals[j]
    cx_, cy_ = pps[j]
    U = f * Pi[:, 0] / np.where(ok, Z, 1) + cx_
    V = f * Pi[:, 1] / np.where(ok, Z, 1) + cy_
    ui, vi = np.round(U).astype(int), np.round(V).astype(int)
    inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
    emap = np.full(H * W, np.nan, dtype=np.float32)
    if inb.sum() < 100:
        return None, None
    sel = np.where(inb)[0]
    z_own = dj[vi[sel], ui[sel]]
    good = (z_own > 0.05) & (cnf[j][vi[sel], ui[sel]] > min_conf) & (cnf[i].reshape(-1)[sel] > min_conf)
    sel, z_own = sel[good], z_own[good]
    if len(sel) < 100:
        return None, None
    rel = (Z[sel] - z_own) / z_own
    emap[vi[sel] * W + ui[sel]] = rel
    return emap.reshape(H, W), None


def plot_pointcloud(ax, cams, pts, cnf, thr=1.0, maxpts=120000, title=""):
    """三视图点云：沿 camera-up 方向看，最能看到层叠"""
    P = np.concatenate([p.reshape(-1, 3) for p in pts], 0)
    C = np.concatenate([c.reshape(-1) for c in cnf], 0)
    m = np.isfinite(P).all(1) & (C > thr)
    P = P[m]
    if len(P) > maxpts:
        idx = np.random.default_rng(0).choice(len(P), maxpts, replace=False)
        P = P[idx]
    cen = P.mean(0)
    P = P - cen
    # 按深度上色（能看出前后分层）
    order = np.argsort(np.linalg.norm(P, axis=1))
    P = P[order]
    ax.scatter(P[::2, 0], P[::2, 1], P[::2, 2], s=0.8, c=P[::2, 2],
               cmap="viridis", alpha=0.5, linewidths=0)
    cc = np.array([c[:3, 3] for c in cams]) - cen
    ax.plot(cc[:, 0], cc[:, 1], cc[:, 2], "r-", lw=2)
    ax.scatter(cc[:, 0], cc[:, 1], cc[:, 2], c="red", s=25)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.tick_params(labelsize=6)
    try:
        ax.set_box_aspect([1, 1, 1])
    except Exception:
        pass
    return len(P)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--pair", default="0,5", help="层叠热图用哪一对 (i,j)")
    args = ap.parse_args()

    tag = args.tag or os.path.basename(args.run.rstrip("/"))
    out = args.out or os.path.join(args.run, "viz")
    os.makedirs(out, exist_ok=True)

    runs = load_run(args.run, tag)
    if not runs:
        print(f"[err] {args.run} 下没有 *_poses.npz")
        return

    # ---------- 图1：点云并排 ----------
    n = len(runs)
    fig = plt.figure(figsize=(6 * n, 6))
    for k, (mode, d) in enumerate(runs.items()):
        ax = fig.add_subplot(1, n, k + 1, projection="3d")
        npts = plot_pointcloud(ax, d["cams"], d["pts"], d["cnf"], title=f"{tag} / {mode}")
        print(f"[viz] {mode}: {npts} pts, span={np.ptp(d['cams'][:, :3, 3], axis=0).round(3)}")
    fig.tight_layout()
    p1 = os.path.join(out, f"{tag}_pointcloud.png")
    fig.savefig(p1, dpi=140)
    plt.close(fig)
    print(f"[out] {p1}")

    # ---------- 图2：层叠热图 ----------
    def best_pair(d):
        nf = len(d["pts"])
        best, bm = (0, min(1, nf - 1)), -1
        for ii in range(nf):
            for jj in range(nf):
                if ii == jj:
                    continue
                em, _ = err_map(d["cams"], d["pts"], d["cnf"],
                                d["focals"], d["pps"], ii, jj)
                if em is None:
                    continue
                v = np.isfinite(em).sum()
                if v > bm:
                    bm, best = v, (ii, jj)
        return best, bm

    if args.pair == "auto":
        picks = {mode: best_pair(d) for mode, d in runs.items()}
        for mode, (pr, cnt) in picks.items():
            print(f"[viz] {mode}: 最佳视角对 {pr}  valid={cnt}")
    else:
        pr = tuple(int(x) for x in args.pair.split(","))
        picks = {mode: (pr, -1) for mode in runs}
    fig, axes = plt.subplots(1, len(runs), figsize=(5 * len(runs), 4.6))
    if len(runs) == 1:
        axes = [axes]
    for ax, (mode, d) in zip(axes, runs.items()):
        nf = len(d["pts"])
        ii, jj = picks[mode][0]
        ii, jj = min(ii, nf - 1), min(jj, nf - 1)
        em, _ = err_map(d["cams"], d["pts"], d["cnf"], d["focals"], d["pps"], ii, jj)
        if em is None:
            ax.text(0.5, 0.5, "no valid overlap", ha="center")
            ax.set_axis_off()
            continue
        m = np.isfinite(em)
        emm = np.ma.masked_invalid(np.clip(em, -0.3, 0.3))
        cmap = plt.get_cmap("coolwarm").copy()
        cmap.set_bad("#d9d9d9")
        im = ax.imshow(emm, cmap=cmap, vmin=-0.3, vmax=0.3, interpolation="nearest")
        v = em[m]
        med = float(np.median(np.abs(v))) if len(v) else float("nan")
        frac = float(np.mean(np.abs(v) > 0.05)) if len(v) else float("nan")
        ax.set_title(f"{mode}  view {ii}->{jj}   valid={m.mean()*100:.0f}%\n"
                     f"median|r|={med:.3f}   area>5%={frac:.2f}", fontsize=9)
        ax.set_axis_off()
        fig.colorbar(im, ax=ax, fraction=0.045, pad=0.02)
    fig.tight_layout()
    p2 = os.path.join(out, f"{tag}_stackheat.png")
    fig.savefig(p2, dpi=140)
    plt.close(fig)
    print(f"[out] {p2}")

    # ---------- 图3：误差分布 ----------
    fig, ax = plt.subplots(figsize=(7, 4))
    for mode, d in runs.items():
        vals = []
        nf = len(d["pts"])
        for ii in range(min(nf, 6)):
            for jj in range(min(nf, 6)):
                if ii == jj:
                    continue
                em, _ = err_map(d["cams"], d["pts"], d["cnf"], d["focals"], d["pps"], ii, jj)
                if em is not None:
                    v = em[np.isfinite(em)]
                    if len(v):
                        vals.append(np.abs(v))
        if not vals:
            continue
        v = np.concatenate(vals)
        v = v[np.isfinite(v)]
        ax.hist(np.clip(v, 0, 1.0), bins=80, alpha=0.55, label=f"{mode}  (median={np.median(v):.3f})",
                density=True)
    ax.set_xlabel("|relative depth error|  (clipped at 1.0)")
    ax.set_ylabel("density")
    ax.set_yscale("log")
    ax.legend()
    ax.set_title(f"{tag}: cross-view depth disagreement")
    fig.tight_layout()
    p3 = os.path.join(out, f"{tag}_hist.png")
    fig.savefig(p3, dpi=140)
    plt.close(fig)
    print(f"[out] {p3}")


if __name__ == "__main__":
    main()
