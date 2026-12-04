#!/usr/bin/env python3
"""多窗口扩样本：把「单点数字」变成「分布」。

对同一序列取多个互不重叠的时间窗（不同运动段），每窗独立跑
global / stream 两种范式，报告跨窗的分布（mean ± std），
并导出可视化所需的数据。

为什么要多窗口
--------------
单窗口的层叠体积只说明「这一段是这个数」。审稿人会问：
换一段呢？换运动模式呢？只有给出跨窗分布，才能说
「层叠是这个范式的稳定属性」。
"""
import argparse
import json
import os

import numpy as np


def prepare_window(args, name, start, count, step):
    """TUM VI 鱼眼 -> 虚拟针孔，写到 <out>/<name>/frames"""
    import cv2

    fx, fy = 190.97847715128717, 190.9733070521226
    cx, cy = 254.93170605935475, 256.8974428996504
    k1, k2, k3, k4 = (0.0034823894022493434, 0.0007150348452162257,
                      -0.0020532361418706202, 0.00020293673591811182)
    s = args.pinhole_scale
    fpx, fpy = fx * s, fy * s
    W = H = 512
    cxp, cyp = W / 2.0, H / 2.0

    xs = (np.arange(W, dtype=np.float64) - cxp) / fpx
    ys = (np.arange(H, dtype=np.float64) - cyp) / fpy
    gx, gy = np.meshgrid(xs, ys)
    r = np.hypot(gx, gy)
    theta = np.arctan(r)
    t2 = theta * theta
    td = theta * (1 + k1 * t2 + k2 * t2**2 + k3 * t2**3 + k4 * t2**4)
    safe = np.where(r > 1e-12, r, 1.0)
    mx = np.where(r > 1e-12, fx * td * gx / safe + cx, cx).astype(np.float32)
    my = np.where(r > 1e-12, fy * td * gy / safe + cy, cy).astype(np.float32)

    src = os.path.join(args.tumvi, "mav0", "cam0", "data")
    names = sorted(os.listdir(src))
    sel = names[start: start + count * step: step]
    outdir = os.path.join(args.out, name, "frames")
    os.makedirs(outdir, exist_ok=True)
    for n in sel:
        im = cv2.imread(os.path.join(src, n), cv2.IMREAD_UNCHANGED)
        if im is None:
            continue
        f = im.astype(np.float32)
        hi = np.percentile(f, 99.5)
        if hi <= 0:
            hi = float(f.max()) or 1.0
        g8 = np.clip(f / hi * 255.0, 0, 255).astype(np.uint8)
        und = cv2.remap(g8, mx, my, interpolation=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        cv2.imwrite(os.path.join(outdir, n.replace(".png", ".jpg")),
                    cv2.cvtColor(und, cv2.COLOR_GRAY2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
    return outdir, [n for n in sel]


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
    H, W = pts[0].shape[:2]
    recs = []
    for i in range(len(pts)):
        for j in range(len(pts)):
            if i == j:
                continue
            R, c = cams[j][:3, :3], cams[j][:3, 3]
            dj = ((pts[j].reshape(-1, 3) - c) @ R)[:, 2].reshape(H, W)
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
            zp, zo = Pi[inb, 2], dj[vi, ui]
            good = (zo > 0.05) & (cnf[j][vi, ui] > min_conf) & (cnf[i].reshape(-1)[inb] > min_conf)
            if good.sum() < 300:
                continue
            r = (zp[good] - zo[good]) / zo[good]
            g = "all" if group_of is None else ("same" if group_of[i] == group_of[j] else "cross")
            recs.append(dict(i=i, j=j, grp=g, n=int(good.sum()),
                             base=float(np.linalg.norm(cams[i][:3, 3] - cams[j][:3, 3])),
                             med_abs=float(np.median(np.abs(r))),
                             med=float(np.median(r)),
                             vol5=float((np.abs(r) > 0.05).mean()),
                             vol10=float((np.abs(r) > 0.10).mean())))
    return recs


def agg(recs, key="med_abs"):
    if not recs:
        return dict(n=0, mean=float("nan"), std=float("nan"), med=float("nan"))
    v = np.array([r[key] for r in recs])
    return dict(n=len(v), mean=float(v.mean()), std=float(v.std()), med=float(np.median(v)))


def run_mast3r(args, frames, mode, model, tag):
    import torch
    import mast3r.utils.path_to_dust3r  # noqa
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_numpy

    paths = sorted(os.path.join(frames, f) for f in os.listdir(frames) if f.endswith(".jpg"))
    cache = os.path.join(args.out, tag, f"cache_{mode}")
    os.makedirs(cache, exist_ok=True)

    def build(sp, ck, si):
        imgs = load_images(sp, size=512, verbose=False)
        pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
        sc = sparse_global_alignment(
            sp, pairs, ck, model, subsample=8, desc_conf="desc_conf",
            kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=si,
            lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
            matching_conf_thr=5.0)
        cams = to_numpy(sc.get_im_poses())
        foc = to_numpy(sc.get_focals())
        pps = to_numpy(sc.get_principal_points())
        p3, _, cf = sc.get_dense_pts3d(clean_depth=True)
        h, w = to_numpy(cf[0]).shape[-2:]
        pts = [to_numpy(p).reshape(h, w, 3) for p in p3]
        cnf = [to_numpy(c).reshape(h, w) if to_numpy(c).ndim == 1 else to_numpy(c) for c in cf]
        return cams, pts, cnf, foc, pps

    if mode == "global":
        return build(paths, cache, False), None

    # stream：分块 + 密集点 Sim(3)
    N = len(paths)
    chunks = []
    i = 0
    while i < N:
        e = min(i + args.chunk, N)
        chunks.append(list(range(i, e)))
        if e >= N:
            break
        i = e - args.overlap

    subs = []
    for ci, ch in enumerate(chunks):
        sp = [paths[k] for k in ch]
        ck = os.path.join(args.out, tag, f"cache_stream_{mode}_{ci}")
        os.makedirs(ck, exist_ok=True)
        cams, pts, cnf, foc, pps = build(sp, ck, True)
        subs.append(dict(idx=ch, cams=cams, pts=pts, cnf=cnf, foc=foc, pps=pps))

    sims = [None]
    for ci in range(1, len(subs)):
        prev, cur = subs[ci - 1], subs[ci]
        ov = sorted(set(prev["idx"]) & set(cur["idx"]))
        S, D = [], []
        for f in ov:
            ip, ic = prev["idx"].index(f), cur["idx"].index(f)
            A = prev["pts"][ip].reshape(-1, 3)
            B = cur["pts"][ic].reshape(-1, 3)
            mA = prev["cnf"][ip].reshape(-1) > 1.0
            mB = cur["cnf"][ic].reshape(-1) > 1.0
            m = mA & mB
            if m.sum():
                D.append(A[m])
                S.append(B[m])
        if not S:
            sims.append(None)
            continue
        S = np.concatenate(S, 0)
        D = np.concatenate(D, 0)
        if len(S) > 20000:
            sel = np.random.default_rng(0).choice(len(S), 20000, replace=False)
            S, D = S[sel], D[sel]
        sims.append(umeyama(S, D))

    ac, ap, acf, afo, app, order, grp = [], [], [], [], [], [], []
    for ci, s_ in enumerate(subs):
        tr = sims[ci]
        for lk, fidx in enumerate(s_["idx"]):
            if fidx in order:
                continue
            cam = s_["cams"][lk].copy()
            p = s_["pts"][lk].copy()
            if tr is not None:
                sc_, R, t = tr
                cam[:3, 3] = sc_ * R @ cam[:3, 3] + t
                cam[:3, :3] = R @ cam[:3, :3]
                p = (sc_ * (p.reshape(-1, 3) @ R.T) + t).reshape(p.shape)
            ac.append(cam); ap.append(p); acf.append(s_["cnf"][lk])
            afo.append(s_["foc"][lk]); app.append(s_["pps"][lk])
            order.append(fidx); grp.append(ci)
    return (ac, ap, acf, afo, app), grp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tumvi", default="/home/aaa/schoolwork/data/tumvi/dataset-room1_512_16")
    ap.add_argument("--out", default="/tmp/gs/sweep")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--count", type=int, default=10)
    ap.add_argument("--step", type=int, default=2, help="帧间隔（2=0.1s）")
    ap.add_argument("--windows", default="0,300,700,1100,1500,1900,2300,2700")
    ap.add_argument("--pinhole_scale", type=float, default=0.5)
    ap.add_argument("--chunk", type=int, default=3)
    ap.add_argument("--overlap", type=int, default=1)
    ap.add_argument("--modes", default="global,stream")
    args = ap.parse_args()

    starts = [int(x) for x in args.windows.split(",")]
    print(f"[sweep] {len(starts)} windows x {args.count} frames, step={args.step}")

    import torch
    import mast3r.utils.path_to_dust3r  # noqa
    from mast3r.model import AsymmetricMASt3R
    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()

    rows = []
    for w, st in enumerate(starts):
        tag = f"w{w:02d}_{st}"
        frames, names = prepare_window(args, tag, st, args.count, args.step)
        rec = dict(window=w, start=st, first=names[0] if names else "", n_frames=len(names))
        for mode in [m for m in args.modes.split(",") if m]:
            res, grp = run_mast3r(args, frames, mode, model, tag)
            cams, pts, cnf, foc, pps = res
            cams = np.asarray(cams)
            rs = stack_stats(cams, pts, cnf, foc, pps, group_of=grp)
            a = agg(rs)
            rec[f"{mode}_med_abs"] = a["mean"]
            rec[f"{mode}_vol5"] = float(np.mean([r["vol5"] for r in rs])) if rs else float("nan")
            rec[f"{mode}_pairs"] = len(rs)
            if grp is not None:
                same = [r for r in rs if r["grp"] == "same"]
                cross = [r for r in rs if r["grp"] == "cross"]
                rec["stream_same_med_abs"] = agg(same)["mean"]
                rec["stream_cross_med_abs"] = agg(cross)["mean"]
            span = float(np.linalg.norm(cams[:, :3, 3].max(0) - cams[:, :3, 3].min(0)))
            rec[f"{mode}_span"] = span
            print(f"  [{tag}/{mode}] pairs={len(rs)} median(|r|)={a['mean']:.4f} "
                  f"vol5={rec[f'{mode}_vol5']:.4f}", flush=True)
            # 存点云与置信度，供 viz_recon.py 出图
            np.savez_compressed(os.path.join(args.out, tag, f"{mode}_poses.npz"),
                                cams=np.array(cams), focals=np.array(foc), pps=np.array(pps),
                                pts=np.stack([np.asarray(p, dtype=np.float32) for p in pts]),
                                cnf=np.stack([np.asarray(c, dtype=np.float32) for c in cnf]),
                                grp=np.array(grp) if grp is not None else np.array([]))
        rows.append(rec)

    print(f"\n{'='*100}")
    print("窗口汇总")
    print(f"{'win':>3}{'start':>7}{'global':>10}{'stream':>10}{'ratio':>8}"
          f"{'g_vol5':>9}{'s_vol5':>9}{'same':>9}{'cross':>9}")
    for r in rows:
        g = r.get("global_med_abs", float("nan"))
        s = r.get("stream_med_abs", float("nan"))
        print(f"{r['window']:>3}{r['start']:>7}{g:>10.4f}{s:>10.4f}{s/max(g,1e-9):>8.2f}"
              f"{r.get('global_vol5',0):>9.4f}{r.get('stream_vol5',0):>9.4f}"
              f"{r.get('stream_same_med_abs',0):>9.4f}{r.get('stream_cross_med_abs',0):>9.4f}")

    G = np.array([r.get("global_med_abs", np.nan) for r in rows], dtype=float)
    S = np.array([r.get("stream_med_abs", np.nan) for r in rows], dtype=float)
    ok = np.isfinite(G) & np.isfinite(S)
    if ok.sum() > 1:
        print(f"\nglobal  : mean={G[ok].mean():.4f}  std={G[ok].std():.4f}  n={ok.sum()}")
        print(f"stream  : mean={S[ok].mean():.4f}  std={S[ok].std():.4f}")
        print(f"ratio   : mean={np.mean(S[ok]/np.maximum(G[ok],1e-9)):.2f}x")
        # 配对检验：每窗独立，用符号检验
        wins = int((S[ok] > G[ok]).sum())
        print(f"符号检验: stream > global 的窗口数 = {wins}/{ok.sum()}")

    with open(os.path.join(args.out, "sweep.json"), "w") as f:
        json.dump(rows, f, indent=1, ensure_ascii=False)
    print(f"\n[out] {args.out}/sweep.json")


if __name__ == "__main__":
    main()
