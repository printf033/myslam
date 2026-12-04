#!/usr/bin/env python3
"""轨迹引导的稠密点云融合（TGDF）：用光流轨迹消除层叠。

算法
----
对每条光流轨迹 t，它在 k 帧里有像素 (u_i, v_i) 与对应的 MASt3R 稠密点 P_i。
几何自洽时 P_i 该重合；层叠时散开。融合位置取加权中位数：

    P*_t = weightedMedian( P_i, w_i ),   w_i = conf_i · exp(-|P_i - c|/τ)

然后把点云里 (k, v_i, u_i) 处的点替换为 P*_t。

关键：**只用像素对应（影像信息）**，深度全部来自 MASt3R。
这不涉及「光流算深度」，绕开了窄基线下同源退化。

避免循环论证
------------
用「轨迹一致性」改点、再用「轨迹一致性」评估，是自证。
所以：

1. **留出验证**：随机留 20% 轨迹不参与融合，用它们评估融合后的 3D 一致性。
   若留出轨迹也变好，说明是真纠正。
2. **独立指标**：同时报跨视角深度分歧（与前几轮同口径），
   它用的是几何投影而非轨迹，只能部分相关。

诚实的说：两个指标都不算完全独立——它们都基于「同一物理点该在同一位置」。
真正独立需要稠密真值表面，TUM VI 没有。这一点必须写进论文限制。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flow_consistency import track_tracks, load_poses_npz


def collect_track_points(tracks, poses, crop_top=64):
    """把每条轨迹转成 [(k, vi, ui, P, conf), ...]"""
    pts = poses["pts"]
    cnf = poses["cnf"]
    N, Hm, Wm = pts.shape[:3]
    out = {}
    for tid, tr in tracks.items():
        items = []
        for (k, u, v) in tr:
            if k >= N:
                continue
            ui = int(round(u))
            vi = int(round(v)) - crop_top
            if not (0 <= ui < Wm and 0 <= vi < Hm):
                continue
            p = pts[k][vi, ui]
            if not np.all(np.isfinite(p)):
                continue
            items.append((k, vi, ui, np.asarray(p, float), float(cnf[k][vi, ui])))
        if len(items) >= 3:
            out[tid] = items
    return out


def fuse_track(items, tau=0.15):
    """返回融合位置 P* 与残差（融合前的散布）"""
    P = np.array([it[3] for it in items])
    C = np.array([it[4] for it in items])
    c = np.median(P, axis=0)
    d = np.linalg.norm(P - c, axis=1)
    ref = max(float(np.median(np.linalg.norm(P - items[0][3], axis=1))), 1e-6)
    w = np.maximum(C, 1e-6) * np.exp(-d / (tau * ref + 1e-9))
    # 加权中位数（逐坐标）
    Pw = np.zeros(3)
    for ax in range(3):
        o = np.argsort(P[:, ax])
        cw = np.cumsum(w[o])
        if cw[-1] <= 0:
            Pw[ax] = c[ax]
        else:
            Pw[ax] = P[o][np.searchsorted(cw, 0.5 * cw[-1])][ax]
    return Pw, float(np.median(d) / ref)


def spread_of(items):
    P = np.array([it[3] for it in items])
    c = np.median(P, axis=0)
    d = np.linalg.norm(P - c, axis=1)
    ref = max(float(np.median(np.linalg.norm(P - items[0][3], axis=1))), 1e-6)
    return float(np.median(d) / ref)


def apply_fusion(poses, fused_map, copy=True):
    """把融合结果写回点云。fused_map: {(k,vi,ui): P*}"""
    z = dict(poses)
    pts = poses["pts"].copy() if copy else poses["pts"]
    hit = 0
    for (k, vi, ui), P in fused_map.items():
        pts[k][vi, ui] = P.astype(pts.dtype)
        hit += 1
    z["pts"] = pts
    return z, hit


def stack_metric(poses, min_conf=1.5, max_pairs=60, stride_pix=4):
    """跨视角相对深度分歧（与前几轮同口径，独立于光流轨迹）"""
    pts, cnf = poses["pts"], poses["cnf"]
    cams, foc, pps = poses["cams"], poses["focals"], poses["pps"]
    N, Hm, Wm = pts.shape[:3]
    # 3D 点是世界系；投影用位姿把 j 的点转到 i 的相机系不方便（MASt3R 点已是世界系），
    # 这里改为：把 j 的点投到 i 的像素，与 i 在该像素的深度比较
    vals = []
    pairs = [(i, j) for i in range(N) for j in range(N) if i != j][:max_pairs]
    for (i, j) in pairs:
        R = cams[i][:3, :3]
        c = cams[i][:3, 3]
        Pj = pts[j][::stride_pix, ::stride_pix].reshape(-1, 3)
        Cfj = cnf[j][::stride_pix, ::stride_pix].reshape(-1)
        if len(Pj) < 500:
            continue
        Pc = (Pj - c) @ R
        Z = Pc[:, 2]
        ok = Z > 0.05
        if ok.sum() < 200:
            continue
        f = foc[i]
        cx_, cy_ = pps[i]
        U = f * Pc[:, 0] / np.where(ok, Z, 1) + cx_
        V = f * Pc[:, 1] / np.where(ok, Z, 1) + cy_
        ui = np.round(U).astype(int)
        vi = np.round(V).astype(int)
        inb = ok & (ui >= 0) & (ui < Wm) & (vi >= 0) & (vi < Hm)
        if inb.sum() < 200:
            continue
        # i 在该像素的深度
        Zi = ((pts[i][vi[inb], ui[inb]] - c) @ R)[:, 2]
        Cf_i = cnf[i][vi[inb], ui[inb]]
        good = (Zi > 0.05) & (Cf_i > min_conf) & (Cfj[inb] > min_conf)
        if good.sum() < 150:
            continue
        zj = Z[inb][good]
        zi = Zi[good]
        r = (zj - zi) / zi
        vals.append(np.median(np.abs(r)))
    if not vals:
        return float("nan")
    return float(np.median(vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--min-len", type=int, default=4)
    ap.add_argument("--holdout", type=float, default=0.2)
    ap.add_argument("--tau", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    frames = sorted(os.path.join(args.run, "frames", f)
                    for f in os.listdir(os.path.join(args.run, "frames"))
                    if f.endswith(".jpg"))
    print(f"[data] {args.run}  {len(frames)} 帧")

    tracks = track_tracks(frames, args.min_len)
    print(f"[flow] {len(tracks)} 条轨迹")

    rng = np.random.default_rng(args.seed)
    tids = sorted(tracks)
    n_hold = int(len(tids) * args.holdout)
    perm = rng.permutation(len(tids))
    hold = {tids[i] for i in perm[:n_hold]}
    fit = {tids[i] for i in perm[n_hold:]}
    print(f"       拟合 {len(fit)} 条 / 留出 {len(hold)} 条")

    for mode in ("global", "stream"):
        poses = load_poses_npz(args.run, mode)
        if poses is None:
            continue
        tp = collect_track_points(tracks, poses)
        print(f"\n{'='*72}\n[{mode}]  可用轨迹 {len(tp)}")

        # 融合（只用 fit 集）
        fused = {}
        for tid in fit:
            items = tp.get(tid)
            if not items:
                continue
            Pstar, _ = fuse_track(items, args.tau)
            for (k, vi, ui, _, _) in items:
                fused[(k, vi, ui)] = Pstar

        poses_f, hit = apply_fusion(poses, fused)
        print(f"  融合写入 {hit} 个像素")

        # 1) 层叠度量（几何，独立于轨迹）
        m0 = stack_metric(poses)
        m1 = stack_metric(poses_f)
        print(f"  跨视角深度分歧 median(|r|):  {m0:.4f}  ->  {m1:.4f}   "
              f"({'↓' if m1 < m0 else '↑'} {abs(m0-m1)/max(m0,1e-9)*100:.0f}%)")

        # 2) 留出验证（轨迹 3D 一致性，但用没参与融合的轨迹）
        s_fit0 = [spread_of(tp[t]) for t in fit if t in tp]
        s_fit1 = [spread_of([(k, vi, ui, fused.get((k, vi, ui), P), c)
                             for (k, vi, ui, P, c) in tp[t]]) for t in fit if t in tp]
        s_h0 = [spread_of(tp[t]) for t in hold if t in tp]
        s_h1 = [spread_of([(k, vi, ui, fused.get((k, vi, ui), P), c)
                           for (k, vi, ui, P, c) in tp[t]]) for t in hold if t in tp]
        if s_fit0 and s_h0:
            print(f"  拟合集轨迹散布 : {np.median(s_fit0):.4f} -> {np.median(s_fit1):.4f}")
            print(f"  留出集轨迹散布 : {np.median(s_h0):.4f} -> {np.median(s_h1):.4f}  "
                  f"({'改善' if np.median(s_h1) < np.median(s_h0) else '未改善'})")


if __name__ == "__main__":
    main()
