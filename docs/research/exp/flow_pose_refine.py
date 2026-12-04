#!/usr/bin/env python3
"""光流引导的位姿精化（Flow-Guided Pose Refinement, FGPR）。

为什么改位姿而不是改点云
------------------------
第十二轮已证明：用 mocap 真值位姿时，MASt3R 的稠密点云几乎不层叠（法向厚度 0.23 m）；
换成估计位姿就炸开（0.60–0.84 m）。**层叠来自位姿，不来自几何预测。**

所以光流该做的是：用「这些像素是同一物理点」这条稀疏约束去**修位姿**。
位姿一改，整帧的稠密点云跟着变好——这才是「稀疏纠正稠密」。

为什么覆盖率不再是问题
----------------------
直接改点云时，247 条轨迹只能触及 985 个像素（0.05%）。
但改位姿时，**一个位姿修正影响该帧的全部 196 万像素**。

算法
----
1. 光流轨迹 t 在 k 帧的像素 (u,v) 处取 MASt3R 稠密点 P_t,k（世界系，已含位姿）
2. 每条轨迹的融合位置 P*_t 作为该物理点的目标位置
3. 优化每帧的位姿修正 ΔT_k，使  ΔT_k · P_t,k  ≈  P*_t
4. 把修正施加回点云：pts'[k] = ΔT_k · pts[k]

这是 gauge-free 的位姿-only BA，固定第 0 帧（ΔT_0 = I）。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flow_consistency import track_tracks, load_poses_npz
from flow_fusion import collect_track_points, stack_metric


def so3_exp(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def refine_poses(tp, n_frames, holdout=set(), tau=0.15, max_iter=60, verbose=True):
    """位姿-only BA。返回 {k: (R, t)} 修正量（第 0 帧为 I）。

    残差：对每条轨迹的每个观测 (k, P)，ΔT_k P 应等于该轨迹的融合位置 P*。
    只用非留出轨迹构残差；留出轨迹仅用于评估。
    """
    from scipy.optimize import least_squares

    # 1) 每条轨迹算融合位置（只用 fit 集）
    targets = {}
    obs = []          # (tid, k, P)
    for tid, items in tp.items():
        if tid in holdout:
            continue
        P = np.array([it[3] for it in items])
        C = np.array([it[4] for it in items])
        c = np.median(P, axis=0)
        d = np.linalg.norm(P - c, axis=1)
        ref = max(float(np.median(d)), 1e-6)
        w = np.maximum(C, 1e-6) * np.exp(-d / (tau * ref + 1e-9))
        Pw = np.zeros(3)
        for ax in range(3):
            o = np.argsort(P[:, ax])
            cw = np.cumsum(w[o])
            Pw[ax] = P[o][np.searchsorted(cw, 0.5 * cw[-1])][ax] if cw[-1] > 0 else c[ax]
        targets[tid] = Pw
        for (k, vi, ui, p, _c) in items:
            obs.append((tid, k, np.asarray(p, float)))

    if verbose:
        print(f"    观测 {len(obs)} 条，轨迹 {len(targets)} 条")
    if not obs:
        return None

    # 2) 参数化：每帧 6 维（第 0 帧固定）
    free = list(range(1, n_frames))
    idx = {k: i for i, k in enumerate(free)}
    x0 = np.zeros(6 * len(free))

    def unpack(x):
        Ts = {0: (np.eye(3), np.zeros(3))}
        for k in free:
            w = x[6 * idx[k]: 6 * idx[k] + 3]
            t = x[6 * idx[k] + 3: 6 * idx[k] + 6]
            Ts[k] = (so3_exp(w), t)
        return Ts

    def resid(x):
        Ts = unpack(x)
        r = np.empty(3 * len(obs))
        for n, (tid, k, P) in enumerate(obs):
            R, t = Ts[k]
            q = R @ P + t
            r[3 * n: 3 * n + 3] = q - targets[tid]
        return r

    solver = least_squares(resid, x0, method="lm", max_nfev=max_iter,
                           xtol=1e-10, ftol=1e-10)
    Ts = unpack(solver.x)
    if verbose:
        r0 = resid(x0)
        print(f"    残差 RMS: {np.sqrt(np.mean(r0**2)):.5f} -> "
              f"{np.sqrt(np.mean(solver.fun**2)):.5f}   (nfev={solver.nfev})")
    return Ts, targets


def apply_pose_fix(poses, Ts):
    """把位姿修正施加到点云：pts'[k] = R_k pts[k] + t_k"""
    pts = poses["pts"].copy()
    cams = poses["cams"].copy()
    N = len(pts)
    for k in range(N):
        if k not in Ts:
            continue
        R, t = Ts[k]
        pts[k] = (R @ pts[k].reshape(-1, 3).T).T.reshape(pts[k].shape) + t
        # 位姿同步修正（c2w）：T' = ΔT · T
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t
        cams[k] = T @ cams[k]
    z = dict(poses)
    z["pts"] = pts
    z["cams"] = cams
    return z


def track_spread_mean(tp, hold, fused_map=None):
    from flow_fusion import spread_of
    vals = []
    for tid in hold:
        items = tp.get(tid)
        if not items:
            continue
        if fused_map is not None:
            items = [(k, vi, ui, fused_map.get((k, vi, ui), P), c)
                     for (k, vi, ui, P, c) in items]
        vals.append(spread_of(items))
    return float(np.median(vals)) if vals else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--min-len", type=int, default=4)
    ap.add_argument("--holdout", type=float, default=0.2)
    ap.add_argument("--tau", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-iter", type=int, default=60)
    args = ap.parse_args()

    frames = sorted(os.path.join(args.run, "frames", f)
                    for f in os.listdir(os.path.join(args.run, "frames"))
                    if f.endswith(".jpg"))
    tracks = track_tracks(frames, args.min_len)
    print(f"[flow] {len(tracks)} 条轨迹")

    rng = np.random.default_rng(args.seed)
    tids = sorted(tracks)
    perm = rng.permutation(len(tids))
    n_hold = int(len(tids) * args.holdout)
    hold = {tids[i] for i in perm[:n_hold]}
    print(f"       留出 {len(hold)} 条用于评估")

    for mode in ("global", "stream"):
        poses = load_poses_npz(args.run, mode)
        if poses is None:
            continue
        tp = collect_track_points(tracks, poses)
        N = len(poses["pts"])
        print(f"\n{'='*74}\n[{mode}]  轨迹 {len(tp)}，帧 {N}")

        m0 = stack_metric(poses)
        s0 = track_spread_mean(tp, hold)

        out = refine_poses(tp, N, holdout=hold, tau=args.tau, max_iter=args.max_iter)
        if out is None:
            print("  无可用观测")
            continue
        Ts, targets = out

        poses_f = apply_pose_fix(poses, Ts)
        m1 = stack_metric(poses_f)

        # 留出轨迹在**修正后的点云**上重新取点
        tp_f = collect_track_points(tracks, poses_f)
        s1 = track_spread_mean(tp_f, hold)

        print(f"\n  跨视角深度分歧 : {m0:.4f} -> {m1:.4f}   "
              f"{'↓' if m1 < m0 else '↑'}{abs(m0-m1)/max(m0,1e-9)*100:.0f}%")
        print(f"  留出轨迹散布   : {s0:.4f} -> {s1:.4f}   "
              f"{'改善' if s1 < s0 else '未改善'} "
              f"({abs(s0-s1)/max(s0,1e-9)*100:.0f}%)")


if __name__ == "__main__":
    main()
