#!/usr/bin/env python3
"""光流 + 极线约束的位姿精化。

上一版错在哪
------------
`flow_pose_refine.py` 用「轨迹的融合 3D 位置」当目标去拉位姿。但那些 3D 位置
来自 MASt3R 的点云，本身就含位姿误差——拿污染的数据当监督，等于自证。
实测结果：跨视角深度分歧反而涨 7–9 倍。

本版改用**极线约束**（epipolar / Sampson error）：

    光流给出同一物理点在两帧的像素 (u_i,v_i)、(u_j,v_j)
    纯影像信息，**完全不依赖深度和点云**
    位姿必须满足：x_j^T F_ij x_i = 0，  F_ij = K^-T [t_ij]_x R_ij K^-1

这才是「稀疏（像素对应）纠正稠密（点云）」的正确形式：
稀疏的像素对应提供位姿约束，位姿一变整帧稠密点云跟着就对了。

残差用 Sampson 距离（一阶近似几何距离，比纯代数误差好）：
    E = (x2ᵀFx1)² / (‖(Fx1)₁₂‖² + ‖(Fᵀx2)₁₂‖²)

参数：每帧 6 自由度修正量 ΔT_k（第 0 帧固定，gauge-free）。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flow_consistency import track_tracks, load_poses_npz
from flow_fusion import stack_metric


def so3_exp(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def skew(t):
    return np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])


def normalize_px(uv, focals, pps):
    """像素 -> 归一化相机坐标 (x/z, y/z, 1)"""
    x = (uv[:, 0] - pps[:, 0]) / focals
    y = (uv[:, 1] - pps[:, 1]) / focals
    return np.stack([x, y, np.ones_like(x)], axis=1)


def sampson(F, x1, x2):
    Fx1 = (F @ x1.T).T
    Ftx2 = (F.T @ x2.T).T
    num = np.sum(x2 * Fx1, axis=1) ** 2
    den = Fx1[:, 0] ** 2 + Fx1[:, 1] ** 2 + Ftx2[:, 0] ** 2 + Ftx2[:, 1] ** 2
    return num / np.maximum(den, 1e-12)


def build_obs(tracks, tracks_use):
    """把轨迹整理成 (帧 i, 像素_i, 帧 j, 像素_j) 的成对观测"""
    pairs = []
    for tid, tr in tracks.items():
        if tid not in tracks_use:
            continue
        for a in range(len(tr)):
            for b in range(a + 1, len(tr)):
                ki, ui, vi = tr[a]
                kj, uj, vj = tr[b]
                if ki == kj:
                    continue
                pairs.append((int(ki), ui, vi, int(kj), uj, vj))
    return pairs


def refine(poses, pairs, holdout_eval=None, max_iter=80):
    from scipy.optimize import least_squares

    cams = poses["cams"]
    focals = poses["focals"]
    pps = poses["pps"]
    N = len(cams)
    free = list(range(1, N))
    idx = {k: i for i, k in enumerate(free)}
    x0 = np.zeros(6 * len(free))

    uvi = np.array([[p[1], p[2]] for p in pairs])
    uvj = np.array([[p[4], p[5]] for p in pairs])
    fi = np.array([focals[p[0]] for p in pairs])
    fj = np.array([focals[p[3]] for p in pairs])
    pi = np.array([pps[p[0]] for p in pairs])
    pj = np.array([pps[p[3]] for p in pairs])
    x1 = normalize_px(uvi, fi, pi)
    x2 = normalize_px(uvj, fj, pj)

    # 把绝对位姿与修正量分开：T_k' = ΔT_k · T_k
    R0 = {k: cams[k][:3, :3].copy() for k in range(N)}
    t0 = {k: cams[k][:3, 3].copy() for k in range(N)}

    def unpack(x):
        Ts = {0: (R0[0], t0[0])}
        for k in free:
            w = x[6 * idx[k]: 6 * idx[k] + 3]
            dt = x[6 * idx[k] + 3: 6 * idx[k] + 6]
            R = so3_exp(w) @ R0[k]
            t = so3_exp(w) @ t0[k] + dt
            Ts[k] = (R, t)
        return Ts

    def resid(x):
        Ts = unpack(x)
        out = np.empty(len(pairs))
        for n, (ki, _ui, _vi, kj, _uj, _vj) in enumerate(pairs):
            Ri, ti = Ts[ki]
            Rj, tj = Ts[kj]
            # 相对位姿 T_ji = T_j^-1 T_i
            Rji = Rj.T @ Ri
            tji = Rj.T @ (ti - tj)
            F = np.linalg.inv(Rji) @ skew(tji)
            # 用相机系归一化坐标，内参已除掉，F = [t]_x R 直接可用
            out[n] = sampson(F, x1[n:n + 1], x2[n:n + 1])[0]
        return out

    r0 = resid(x0)
    print(f"    初始 Sampson: 中位 {np.median(r0):.4e}  "
          f"(≈{np.median(np.sqrt(r0))*fj.mean():.2f} px)")
    solver = least_squares(resid, x0, method="trf", max_nfev=max_iter,
                           xtol=1e-12, ftol=1e-12, verbose=0)
    r1 = solver.fun
    print(f"    优化后 Sampson: 中位 {np.median(r1):.4e}  "
          f"(≈{np.median(np.sqrt(r1))*fj.mean():.2f} px)   nfev={solver.nfev}")
    return unpack(solver.x), float(np.median(r0)), float(np.median(r1))


def apply(poses, Ts):
    pts = poses["pts"].copy()
    cams = poses["cams"].copy()
    N = len(pts)
    R0 = {k: cams[k][:3, :3].copy() for k in range(N)}
    t0 = {k: cams[k][:3, 3].copy() for k in range(N)}
    for k in range(N):
        Rk, tk = Ts[k]
        # ΔT_k = T'_k T_k^{-1}
        dR = Rk @ R0[k].T
        dt = tk - dR @ t0[k]
        pts[k] = (dR @ pts[k].reshape(-1, 3).T).T.reshape(pts[k].shape) + dt
        T = np.eye(4)
        T[:3, :3] = Rk
        T[:3, 3] = tk
        cams[k] = T
    z = dict(poses)
    z["pts"] = pts
    z["cams"] = cams
    return z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--min-len", type=int, default=4)
    ap.add_argument("--holdout", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-iter", type=int, default=80)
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
    fit = {tids[i] for i in perm[n_hold:]}

    for mode in ("global", "stream"):
        poses = load_poses_npz(args.run, mode)
        if poses is None:
            continue
        m0 = stack_metric(poses)
        print(f"\n{'='*74}\n[{mode}]   跨视角深度分歧(前) {m0:.4f}")

        pairs = build_obs(tracks, fit)
        print(f"    成对观测 {len(pairs)}")
        if not pairs:
            continue
        Ts, r_before, r_after = refine(poses, pairs, max_iter=args.max_iter)

        poses_f = apply(poses, Ts)
        m1 = stack_metric(poses_f)
        print(f"    跨视角深度分歧(后) {m1:.4f}   "
              f"{'↓' if m1 < m0 else '↑'}{abs(m0-m1)/max(m0,1e-9)*100:.0f}%")

        # 留出轨迹的 Sampson（没参与优化，用于检验是否只是过拟合）
        hpairs = build_obs(tracks, hold)
        if hpairs:
            cams = poses_f["cams"]
            foc = poses_f["focals"]
            pp = poses_f["pps"]
            vals = []
            for (ki, ui, vi, kj, uj, vj) in hpairs:
                Ri, ti = cams[ki][:3, :3], cams[ki][:3, 3]
                Rj, tj = cams[kj][:3, :3], cams[kj][:3, 3]
                Rji = Rj.T @ Ri
                tji = Rj.T @ (ti - tj)
                F = np.linalg.inv(Rji) @ skew(tji)
                a = normalize_px(np.array([[ui, vi]]), np.array([foc[ki]]), np.array([pp[ki]]))
                b = normalize_px(np.array([[uj, vj]]), np.array([foc[kj]]), np.array([pp[kj]]))
                vals.append(sampson(F, a, b)[0])
            print(f"    留出轨迹 Sampson 中位: {np.median(vals):.4e} "
                  f"(≈{np.median(np.sqrt(vals))*foc.mean():.2f} px)")


if __name__ == "__main__":
    main()
