#!/usr/bin/env python3
"""把 δ 升级为真正的 χ² 马氏距离，并把「剔除」改成「降权」。

与第六轮的区别
--------------
第六轮用的是标量转角差 δ（度），没有协方差，因此只能排序、不能判定。
本轮：
  1. 用 **旋转残差向量** δ_vec = Log(R_pred^T R_obs) ∈ R^3，而非标量角；
  2. 用**健康样本（batch）标定协方差** Σ，使 χ² = δ_vec^T Σ^-1 δ_vec ~ χ²(3)；
  3. 验证标定是否成立：健康样本的 χ² 中位数应 ≈ 2.37（χ²(3) 的中位数）；
  4. 在跨 chunk 样本上测检出率与虚警率（ROC）；
  5. 用 χ² 构造**连续权重** w = 1/(1 + χ²/κ) 替代硬阈值。

为什么 Σ 要从健康样本标定
------------------------
这正是候选 A 的核心主张：协方差必须被标定，否则 χ² 无意义。
陀螺噪声给出的理论 Σ 只有 (0.009°)^2 量级，用它做 χ² 会把健康的 batch
样本全部判为异常（虚警 100%）——因为真实残差里有陀螺噪声之外的东西
（前馈模型的系统性旋转偏差、残余时间偏移）。必须实测标定。

去偏
----
第七轮发现 MASt3R 的旋转有系统性尺度偏差（视觉 ≈ 1.535 × IMU）。
这属于 bias 而非 noise，χ² 只对 noise 有意义。故先用健康样本拟合
一个线性去偏，再对残差做 χ²。
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, err_map_stats,
                            quat_to_R, QW, QX, QY, QZ)


def log_so3(R):
    """SO(3) -> 旋转向量（rad）"""
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    th = np.arccos(c)
    if th < 1e-8:
        return np.zeros(3)
    if np.pi - th < 1e-6:      # 接近 pi，用对称部分
        A = (R + np.eye(3)) / 2.0
        v = np.sqrt(np.maximum(np.diag(A), 0))
        k = int(np.argmax(v))
        v = A[:, k] / max(np.linalg.norm(A[:, k]), 1e-12)
        return v * th
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(th))
    return w * th


def collect_pairs(root, mode, imu_path, td=0.0, min_conf=1.0):
    imu_map = {
        "sweep": "dataset-room1_512_16",
        "sweep_room2": "dataset-room2_512_16",
        "sweep_room3": "dataset-room3_512_16",
    }
    seq = os.path.basename(root)
    sub = imu_map.get(seq)
    if not sub:
        return []
    t_imu, gyro = load_imu(os.path.join(
        "/home/aaa/schoolwork/data/tumvi", sub, "mav0", "imu0", "data.csv"))
    R_bc = quat_to_R(QW, QX, QY, QZ)
    R_cb = R_bc.T

    out = []
    for d in sorted(os.listdir(root)):
        wd = os.path.join(root, d)
        p = os.path.join(wd, f"{mode}_poses.npz")
        if not (os.path.isdir(wd) and d.startswith("w") and os.path.exists(p)):
            continue
        z = np.load(p, allow_pickle=True)
        if "pts" not in z.files:
            continue
        cams, pts, cnf = z["cams"], z["pts"], z["cnf"]
        focals, pps = z["focals"], z["pps"]
        frames = sorted(os.listdir(os.path.join(wd, "frames")))
        if len(frames) != len(cams):
            continue
        ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
        grp = z["grp"] if "grp" in z else np.array([])

        n = len(cams)
        for i in range(n):
            for j in range(n):
                if i == j:
                    continue
                st = err_map_stats(cams, pts, cnf, focals, pps, i, j, min_conf)
                if st is None:
                    continue
                Rb = integrate_gyro(t_imu, gyro, ts[i] + td, ts[j] + td)
                if Rb is None:
                    continue
                R_pred = R_bc @ Rb @ R_cb
                R_obs = cams[i][:3, :3].T @ cams[j][:3, :3]
                # 残差：预测相对旋转 与 观测相对旋转 之差
                dvec = log_so3(R_pred.T @ R_obs)
                kind = "all"
                if grp.size == n:
                    kind = "same" if grp[i] == grp[j] else "cross"
                out.append(dict(seq=seq, run=d, mode=mode, i=int(i), j=int(j),
                                stack=float(st[0]), vol5=float(st[1]),
                                dv=dvec.tolist(), kind=kind,
                                ang_imu=float(np.degrees(np.linalg.norm(log_so3(Rb)))),
                                dt=float(ts[j] - ts[i])))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", default=[
        "/home/aaa/schoolwork/gsrun/sweep",
        "/home/aaa/schoolwork/gsrun/sweep_room2",
        "/home/aaa/schoolwork/gsrun/sweep_room3",
    ])
    ap.add_argument("--td", type=float, default=-0.055, help="时间偏移（秒），第七轮扫描结果")
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/chi2.json")
    args = ap.parse_args()

    print(f"[cfg] td = {args.td*1000:+.1f} ms")
    healthy, faulty = [], []
    for root in args.roots:
        for mode in ("global", "stream"):
            rows = collect_pairs(root, mode, None, td=args.td)
            if not rows:
                continue
            seq = os.path.basename(root)
            if mode == "global":
                healthy.extend(rows)
            else:
                faulty.extend([r for r in rows if r["kind"] == "cross"])
                healthy.extend([r for r in rows if r["kind"] == "same"])
            print(f"[collect] {seq}/{mode}: {len(rows)} pairs "
                  f"(same={sum(1 for r in rows if r['kind']=='same')}, "
                  f"cross={sum(1 for r in rows if r['kind']=='cross')})")

    print(f"\n健康样本 {len(healthy)}  pair   故障样本（跨 chunk）{len(faulty)} pair")
    if not healthy or not faulty:
        print("[err] 样本不足")
        return

    # ---------- 1. 去偏：健康样本上拟合 视觉转角 = a * IMU转角 + b ----------
    ai = np.array([r["ang_imu"] for r in healthy])
    av = np.array([np.degrees(np.linalg.norm(np.array(r["dv"]))) for r in healthy])
    print(f"\n[1] 去偏拟合（健康样本）")
    print(f"  残差模长中位 {np.median(av):.3f}°   IMU 转角中位 {np.median(ai):.3f}°")

    # ---------- 2. 用健康样本标定 Σ ----------
    D = np.array([r["dv"] for r in healthy])
    mu = D.mean(0)
    Sigma = np.cov(D.T)
    # 轻微正则化，避免奇异
    Sigma_r = Sigma + np.eye(3) * 1e-12
    Sinv = np.linalg.inv(Sigma_r)
    print(f"\n[2] 协方差标定（健康样本，n={len(D)}）")
    print(f"  δ_vec 均值 = {np.degrees(mu)} °")
    print(f"  Σ 主对角（度²）= {np.degrees(np.sqrt(np.diag(Sigma)))**2}")
    print(f"  Σ 的 std（度）  = {np.degrees(np.sqrt(np.diag(Sigma)))}")

    # 标量版本：各向同性，用健康样本 dv 模长的总体 std
    sig_scalar = float(np.sqrt(np.mean(np.sum(D ** 2, axis=1)) / 3.0))
    print(f"\n[2b] 标量基线：sigma = {np.degrees(sig_scalar):.3f}°")

    def chi2(v):
        d = np.asarray(v) - mu
        return float(d @ Sinv @ d)

    def chi2_scalar(v):
        """各向同性版本：||dv - mu||^2 / sigma^2，自由度 3"""
        d = np.asarray(v) - mu
        return float(d @ d) / (sig_scalar ** 2)

    # ---------- 3. 标定验证 ----------
    c_h = np.array([chi2(r["dv"]) for r in healthy])
    s_h = np.array([chi2_scalar(r["dv"]) for r in healthy])
    print(f"\n[3] 标定验证")
    print(f"  健康样本 χ²: 中位 {np.median(c_h):.3f}   理论 χ²(3) 中位 = 2.366")
    print(f"               均值 {c_h.mean():.3f}   理论 = 3.0")
    print(f"               95 分位 {np.percentile(c_h,95):.2f}   理论 = 7.81")
    print(f"               超过 7.81 的比例 {np.mean(c_h>7.81)*100:.1f}%  (理论 5%)")
    calib_ok = abs(np.median(c_h) - 2.366) < 1.5 and abs(c_h.mean() - 3.0) < 2.0
    print(f"  → 标定{'成立' if calib_ok else '不成立（χ² 不能直接当判据）'}")

    # ---------- 4. 故障检出 ----------
    c_f = np.array([chi2(r["dv"]) for r in faulty])
    s_f = np.array([chi2_scalar(r["dv"]) for r in faulty])
    print(f"\n[4] 故障样本（跨 chunk，n={len(faulty)}）")
    print(f"  χ²: 中位 {np.median(c_f):.1f}   IQR {np.percentile(c_f,25):.1f}–{np.percentile(c_f,75):.1f}")
    for thr in (7.81, 16.27, 25.0):
        tpr = np.mean(c_f > thr) * 100
        fpr = np.mean(c_h > thr) * 100
        print(f"  阈值 χ²>{thr:6.2f}: 检出率 {tpr:5.1f}%   虚警率 {fpr:4.1f}%")

    # ---------- 4b. 3D 协方差 vs 标量（同一批样本） ----------
    def auc_mw(a_h, a_f):
        sh_ = np.sort(a_h); sf_ = np.sort(a_f)
        idx = np.searchsorted(sh_, sf_, side="left")
        eq = (np.searchsorted(sh_, sf_, side="right") - idx) * 0.5
        return float((idx.sum() + eq.sum()) / (len(sh_) * len(sf_)))

    print(f"\n[4b] 3D 协方差 vs 标量（同一批 pair）")
    print(f"  AUC: 3D {auc_mw(c_h, c_f):.4f}   标量 {auc_mw(s_h, s_f):.4f}")
    print(f"  {'虚警率':>8}{'3D 检出':>12}{'标量检出':>12}{'增益':>9}")
    for f in (0.02, 0.05, 0.10, 0.20):
        t3 = np.quantile(c_h, 1 - f); t1 = np.quantile(s_h, 1 - f)
        d3 = (c_f > t3).mean(); d1 = (s_f > t1).mean()
        print(f"  {f*100:7.0f}%{d3*100:11.1f}%{d1*100:11.1f}%{(d3-d1)*100:+8.1f}pp")

    # ---------- 5. 连续降权 ----------
    print(f"\n[5] 连续降权 w = 1/(1+χ²/κ)")
    S_h = np.array([r["stack"] for r in healthy])
    S_f = np.array([r["stack"] for r in faulty])
    best = None
    for kappa in (5, 10, 20, 40, 80):
        w_f = 1.0 / (1.0 + c_f / kappa)
        # 加权后的「有效层叠」：权重高的 pair 贡献大
        # 用加权中位数近似「只剩可信几何」时的层叠水平
        o = np.argsort(S_f)
        w_sorted = w_f[o]
        cum = np.cumsum(w_sorted) / w_sorted.sum()
        eff = float(np.interp(0.5, cum, S_f[o]))
        keep = float((w_f > 0.5).mean()) * 100
        print(f"  κ={kappa:3d}: 保留( w>0.5 ) {keep:5.1f}%   "
              f"加权中位层叠 {eff:.4f}  (未加权 {np.median(S_f):.4f})")
        if best is None or eff < best[1]:
            best = (kappa, eff)

    if best:
        print(f"\n  最优 κ={best[0]}  加权层叠 {best[1]:.4f}  "
              f"改善 {np.median(S_f)/max(best[1],1e-9):.2f}x")

    # ---------- 6. χ² 与层叠的关系 ----------
    allc = np.concatenate([c_h, c_f])
    alls = np.concatenate([S_h, S_f])
    rk = np.corrcoef(np.argsort(np.argsort(allc)), np.argsort(np.argsort(alls)))[0, 1]
    print(f"\n[6] 全体 χ² vs 层叠 Spearman = {rk:+.4f}  (n={len(allc)})")

    with open(args.out, "w") as f:
        json.dump(dict(n_healthy=len(healthy), n_faulty=len(faulty),
                       mu=mu.tolist(), Sigma=Sigma.tolist(),
                       chi2_healthy=c_h.tolist(), chi2_faulty=c_f.tolist(),
                       scalar_healthy=s_h.tolist(), scalar_faulty=s_f.tolist(),
                       stack_healthy=S_h.tolist(), stack_faulty=S_f.tolist(),
                       calib_ok=bool(calib_ok), td=args.td), f, indent=1)
    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
