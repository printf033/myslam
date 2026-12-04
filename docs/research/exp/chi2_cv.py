#!/usr/bin/env python3
"""留一序列交叉验证：Σ 在一个序列上标定，在另一个序列上测试。

为什么必须做
------------
第八轮在 room2+room3 上合并标定 Σ，又在同一批数据上测 ROC —— 这是 in-sample。
若 Σ 只是拟合了这两个序列的特有偏差，换序列就会失效。
用 leave-one-sequence-out 才能回答「标定是否可迁移」。

这正是候选 A 的核心主张：协方差必须能跨序列校准，否则只是过拟合。
"""
import json
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, quat_to_R, QW, QX, QY, QZ)
from chi2_adjudicate import log_so3

IMU_MAP = {"sweep": "dataset-room1_512_16",
           "sweep_room2": "dataset-room2_512_16",
           "sweep_room3": "dataset-room3_512_16"}


def gather(root, mode, td=-0.055):
    seq = os.path.basename(root)
    sub = IMU_MAP.get(seq)
    if not sub:
        return []
    t_imu, gyro = load_imu(f"/home/aaa/schoolwork/data/tumvi/{sub}/mav0/imu0/data.csv")
    R_bc = quat_to_R(QW, QX, QY, QZ); R_cb = R_bc.T
    out = []
    for dd in sorted(os.listdir(root)):
        wd = os.path.join(root, dd)
        p = os.path.join(wd, f"{mode}_poses.npz")
        if not (os.path.isdir(wd) and dd.startswith("w") and os.path.exists(p)):
            continue
        z = np.load(p, allow_pickle=True)
        if "pts" not in z.files:
            continue
        cams = z["cams"]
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
                Rb = integrate_gyro(t_imu, gyro, ts[i] + td, ts[j] + td)
                if Rb is None:
                    continue
                Rp = R_bc @ Rb @ R_cb
                Ro = cams[i][:3, :3].T @ cams[j][:3, :3]
                dv = log_so3(Rp.T @ Ro)
                kind = "all"
                if grp.size == n:
                    kind = "same" if grp[i] == grp[j] else "cross"
                out.append((seq, dv, kind))
    return out


def auc_mw(a_h, a_f):
    sh_ = np.sort(a_h); sf_ = np.sort(a_f)
    idx = np.searchsorted(sh_, sf_, side="left")
    eq = (np.searchsorted(sh_, sf_, side="right") - idx) * 0.5
    return float((idx.sum() + eq.sum()) / (len(sh_) * len(sf_)))


def main():
    roots = ["/home/aaa/schoolwork/gsrun/sweep",
             "/home/aaa/schoolwork/gsrun/sweep_room2",
             "/home/aaa/schoolwork/gsrun/sweep_room3"]
    healthy, faulty = {}, {}
    for r in roots:
        seq = os.path.basename(r)
        h, f = [], []
        for s, dv, kind in gather(r, "global"):
            h.append(dv)
        for s, dv, kind in gather(r, "stream"):
            (h if kind == "same" else f).append(dv)
        healthy[seq] = np.array(h); faulty[seq] = np.array(f)
        print(f"[data] {seq}: healthy {len(h)}  faulty {len(f)}")

    seqs = [s for s in healthy if len(healthy[s]) > 30 and len(faulty[s]) > 30]
    print(f"\n可用于交叉验证的序列: {seqs}")

    def fit_sigma(D):
        mu = D.mean(0)
        S = np.cov(D.T) + np.eye(3) * 1e-12
        return mu, np.linalg.inv(S)

    def chi2_of(v, mu, Si):
        d = np.asarray(v) - mu
        return float(d @ Si @ d)

    print(f"\n{'='*78}\n留一序列交叉验证")
    print(f"{'训练':>14}{'测试':>14}{'AUC':>9}{'虚警5%检出':>12}{'虚警2%检出':>12}")

    res = []
    for te in seqs:
        tr = [s for s in seqs if s != te]
        Dtr = np.concatenate([healthy[s] for s in tr])
        mu, Si = fit_sigma(Dtr)
        ch = np.array([chi2_of(v, mu, Si) for v in healthy[te]])
        cf = np.array([chi2_of(v, mu, Si) for v in faulty[te]])
        a = auc_mw(ch, cf)
        d5 = (cf > np.quantile(ch, 0.95)).mean()
        d2 = (cf > np.quantile(ch, 0.98)).mean()
        print(f"{'+'.join(tr):>14}{te:>14}{a:>9.4f}{d5*100:>11.1f}%{d2*100:>11.1f}%")
        res.append((te, a, d5, d2))

    if res:
        print(f"\n  平均 AUC = {np.mean([r[1] for r in res]):.4f}")
        print(f"  平均 虚警5% 检出率 = {np.mean([r[2] for r in res])*100:.1f}%")
        print(f"  平均 虚警2% 检出率 = {np.mean([r[3] for r in res])*100:.1f}%")

    # 对照：in-sample（所有序列合并标定）
    D_all = np.concatenate([healthy[s] for s in seqs])
    mu, Si = fit_sigma(D_all)
    ch = np.array([chi2_of(v, mu, Si) for s in seqs for v in healthy[s]])
    cf = np.array([chi2_of(v, mu, Si) for s in seqs for v in faulty[s]])
    print(f"\n  对照 in-sample（合并标定）AUC = {auc_mw(ch, cf):.4f}")
    print(f"  迁移损失 ≈ {auc_mw(ch, cf) - np.mean([r[1] for r in res]):+.4f}")

    # 标定是否在测试序列上仍然成立（χ² 均值 ≈ 3）
    print(f"\n  标定迁移检查（测试序列上健康样本的 χ² 均值应 ≈3）:")
    for te in seqs:
        tr = [s for s in seqs if s != te]
        Dtr = np.concatenate([healthy[s] for s in tr])
        mu, Si = fit_sigma(Dtr)
        ch = np.array([chi2_of(v, mu, Si) for v in healthy[te]])
        print(f"    train={('+'.join(tr)):>24} test={te:<14} χ²均值={ch.mean():.2f} 中位={np.median(ch):.2f}")


if __name__ == "__main__":
    main()
