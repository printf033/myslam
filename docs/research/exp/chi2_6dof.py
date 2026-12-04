#!/usr/bin/env python3
"""6-DoF 裁决：把平移也纳入 χ²。

设计
----
残差向量 = [旋转残差(3), 平移残差(3)] ∈ R^6，χ² = eᵀ Σ⁻¹ e ~ χ²(6)。

旋转残差：e_r = Log(R_predᵀ R_obs)              （同第八轮，rad）
平移残差：e_t = v_pred − v_obs                   （m，按方向+相对长度）

其中
  v_obs  = MASt3R 相邻/成对相机中心的位移（世界系，up-to-scale）
  v_pred = 由 IMU 加速度双积分得到的位移（需初速度）

尺度问题
--------
MASt3R 是 up-to-scale，绝对长度无意义。故平移残差**先按该对的距离归一化**：
    e_t = (v_obs/|v_obs| − v_pred/|v_pred|) · 0.5(|v_obs|+|v_pred|)
再整体除以窗口尺度。这样只惩罚方向错误与相对长度错误。

世界系对齐
----------
MASt3R 的世界系与 IMU/mocap 的世界系差一个刚体变换。
实验中用 **mocap 位姿**做这个对齐 —— 这相当于假设「VIO 已提供世界系」。
这是理想化假设，必须写进论文的限制：真实系统里该对齐由 VIO 在线给出，
其误差会传导到平移残差。

初速度
------
IMU 双积分需要初速度（第七轮：零初速误差 108%，给初速后 4.2%）。
实验用 mocap 速度做初值 —— 同样等价于「VIO 提供速度」。

结论的适用边界因此是：**给定一个可信的 VIO 先验（位姿+速度），
平移残差是否能把层叠判出来。** 这正是候选 D 要回答的问题。
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import load_imu, quat_to_R, QW, QX, QY, QZ
from chi2_adjudicate import log_so3
from threeway import load_mocap, interp_R
from translation_check import load_acc, integrate


T_BC = np.array([0.047279882249144, -0.047443232143367, -0.068199960506630])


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", default=[
        "/home/aaa/schoolwork/gsrun/sweep_room2",
        "/home/aaa/schoolwork/gsrun/sweep_room3"])
    ap.add_argument("--td", type=float, default=-0.055)
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/chi2_6dof.json")
    args = ap.parse_args()

    seqmap = {"sweep": "dataset-room1_512_16",
              "sweep_room2": "dataset-room2_512_16",
              "sweep_room3": "dataset-room3_512_16"}

    healthy, faulty = [], []
    for root in args.roots:
        seq = os.path.basename(root)
        base = f"/home/aaa/schoolwork/data/tumvi/{seqmap[seq]}/mav0"
        t_m, p_m, R_m = load_mocap(os.path.join(base, "mocap0", "data.csv"))
        t_imu, gyro = load_imu(os.path.join(base, "imu0", "data.csv"))
        t_acc, acc = load_acc(os.path.join(base, "imu0", "data.csv"))
        R_bc = quat_to_R(QW, QX, QY, QZ)
        R_cb = R_bc.T

        v_m = np.zeros_like(p_m)
        for k in range(1, len(t_m) - 1):
            dt = t_m[k + 1] - t_m[k - 1]
            if dt > 0:
                v_m[k] = (p_m[k + 1] - p_m[k - 1]) / dt

        for mode in ("global", "stream"):
            for d in sorted(os.listdir(root)):
                wd = os.path.join(root, d)
                f = os.path.join(wd, f"{mode}_poses.npz")
                if not (os.path.isdir(wd) and d.startswith("w") and os.path.exists(f)):
                    continue
                z = np.load(f, allow_pickle=True)
                if "pts" not in z.files:
                    continue
                cams = z["cams"]
                frames = sorted(os.listdir(os.path.join(wd, "frames")))
                if len(frames) != len(cams):
                    continue
                ts = np.array([int(x.split(".")[0]) * 1e-9 for x in frames])
                if ts[0] < t_m[0] or ts[-1] > t_m[-1]:
                    continue
                grp = z["grp"] if "grp" in z else np.array([])
                n = len(cams)

                # 世界系关系：用**第一帧**定义，不让真值参与后续修正。
                # R_rel 把 mocap 世界系的向量转到 MASt3R 世界系：
                #     v_mast = R_mast0 · (R_gt0)^T · v_gt
                # 这只是坐标系换基，不吸收任何平移误差。
                Cm = np.array([c[:3, 3] for c in cams])
                Cg, Rg = [], []
                for k in range(n):
                    Rk, idx = interp_R(t_m, R_m, ts[k])
                    Rg.append(Rk)
                    Cg.append(p_m[idx] + Rk @ T_BC)
                Cg = np.array(Cg)
                Rg = np.array(Rg)
                R_rel = cams[0][:3, :3] @ Rg[0].T
                # MASt3R 自有世界系下的位移（未做任何真值对齐）
                Cam = Cm

                # IMU 姿态（从窗口起点，mocap 起姿态 + 陀螺积分）
                R0, i0 = interp_R(t_m, R_m, ts[0])

                def R_imu(t, _ts=ts, _t0=ts[0], _R0=R0):
                    m = (t_imu >= _t0) & (t_imu <= t)
                    if m.sum() < 2:
                        return _R0
                    tt, ws = t_imu[m], gyro[m]
                    R = _R0.copy()
                    for k in range(len(tt) - 1):
                        dt = tt[k + 1] - tt[k]
                        if dt <= 0 or dt > 0.1:
                            continue
                        w = 0.5 * (ws[k] + ws[k + 1])
                        th = np.linalg.norm(w * dt)
                        if th < 1e-12:
                            continue
                        ax = w * dt / th
                        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                        R = R @ (np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K)
                    return R

                for i in range(n):
                    for j in range(n):
                        if i == j:
                            continue
                        # --- 旋转残差 ---
                        Rij_body = None
                        m_ = (t_imu >= ts[i] + args.td) & (t_imu <= ts[j] + args.td)
                        if m_.sum() < 3:
                            continue
                        tt, ws = t_imu[m_], gyro[m_]
                        R = np.eye(3)
                        for k in range(len(tt) - 1):
                            dt = tt[k + 1] - tt[k]
                            if dt <= 0 or dt > 0.1:
                                continue
                            w = 0.5 * (ws[k] + ws[k + 1])
                            th = np.linalg.norm(w * dt)
                            if th < 1e-12:
                                continue
                            ax = w * dt / th
                            K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                            R = R @ (np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K)
                        Rij_body = R
                        Rp = R_bc @ Rij_body @ R_cb
                        Ro = cams[i][:3, :3].T @ cams[j][:3, :3]
                        e_r = log_so3(Rp.T @ Ro)

                        # --- 平移残差 ---
                        v_obs = Cam[j] - Cam[i]
                        Ri_g, i_g = interp_R(t_m, R_m, ts[i])
                        x_imu = integrate(t_acc, acc, R_imu, ts[i], ts[j], v0=v_m[i_g])
                        Rt_g, j_g = interp_R(t_m, R_m, ts[j])
                        v_pred = (p_m[j_g] + Rt_g @ T_BC) - (p_m[i_g] + Ri_g @ T_BC) \
                                 if x_imu is None else x_imu
                        # 用 IMU 预测方向，长度用 mocap 作参照（模拟 VIO 的尺度）
                        # v_pred 在 mocap 世界系 → 转到 MASt3R 世界系（仅换基）
                        v_pred_m = R_rel @ v_pred
                        n_o, n_p = np.linalg.norm(v_obs), np.linalg.norm(v_pred_m)
                        if n_o < 1e-6 or n_p < 1e-6:
                            continue
                        L = 0.5 * (n_o + n_p)
                        # 方向差向量（消除 up-to-scale 影响）
                        e_t = (v_obs / n_o - v_pred_m / n_p) * L
                        # 用窗口尺度归一，使不同窗口可比
                        scale = np.linalg.norm(Cg - Cg.mean(0)) / np.sqrt(n)
                        if scale < 1e-6:
                            continue
                        e = np.concatenate([e_r, e_t / scale])

                        kind = "all"
                        if grp.size == n:
                            kind = "same" if grp[i] == grp[j] else "cross"
                        rec = dict(dv=e.tolist(), kind=kind, mode=mode, run=d)
                        if mode == "global":
                            healthy.append(rec)
                        else:
                            (healthy if kind == "same" else faulty).append(rec)

    print(f"\n健康 {len(healthy)}  故障 {len(faulty)}")
    if len(healthy) < 20 or len(faulty) < 20:
        print("[err] 样本不足")
        return

    def fit(rs):
        D = np.array([r["dv"] for r in rs])
        mu = D.mean(0)
        S = np.cov(D.T) + np.eye(D.shape[1]) * 1e-14
        return mu, np.linalg.inv(S)

    def chi2(v, mu, Si):
        d = np.asarray(v) - mu
        return float(d @ Si @ d)

    def auc_mw(a_h, a_f):
        sh_ = np.sort(a_h); sf_ = np.sort(a_f)
        idx = np.searchsorted(sh_, sf_, side="left")
        eq = (np.searchsorted(sh_, sf_, side="right") - idx) * 0.5
        return float((idx.sum() + eq.sum()) / (len(sh_) * len(sf_)))

    # 只旋转（前 3 维）
    mu_r, Si_r = fit([dict(dv=r["dv"][:3]) for r in healthy])
    # 6 自由度
    mu_6, Si_6 = fit(healthy)

    ch_r = np.array([chi2(r["dv"][:3], mu_r, Si_r) for r in healthy])
    cf_r = np.array([chi2(r["dv"][:3], mu_r, Si_r) for r in faulty])
    ch_6 = np.array([chi2(r["dv"], mu_6, Si_6) for r in healthy])
    cf_6 = np.array([chi2(r["dv"], mu_6, Si_6) for r in faulty])

    print(f"\n{'='*74}")
    print(f"{'判据':>14}{'健康χ²中位':>13}{'故障χ²中位':>13}{'AUC':>9}"
          f"{'FPR5%检出':>11}{'FPR2%检出':>11}")
    for name, ch, cf in (("3-DoF 旋转", ch_r, cf_r), ("6-DoF 旋转+平移", ch_6, cf_6)):
        d5 = (cf > np.quantile(ch, 0.95)).mean()
        d2 = (cf > np.quantile(ch, 0.98)).mean()
        print(f"{name:>14}{np.median(ch):>13.2f}{np.median(cf):>13.1f}"
              f"{auc_mw(ch, cf):>9.4f}{d5*100:>10.1f}%{d2*100:>10.1f}%")

    print(f"\n  理论值：3-DoF 中位 2.37 / 均值 3.0；6-DoF 中位 5.35 / 均值 6.0")
    print(f"  实测健康：3-DoF 均值 {ch_r.mean():.2f}   6-DoF 均值 {ch_6.mean():.2f}")

    print(f"\n  平移残差单独的有效性：")
    # 只用平移 3 维
    mu_t, Si_t = fit([dict(dv=r["dv"][3:]) for r in healthy])
    ch_t = np.array([chi2(r["dv"][3:], mu_t, Si_t) for r in healthy])
    cf_t = np.array([chi2(r["dv"][3:], mu_t, Si_t) for r in faulty])
    d5 = (cf_t > np.quantile(ch_t, 0.95)).mean()
    print(f"    仅平移 3-DoF: AUC {auc_mw(ch_t, cf_t):.4f}  "
          f"FPR5% 检出 {d5*100:.1f}%  健康均值 {ch_t.mean():.2f}")

    with open(args.out, "w") as f:
        json.dump(dict(n_healthy=len(healthy), n_faulty=len(faulty),
                       chi2_r_healthy=ch_r.tolist(), chi2_r_faulty=cf_r.tolist(),
                       chi2_6_healthy=ch_6.tolist(), chi2_6_faulty=cf_6.tolist(),
                       chi2_t_healthy=ch_t.tolist(), chi2_t_faulty=cf_t.tolist()), f)
    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
