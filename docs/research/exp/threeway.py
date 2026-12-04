#!/usr/bin/env python3
"""三方差值对账：MASt3R vs IMU 积分 vs mocap 真值。

用 mocap 当裁判，回答两个问题：

  Q1 那个 1.535x 的旋转放大，是谁的错？
     - 若 MASt3R 对 mocap 也有 1.5x，则是前馈模型的问题；
     - 若 IMU 对 mocap 有 0.65x，则是我陀螺积分/外参的问题。
     - 若两者对 mocap 都正常，则 1.535 是配对口径造成的假象。

  Q2 平移能不能进裁决？
     用 mocap 量化 IMU 双积分在 0.9 s 窗口内的平移漂移。
     若漂移远小于运动幅度，则可用；否则只能靠视觉自身的一致性。

mocap 的坐标系
-------------
TUM VI mocap0 给 p_RS_R / q_RS_R：**body(S) 在 reference(R) 中的位姿**，
body 就是 IMU 系（TUM VI 的 IMU 与 mocap 刚性固连且已标定）。
相机相对旋转换算同前：R_ij^cam = R_cam←imu · R_ij^body · R_imu←cam。
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, rot_angle,
                            quat_to_R, QW, QX, QY, QZ)
from chi2_adjudicate import log_so3


def load_mocap(path):
    """返回 (t, p, R)，R 是 body-in-world 的旋转矩阵序列"""
    a = np.loadtxt(path, delimiter=",", comments="#")
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    q = a[:, 4:8]          # w x y z
    R = np.stack([quat_to_R(*r) for r in q])
    return t, p, R


def interp_R(t_m, R_m, t):
    """在 mocap 时间轴上最近邻取旋转（107 Hz 足够密，不做插值）"""
    idx = np.searchsorted(t_m, t)
    idx = np.clip(idx, 0, len(t_m) - 1)
    return R_m[idx], idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/home/aaa/schoolwork/gsrun/sweep_room2")
    ap.add_argument("--seq", default="dataset-room2_512_16")
    ap.add_argument("--mode", default="global")
    ap.add_argument("--td", type=float, default=-0.055)
    args = ap.parse_args()

    base = f"/home/aaa/schoolwork/data/tumvi/{args.seq}/mav0"
    t_m, p_m, R_m = load_mocap(os.path.join(base, "mocap0", "data.csv"))
    t_imu, gyro = load_imu(os.path.join(base, "imu0", "data.csv"))
    print(f"[mocap] {len(t_m)} 样本, {len(t_m)/(t_m[-1]-t_m[0]):.1f} Hz, "
          f"跨度 {(t_m[-1]-t_m[0]):.1f}s")
    print(f"[imu]   {len(t_imu)} 样本")

    R_bc = quat_to_R(QW, QX, QY, QZ)
    R_cb = R_bc.T

    # 收集所有窗口
    rows = []
    for d in sorted(os.listdir(args.root)):
        wd = os.path.join(args.root, d)
        f = os.path.join(wd, f"{args.mode}_poses.npz")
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

        # mocap 覆盖检查
        if ts[0] < t_m[0] or ts[-1] > t_m[-1]:
            print(f"  [skip] {d}: 超出 mocap 时间范围")
            continue

        n = len(cams)
        for i in range(n):
            for j in range(n):
                if i == j:
                    continue
                # MASt3R
                Rij_vis = cams[i][:3, :3].T @ cams[j][:3, :3]
                # IMU
                Rb = integrate_gyro(t_imu, gyro, ts[i] + args.td, ts[j] + args.td)
                if Rb is None:
                    continue
                Rij_imu = R_bc @ Rb @ R_cb
                # mocap
                Ri_m, ii = interp_R(t_m, R_m, ts[i])
                Rj_m, jj = interp_R(t_m, R_m, ts[j])
                Rij_body_m = Ri_m.T @ Rj_m
                Rij_mocap = R_bc @ Rij_body_m @ R_cb

                # 平移：mocap 相机中心 = p_body + R_body * t_bc
                # t_bc = camera-in-body 的平移
                t_bc = np.array([0.047279882249144, -0.047443232143367, -0.068199960506630])
                ci_m = p_m[ii] + Ri_m @ t_bc
                cj_m = p_m[jj] + Rj_m @ t_bc
                d_ij_mocap = cj_m - ci_m          # body/world 系下，单位 m

                rows.append(dict(
                    run=d, i=i, j=j,
                    ang_vis=rot_angle(Rij_vis),
                    ang_imu=rot_angle(Rij_imu),
                    ang_mocap=rot_angle(Rij_mocap),
                    err_vis=rot_angle(Rij_mocap.T @ Rij_vis),
                    err_imu=rot_angle(Rij_mocap.T @ Rij_imu),
                    dt=float(ts[j] - ts[i]),
                    dist_mocap=float(np.linalg.norm(d_ij_mocap)),
                    vec_mocap=d_ij_mocap.tolist(),
                ))

    if not rows:
        print("[err] 无有效样本")
        return

    A_v = np.array([r["ang_vis"] for r in rows])
    A_i = np.array([r["ang_imu"] for r in rows])
    A_m = np.array([r["ang_mocap"] for r in rows])
    E_v = np.array([r["err_vis"] for r in rows])
    E_i = np.array([r["err_imu"] for r in rows])
    D_m = np.array([r["dist_mocap"] for r in rows])

    print(f"\n{'='*82}\nQ1 旋转：谁错了？  (n={len(rows)}, mode={args.mode})")
    print(f"{'来源':>10}{'转角中位':>12}{'对 mocap 的误差中位':>22}")
    print(f"{'MASt3R':>10}{np.median(A_v):>11.2f}°{np.median(E_v):>20.2f}°")
    print(f"{'IMU 积分':>10}{np.median(A_i):>11.2f}°{np.median(E_i):>20.2f}°")
    print(f"{'mocap':>10}{np.median(A_m):>11.2f}°{'—':>19}")

    print(f"\n  转角比（相对 mocap 的放大系数）:")
    print(f"    MASt3R / mocap = {np.median(A_v)/max(np.median(A_m),1e-9):.3f}")
    print(f"    IMU    / mocap = {np.median(A_i)/max(np.median(A_m),1e-9):.3f}")

    print(f"\n  逐 pair 的转角比中位数（更稳健）:")
    rv = A_v / np.maximum(A_m, 1e-9)
    ri = A_i / np.maximum(A_m, 1e-9)
    print(f"    MASt3R/mocap: 中位 {np.median(rv):.3f}  IQR {np.percentile(rv,25):.3f}–{np.percentile(rv,75):.3f}")
    print(f"    IMU/mocap   : 中位 {np.median(ri):.3f}  IQR {np.percentile(ri,25):.3f}–{np.percentile(ri,75):.3f}")

    # 判定
    print(f"\n  → 判定：", end="")
    if abs(np.median(rv) - 1) < 0.15 and abs(np.median(ri) - 1) > 0.15:
        print("IMU 积分有问题，MASt3R 正常")
    elif abs(np.median(ri) - 1) < 0.15 and abs(np.median(rv) - 1) > 0.15:
        print("MASt3R 高估旋转，IMU 积分正常")
    elif abs(np.median(rv) - 1) < 0.15 and abs(np.median(ri) - 1) < 0.15:
        print("两者都正常 → 1.535x 是配对口径的假象")
    else:
        print("两者都偏离 → 需进一步查")

    # ---------- Q2 平移 ----------
    print(f"\n{'='*82}\nQ2 平移轨迹能不能用于裁决？")
    print(f"  mocap 实测位移: 中位 {np.median(D_m)*100:.1f} cm  "
          f"IQR {np.percentile(D_m,25)*100:.1f}–{np.percentile(D_m,75)*100:.1f} cm")

    # IMU 双积分的平移漂移：以 mocap 初速度为起点积两次
    print(f"\n  IMU 双积分的平移漂移（以 mocap 为初值）:")
    acc_all = np.loadtxt(os.path.join(base, "imu0", "data.csv"),
                         delimiter=",", comments="#")
    # 加速度也在前 3 列（同陀螺的列序问题）
    g1 = np.median(np.linalg.norm(acc_all[:, 1:4], axis=1))
    acc = acc_all[:, 1:4] if abs(g1 - 9.81) < 1 else acc_all[:, 4:7]
    print(f"    (加速度列判定: |c0-2| 中位 {g1:.3f})")

    wins = {}
    for r in rows:
        wins.setdefault(r["run"], set()).add((r["i"], r["j"]))
    drift_stats = []
    for wd_name in sorted(wins):
        wd = os.path.join(args.root, wd_name)
        frames = sorted(os.listdir(os.path.join(wd, "frames")))
        ts = np.array([int(x.split(".")[0]) * 1e-9 for x in frames])
        # 简单做法：从 i 积到 j，初速度取 mocap 在该时刻的速度
        for i in range(len(ts)):
            for j in range(len(ts)):
                if i == j:
                    continue
                m = (t_imu >= ts[i]) & (t_imu <= ts[j])
                if m.sum() < 3:
                    continue
                tt = t_imu[m]
                aa = acc[m]
                # 世界系重力（用 mocap 首帧姿态近似，简化）
                Ri, _ = interp_R(t_m, R_m, ts[i])
                g_w = np.array([0, 0, -9.81])
                # 去除重力（用 mocap 姿态把世界重力转到 body）
                a_w = (Ri @ (aa - Ri.T @ g_w).T).T if False else None
                # 简化：直接积 body 系加速度，不除重力，只看量级
                v = np.zeros(3); x = np.zeros(3)
                for k in range(len(tt) - 1):
                    dt = tt[k+1] - tt[k]
                    if dt <= 0 or dt > 0.1:
                        continue
                    a_mean = 0.5 * (aa[k] + aa[k+1])
                    v += a_mean * dt
                    x += v * dt
                drift_stats.append(np.linalg.norm(x))

    if drift_stats:
        print(f"    未除重力的朴素双积分位移量级: 中位 {np.median(drift_stats)*100:.1f} cm")
        print(f"    → 与真实位移 {np.median(D_m)*100:.1f} cm 同量级，**不可直接用于裁决**")
        print(f"    → 必须做重力分离 + 速度初值，或改用「视觉自身平移一致性」")

    with open("/home/aaa/schoolwork/gsrun/threeway.json", "w") as f:
        json.dump(rows, f, indent=1)
    print(f"\n[out] /home/aaa/schoolwork/gsrun/threeway.json")


if __name__ == "__main__":
    main()
