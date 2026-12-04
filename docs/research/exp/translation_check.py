#!/usr/bin/env python3
"""平移能否进裁决：量化 IMU 双积分在 0.9 s 窗口内的可用性。

朴素的 body 系双积分会被重力吃穿（第七轮实测 46.9 cm，比真实位移还大）。
本脚本做正确的重力分离与初速度设定，看漂移到什么程度：

  A. 理想条件：用 mocap 姿态做重力分离 + mocap 速度做初值  → 下界
  B. 实用条件：用 IMU 陀螺积分做姿态 + 零初速度           → 真实可用性

若 B 的漂移远大于真实位移，结论就是「短窗 IMU 平移不可用」，
必须改用视觉自身的平移一致性（即层叠度量的平移版本）。
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import load_imu, quat_to_R, QW, QX, QY, QZ
from threeway import load_mocap, interp_R


def load_acc(path):
    a = np.loadtxt(path, delimiter=",", comments="#")
    g1 = np.median(np.linalg.norm(a[:, 1:4], axis=1))
    acc = a[:, 1:4] if abs(g1 - 9.81) < 1 else a[:, 4:7]
    return a[:, 0] * 1e-9, acc


def integrate(t, acc, R_body_world, t0, t1, v0=None, use_gt_att=False):
    """双积分位移。R_body_world: callable(t)->R，或固定矩阵"""
    m = (t >= t0) & (t <= t1)
    if m.sum() < 3:
        return None
    tt, aa = t[m], acc[m]
    v = np.zeros(3) if v0 is None else v0.copy()
    x = np.zeros(3)
    g_w = np.array([0.0, 0.0, -9.81])
    for k in range(len(tt) - 1):
        dt = tt[k + 1] - tt[k]
        if dt <= 0 or dt > 0.05:
            continue
        R = R_body_world(0.5 * (tt[k] + tt[k + 1]))
        a_w = R @ (0.5 * (aa[k] + aa[k + 1])) + g_w
        v += a_w * dt
        x += v * dt
    return x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/home/aaa/schoolwork/gsrun/sweep_room2")
    ap.add_argument("--seq", default="dataset-room2_512_16")
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/translation.json")
    args = ap.parse_args()

    base = f"/home/aaa/schoolwork/data/tumvi/{args.seq}/mav0"
    t_m, p_m, R_m = load_mocap(os.path.join(base, "mocap0", "data.csv"))
    t_imu, gyro = load_imu(os.path.join(base, "imu0", "data.csv"))
    t_acc, acc = load_acc(os.path.join(base, "imu0", "data.csv"))
    print(f"[mocap] {len(t_m)}  [imu] {len(t_imu)}")

    # 速度真值（中心差分）
    v_m = np.zeros_like(p_m)
    for k in range(1, len(t_m) - 1):
        dt = t_m[k + 1] - t_m[k - 1]
        if dt > 0:
            v_m[k] = (p_m[k + 1] - p_m[k - 1]) / dt
    v_m[0], v_m[-1] = v_m[1], v_m[-2]

    def R_gt(t):
        R, _ = interp_R(t_m, R_m, t)
        return R

    # IMU 姿态：从 mocap 首帧起算做陀螺积分（实用条件也是这么做的）
    def make_R_imu(t_start):
        # 惰性：给定起点，返回可查的姿态函数（简化：逐次积分，缓存）
        cache = {"t": t_start, "R": R_gt(t_start), "buf": []}

        def f(t):
            R0, _ = interp_R(t_m, R_m, t_start)
            m = (t_imu >= t_start) & (t_imu <= t)
            if m.sum() < 2:
                return R0
            ts, ws = t_imu[m], gyro[m]
            R = R0.copy()
            for k in range(len(ts) - 1):
                dt = ts[k + 1] - ts[k]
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

        return f

    res = []
    for d in sorted(os.listdir(args.root)):
        wd = os.path.join(args.root, d)
        if not (os.path.isdir(wd) and d.startswith("w")):
            continue
        fr = os.path.join(wd, "frames")
        if not os.path.isdir(fr):
            continue
        frames = sorted(os.listdir(fr))
        ts = np.array([int(x.split(".")[0]) * 1e-9 for x in frames])
        if ts[0] < t_m[0] or ts[-1] > t_m[-1] or len(ts) < 2:
            continue

        t0, t1 = ts[0], ts[-1]
        _, i0 = interp_R(t_m, R_m, t0)
        gt_disp = p_m[-1] if False else None
        _, i1 = interp_R(t_m, R_m, t1)
        gt = p_m[i1] - p_m[i0]
        gt_norm = float(np.linalg.norm(gt))

        # A: 理想（mocap 姿态 + mocap 初速度）
        xA = integrate(t_acc, acc, lambda t: R_gt(t), t0, t1, v0=v_m[i0])
        # B: 实用（IMU 姿态 + 零初速度）
        Rf = make_R_imu(t0)
        xB = integrate(t_acc, acc, Rf, t0, t1, v0=None)
        # B2: 实用 + 初速度已知（系统里可由视觉给）
        xB2 = integrate(t_acc, acc, Rf, t0, t1, v0=v_m[i0])

        def rel(x):
            return float(np.linalg.norm(x - gt) / max(gt_norm, 1e-6)) if x is not None else float("nan")

        res.append(dict(run=d, gt_cm=gt_norm * 100,
                        A_err=rel(xA), B_err=rel(xB), B2_err=rel(xB2),
                        dt=float(t1 - t0)))
        print(f"  {d}: 真实位移 {gt_norm*100:5.1f} cm | "
              f"A(理想) {rel(xA)*100:6.1f}%  "
              f"B(实用) {rel(xB)*100:7.1f}%  "
              f"B2(给初速) {rel(xB2)*100:6.1f}%", flush=True)

    if not res:
        print("[err] 无数据")
        return
    A = np.array([r["A_err"] for r in res])
    B = np.array([r["B_err"] for r in res])
    B2 = np.array([r["B2_err"] for r in res])
    print(f"\n{'='*70}")
    print(f"相对位移误差（中位，{len(res)} 窗口，dt≈{np.median([r['dt'] for r in res]):.2f}s）")
    print(f"  A 理想（mocap姿态+mocap初速）: {np.median(A)*100:6.1f}%")
    print(f"  B2 实用（IMU姿态+真初速）    : {np.median(B2)*100:6.1f}%")
    print(f"  B  实用（IMU姿态+零初速）    : {np.median(B)*100:7.1f}%")
    print()
    print(f"  真实位移中位 {np.median([r['gt_cm'] for r in res]):.1f} cm")
    thr = 0.30
    print(f"\n  判据：若 B2 < {thr*100:.0f}% 则「IMU 平移在短窗可用（需视觉给初速）」")
    print(f"        B2 中位 = {np.median(B2)*100:.1f}%  → "
          f"{'可用' if np.median(B2) < thr else '不可用'}")

    with open(args.out, "w") as f:
        json.dump(res, f, indent=1)
    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
