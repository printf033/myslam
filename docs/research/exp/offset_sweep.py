#!/usr/bin/env python3
"""残余疑点：视觉/IMU 转角在健康区间仍有 1.16x 差距，是时间偏移吗？

陀螺白噪声密度 0.00016 rad/s/√Hz，0.9 s 积分给出的角度误差标准差
≈ 0.00016·√0.9 ≈ 1.5e-4 rad = 0.009°，远小于观测到的 1.16x。
所以差距不能归因于陀螺噪声，必须查系统性的时间偏移。

方法：扫描相机-IMU 时间偏移 td，对每个 td 重算 δ，看 δ 何时最小。
若最小值不在 td=0，就说明存在真实的残余偏移。
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, rot_angle, err_map_stats,
                            quat_to_R, QW, QX, QY, QZ)


def analyse(run_dir, mode, imu_path, offsets, min_conf=1.0):
    p = os.path.join(run_dir, f"{mode}_poses.npz")
    z = np.load(p, allow_pickle=True)
    if "pts" not in z.files:
        return None
    cams = z["cams"]
    frames = sorted(os.listdir(os.path.join(run_dir, "frames")))
    ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
    if len(frames) != len(cams):
        return None
    t_imu, gyro = load_imu(imu_path)
    R_bc = quat_to_R(QW, QX, QY, QZ)
    R_cb = R_bc.T

    n = len(cams)
    pairs = [(i, j) for i in range(n) for j in range(n) if i != j]
    res = {}
    for td in offsets:
        ds, mags_i, mags_v = [], [], []
        for i, j in pairs:
            Rij_body = integrate_gyro(t_imu, gyro, ts[i] + td, ts[j] + td)
            if Rij_body is None:
                continue
            Rij_pred = R_bc @ Rij_body @ R_cb
            Rij_obs = cams[i][:3, :3].T @ cams[j][:3, :3]
            ds.append(rot_angle(Rij_obs.T @ Rij_pred))
            mags_i.append(rot_angle(Rij_body))
            mags_v.append(rot_angle(Rij_obs))
        if ds:
            res[float(td)] = dict(
                d_med=float(np.median(ds)), d_mean=float(np.mean(ds)),
                mag_i=float(np.median(mags_i)), mag_v=float(np.median(mags_v)),
                n=len(ds))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", default=[
        "/home/aaa/schoolwork/gsrun/sweep_room2",
        "/home/aaa/schoolwork/gsrun/sweep_room3",
    ])
    ap.add_argument("--mode", default="stream")
    ap.add_argument("--range", type=float, default=0.08, help="±秒")
    ap.add_argument("--step", type=float, default=0.005)
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/offset_sweep.json")
    args = ap.parse_args()

    imu_map = {
        "sweep": "dataset-room1_512_16",
        "sweep_room2": "dataset-room2_512_16",
        "sweep_room3": "dataset-room3_512_16",
    }
    base = "/home/aaa/schoolwork/data/tumvi"
    offsets = np.arange(-args.range, args.range + 1e-9, args.step)

    # 汇总所有窗口：对每个 td，把所有 pair 的 δ 收集起来
    pooled = {float(td): [] for td in offsets}
    pooled_mag = {float(td): ([], []) for td in offsets}
    used = 0

    for root in args.roots:
        seq = os.path.basename(root)
        sub = imu_map.get(seq)
        if not sub:
            continue
        imu = os.path.join(base, sub, "mav0", "imu0", "data.csv")
        if not os.path.exists(imu):
            continue
        z = np.load(os.path.join(root, "w02_700", f"{args.mode}_poses.npz"),
                    allow_pickle=True) if False else None
        for d in sorted(os.listdir(root)):
            wd = os.path.join(root, d)
            if not (os.path.isdir(wd) and d.startswith("w")):
                continue
            if not os.path.exists(os.path.join(wd, f"{args.mode}_poses.npz")):
                continue
            # 逐窗口做，避免一次性载入太多
            zz = np.load(os.path.join(wd, f"{args.mode}_poses.npz"), allow_pickle=True)
            if "pts" not in zz.files:
                continue
            cams = zz["cams"]
            frames = sorted(os.listdir(os.path.join(wd, "frames")))
            if len(frames) != len(cams):
                continue
            ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
            t_imu, gyro = load_imu(imu)
            R_bc = quat_to_R(QW, QX, QY, QZ)
            R_cb = R_bc.T
            n = len(cams)
            for td in offsets:
                for i in range(n):
                    for j in range(n):
                        if i == j:
                            continue
                        Rb = integrate_gyro(t_imu, gyro, ts[i] + td, ts[j] + td)
                        if Rb is None:
                            continue
                        Rp = R_bc @ Rb @ R_cb
                        Ro = cams[i][:3, :3].T @ cams[j][:3, :3]
                        pooled[float(td)].append(rot_angle(Ro.T @ Rp))
                        a, b = pooled_mag[float(td)]
                        a.append(rot_angle(Rb)); b.append(rot_angle(Ro))
            used += 1
        print(f"[scan] {seq} 完成，累计 {used} 个窗口")

    print(f"\n{'='*78}\n时间偏移扫描（{used} 个窗口，mode={args.mode}）")
    print(f"{'td [ms]':>10}{'δ 中位 [°]':>14}{'IMU 转角':>11}{'视觉转角':>11}{'视觉/IMU':>11}")
    best = None
    for td in offsets:
        v = pooled[float(td)]
        if not v:
            continue
        a, b = pooled_mag[float(td)]
        mi, mv = np.median(a), np.median(b)
        d = float(np.median(v))
        print(f"{td*1000:>10.1f}{d:>14.3f}{mi:>11.2f}{mv:>11.2f}{mv/max(mi,1e-9):>11.2f}")
        if best is None or d < best[1]:
            best = (td, d)

    if best:
        print(f"\n最优偏移 td = {best[0]*1000:+.1f} ms   δ 中位 = {best[1]:.3f}°")
        v0 = pooled.get(0.0, [])
        if v0:
            print(f"td=0 时 δ 中位 = {np.median(v0):.3f}°"
                  f"   改善 {np.median(v0)/max(best[1],1e-9):.2f}x")

    with open(args.out, "w") as f:
        json.dump({str(k): v for k, v in pooled.items()}, f)
    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
