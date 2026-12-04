#!/usr/bin/env python3
"""批量验证：惯性一致性作为层叠预测器（跨序列、跨窗口、跨范式）。

单窗口只有 6–8 个 pair，不足以支撑相关性结论。本脚本遍历所有已跑的
sweep 目录，把 (旋转不一致度 δ, 层叠 r) 收集成一个池，做整体统计。

同时验证一个更强的命题：
  「按 δ 剔除不可信的视角对后，剩余几何是否真的更准」
  用「δ < 阈值 的子集」与「全集」比较层叠中位数，并给出剔除比例，
  以排除「只要样本少就更好」的平凡解释。
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, rot_angle,
                            err_map_stats, quat_to_R, QW, QX, QY, QZ)


def collect(run_dir, mode, imu_path, min_conf=1.0):
    p = os.path.join(run_dir, f"{mode}_poses.npz")
    if not os.path.exists(p):
        return []
    z = np.load(p, allow_pickle=True)
    if "pts" not in z.files:
        return []          # 旧版 sweep 未存点云，跳过
    cams, pts, cnf = z["cams"], z["pts"], z["cnf"]
    focals, pps = z["focals"], z["pps"]
    frames = sorted(os.listdir(os.path.join(run_dir, "frames")))
    ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
    if len(frames) != len(cams):
        return []
    t_imu, gyro = load_imu(imu_path)
    R_bc = quat_to_R(QW, QX, QY, QZ)
    R_cb = R_bc.T

    grp = z["grp"] if "grp" in z else np.array([])
    out = []
    n = len(cams)
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            st = err_map_stats(cams, pts, cnf, focals, pps, i, j, min_conf)
            if st is None:
                continue
            stack, vol5, _ = st
            Rij_body = integrate_gyro(t_imu, gyro, ts[i], ts[j])
            if Rij_body is None:
                continue
            Rij_pred = R_bc @ Rij_body @ R_cb
            Rij_obs = cams[i][:3, :3].T @ cams[j][:3, :3]
            d = rot_angle(Rij_obs.T @ Rij_pred)
            ang_imu = rot_angle(Rij_body)
            ang_vis = rot_angle(Rij_obs)
            kind = "all"
            if grp.size == n:
                kind = "same" if grp[i] == grp[j] else "cross"
            out.append(dict(run=os.path.basename(run_dir), mode=mode, i=int(i), j=int(j),
                            stack=float(stack), vol5=float(vol5), drot=float(d),
                            ang_imu=float(ang_imu), ang_vis=float(ang_vis),
                            dt=float(ts[j] - ts[i]), kind=kind))
    return out


def report(rows, label):
    if len(rows) < 5:
        print(f"\n[{label}] n={len(rows)} 太少，跳过")
        return
    S = np.array([r["stack"] for r in rows])
    D = np.array([r["drot"] for r in rows])
    V = np.array([r["ang_vis"] for r in rows])
    A = np.array([r["ang_imu"] for r in rows])
    print(f"\n{'='*80}\n[{label}]  n={len(rows)} pairs")
    print(f"  层叠 median(|r|) : 中位 {np.median(S):.4f}  IQR {np.percentile(S,25):.4f}–{np.percentile(S,75):.4f}")
    print(f"  旋转不一致 δ     : 中位 {np.median(D):.3f}°  IQR {np.percentile(D,25):.3f}–{np.percentile(D,75):.3f}°")
    print(f"  转角量级         : IMU {np.median(A):.2f}°  vs  视觉 {np.median(V):.2f}°"
          f"  (比 {np.median(V)/max(np.median(A),1e-9):.2f}x)")
    pr = np.corrcoef(D, S)[0, 1]
    rk = np.corrcoef(np.argsort(np.argsort(D)), np.argsort(np.argsort(S)))[0, 1]
    print(f"  corr(δ, 层叠)    : Pearson {pr:+.4f}   Spearman {rk:+.4f}")

    # 分位分组（五分位，避免三分位太粗）
    qs = np.quantile(D, [0.2, 0.4, 0.6, 0.8])
    bins = np.digitize(D, qs)
    print(f"  按 δ 五分位：")
    for b in range(5):
        m = bins == b
        if m.sum():
            print(f"    Q{b+1} (δ~{np.median(D[m]):6.2f}°) : n={m.sum():3d}  "
                  f"层叠中位 {np.median(S[m]):.4f}")

    # 裁决模拟：按 δ 阈值剔除，看剩余层的层叠是否更低，
    # 并与「随机剔除同样比例」对照，排除「样本少先赢」的平凡解释。
    print(f"  按 δ 阈值剔除（对照随机剔除同比例）：")
    rng = np.random.default_rng(0)
    for pct in (0.2, 0.4, 0.6):
        thr = np.quantile(D, pct)
        keep = D <= thr
        if keep.sum() < 5:
            continue
        base = np.median(S)
        sel = np.median(S[keep])
        # 随机剔除相同比例，重复 200 次取中位
        rand = []
        for _ in range(200):
            idx = rng.choice(len(S), keep.sum(), replace=False)
            rand.append(np.median(S[idx]))
        rmed = np.median(rand)
        print(f"    剔除 {pct*100:2.0f}% (δ>{thr:5.2f}°) : 剩余 {keep.sum():3d}  "
              f"层叠中位 {sel:.4f}  (随机同量 {rmed:.4f}, 改善 {rmed/max(sel,1e-9):.2f}x)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", default=[
        "/home/aaa/schoolwork/gsrun/sweep",
        "/home/aaa/schoolwork/gsrun/sweep_room2",
        "/home/aaa/schoolwork/gsrun/sweep_room3",
    ])
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/imu_pool.json")
    args = ap.parse_args()

    imu_map = {
        "sweep": "/home/aaa/schoolwork/data/tumvi/dataset-room1_512_16/mav0/imu0/data.csv",
        "sweep_room2": "/home/aaa/schoolwork/data/tumvi/dataset-room2_512_16/mav0/imu0/data.csv",
        "sweep_room3": "/home/aaa/schoolwork/data/tumvi/dataset-room3_512_16/mav0/imu0/data.csv",
    }

    allrows = []
    for root in args.roots:
        seq = os.path.basename(root)
        imu = imu_map.get(seq)
        if not imu or not os.path.exists(imu):
            print(f"[skip] {seq}: 无对应 IMU")
            continue
        for d in sorted(glob.glob(os.path.join(root, "w*_*"))):
            if not os.path.isdir(d):
                continue
            for mode in ("global", "stream"):
                rows = collect(d, mode, imu)
                for r in rows:
                    r["seq"] = seq
                allrows.extend(rows)
        print(f"[collect] {seq}: 累计 {len(allrows)} pairs")

    if not allrows:
        print("[err] 无数据")
        return

    print(f"\n总样本 {len(allrows)} pairs")
    report(allrows, "全部")
    for m in ("global", "stream"):
        report([r for r in allrows if r["mode"] == m], f"mode={m}")
    for s in sorted(set(r["seq"] for r in allrows)):
        report([r for r in allrows if r["seq"] == s], f"seq={s}")
    cross = [r for r in allrows if r["kind"] == "cross"]
    same = [r for r in allrows if r["kind"] == "same"]
    if cross:
        report(cross, "stream 跨 chunk")
    if same:
        report(same, "stream chunk 内")

    with open(args.out, "w") as f:
        json.dump(allrows, f, indent=1)
    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
