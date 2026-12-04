#!/usr/bin/env python3
"""核心验证：惯性先验能否预测并降低层叠。

这是候选 D（惯性裁决的高斯落地）的第一步实验，回答两个问题：

  Q1 诊断：MASt3R 的相对旋转与 IMU 陀螺积分的一致性，能否预测层叠？
         如果可以，说明「惯性一致性」是一个合法的 χ² 依据。
  Q2 干预：用 IMU 相对旋转替换 MASt3R 的旋转，层叠是否下降？
         如果可以，说明层叠的一部分确实来自旋转误差，而不是深度本身。

为什么用陀螺积分
----------------
短时窗（<1 s）内，MEMS 陀螺的角度随机游走远小于视觉旋转的误差；
而且陀螺是**独立于视觉**的测量，不共享同一个退化源。
加速度计则不同：它需要重力分离和速度积分，短窗内不可靠。故只用陀螺。

坐标系关系
----------
IMU 输出 body 系角速度（TUM VI 的 w_RS_S_* 即 body 系）。
陀螺积分给 R_ij^body = body_j 相对 body_i。
MASt3R 给 cam2world，故 R_ij^cam = R_i^T R_j。
两者通过外参连接：R_ij^cam = R_cb · R_ij^body · R_bc
（R_bc = camera-in-body，来自 config/tum_vi.lua 的 quaternion）
"""
import argparse
import json
import os

import numpy as np

# TUM VI cam0 官方外参（camera in body），config/tum_vi.lua
QW, QX, QY, QZ = (-0.007688510750625, -0.013355443369657,
                  -0.694796521648944, 0.719041245297768)


def quat_to_R(w, x, y, z):
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def so3_exp(phi):
    th = np.linalg.norm(phi)
    if th < 1e-12:
        return np.eye(3)
    k = phi / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def rot_angle(R):
    """旋转矩阵的转角（度）"""
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def load_imu(path):
    """读 IMU，自动判定哪三列是角速度。

    为什么不能信 header
    -------------------
    TUM VI 的官方 header 是 `w_x,w_y,w_z,a_x,a_y,a_z`，但 HuggingFace 镜像
    `gladiator7737/tum-vi` 的 bag 里实际是 **反过来**的（a 在前、w 在后）。
    直接按 header 取会把重力当角速度，积分出 60°/0.9s 的假旋转。

    判据：静止/慢速时加速度模长应 ≈9.81，角速度模长应 ≈0。
    取模长中位数更接近 9.81 的那一组为加速度计。
    """
    arr = np.loadtxt(path, delimiter=",", comments="#")
    t = arr[:, 0] * 1e-9
    g1 = np.median(np.linalg.norm(arr[:, 1:4], axis=1))
    g2 = np.median(np.linalg.norm(arr[:, 4:7], axis=1))
    if abs(g1 - 9.81) < abs(g2 - 9.81):
        gyro = arr[:, 4:7]       # 实际顺序 a 在前
        order = "a|w (与 header 相反)"
    else:
        gyro = arr[:, 1:4]
        order = "w|a (与 header 一致)"
    print(f"[imu] 列顺序判定: {order}  (|c0-2|中位={g1:.3f}, |c3-5|中位={g2:.3f})")
    return t, gyro


def integrate_gyro(t_imu, gyro, t0, t1):
    """[t0, t1] 的陀螺积分，返回 R(t1 相对 t0)，body 系"""
    m = (t_imu >= t0) & (t_imu <= t1)
    if m.sum() < 2:
        return None
    ts = t_imu[m]
    ws = gyro[m]
    R = np.eye(3)
    for k in range(len(ts) - 1):
        dt = ts[k + 1] - ts[k]
        if dt <= 0 or dt > 0.1:
            continue
        w = 0.5 * (ws[k] + ws[k + 1])
        R = R @ so3_exp(w * dt)
    return R


def err_map_stats(cams, pts, cnf, focals, pps, i, j, min_conf=1.0):
    """视角 i 的点投到 j，返回 (median|r|, vol5, 像素级 r)"""
    H, W = pts[0].shape[:2]
    R, c = cams[j][:3, :3], cams[j][:3, 3]
    dj = ((pts[j].reshape(-1, 3) - c) @ R)[:, 2].reshape(H, W)
    Pi = (pts[i].reshape(-1, 3) - c) @ R
    Z = Pi[:, 2]
    ok = Z > 0.05
    if ok.sum() < 500:
        return None
    f = focals[j]
    cx_, cy_ = pps[j]
    U = f * Pi[:, 0] / np.where(ok, Z, 1) + cx_
    V = f * Pi[:, 1] / np.where(ok, Z, 1) + cy_
    ui, vi = np.round(U).astype(int), np.round(V).astype(int)
    inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
    if inb.sum() < 500:
        return None
    ui, vi = ui[inb], vi[inb]
    zp, zo = Pi[inb, 2], dj[vi, ui]
    good = (zo > 0.05) & (cnf[j][vi, ui] > min_conf) & (cnf[i].reshape(-1)[inb] > min_conf)
    if good.sum() < 300:
        return None
    r = (zp[good] - zo[good]) / zo[good]
    return float(np.median(np.abs(r))), float((np.abs(r) > 0.05).mean()), r


def rebuild_with_imu_rot(cams, pts, timestamps, t_imu, gyro, R_bc, mode="chain"):
    """用 IMU 陀螺积分替换相对旋转，重建位姿链；点云随之重表达。

    保持 cam0 的世界位姿与各视角的**相机系**点云不变，只改世界系旋转。
    """
    n = len(cams)
    R_cb = R_bc.T
    cams_new = np.array([c.copy() for c in cams])

    if mode == "chain":
        # 累积：R_k' = R_0 * prod(R_imu_cam)
        R_cur = cams[0][:3, :3].copy()
        for j in range(1, n):
            Rij_body = integrate_gyro(t_imu, gyro, timestamps[j - 1], timestamps[j])
            if Rij_body is None:
                return None
            Rij_cam = R_bc @ Rij_body @ R_cb
            R_cur = R_cur @ Rij_cam
            cams_new[j][:3, :3] = R_cur
    else:  # "pair0"：每帧直接从 cam0 积分，避免链式累积
        for j in range(1, n):
            R0j_body = integrate_gyro(t_imu, gyro, timestamps[0], timestamps[j])
            if R0j_body is None:
                return None
            R0j_cam = R_bc @ R0j_body @ R_cb
            cams_new[j][:3, :3] = cams[0][:3, :3] @ R0j_cam

    # 点云重表达：X_w' = R' R^T (X_w - t) + t
    pts_new = []
    for k in range(n):
        R_old, t_old = cams[k][:3, :3], cams[k][:3, 3]
        R_new, t_new = cams_new[k][:3, :3], cams_new[k][:3, 3]
        Xc = (pts[k].reshape(-1, 3) - t_old) @ R_old
        Xw = Xc @ R_new.T + t_new
        pts_new.append(Xw.reshape(pts[k].shape))
    return cams_new, pts_new


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="sweep 的某个 wXX_YYY 目录")
    ap.add_argument("--imu", default="/home/aaa/schoolwork/data/tumvi/dataset-room2_512_16/mav0/imu0/data.csv")
    ap.add_argument("--mode", default="global", choices=["global", "stream"])
    ap.add_argument("--min-conf", type=float, default=1.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    z = np.load(os.path.join(args.run, f"{args.mode}_poses.npz"), allow_pickle=True)
    cams, pts, cnf = z["cams"], z["pts"], z["cnf"]
    focals, pps = z["focals"], z["pps"]
    n = len(cams)

    frames = sorted(os.listdir(os.path.join(args.run, "frames")))
    ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
    print(f"[data] {n} views, 跨度 {ts[-1]-ts[0]:.3f}s")

    t_imu, gyro = load_imu(args.imu)
    print(f"[imu] {len(t_imu)} samples, {1/np.median(np.diff(t_imu)):.1f} Hz")

    R_bc = quat_to_R(QW, QX, QY, QZ)
    R_cb = R_bc.T

    # ---------- Q1：诊断 ----------
    rows = []
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            st = err_map_stats(cams, pts, cnf, focals, pps, i, j, args.min_conf)
            if st is None:
                continue
            stk, vol5, _ = st
            Rij_body = integrate_gyro(t_imu, gyro, ts[i], ts[j])
            if Rij_body is None:
                continue
            # R_cam_j_cam_i = R_cam<-imu · R_body_j_body_i · R_imu<-cam
            Rij_cam_pred = R_bc @ Rij_body @ R_cb
            Rij_cam_obs = cams[i][:3, :3].T @ cams[j][:3, :3]
            d_rot = rot_angle(Rij_cam_obs.T @ Rij_cam_pred)
            # 相对基线（弧度尺度上的量级参考）
            rows.append(dict(i=i, j=j, stack=stk, vol5=vol5, drot_deg=d_rot,
                             dt=float(ts[j] - ts[i])))

    if not rows:
        print("[err] 无有效 pair")
        return

    S = np.array([r["stack"] for r in rows])
    D = np.array([r["drot_deg"] for r in rows])
    print(f"\n{'='*78}\nQ1 惯性一致性 vs 层叠  (n={len(rows)} pairs)")
    print(f"  层叠 median(|r|) : 中位 {np.median(S):.4f}  范围 {S.min():.4f}–{S.max():.4f}")
    print(f"  旋转不一致       : 中位 {np.median(D):.3f}°   范围 {D.min():.3f}–{D.max():.3f}°")
    # 量级诊断：只比转角大小，与外参无关
    mags = []
    for r in rows[:200]:
        i, j = r["i"], r["j"]
        Rij_body = integrate_gyro(t_imu, gyro, ts[i], ts[j])
        if Rij_body is None:
            continue
        ang_imu = rot_angle(Rij_body)
        ang_vis = rot_angle(cams[i][:3, :3].T @ cams[j][:3, :3])
        mags.append((ang_imu, ang_vis))
    if mags:
        ai = np.array([m[0] for m in mags]); av = np.array([m[1] for m in mags])
        print(f"  转角量级   IMU 中位 {np.median(ai):.3f}°  MASt3R 中位 {np.median(av):.3f}°"
              f"   比值 {np.median(av)/max(np.median(ai),1e-9):.2f}")

    for name, a in (("Pearson", np.corrcoef(D, S)[0, 1]),
                    ("Spearman", np.corrcoef(np.argsort(np.argsort(D)),
                                             np.argsort(np.argsort(S)))[0, 1])):
        print(f"  corr(旋转不一致, 层叠) [{name:8s}] = {a:+.4f}")

    # 分位数分组：不一致度高的一组，层叠是否也高
    q = np.quantile(D, [0.33, 0.67])
    lo = S[D <= q[0]]
    mid = S[(D > q[0]) & (D <= q[1])]
    hi = S[D > q[1]]
    print(f"\n  按旋转不一致度三分位：")
    print(f"    低 (<= {q[0]:.2f}°) : n={len(lo):3d}  层叠中位 {np.median(lo):.4f}")
    print(f"    中             : n={len(mid):3d}  层叠中位 {np.median(mid):.4f}")
    print(f"    高 (> {q[1]:.2f}°)  : n={len(hi):3d}  层叠中位 {np.median(hi):.4f}")
    if len(hi) and len(lo):
        print(f"    高低比 = {np.median(hi)/max(np.median(lo),1e-9):.2f}x")

    # ---------- Q2：干预 ----------
    print(f"\n{'='*78}\nQ2 用 IMU 旋转替换后的层叠")
    base_m, base_v = np.median(S), np.mean([r["vol5"] for r in rows])
    print(f"  baseline (MASt3R 原始)   : median(|r|)={base_m:.4f}  vol5={base_v:.4f}")

    for mode in ("chain", "pair0"):
        out = rebuild_with_imu_rot(cams, pts, ts, t_imu, gyro, R_bc, mode)
        if out is None:
            print(f"  {mode:22s}: 失败")
            continue
        cams_n, pts_n = out
        vals, vols = [], []
        for i in range(n):
            for j in range(n):
                if i == j:
                    continue
                st = err_map_stats(cams_n, pts_n, cnf, focals, pps, i, j, args.min_conf)
                if st is None:
                    continue
                vals.append(st[0]); vols.append(st[1])
        if vals:
            print(f"  IMU 旋转 {mode:15s}: median(|r|)={np.median(vals):.4f}  "
                  f"vol5={np.mean(vols):.4f}  "
                  f"({np.median(vals)/max(base_m,1e-9):.2f}x vs baseline)")

    if args.out:
        with open(args.out, "w") as f:
            json.dump(rows, f, indent=1)
        print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
