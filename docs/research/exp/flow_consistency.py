#!/usr/bin/env python3
"""光流轨迹 3D 一致性：验证「用光流纠正稠密层叠」这条路有没有信号。

思路
----
一条 LK 光流轨迹贯穿 k 帧，每帧给出像素 (u,v)。用这个像素去索引该帧
MASt3R 的稠密点云 pts[k][v][u]，就得到 k 个 3D 点。

    几何自洽 → 这些点收敛到同一处（散布小）
    层叠     → 同一物理点被建成多层（散布大）

**关键：不需要光流提供深度。** 只需要它给出「哪些像素是同一物理点」这个关联，
深度由 MASt3R 的稠密点云提供。这绕开了「窄基线下光流与深度同源退化」的问题。

与 myslam 的一致性
------------------
LK 参数完全照抄 `src/frontend/mei_tracker.hpp`：
    窗口 31x31、4 层金字塔、前向-后向一致残差 > 2.0 px 判死
特征检测用 GFTT（也是 myslam 的选择）。

坐标系注意
----------
MASt3R 的 `load_images` 会把 512x512 裁成 384x512（垂直各切 64 px）。
所以像素 (u, v) 在 512 图里，对应点云里的 (u, v-64)。v 不在 [64, 448) 的
轨迹点没有对应的稠密点，跳过。
"""
import argparse
import os
import sys

import numpy as np


def load_poses_npz(run, mode):
    p = os.path.join(run, f"{mode}_poses.npz")
    if not os.path.exists(p):
        return None
    z = np.load(p, allow_pickle=True)
    if "pts" not in z.files:
        return None
    return dict(cams=z["cams"], pts=z["pts"], cnf=z["cnf"],
                focals=z["focals"], pps=z["pps"])


def track_tracks(frames, min_track_len, max_pts_per_frame=400, fb_thr=2.0, min_dist=12):
    """跑 LK，返回 {track_id: [(frame_idx, u, v), ...]}

    参数与 mei_tracker.hpp 一致。
    """
    import cv2

    grays = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in frames]
    if any(g is None for g in grays):
        raise RuntimeError("读不到帧")

    tracks = {}
    next_id = 0
    # 上一帧的点与其轨迹 id
    prev_pts = None
    prev_ids = None

    for k, g in enumerate(grays):
        if prev_pts is None or len(prev_pts) < 50:
            # 重新检测
            gftt = cv2.goodFeaturesToTrack(
                g, maxCorners=max_pts_per_frame, qualityLevel=0.01,
                minDistance=min_dist, blockSize=7)
            if gftt is None:
                prev_pts = None
                continue
            pts = gftt.reshape(-1, 2).astype(np.float32)
            ids = list(range(next_id, next_id + len(pts)))
            next_id += len(pts)
            for pid, (u, v) in zip(ids, pts):
                tracks[pid] = [(k, float(u), float(v))]
            prev_pts, prev_ids = pts, ids
            continue

        # 前向 LK
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(
            grays[k - 1], g, prev_pts, None,
            winSize=(31, 31), maxLevel=4)
        # 反向 LK
        back, bst, _ = cv2.calcOpticalFlowPyrLK(
            g, grays[k - 1], nxt, None,
            winSize=(31, 31), maxLevel=4)

        keep_pts, keep_ids = [], []
        h, w = g.shape[:2]
        # OpenCV 4.13 的 LK 输出是 (N,2)，老版本是 (N,1,2)：统一成 (N,2)
        nxt2 = nxt.reshape(-1, 2)
        back2 = back.reshape(-1, 2)
        for i in range(len(prev_pts)):
            if st.reshape(-1)[i] == 0 or bst.reshape(-1)[i] == 0:
                continue
            u, v = float(nxt2[i][0]), float(nxt2[i][1])
            if not (0 <= u < w and 0 <= v < h):
                continue
            # 前向-后向一致：往返残差 > 2px 判死（与 myslam 同款）
            dx = float(back2[i][0]) - float(prev_pts[i][0])
            dy = float(back2[i][1]) - float(prev_pts[i][1])
            if np.hypot(dx, dy) > fb_thr:
                continue
            keep_pts.append([u, v])
            keep_ids.append(prev_ids[i])
            tracks[prev_ids[i]].append((k, float(u), float(v)))

        # 补充新点：总点数低于预算时检测
        if len(keep_pts) < max_pts_per_frame:
            gftt = cv2.goodFeaturesToTrack(
                g, maxCorners=max_pts_per_frame - len(keep_pts),
                qualityLevel=0.01, minDistance=min_dist, blockSize=7)
            if gftt is not None:
                new = gftt.reshape(-1, 2).astype(np.float32)
                ids = list(range(next_id, next_id + len(new)))
                next_id += len(ids)
                for pid, (u, v) in zip(ids, new):
                    tracks[pid] = [(k, float(u), float(v))]
                    keep_pts.append([u, v])
                    keep_ids.append(pid)

        if not keep_pts:
            prev_pts = None
            continue
        prev_pts = np.array(keep_pts, dtype=np.float32)
        prev_ids = keep_ids

    # 只保留足够长的轨迹
    return {tid: pts for tid, pts in tracks.items() if len(pts) >= min_track_len}


def track_3d_spread(tracks, poses, crop_top=64):
    """每条轨迹的 3D 散布（相对到相机距离归一化）"""
    pts = poses["pts"]          # (N, Hm, Wm, 3)
    N, Hm, Wm = pts.shape[:3]
    cams = poses["cams"]

    out = []
    for tid, tr in tracks.items():
        P = []
        for (k, u, v) in tr:
            if k >= N:
                continue
            ui = int(round(u))
            vi = int(round(v)) - crop_top     # 512 图 -> 384 图
            if not (0 <= ui < Wm and 0 <= vi < Hm):
                continue
            p = pts[k][vi, ui]
            if not np.all(np.isfinite(p)):
                continue
            P.append(p)
        if len(P) < 3:
            continue
        P = np.array(P)
        c = np.median(P, axis=0)
        spread = float(np.median(np.linalg.norm(P - c, axis=1)))
        # 归一化：用轨迹首尾相机中心的距离做尺度参考
        cam0 = cams[tr[0][0]][:3, 3]
        cam1 = cams[tr[-1][0]][:3, 3]
        baseline = float(np.linalg.norm(cam1 - cam0))
        depth = float(np.median(np.linalg.norm(P - cam0, axis=1)))
        ref = max(depth, 1e-3)
        out.append(dict(tid=tid, n=len(P), spread=spread,
                        spread_rel=spread / ref,
                        baseline=baseline, depth=depth))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--min-len", type=int, default=4)
    ap.add_argument("--max-pts", type=int, default=400)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    frames = sorted(os.path.join(args.run, "frames", f)
                    for f in os.listdir(os.path.join(args.run, "frames"))
                    if f.endswith(".jpg"))
    print(f"[data] {len(frames)} 帧")

    print("[flow] LK 跟踪（31x31 / 4 层 / FB 2.0px）...", flush=True)
    tracks = track_tracks(frames, args.min_len, args.max_pts)
    lens = [len(v) for v in tracks.values()]
    print(f"       {len(tracks)} 条轨迹，长度中位 {np.median(lens) if lens else 0:.0f}，"
          f"最长 {max(lens) if lens else 0}")

    for mode in ("global", "stream"):
        poses = load_poses_npz(args.run, mode)
        if poses is None:
            continue
        rows = track_3d_spread(tracks, poses)
        if not rows:
            print(f"[{mode}] 无有效轨迹")
            continue
        rel = np.array([r["spread_rel"] for r in rows])
        print(f"\n{'='*70}\n[{mode}]  轨迹 {len(rows)} 条")
        print(f"  归一化 3D 散布 spread/depth:")
        print(f"    中位 {np.median(rel):.5f}   均值 {rel.mean():.5f}")
        print(f"    p25 {np.percentile(rel,25):.5f}  p75 {np.percentile(rel,75):.5f}  "
              f"p90 {np.percentile(rel,90):.5f}")
        if args.out:
            np.save(args.out.replace('.npz', f'_{mode}.npy'), rel)
            print(f"    [out] {args.out.replace('.npz', f'_{mode}.npy')}")


if __name__ == "__main__":
    main()
