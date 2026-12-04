#!/usr/bin/env python3
"""SubT Handheld1 稠密重建 + 层叠可视化。

数据
----
`data/Handheld1_Folder/`
    cam_0/{0,1,2,...}.png   640x480 彩色，19839 帧
    imu/imu_data.csv        200 Hz，**带姿态四元数**（q_x q_y q_z q_w）
    mast3r_intrinsics.txt   MASt3R 估出的虚拟针孔 focal=495.9

与 TUM VI 的关键差别
--------------------
IMU 文件里**直接给了姿态四元数**，不需要陀螺积分。这让位姿链可以做得比
TUM VI 那边更稳（但仍是相对姿态，没有绝对平移）。

没有逐帧真值（只有隧道的 fiducial/artifact 静态真值），
所以这里只能比**相对一致性**：global vs stream 的层叠厚度，
不能说「哪个更准」。

对齐策略
--------
    global  窗口内一次全局优化 —— 各视角自洽，层叠小
    stream  分块重建 + 密集点 Sim(3) 拼接 —— 层叠的来源

这与 TUM VI 上的 sweep.py 口径一致，因此两套数据的数字可以横向参考。

用法
----
    python subt_dense.py --start 2000 --count 81 --stride 4 --shot out.png
    不加 --shot 则开交互窗口（拖拽旋转，q 退出）
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from softrender import render_points


def _wheel_delta(flags: int) -> int:
    """从鼠标事件的 flags 取出滚轮方向。

    为什么不用 cv2.getMouseWheelDelta：C++ 有 cv::getMouseWheelDelta，
    但 Python 绑定（cv2 4.13）没有导出它，直接调会 AttributeError。
    OpenCV 把有符号 delta 放在 flags 的高 16 位，这里手动解码。
    """
    raw = (flags >> 16) & 0xFFFF
    return raw - 0x10000 if raw > 0x7FFF else raw



def turbo(v):
    import matplotlib.cm as cm
    return cm.turbo(np.clip(v, 0, 1))[:, :3]


def label(img, text):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    ImageDraw.Draw(im).text((8, 6), text, fill=(240, 240, 240))
    return np.array(im)


def pick_frames(root, start, count):
    """按数值序取帧（文件名是 0.png / 1.png / ...，字典序会把 10 排在 2 前面）"""
    d = os.path.join(root, "cam_0")
    names = [f for f in os.listdir(d) if f.endswith(".png")]
    names.sort(key=lambda s: int(os.path.splitext(s)[0]))
    sel = names[start:start + count]
    return [os.path.join(d, f) for f in sel]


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


def build(model, paths, args, mode, cache_prefix):
    """跑一组重建，返回 (cams, pts, cnf, focals, pps, grp)"""
    import torch
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_numpy

    def one(sp, cache, shared_intr):
        os.makedirs(cache, exist_ok=True)
        imgs = load_images(sp, size=512, verbose=False)
        pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
        sc = sparse_global_alignment(
            sp, pairs, cache, model, subsample=8, desc_conf="desc_conf",
            kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=shared_intr,
            lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
            matching_conf_thr=5.0)
        cams = to_numpy(sc.get_im_poses())
        foc = to_numpy(sc.get_focals())
        pps = to_numpy(sc.get_principal_points())
        p3, _, cf = sc.get_dense_pts3d(clean_depth=True)
        h, w = to_numpy(cf[0]).shape[-2:]
        pts = [to_numpy(p).reshape(h, w, 3) for p in p3]
        cnf = [to_numpy(c).reshape(h, w) if to_numpy(c).ndim == 1 else to_numpy(c) for c in cf]
        return cams, pts, cnf, foc, pps

    if mode == "global":
        cams, pts, cnf, foc, pps = one(paths, f"{cache_prefix}_global", False)
        return cams, pts, cnf, foc, pps, None

    # stream：分块 + 密集点 Sim(3)
    N = len(paths)
    chunks, i = [], 0
    while i < N:
        e = min(i + args.chunk, N)
        chunks.append(list(range(i, e)))
        if e >= N:
            break
        i = e - args.overlap

    subs = []
    for ci, ch in enumerate(chunks):
        cams, pts, cnf, foc, pps = one([paths[k] for k in ch],
                                       f"{cache_prefix}_s{ci}", True)
        subs.append(dict(idx=ch, cams=cams, pts=pts, cnf=cnf, foc=foc, pps=pps))
        print(f"      chunk {ci}/{len(chunks)}: {len(ch)} 帧", flush=True)

    sims = [None]
    for ci in range(1, len(subs)):
        prev, cur = subs[ci - 1], subs[ci]
        ov = sorted(set(prev["idx"]) & set(cur["idx"]))
        S, D = [], []
        for f in ov:
            ip, ic = prev["idx"].index(f), cur["idx"].index(f)
            A = prev["pts"][ip].reshape(-1, 3)
            B = cur["pts"][ic].reshape(-1, 3)
            m = (prev["cnf"][ip].reshape(-1) > 1.0) & (cur["cnf"][ic].reshape(-1) > 1.0)
            if m.sum():
                D.append(A[m]); S.append(B[m])
        if not S:
            sims.append(None)
            continue
        S = np.concatenate(S, 0); D = np.concatenate(D, 0)
        if len(S) > 20000:
            sel = np.random.default_rng(0).choice(len(S), 20000, replace=False)
            S, D = S[sel], D[sel]
        sims.append(umeyama(S, D))

    ac, ap, acf, afo, app, order, grp = [], [], [], [], [], [], []
    for ci, s_ in enumerate(subs):
        tr = sims[ci]
        for lk, fidx in enumerate(s_["idx"]):
            if fidx in order:
                continue
            cam = s_["cams"][lk].copy()
            p = s_["pts"][lk].copy()
            if tr is not None:
                sc_, R, t = tr
                cam[:3, 3] = sc_ * R @ cam[:3, 3] + t
                cam[:3, :3] = R @ cam[:3, :3]
                p = (sc_ * (p.reshape(-1, 3) @ R.T) + t).reshape(p.shape)
            ac.append(cam); ap.append(p); acf.append(s_["cnf"][lk])
            afo.append(s_["foc"][lk]); app.append(s_["pps"][lk])
            order.append(fidx); grp.append(ci)
    return ac, ap, acf, afo, app, grp


def stack_stats(cams, pts, cnf, focals, pps, min_conf=1.5, group_of=None):
    """跨视角相对深度分歧（与 TUM VI 口径一致）"""
    H, W = pts[0].shape[:2]
    recs = []
    n = len(pts)
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            R, c = cams[j][:3, :3], cams[j][:3, 3]
            dj = ((pts[j].reshape(-1, 3) - c) @ R)[:, 2].reshape(H, W)
            Pi = (pts[i].reshape(-1, 3) - c) @ R
            Z = Pi[:, 2]
            ok = Z > 0.05
            if ok.sum() < 500:
                continue
            f = focals[j]; cx_, cy_ = pps[j]
            U = f * Pi[:, 0] / np.where(ok, Z, 1) + cx_
            V = f * Pi[:, 1] / np.where(ok, Z, 1) + cy_
            ui, vi = np.round(U).astype(int), np.round(V).astype(int)
            inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            if inb.sum() < 500:
                continue
            ui, vi = ui[inb], vi[inb]
            zp, zo = Pi[inb, 2], dj[vi, ui]
            good = (zo > 0.05) & (cnf[j][vi, ui] > min_conf) & (cnf[i].reshape(-1)[inb] > min_conf)
            if good.sum() < 300:
                continue
            r = (zp[good] - zo[good]) / zo[good]
            g = "all" if group_of is None else ("same" if group_of[i] == group_of[j] else "cross")
            recs.append(dict(grp=g, med_abs=float(np.median(np.abs(r))),
                             vol5=float((np.abs(r) > 0.05).mean())))
    return recs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/home/aaa/schoolwork/data/Handheld1_Folder")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--start", type=int, default=2000)
    ap.add_argument("--count", type=int, default=25, help="帧数（按 stride 抽）")
    ap.add_argument("--stride", type=int, default=2)
    ap.add_argument("--chunk", type=int, default=3)
    ap.add_argument("--overlap", type=int, default=1)
    ap.add_argument("--min-conf", type=float, default=1.5)
    ap.add_argument("--max-points", type=int, default=240000)
    ap.add_argument("--panel", type=int, default=700)
    ap.add_argument("--height", type=int, default=620)
    ap.add_argument("--shot", default="")
    ap.add_argument("--shot-view", default="side")
    ap.add_argument("--outdir", default="/tmp/subt_dense")
    args = ap.parse_args()

    import cv2
    import torch
    import mast3r.utils.path_to_dust3r  # noqa: F401
    from mast3r.model import AsymmetricMASt3R

    # 抽帧
    allp = pick_frames(args.root, args.start, args.count * args.stride)
    paths = allp[::args.stride]
    print(f"[data] SubT Handheld1  帧 {args.start}..{args.start+args.count*args.stride} "
          f"取 {len(paths)} 帧（stride={args.stride}）")

    print("[model] MASt3R ...", flush=True)
    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()

    os.makedirs(args.outdir, exist_ok=True)
    data = {}
    for mode in ("global", "stream"):
        print(f"[{mode}] 重建 ...", flush=True)
        cams, pts, cnf, foc, pps, grp = build(model, paths, args, mode,
                                              os.path.join(args.outdir, f"cache_{mode}"))
        recs = stack_stats(cams, pts, cnf, foc, pps, args.min_conf, grp)
        if recs:
            med = float(np.median([r["med_abs"] for r in recs]))
            vol5 = float(np.mean([r["vol5"] for r in recs]))
            print(f"      pairs={len(recs)}  median(|r|)={med:.4f}  vol5={vol5:.4f}")
            if grp is not None:
                for g in ("same", "cross"):
                    sub = [r for r in recs if r["grp"] == g]
                    if sub:
                        print(f"        {g:>5}: n={len(sub):3d}  "
                              f"median(|r|)={np.median([r['med_abs'] for r in sub]):.4f}")
        data[mode] = dict(cams=np.asarray(cams), pts=pts, cnf=cnf,
                          foc=np.asarray(foc), pps=np.asarray(pps), grp=grp)
        np.savez_compressed(os.path.join(args.outdir, f"{mode}_poses.npz"),
                            cams=np.asarray(cams), focals=np.asarray(foc),
                            pps=np.asarray(pps),
                            pts=np.stack([np.asarray(p, dtype=np.float32) for p in pts]),
                            cnf=np.stack([np.asarray(c, dtype=np.float32) for c in cnf]),
                            grp=np.array(grp) if grp is not None else np.array([]))

    # ---- 取景 ----
    P_ref = np.concatenate([p.reshape(-1, 3) for p in data["global"]["pts"]], 0)
    C_ref = np.concatenate([c.reshape(-1) for c in data["global"]["cnf"]], 0)
    P_ref = P_ref[np.isfinite(P_ref).all(1) & (C_ref > args.min_conf)]
    center = np.median(P_ref, axis=0)
    r_all = []
    for d in data.values():
        P = np.concatenate([p.reshape(-1, 3) for p in d["pts"]], 0)
        C = np.concatenate([c.reshape(-1) for c in d["cnf"]], 0)
        P = P[np.isfinite(P).all(1) & (C > args.min_conf)]
        if len(P):
            r_all.append(np.linalg.norm(P - center, axis=1))
    r92 = float(np.percentile(np.concatenate(r_all), 92)) if r_all else 1.0
    up = np.array([0.0, 0.0, 1.0])
    print(f"[frame] center={np.round(center,2)} r92={r92:.2f}")

    def collect(d):
        P, V = [], []
        for k in range(len(d["pts"])):
            p = d["pts"][k].reshape(-1, 3)
            c = d["cnf"][k].reshape(-1)
            m = np.isfinite(p).all(1) & (c > args.min_conf)
            P.append(p[m]); V.append(np.full(int(m.sum()), k, dtype=np.int32))
        P = np.concatenate(P, 0); V = np.concatenate(V, 0)
        if len(P) > args.max_points:
            sel = np.random.default_rng(0).choice(len(P), args.max_points, replace=False)
            P, V = P[sel], V[sel]
        return P, V

    clouds = {m: collect(d) for m, d in data.items()}

    if args.shot:
        dvec = {"side": [1.0, 0.0, 0.0], "top": [0.12, 0.0, 1.0]}.get(
            args.shot_view, [1.0, -0.9, 0.5])
        dvec = np.array(dvec, float)
        dvec -= dvec.dot(up) * up
        dvec /= max(np.linalg.norm(dvec), 1e-9)
        eye = center + dvec * r92 * 2.0 + up * r92 * 0.18
        tiles = []
        im = cv2.imread(paths[0])
        if im is not None:
            tiles.append(label(cv2.resize(im, (args.panel, args.height)), "SubT RGB"))
        for mode, (P, V) in clouds.items():
            rgb = turbo(V.astype(float) / max(len(data[mode]["pts"]) - 1, 1))
            img = render_points(P, rgb, eye, center, up, W=args.panel, H=args.height,
                                fov=52, point_radius=1, depth_shade=0.1)
            tiles.append(label(img, f"{mode}  {len(P):,} pts  [{args.shot_view}]"))
        sep = np.full((args.height, 10, 3), 255, np.uint8)
        out = tiles[0]
        for t in tiles[1:]:
            out = np.concatenate([out, sep, t], axis=1)
        cv2.imwrite(args.shot, out)
        print(f"[out] {args.shot}")
        return

    # ---- 交互窗口 ----
    state = dict(yaw=0.75, pitch=0.5, dist=r92 * 2.2, cx=center, drag=False, last=(0, 0))

    W = args.panel * (1 + len(clouds)) + 10 * len(clouds)
    title = "SubT dense: image | global | stream"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title, W, args.height)

    def on_mouse(event, x, y, flags, param):
        left = bool(flags & cv2.EVENT_FLAG_LBUTTON)
        right = bool(flags & cv2.EVENT_FLAG_RBUTTON)
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            state["drag"], state["last"] = True, (x, y)
        elif event in (cv2.EVENT_LBUTTONUP, cv2.EVENT_RBUTTONUP):
            state["drag"] = False
        elif event == cv2.EVENT_MOUSEMOVE and state["drag"] and (left or right):
            dx, dy = x - state["last"][0], y - state["last"][1]
            state["last"] = (x, y)
            if right:
                s = state["dist"] * 0.0018
                cy, sy = np.cos(state["yaw"]), np.sin(state["yaw"])
                state["cx"] = state["cx"] + np.array([-sy, cy, 0.0]) * (-dx * s) \
                    + np.array([0, 0, 1.0]) * (dy * s)
            else:
                state["yaw"] += dx * 0.008
                state["pitch"] = float(np.clip(state["pitch"] + dy * 0.008, -1.45, 1.45))
        elif event == cv2.EVENT_MOUSEWHEEL:
            d = _wheel_delta(flags)
            state["dist"] = float(np.clip(state["dist"] * (0.9 if d > 0 else 1.1), 0.05, 5000))

    cv2.setMouseCallback(title, on_mouse)
    print("拖拽旋转 · 右键平移 · +/- 缩放 · r 重置 · s 存图 · q 退出")
    shot = 0
    while True:
        cp = np.cos(state["pitch"])
        eye = state["cx"] + np.array([cp * np.sin(state["yaw"]), np.sin(state["pitch"]),
                                      cp * np.cos(state["yaw"])]) * state["dist"]
        tiles = []
        im = cv2.imread(paths[0])
        if im is not None:
            tiles.append(label(cv2.resize(im, (args.panel, args.height)), "SubT RGB"))
        for mode, (P, V) in clouds.items():
            rgb = turbo(V.astype(float) / max(len(data[mode]["pts"]) - 1, 1))
            img = render_points(P, rgb, eye, state["cx"], up, W=args.panel, H=args.height,
                                fov=52, point_radius=1, depth_shade=0.1)
            tiles.append(label(img, f"{mode}  {len(P):,} pts"))
        sep = np.full((args.height, 10, 3), 255, np.uint8)
        canvas = tiles[0]
        for t in tiles[1:]:
            canvas = np.concatenate([canvas, sep, t], axis=1)
        cv2.imshow(title, canvas)
        k = cv2.waitKey(20) & 0xFF
        if k in (ord('q'), 27):
            break
        if k in (ord('+'), ord('=')):
            state["dist"] = max(0.05, state["dist"] * 0.9)
        elif k in (ord('-'), ord('_')):
            state["dist"] *= 1.1
        elif k in (ord('r'), ord('R')):
            state.update(dist=r92 * 2.2, yaw=0.75, pitch=0.5, cx=center)
        elif k in (ord('s'), ord('S')):
            shot += 1
            p = os.path.join(args.outdir, f"subt_shot_{shot:02d}.png")
            cv2.imwrite(p, canvas)
            print(f"[out] {p}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
