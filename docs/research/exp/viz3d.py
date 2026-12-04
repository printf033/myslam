#!/usr/bin/env python3
"""三维重建效果渲染：batch / stream 对比（软件光栅化）。

产出
----
*  `<tag>_oblique.png`   斜视双联（主要看图用这张）
*  `<tag>_side.png`      侧视（层叠表现为"多层墙面"）
*  `<tag>_top.png`       俯视（看轨迹与地面）
*  `<tag>_<mode>_spin.gif` 绕轴旋转动画
*  `<tag>_density.png`   层叠密度切面：沿平面法向的点分布

配色
----
按**视角序号**用 turbo 上色。同一块场景若被多个视角建成多层，
不同层的颜色不同 —— 层叠会直接显示为彩色条纹。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from softrender import render_points, render_traj


def load_run(run_dir, mode):
    p = os.path.join(run_dir, f"{mode}_poses.npz")
    if not os.path.exists(p):
        return None
    z = np.load(p, allow_pickle=True)
    if "pts" not in z.files:
        return None
    return dict(cams=z["cams"], pts=z["pts"], cnf=z["cnf"],
                focals=z["focals"], pps=z["pps"],
                grp=z["grp"] if "grp" in z else np.array([]))


def collect(d, min_conf=1.5):
    P, V = [], []
    for k in range(len(d["pts"])):
        p = d["pts"][k].reshape(-1, 3)
        c = d["cnf"][k].reshape(-1)
        m = np.isfinite(p).all(1) & (c > min_conf)
        P.append(p[m]); V.append(np.full(m.sum(), k))
    return np.concatenate(P), np.concatenate(V)


def turbo(v):
    import matplotlib.cm as cm
    return cm.turbo(np.clip(v, 0, 1))[:, :3]


def frame_from(P):
    c = P.mean(0)
    Q = P - c
    w, Vec = np.linalg.eigh(np.cov(Q.T))
    up = Vec[:, 0]
    if up[2] < 0:
        up = -up
    span = np.percentile(np.linalg.norm(Q, axis=1), 92)
    return c, up, span


def views_for(c, up, span):
    def orth(v):
        v = np.asarray(v, float)
        v = v - v.dot(up) * up
        n = np.linalg.norm(v)
        return v / n if n > 1e-9 else np.array([1.0, 0, 0])

    out = {}
    for name, d in (("oblique", [1.0, 0.9, 0.5]), ("side", [1.0, 0.0, 0.0]),
                    ("top", [0.15, 0.0, 1.0])):
        out[name] = c + orth(d) * span * 3.0 + up * span * 0.22
    return out


def hstack(imgs, sep_w=10):
    if len(imgs) == 1:
        return imgs[0]
    h = max(i.shape[0] for i in imgs)
    parts = []
    for k, im in enumerate(imgs):
        if im.shape[0] < h:
            pad = np.full((h - im.shape[0], im.shape[1], 3), 255, np.uint8)
            im = np.vstack([im, pad])
        parts.append(im)
        if k < len(imgs) - 1:
            parts.append(np.full((h, sep_w, 3), 255, np.uint8))
    return np.concatenate(parts, axis=1)


def label(img, text):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, im.width, 34], fill=(255, 255, 255))
    dr.text((10, 8), text, fill=(0, 0, 0))
    return np.array(im)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--min-conf", type=float, default=1.5)
    ap.add_argument("--max-points", type=int, default=280000)
    ap.add_argument("--no-spin", dest="spin", action="store_false", default=True)
    args = ap.parse_args()

    import imageio.v2 as iio

    tag = args.tag or os.path.basename(args.run.rstrip("/"))
    out = args.out or os.path.join(args.run, "viz3d")
    os.makedirs(out, exist_ok=True)

    runs = {}
    for m in ("global", "stream"):
        d = load_run(args.run, m)
        if d:
            runs[m] = d
    if not runs:
        print("[err] 无数据")
        return

    ref = runs.get("global") or runs["stream"]
    Pref, _ = collect(ref, args.min_conf)
    c, up, span = frame_from(Pref)
    vs = views_for(c, up, span)
    print(f"[frame] c={np.round(c,3)} span={span:.3f} up={np.round(up,2)}")

    panels = {}
    for mode, d in runs.items():
        P, V = collect(d, args.min_conf)
        keep = np.linalg.norm(P - c, axis=1) < span * 2.5
        P, V = P[keep], V[keep]
        if len(P) > args.max_points:
            sel = np.random.default_rng(0).choice(len(P), args.max_points, replace=False)
            P, V = P[sel], V[sel]
        rgb = turbo(V.astype(float) / max(len(d["pts"]) - 1, 1))
        panels[mode] = (P, rgb, d)
        print(f"[{mode}] {len(P)} pts")

    # 三个静态视角
    for vname, eye in vs.items():
        imgs = []
        for mode, (P, rgb, d) in panels.items():
            img = render_points(P, rgb, eye, c, up, W=820, H=620, fov=50,
                                point_radius=1, depth_shade=0.15)
            img = render_traj(d["cams"], eye, c, up, W=820, H=620, fov=50, img=img)
            imgs.append(label(img, f"{tag} / {mode}   {len(P)} pts"))
        p = os.path.join(out, f"{tag}_{vname}.png")
        iio.imwrite(p, hstack(imgs))
        print(f"[out] {p}")

    # ---- 切片视图：最能看出层叠 ----
    Q = Pref - c
    w_, Vec = np.linalg.eigh(np.cov(Q.T))
    ax_along = Vec[:, 2]          # 最大方差 = 沿场景延伸方向
    slice_imgs = []
    for mode, (P, rgb, d) in panels.items():
        pr = (P - c) @ ax_along
        lo, hi = np.percentile(pr, [40, 60])
        m = (pr >= lo) & (pr <= hi)
        n = int(m.sum())
        ns = float(((P - c) @ up).std())
        eye = c + ax_along * span * 3.0 + up * span * 0.08
        img = render_points(P[m], rgb[m], eye, c, up, W=820, H=620, fov=42,
                            point_radius=1)
        slice_imgs.append(label(
            img, f"{tag} / {mode}  mid-slice  {n} pts  normal-std={ns:.3f}"))
        print(f"[slice] {mode}: {n} pts, normal-std={ns:.3f}")
    p = os.path.join(out, f"{tag}_slice.png")
    iio.imwrite(p, hstack(slice_imgs))
    print(f"[out] {p}")

    # 层叠密度切面
    fig_imgs = []
    for mode, (P, rgb, d) in panels.items():
        proj = (P - c) @ up
        lo, hi = np.percentile(proj, [1, 99])
        h, _ = np.histogram(np.clip(proj, lo, hi), bins=180, range=(lo, hi))
        W, Hh = 820, 620
        img = np.full((Hh, W, 3), 255, np.uint8)
        nz = h / max(h.max(), 1)
        xs = np.linspace(45, W - 25, len(nz)).astype(int)
        for k in range(len(nz)):
            hh = int(nz[k] * (Hh - 110))
            x = xs[k]
            if hh > 0:
                img[Hh - 60 - hh:Hh - 60, max(x - 2, 0):x + 3] = (40, 40, 90)
        img = label(img, f"{tag} / {mode}   point spread along surface normal")
        fig_imgs.append(img)
    p = os.path.join(out, f"{tag}_density.png")
    iio.imwrite(p, hstack(fig_imgs))
    print(f"[out] {p}")

    # 旋转动画
    if args.spin:
        n_frames = 40
        W, Hh = 620, 480
        spins = {m: [] for m in panels}
        a0 = np.array([1.0, 0, 0]) - (np.array([1.0, 0, 0]) @ up) * up
        a0 /= np.linalg.norm(a0)
        b0 = np.cross(up, a0)
        for k in range(n_frames):
            th = 2 * np.pi * k / n_frames
            e = np.cos(th) * a0 + np.sin(th) * b0
            eye = c + e * span * 3.0 + up * span * 0.22
            for mode, (P, rgb, d) in panels.items():
                spins[mode].append(
                    render_points(P, rgb, eye, c, up, W=W, H=Hh, fov=50,
                                  point_radius=1, depth_shade=0.15))
            if k % 10 == 0:
                print(f"  spin {k}/{n_frames}", flush=True)
        for mode, fr in spins.items():
            p = os.path.join(out, f"{tag}_{mode}_spin.gif")
            iio.mimsave(p, fr, fps=12, loop=0)
            print(f"[out] {p}")

    print(f"\n全部产出: {out}")


if __name__ == "__main__":
    main()
