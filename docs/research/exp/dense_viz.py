#!/usr/bin/env python3
"""稠密重建一体 viz：图像 + 稠密点云（global / stream 对比），实时交互。

一块看到什么
------------
    [ 当前帧图像+特征 ] [ 稠密点云 global ] [ 稠密点云 stream ]

global 与 stream 用**同一个相机**，所以两边的差异完全来自位姿/几何本身。
层叠在 stream 侧表现为**多条不同颜色的带状面平行排开**（颜色 = 视角序号）。

数据来源
--------
`sweep.py` / `stream_vs_global.py` 的输出目录（含 `frames/` 与
`*_poses.npz`）。点云是 MASt3R 的稠密输出（每视角 384×512）。

交互
----
    ←/→     上一帧 / 下一帧（只切换图像，点云是整窗累积的）
    左键拖   旋转       右键拖   平移
    +/-     缩放        r       重置视角
    s       存图        q/ESC   退出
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
    但 **Python 绑定（cv2 4.13）没有导出它**，直接调会 AttributeError。
    OpenCV 的编码是把有符号 delta 放在 flags 的高 16 位，这里手动解码。
    """
    raw = (flags >> 16) & 0xFFFF
    return raw - 0x10000 if raw > 0x7FFF else raw



def turbo(v):
    import matplotlib.cm as cm
    return cm.turbo(np.clip(v, 0, 1))[:, :3]


def label(img, text):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    ImageDraw.Draw(im).text((8, 6), text, fill=(235, 235, 235))
    return np.array(im)


def load_window(run, mode, min_conf=1.5, max_pts=240000):
    p = os.path.join(run, f"{mode}_poses.npz")
    if not os.path.exists(p):
        return None
    z = np.load(p, allow_pickle=True)
    if "pts" not in z.files:
        return None
    P, V = [], []
    for k in range(len(z["pts"])):
        pt = z["pts"][k].reshape(-1, 3)
        cf = z["cnf"][k].reshape(-1)
        m = np.isfinite(pt).all(1) & (cf > min_conf)
        P.append(pt[m])
        V.append(np.full(int(m.sum()), k, dtype=np.int32))
    P = np.concatenate(P, 0)
    V = np.concatenate(V, 0)
    if len(P) > max_pts:
        sel = np.random.default_rng(0).choice(len(P), max_pts, replace=False)
        P, V = P[sel], V[sel]
    return dict(P=P, V=V, nviews=len(z["pts"]))


class Cam:
    """共享相机：两个面板用同一组参数，差异才可比"""

    def __init__(self):
        self.yaw, self.pitch, self.dist = 0.75, 0.5, 5.0
        self.center = np.zeros(3)
        self.dragging = False
        self.last = (0, 0)

    def eye(self):
        cp = np.cos(self.pitch)
        return self.center + np.array([cp * np.sin(self.yaw), np.sin(self.pitch),
                                       cp * np.cos(self.yaw)]) * self.dist

    def on_mouse(self, event, x, y, flags):
        import cv2
        left = bool(flags & cv2.EVENT_FLAG_LBUTTON)
        right = bool(flags & cv2.EVENT_FLAG_RBUTTON)
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            self.dragging, self.last = True, (x, y)
        elif event in (cv2.EVENT_LBUTTONUP, cv2.EVENT_RBUTTONUP):
            self.dragging = False
        elif event == cv2.EVENT_MOUSEMOVE and self.dragging and (left or right):
            dx, dy = x - self.last[0], y - self.last[1]
            self.last = (x, y)
            if right:
                s = self.dist * 0.0018
                cy, sy = np.cos(self.yaw), np.sin(self.yaw)
                self.center += np.array([-sy, cy, 0.0]) * (-dx * s) + np.array([0, 0, 1.0]) * (dy * s)
            else:
                self.yaw += dx * 0.008
                self.pitch = float(np.clip(self.pitch + dy * 0.008, -1.45, 1.45))
        elif event == cv2.EVENT_MOUSEWHEEL:
            d = _wheel_delta(flags)
            self.dist = float(np.clip(self.dist * (0.9 if d > 0 else 1.1), 0.05, 5000))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--panel", type=int, default=640)
    ap.add_argument("--height", type=int, default=620)
    ap.add_argument("--min-conf", type=float, default=1.5)
    ap.add_argument("--max-points", type=int, default=240000)
    ap.add_argument("--shot", default="", help="给定时离屏出一张 PNG 后退出")
    ap.add_argument("--shot-view", default="oblique")
    args = ap.parse_args()

    import cv2

    frames_dir = os.path.join(args.run, "frames")
    frames = sorted(os.path.join(frames_dir, f) for f in os.listdir(frames_dir)
                    if f.endswith(".jpg")) if os.path.isdir(frames_dir) else []

    data = {}
    for mode in ("global", "stream"):
        d = load_window(args.run, mode, args.min_conf, args.max_points)
        if d:
            data[mode] = d
            print(f"[{mode}] {len(d['P']):,} pts / {d['nviews']} views")
    if not data:
        print("[err] 无点云数据")
        return

    ref = data.get("global") or list(data.values())[0]
    cam = Cam()
    cam.center = np.median(ref["P"], axis=0)
    r_all = np.concatenate([np.linalg.norm(d["P"] - cam.center, axis=1) for d in data.values()])
    r92 = float(np.percentile(r_all, 92))
    cam.dist = r92 * 2.2
    up = np.array([0.0, 0.0, 1.0])
    print(f"[frame] center={np.round(cam.center,2)} r92={r92:.2f}")

    if args.shot:
        v = args.shot_view
        dvec = {"side": [1.0, 0.0, 0.0], "top": [0.12, 0.0, 1.0]}.get(v, [1.0, -0.9, 0.5])
        dvec = np.array(dvec, float)
        dvec -= dvec.dot(up) * up
        dvec /= max(np.linalg.norm(dvec), 1e-9)
        eye = cam.center + dvec * r92 * 2.0 + up * r92 * 0.18
        tiles = []
        # 图像面板：与交互模式保持一致，否则"一块看到"就缺了一半
        if frames:
            im = cv2.imread(frames[0])
            if im is not None:
                im = cv2.resize(im, (args.panel, args.height), interpolation=cv2.INTER_AREA)
                tiles.append(label(im, "RGB frame (MASt3R input)"))
        for mode, d in data.items():
            rgb = turbo(d["V"].astype(float) / max(d["nviews"] - 1, 1))
            img = render_points(d["P"], rgb, eye, cam.center, up,
                                W=args.panel, H=args.height, fov=52,
                                point_radius=1, depth_shade=0.1)
            tiles.append(label(img, f"{mode}  {len(d['P']):,} pts  [{v}]"))
        sep = np.full((tiles[0].shape[0], 10, 3), 255, np.uint8)
        out = tiles[0]
        for t in tiles[1:]:
            out = np.concatenate([out, sep, t], axis=1)
        cv2.imwrite(args.shot, out)
        print(f"[out] {args.shot}")
        return

    W = args.panel * (1 + len(data)) + 10 * len(data)
    title = "dense recon: image | global | stream"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title, W, args.height)
    cv2.setMouseCallback(title, lambda e, x, y, f, p: cam.on_mouse(e, x, y, f))

    fi = 0
    shot_no = 0
    print("←/→ 换帧 · 拖拽旋转 · 右键平移 · +/- 缩放 · r 重置 · s 存图 · q 退出")
    while True:
        tiles = []
        # 图像面板
        if frames:
            im = cv2.imread(frames[min(fi, len(frames) - 1)])
            if im is not None:
                if im.shape[0] != args.height or im.shape[1] != args.panel:
                    im = cv2.resize(im, (args.panel, args.height), interpolation=cv2.INTER_AREA)
                tiles.append(label(im, f"frame {fi+1}/{len(frames)}"))
        for mode, d in data.items():
            rgb = turbo(d["V"].astype(float) / max(d["nviews"] - 1, 1))
            img = render_points(d["P"], rgb, cam.eye(), cam.center, up,
                                W=args.panel, H=args.height, fov=52,
                                point_radius=1, depth_shade=0.1)
            tiles.append(label(img, f"{mode}  {len(d['P']):,} pts"))
        sep = np.full((args.height, 10, 3), 255, np.uint8)
        canvas = tiles[0]
        for t in tiles[1:]:
            canvas = np.concatenate([canvas, sep, t], axis=1)

        cv2.imshow(title, canvas)
        k = cv2.waitKey(20) & 0xFF
        if k in (ord('q'), 27):
            break
        if k in (ord('+'), ord('=')):
            cam.dist = max(0.05, cam.dist * 0.9)
        elif k in (ord('-'), ord('_')):
            cam.dist *= 1.1
        elif k in (ord('r'), ord('R')):
            cam.center = np.median(ref["P"], axis=0)
            cam.dist, cam.yaw, cam.pitch = r92 * 2.2, 0.75, 0.5
        elif k in (ord('s'), ord('S')):
            shot_no += 1
            p = os.path.join(args.run, f"shot_{shot_no:02d}.png")
            cv2.imwrite(p, canvas)
            print(f"[out] {p}")
        elif k == 2:   # ←
            fi = max(0, fi - 1)
        elif k == 3:   # →
            fi = min(max(len(frames) - 1, 0), fi + 1)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
