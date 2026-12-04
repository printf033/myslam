#!/usr/bin/env python3
"""稠密层叠查看器（交互式）：读已跑出的稠密点云 + 估计位姿，实时拖拽查看。

数据从哪来
----------
`stream_vs_global.py` / `sweep.py` 跑完会在每个窗口目录下留
`global_poses.npz` 与 `stream_poses.npz`，里面是 **MASt3R 的稠密点云**
（每视角 384×512）+ 对应位姿：

    global  一次全局优化的位姿 —— 几何自洽，层叠小
    stream  分块重建 + Sim(3) 拼接的位姿 —— 层叠的来源

本脚本把两者并排实时渲染出来，拖拽即可看出差别。

为什么层叠只在 stream 里明显
----------------------------
真值位姿下 MASt3R 的单帧几何是贴合的（实测法向厚度 0.23 m）；
层叠来自**位姿拼接误差**把各视角的点放到了错误的深度上。
所以要看层叠，必须用估计位姿。

交互（与 myslam viz 一致）
--------------------------
    左键拖拽旋转 · 右键拖拽平移 · +/- 缩放 · r 重置 · s 存图 · q 退出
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


class Viewer:
    def __init__(self, W, H, title):
        import cv2
        self.cv2 = cv2
        self.W, self.H, self.title = W, H, title
        self.yaw, self.pitch, self.dist = 0.75, 0.5, 5.0
        self.center = np.zeros(3)
        self.dragging = False
        self.last = (0, 0)
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, W, H)
        cv2.setMouseCallback(title, self._on_mouse)

    def _on_mouse(self, event, x, y, flags, param):
        cv2 = self.cv2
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

    def eye(self):
        cp = np.cos(self.pitch)
        return self.center + np.array([cp * np.sin(self.yaw), np.sin(self.pitch),
                                       cp * np.cos(self.yaw)]) * self.dist


def load_window(run, mode, min_conf=1.5, max_pts=260000):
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="sweep 的某个 wXX_YYY 目录")
    ap.add_argument("--panel", type=int, default=780)
    ap.add_argument("--height", type=int, default=700)
    ap.add_argument("--min-conf", type=float, default=1.5)
    ap.add_argument("--max-points", type=int, default=260000)
    ap.add_argument("--views", default="", help="离屏输出视角：oblique,side,top")
    ap.add_argument("--outdir", default="/tmp/dense_viz")
    args = ap.parse_args()

    import cv2

    data = {}
    for mode in ("global", "stream"):
        d = load_window(args.run, mode, args.min_conf, args.max_points)
        if d:
            data[mode] = d
            print(f"[{mode}] {len(d['P']):,} pts, {d['nviews']} views")
    if not data:
        print("[err] 无数据")
        return

    # 取景必须覆盖**两个**点云：stream 散布更广，只按 global 定视角会把它裁掉，
    # 两边就不可比了。用 global 的中心 + 两者合并后的 92 分位半径。
    ref = data.get("global") or list(data.values())[0]
    center = np.median(ref["P"], axis=0)
    r_all = []
    for d in data.values():
        r_all.append(np.linalg.norm(d["P"] - center, axis=1))
    r90 = float(np.percentile(np.concatenate(r_all), 92))
    r_glob = float(np.percentile(np.linalg.norm(ref["P"] - center, axis=1), 90))
    print(f"[frame] center={np.round(center,2)} r90(global)={r_glob:.2f} r92(both)={r90:.2f}")

    up = np.array([0.0, 0.0, 1.0])

    def render_all(viewer=None, eye=None):
        imgs = []
        for mode, d in data.items():
            rgb = turbo(d["V"].astype(float) / max(d["nviews"] - 1, 1))
            e = eye if eye is not None else (viewer.eye() if viewer else center + np.array([1, -1, 0.5]) * r90 * 2)
            img = render_points(d["P"], rgb, e, center, up,
                                W=args.panel, H=args.height, fov=52,
                                point_radius=1, depth_shade=0.1)
            img = label(img, f"{mode}   {len(d['P']):,} pts   "
                             f"{os.path.basename(args.run)}")
            imgs.append(img)
        sep = np.full((imgs[0].shape[0], 10, 3), 255, np.uint8)
        out = imgs[0]
        for im in imgs[1:]:
            out = np.concatenate([out, sep, im], axis=1)
        return out

    # 离屏多视角
    if args.views:
        os.makedirs(args.outdir, exist_ok=True)
        for v in [x for x in args.views.split(",") if x]:
            if v == "side":
                d = np.array([1.0, 0.0, 0.0])
            elif v == "top":
                d = np.array([0.12, 0.0, 1.0])
            else:
                d = np.array([1.0, -0.9, 0.5])
            d = d - d.dot(up) * up
            d = d / max(np.linalg.norm(d), 1e-9)
            eye = center + d * r90 * 2.0 + up * r90 * 0.18
            img = render_all(eye=eye)
            p = os.path.join(args.outdir, f"stack_{v}.png")
            cv2.imwrite(p, img)
            print(f"[out] {p}")
        return

    # 交互窗口
    viewer = Viewer(args.panel * len(data) + 10 * (len(data) - 1), args.height,
                    "dense stacking: global | stream")
    viewer.center = center
    viewer.dist = r90 * 2.2

    # 鼠标坐标要映射到每个面板各自的视角（用同一个 camera，所以直接透传）
    def _cb(event, x, y, flags, param):
        viewer._on_mouse(event, x, y, flags, param)
    cv2.setMouseCallback(viewer.title, _cb)

    print("拖拽旋转 · 右键平移 · +/- 缩放 · r 重置 · s 存图 · q 退出")
    frame_no = 0
    while True:
        img = render_all(viewer)
        cv2.imshow(viewer.title, img)
        k = cv2.waitKey(20) & 0xFF
        if k in (ord('q'), 27):
            break
        if k in (ord('+'), ord('=')):
            viewer.dist = max(0.05, viewer.dist * 0.9)
        elif k in (ord('-'), ord('_')):
            viewer.dist *= 1.1
        elif k in (ord('r'), ord('R')):
            viewer.center, viewer.dist = center, r90 * 2.2
            viewer.yaw, viewer.pitch = 0.75, 0.5
        elif k in (ord('s'), ord('S')):
            frame_no += 1
            p = os.path.join(args.outdir, f"shot_{frame_no:02d}.png")
            os.makedirs(args.outdir, exist_ok=True)
            cv2.imwrite(p, img)
            print(f"[out] {p}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
