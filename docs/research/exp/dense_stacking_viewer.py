#!/usr/bin/env python3
"""稠密重建层叠查看器：MASt3R 稠密点云 + 真值位姿，实时可交互。

为什么用真值位姿
----------------
要回答的问题是「MASt3R 的前馈几何本身会不会层叠」。如果位姿也由估计器给，
误差就分不清是位姿错还是几何错。用 mocap 位姿把每帧的稠密点云放到世界系，
层叠就**只能**来自 MASt3R 的几何预测。

（真正的流式系统位姿也会漂，那时层叠会更大；这里给的是下界。）

变换链
------
    T_world_cam(t) = T_world_body(t) · T_body_cam
    T_body_cam     = inv(T_cam_imu)        # camchain.yaml
    P_world        = T_world_cam(t) · P_cam

MASt3R 对 (k-1, k) 输出两张点云，**都在 cam(k-1) 系**：
    out[0]["pts3d"]                视角 k-1 的点（自身系 = cam(k-1)）
    out[1]["pts3d_in_other_view"]  视角 k  的点（已是 cam(k-1) 系）
所以两者都乘同一个 T_world_cam(t_{k-1})。

交互（与 myslam viz 一致）
--------------------------
    左键拖拽旋转 · 右键拖拽平移 · +/- 缩放 · r 重置 · q 退出
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from softrender import render_points

# cam0 相对 IMU 的变换 T_cam_imu（TUM VI camchain.yaml，与 config/tum_vi.lua 同源）
T_CAM_IMU = np.array([
    [-0.9995250378696743, 0.029615343885863205, -0.008522328211654736, 0.04727988224914392],
    [0.0075019185074052044, -0.03439736061393144, -0.9993800792498829, -0.047443232143367084],
    [-0.02989013031643309, -0.998969345370175, 0.03415885127385616, -0.0681999605066297],
    [0.0, 0.0, 0.0, 1.0],
])


def _wheel_delta(flags: int) -> int:
    """从鼠标事件的 flags 取出滚轮方向。

    为什么不用 cv2.getMouseWheelDelta：C++ 有 cv::getMouseWheelDelta，
    但 **Python 绑定（cv2 4.13）没有导出它**，直接调会 AttributeError。
    OpenCV 的编码是把有符号 delta 放在 flags 的高 16 位，这里手动解码。
    """
    raw = (flags >> 16) & 0xFFFF
    return raw - 0x10000 if raw > 0x7FFF else raw



def quat_to_R(w, x, y, z):
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def load_mocap(path):
    a = np.loadtxt(path, delimiter=",", comments="#")
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    q = a[:, 4:8]     # w x y z
    R = np.stack([quat_to_R(*r) for r in q])
    return t, p, R


def pose_at(t_m, p_m, R_m, t):
    """最近邻取 mocap 位姿，返回 T_world_body（4x4）"""
    i = int(np.clip(np.searchsorted(t_m, t), 0, len(t_m) - 1))
    T = np.eye(4)
    T[:3, :3] = R_m[i]
    T[:3, 3] = p_m[i]
    return T


# ---------------------------------------------------------------- 帧准备


def prepare_frames(args):
    import cv2

    fx, fy = 190.97847715128717, 190.9733070521226
    cx, cy = 254.93170605935475, 256.8974428996504
    k1, k2, k3, k4 = (0.0034823894022493434, 0.0007150348452162257,
                      -0.0020532361418706202, 0.00020293673591811182)
    s = args.pinhole_scale
    fpx, fpy = fx * s, fy * s
    W = H = 512
    cxp, cyp = W / 2.0, H / 2.0
    xs = (np.arange(W, dtype=np.float64) - cxp) / fpx
    ys = (np.arange(H, dtype=np.float64) - cyp) / fpy
    gx, gy = np.meshgrid(xs, ys)
    r = np.hypot(gx, gy)
    th = np.arctan(r)
    t2 = th * th
    td = th * (1 + k1 * t2 + k2 * t2**2 + k3 * t2**3 + k4 * t2**4)
    safe = np.where(r > 1e-12, r, 1.0)
    mx = np.where(r > 1e-12, fx * td * gx / safe + cx, cx).astype(np.float32)
    my = np.where(r > 1e-12, fy * td * gy / safe + cy, cy).astype(np.float32)

    src = os.path.join(args.tumvi, "mav0", "cam0", "data")
    names = sorted(os.listdir(src))[args.start: args.start + args.count]
    os.makedirs(args.frames_dir, exist_ok=True)
    paths, stamps = [], []
    for n in names:
        dst = os.path.join(args.frames_dir, n.replace(".png", ".jpg"))
        if not os.path.exists(dst):
            im = cv2.imread(os.path.join(src, n), cv2.IMREAD_UNCHANGED)
            if im is None:
                continue
            f = im.astype(np.float32)
            hi = np.percentile(f, 99.5)
            if hi <= 0:
                hi = float(f.max()) or 1.0
            g8 = np.clip(f / hi * 255.0, 0, 255).astype(np.uint8)
            und = cv2.remap(g8, mx, my, interpolation=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_CONSTANT, borderValue=0)
            cv2.imwrite(dst, cv2.cvtColor(und, cv2.COLOR_GRAY2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, 95])
        paths.append(dst)
        stamps.append(int(n.split(".")[0]) * 1e-9)
    return paths, np.array(stamps)


# ---------------------------------------------------------------- 查看器


class Viewer:
    def __init__(self, W, H, title):
        import cv2
        self.cv2 = cv2
        self.W, self.H = W, H
        self.title = title
        self.yaw, self.pitch, self.dist = 0.7, 0.55, 5.0
        self.center = np.zeros(3)
        self.dragging = False
        self.last = (0, 0)
        self.need_fit = True
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, W, H)
        cv2.setMouseCallback(title, self._on_mouse)

    def _on_mouse(self, event, x, y, flags, param):
        cv2 = self.cv2
        left = bool(flags & cv2.EVENT_FLAG_LBUTTON)
        right = bool(flags & cv2.EVENT_FLAG_RBUTTON)
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            self.dragging = True
            self.last = (x, y)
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

    def fit(self, P):
        c = np.median(P, axis=0)
        r = np.percentile(np.linalg.norm(P - c, axis=1), 90)
        self.center = c
        self.dist = float(max(r, 0.05) * 2.2)
        self.need_fit = False

    def key(self, k):
        cv2 = self.cv2
        if k in (ord('q'), 27):
            return 'quit'
        if k in (ord('+'), ord('=')):
            self.dist = max(0.05, self.dist * 0.85)
        elif k in (ord('-'), ord('_')):
            self.dist *= 1.18
        elif k in (ord('r'), ord('R')):
            self.need_fit = True
        return None


def turbo(v):
    import matplotlib.cm as cm
    return cm.turbo(np.clip(v, 0, 1))[:, :3]


def label(img, text):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    ImageDraw.Draw(im).text((8, 6), text, fill=(235, 235, 235))
    return np.array(im)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tumvi", default="/home/aaa/schoolwork/data/tumvi/dataset-room1_512_16")
    ap.add_argument("--frames-dir", default="/tmp/dense_viz/frames")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--start", type=int, default=200)
    ap.add_argument("--count", type=int, default=81)
    ap.add_argument("--stride", type=int, default=4, help="每几帧重建一次")
    ap.add_argument("--points-per-view", type=int, default=30000)
    ap.add_argument("--min-conf", type=float, default=1.5)
    ap.add_argument("--max-range", type=float, default=8.0, help="只保留距相机这么近的点（米）")
    ap.add_argument("--pinhole-scale", type=float, default=0.5)
    ap.add_argument("--panel", type=int, default=900)
    ap.add_argument("--height", type=int, default=700)
    ap.add_argument("--snapshot", default="")
    ap.add_argument("--snapshot-every", type=int, default=0)
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--views", default="", help="离屏模式额外出的视角，逗号分隔：oblique,side,top")
    ap.add_argument("--outdir", default="/tmp/dense_viz", help="离屏多视角输出目录")
    args = ap.parse_args()

    import cv2
    import torch
    import mast3r.utils.path_to_dust3r  # noqa: F401
    from mast3r.model import AsymmetricMASt3R
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_device, to_numpy

    print("[1/4] 帧 + mocap ...", flush=True)
    paths, stamps = prepare_frames(args)
    t_m, p_m, R_m = load_mocap(os.path.join(args.tumvi, "mav0", "mocap0", "data.csv"))
    T_BODY_CAM = np.linalg.inv(T_CAM_IMU)
    print(f"      {len(paths)} 帧，mocap {len(t_m)} 条")

    print("[2/4] MASt3R ...", flush=True)
    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()
    imgs = load_images(paths, size=512, verbose=False)
    print("      就绪")

    viewer = None if args.no_window else Viewer(args.panel, args.height, "dense stacking viewer")
    outdir = os.path.dirname(args.snapshot) if args.snapshot else ""
    if outdir:
        os.makedirs(outdir, exist_ok=True)

    P_all, V_all = [], []
    n_kf = 0
    t0 = time.time() if False else None
    import time as _t
    t0 = _t.time()

    idx = 0
    while idx + args.stride < len(imgs):
        # instance 是字符串，dust3r 的 is_symmetrized 会按下标访问它
        # （x[i] / x[i+1]）。load_images 给的 instance 是全局序号，索引到
        # 两位数时 x[i+1] 直接越界。每次调用前重置成单字符。
        a = to_device(dict(imgs[idx], instance="0"), "cuda")
        b = to_device(dict(imgs[idx + args.stride], instance="1"), "cuda")
        t_recon = _t.time()
        with torch.no_grad():
            out = model(a, b)
        dt = _t.time() - t_recon

        o0 = out[0] if isinstance(out, (tuple, list)) else out
        o1 = out[1] if isinstance(out, (tuple, list)) else out

        pts0 = np.squeeze(to_numpy(o0["pts3d"]))              # (H,W,3)  cam(k-1)
        cf0 = np.squeeze(to_numpy(o0["conf"]))
        pts1 = np.squeeze(to_numpy(o1["pts3d_in_other_view"]))  # (H,W,3)  cam(k-1)
        cf1 = np.squeeze(to_numpy(o1["conf"]))

        # 世界系：T_world_cam(t_{k-1})
        T_wb = pose_at(t_m, p_m, R_m, stamps[idx])
        T_wc = T_wb @ T_BODY_CAM

        h, w = pts0.shape[:2]
        step = max(1, int(np.sqrt(h * w / max(args.points_per_view, 1))))

        for pts, cf, vid in ((pts0, cf0, idx), (pts1, cf1, idx + args.stride)):
            p = pts[::step, ::step].reshape(-1, 3).astype(np.float64)
            c = cf[::step, ::step].reshape(-1)
            good = np.isfinite(p).all(1) & (c > args.min_conf)
            p = p[good]
            if len(p) == 0:
                continue
            # 距离裁剪：远点噪声大，且会把画面撑开
            near = np.linalg.norm(p, axis=1) < args.max_range
            p = p[near]
            if len(p) == 0:
                continue
            pw = (T_wc[:3, :3] @ p.T).T + T_wc[:3, 3]
            P_all.append(pw.astype(np.float32))
            V_all.append(np.full(len(pw), vid, dtype=np.int32))

        n_kf += 1
        idx += args.stride

        if not P_all:
            continue
        P = np.concatenate(P_all, 0)
        V = np.concatenate(V_all, 0)

        if viewer is not None and viewer.need_fit and len(P) > 5000:
            viewer.fit(P)

        rgb = turbo(V.astype(float) / max(V.max(), 1))
        eye = viewer.eye() if viewer else np.array([3.0, -3.0, 2.0])
        center = viewer.center if viewer else np.median(P, 0)
        img = render_points(P, rgb, eye, center, np.array([0, 0, 1.0]),
                            W=args.panel, H=args.height, fov=52, point_radius=1,
                            depth_shade=0.12)
        img = label(img, f"MASt3R dense + mocap pose   frames {n_kf*args.stride}/{len(paths)}"
                         f"   pts {len(P):,}   {dt*1000:.0f}ms/pair")

        if viewer is not None:
            cv2.imshow(viewer.title, img)
            if viewer.key(cv2.waitKey(1) & 0xFF) == 'quit':
                break
        if args.snapshot_every and n_kf % args.snapshot_every == 0 and outdir:
            p = os.path.join(outdir, f"snap_{n_kf:04d}.png")
            cv2.imwrite(p, img)
            print(f"      [snap] {p}  {len(P):,} pts", flush=True)

    if P_all:
        P = np.concatenate(P_all, 0)
        V = np.concatenate(V_all, 0)
        rgb = turbo(V.astype(float) / max(V.max(), 1))
        if viewer is not None:
            eye, center = viewer.eye(), viewer.center
        else:
            # 离屏模式没有交互取景，按点云分布自动定视角
            center = np.median(P, axis=0)
            r = float(np.percentile(np.linalg.norm(P - center, axis=1), 90))
            r = max(r, 0.1)
            eye = center + np.array([1.0, -1.0, 0.55]) * r * 2.2 / np.linalg.norm([1.0, -1.0, 0.55])
            print(f"[frame] center={np.round(center,2)} r90={r:.2f}m")
        img = render_points(P, rgb, eye, center, np.array([0, 0, 1.0]),
                            W=args.panel, H=args.height, fov=52, point_radius=1,
                            depth_shade=0.12)
        img = label(img, f"MASt3R dense + mocap pose   {len(P):,} pts   {n_kf} pairs")
        if args.snapshot:
            cv2.imwrite(args.snapshot, img)
            print(f"[out] {args.snapshot}")

        # 多视角：层叠只有从侧视才看得出来
        if args.views:
            os.makedirs(args.outdir, exist_ok=True)
            up = np.array([0.0, 0.0, 1.0])
            for v in [x for x in args.views.split(",") if x]:
                if v == "side":
                    d = np.array([1.0, 0.0, 0.0]); d -= d.dot(up) * up
                elif v == "top":
                    d = np.array([0.1, 0.0, 1.0])
                else:
                    d = np.array([1.0, -0.9, 0.5]); d -= d.dot(up) * up
                d = d / max(np.linalg.norm(d), 1e-9)
                eye2 = center + d * r * 2.0 + up * r * 0.15
                img2 = render_points(P, rgb, eye2, center, up,
                                     W=args.panel, H=args.height, fov=52,
                                     point_radius=1, depth_shade=0.12)
                img2 = label(img2, f"{v}   {len(P):,} pts")
                p2 = os.path.join(args.outdir, f"view_{v}.png")
                cv2.imwrite(p2, img2)
                print(f"[out] {p2}")
        print(f"\n总计 {_t.time()-t0:.1f}s，{n_kf} 对，{len(P):,} 点")

    if viewer is not None:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
