#!/usr/bin/env python3
"""纯 numpy 软件光栅化点云渲染器。

为什么不用 open3d
-----------------
open3d 的 OffscreenRenderer 在本机 EGL 可初始化，但点云的顶点色与
point_size 全部失效（实测：无论怎么设 MaterialRecord，输出只有 7 种灰度）。
与其和它纠缠，不如自己投影 + z-buffer，几十行 numpy 就够，且完全可控。

渲染流程
--------
1. 世界系 → 相机系（look-at）
2. 透视投影 → 像素坐标 + 深度
3. 按深度排序（远→近）绘制，用 z-buffer 保证遮挡正确
4. 开销：每点画一个 radius×radius 的方块，用 numpy 花式索引批量写
"""
import numpy as np


def look_at(eye, target, up):
    """world->cam 旋转 M 与平移 t，约定相机朝 +Z 看（点在前方时 Z>0）"""
    eye = np.asarray(eye, float)
    z = np.asarray(target, float) - eye      # 指向前方，故前方点 Z>0
    z /= max(np.linalg.norm(z), 1e-12)
    x = np.cross(up, z)
    x /= max(np.linalg.norm(x), 1e-12)
    y = np.cross(z, x)
    R = np.stack([x, y, z], axis=1)      # world→cam 的旋转（列 = cam 基）
    return R.T, -R.T @ eye


def render_points(P, rgb, eye, target, up, W=900, H=680, fov=50.0,
                  point_radius=1, bg=(1.0, 1.0, 1.0), near=0.02,
                  depth_shade=0.0, gamma=1.0):
    """P:(N,3) rgb:(N,3) in [0,1] → uint8 (H,W,3)"""
    P = np.asarray(P, float)
    rgb = np.asarray(rgb, float)

    # 剔除极端离群点（避免 NaN/inf 撑爆投影）
    fin = np.isfinite(P).all(1)
    P, rgb = P[fin], rgb[fin]

    R, t = look_at(eye, target, up)
    Pc = P @ R.T + t
    Z = Pc[:, 2]
    valid = Z > near
    Pc, Z, rgb = Pc[valid], Z[valid], rgb[valid]
    if len(Z) == 0:
        return np.full((H, W, 3), np.uint8(np.array(bg) * 255))

    f = 0.5 * H / np.tan(np.radians(fov) / 2)
    U = f * Pc[:, 0] / Z + W / 2
    V = f * Pc[:, 1] / Z + H / 2
    inb = (U >= -point_radius) & (U < W + point_radius) & \
          (V >= -point_radius) & (V < H + point_radius)
    U, V, Z, rgb = U[inb], V[inb], Z[inb], rgb[inb]
    if len(Z) == 0:
        return np.full((H, W, 3), np.uint8(np.array(bg) * 255))

    # 深度色调：越远越淡（可选，帮助看清分层）
    if depth_shade > 0:
        zn = (Z - Z.min()) / max(Z.max() - Z.min(), 1e-9)
        rgb = rgb * (1 - depth_shade * zn)[:, None] + depth_shade * zn[:, None]
    rgb = np.clip(rgb, 0, 1) ** gamma

    ui = np.round(U).astype(np.int32)
    vi = np.round(V).astype(np.int32)

    # z-buffer
    zbuf = np.full(H * W, np.inf, np.float32)
    cbuf = np.tile(np.array(bg, np.float32) * 255, (H * W, 1)).astype(np.float32)

    r = max(int(point_radius), 0)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            x = ui + dx
            y = vi + dy
            ok = (x >= 0) & (x < W) & (y >= 0) & (y < H)
            if not ok.any():
                continue
            idx = y[ok] * W + x[ok]
            zz = Z[ok]
            # 只在更近时写
            nearer = zz < zbuf[idx]
            if not nearer.any():
                continue
            sel = idx[nearer]
            zbuf[sel] = zz[nearer]
            cbuf[sel] = rgb[ok][nearer] * 255

    return cbuf.reshape(H, W, 3).astype(np.uint8)


def render_traj(cams, eye, target, up, W=900, H=680, fov=50.0,
                img=None, color=(0.85, 0.1, 0.1), thick=3):
    """在已有图像上叠加相机轨迹（画线段）"""
    if img is None:
        img = np.full((H, W, 3), 255, np.uint8)
    R, t = look_at(eye, target, up)
    cc = np.array([c[:3, 3] for c in cams])
    Pc = cc @ R.T + t
    Z = Pc[:, 2]
    if (Z <= 0.02).all():
        return img
    f = 0.5 * H / np.tan(np.radians(fov) / 2)
    U = f * Pc[:, 0] / np.maximum(Z, 1e-6) + W / 2
    V = f * Pc[:, 1] / np.maximum(Z, 1e-6) + H / 2
    col = np.array(color) * 255
    for k in range(len(U) - 1):
        if Z[k] <= 0.02 or Z[k + 1] <= 0.02:
            continue
        n = int(max(abs(U[k + 1] - U[k]), abs(V[k + 1] - V[k]))) + 1
        xs = np.linspace(U[k], U[k + 1], n)
        ys = np.linspace(V[k], V[k + 1], n)
        for ddx in range(-thick // 2, thick // 2 + 1):
            for ddy in range(-thick // 2, thick // 2 + 1):
                xi = np.round(xs).astype(int) + ddx
                yi = np.round(ys).astype(int) + ddy
                ok = (xi >= 0) & (xi < W) & (yi >= 0) & (yi < H)
                img[yi[ok], xi[ok]] = col.astype(np.uint8)
    return img
