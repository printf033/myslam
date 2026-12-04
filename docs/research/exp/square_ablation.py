#!/usr/bin/env python3
"""查 1.42x 旋转放大的根因：MASt3R 的方形裁切 vs 内参假设。

发现
----
`dust3r/utils/image.py::load_images` 对 512x512 输入做了：

    halfw = 256; halfh = 3*halfw/4 = 192
    crop((cx-256, cy-192, cx+256, cy+192))   →  512x384

即**垂直方向切掉上下各 64 像素**。我的去畸变是在 512x512 上做的
（f'=95.49，主点 256,256），裁切后主点变为 (256,192)，正好在中线，
但垂直视场从 69.5° 缩到 63.6°，且**像素与物理焦距的对应关系不变**。

假设：这不是 focal 的问题，而是 MASt3R 的位姿/点云在「自由 focal」
下的 up-to-scale 自洽解与真实度量不对应。若假设成立，改 `square_ok=True`
（不裁）应当不改变旋转比。

方法：同一批图像、同一模型，只改 square_ok，比较旋转比与误差。
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, "/home/aaa/schoolwork/mast3r")
sys.path.insert(0, "/home/aaa/schoolwork/mast3r/dust3r")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def load_imgs(paths, size, square_ok, patch_size=16):
    """复刻 load_images，但可控制 square_ok（原函数默认 False 会裁成 3:2）"""
    from PIL import Image, ImageOps
    from dust3r.utils.image import ImgNorm, _resize_pil_image
    imgs = []
    for p in paths:
        img = ImageOps.exif_transpose(Image.open(p)).convert("RGB")
        W1, H1 = img.size
        img = _resize_pil_image(img, size)
        W, H = img.size
        cx, cy = W // 2, H // 2
        halfw = ((2 * cx) // patch_size) * patch_size / 2
        halfh = ((2 * cy) // patch_size) * patch_size / 2
        if not square_ok and W == H:
            halfh = 3 * halfw / 4
        img = img.crop((cx - halfw, cy - halfh, cx + halfw, cy + halfh))
        imgs.append(dict(img=ImgNorm(img)[None], true_shape=np.int32([img.size[::-1]]),
                         idx=len(imgs), instance=str(len(imgs))))
    return imgs


def run(cfg, args, model, square_ok):
    import torch
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    from dust3r.utils.device import to_numpy
    from imu_adjudicate import (load_imu, integrate_gyro, rot_angle,
                                quat_to_R, QW, QX, QY, QZ)
    from threeway import load_mocap, interp_R

    wd = os.path.join(args.root, cfg)
    paths = sorted(os.path.join(wd, "frames", f)
                   for f in os.listdir(os.path.join(wd, "frames")) if f.endswith(".jpg"))
    imgs = load_imgs(paths, 512, square_ok)
    print(f"\n[{cfg}] square_ok={square_ok}  实际尺寸 {imgs[0]['img'].shape}")
    pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
    cache = f"/home/aaa/schoolwork/gsrun/sq_{int(square_ok)}_{cfg}"
    os.makedirs(cache, exist_ok=True)
    sc = sparse_global_alignment(
        paths, pairs, cache, model, subsample=8, desc_conf="desc_conf",
        kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=False,
        lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
        matching_conf_thr=5.0)
    cams = to_numpy(sc.get_im_poses())
    foc = to_numpy(sc.get_focals())

    base = f"/home/aaa/schoolwork/data/tumvi/{args.seq}/mav0"
    t_m, p_m, R_m = load_mocap(os.path.join(base, "mocap0", "data.csv"))
    t_imu, gyro = load_imu(os.path.join(base, "imu0", "data.csv"))
    R_bc = quat_to_R(QW, QX, QY, QZ); R_cb = R_bc.T
    frames = sorted(os.listdir(os.path.join(wd, "frames")))
    ts = np.array([int(x.split(".")[0]) * 1e-9 for x in frames])

    ratios, errs = [], []
    n = len(cams)
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            if ts[0] < t_m[0] or ts[-1] > t_m[-1]:
                continue
            Rv = cams[i][:3, :3].T @ cams[j][:3, :3]
            Ri, ii = interp_R(t_m, R_m, ts[i]); Rj, jj = interp_R(t_m, R_m, ts[j])
            Rm = R_bc @ (Ri.T @ Rj) @ R_cb
            av, am = rot_angle(Rv), rot_angle(Rm)
            if am > 1.0:
                ratios.append(av / am)
            errs.append(rot_angle(Rm.T @ Rv))

    if not ratios:
        return None
    return dict(square_ok=square_ok, n=len(ratios),
                foc_med=float(np.median(foc)),
                ratio=float(np.median(ratios)),
                ratio_iqr=(float(np.percentile(ratios, 25)), float(np.percentile(ratios, 75))),
                err=float(np.median(errs)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/home/aaa/schoolwork/gsrun/sweep_room2")
    ap.add_argument("--seq", default="dataset-room2_512_16")
    ap.add_argument("--wins", default="w00_0,w02_700,w04_1500,w05_1900")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    args = ap.parse_args()

    import mast3r.utils.path_to_dust3r  # noqa
    from mast3r.model import AsymmetricMASt3R
    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()

    print(f"{'窗口':>10}{'square_ok':>11}{'focal中位':>11}{'旋转比':>10}{'误差°':>9}")
    allr = {}
    for cfg in args.wins.split(","):
        for sq in (False, True):
            r = run(cfg, args, model, sq)
            if r is None:
                continue
            allr[(cfg, sq)] = r
            print(f"{cfg:>10}{str(sq):>11}{r['foc_med']:>11.1f}{r['ratio']:>10.3f}{r['err']:>9.2f}")

    print(f"\n{'='*60}")
    f_ratio = [v["ratio"] for k, v in allr.items() if not k[1]]
    t_ratio = [v["ratio"] for k, v in allr.items() if k[1]]
    if f_ratio and t_ratio:
        print(f"裁切 3:2 (square_ok=False): 旋转比中位 {np.median(f_ratio):.3f}")
        print(f"保持方图 (square_ok=True) : 旋转比中位 {np.median(t_ratio):.3f}")
        print(f"→ 差异 {abs(np.median(f_ratio)-np.median(t_ratio)):.3f}，"
              f"{'裁切不是主因' if abs(np.median(f_ratio)-np.median(t_ratio))<0.1 else '裁切有影响'}")


if __name__ == "__main__":
    main()
