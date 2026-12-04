#!/usr/bin/env python3
"""用光流轨迹替换 MASt3R 的描述子匹配（Flow-as-Correspondence, FaC）。

核心想法（用户提出）
--------------------
MASt3R 判断「两个像素是不是同一物理点」靠 `desc` 描述子的互相最近邻匹配。
这个匹配是**逐对、局部**的，跨多帧时容易自相矛盾——这正是层叠的根源之一。
光流的跨帧轨迹天然给出「同一性」：一条轨迹走过的像素，就是同一个点。

所以：**把光流的轨迹当匹配图注入 MASt3R 的全局优化**，
而不是事后去纠正它。

为什么这次可能成，前三次不行
----------------------------
| 前三次 | 失败原因 |
| :--- | :--- |
| 融合点云 | 覆盖率 0.05% |
| 点云位置拉位姿 | 自证（监督来自被污染的点云） |
| 极线约束 | 尺度不可观（层叠主要是尺度问题） |

本次：光流只提供**像素配对**（纯影像信息），深度与位姿全部由 MASt3R 的
联合优化给出。不涉及「光流算深度」，也不拿点云当监督。

注入点
------
`sparse_ga.forward_mast3r` 对每对图像调用 `extract_correspondences(descs, qonfs)`，
返回 `(xy1, xy2, confs)`。运行时替换这个函数即可，不动源码。

坐标约定
--------
`xy` 在 **384×512** 空间（MASt3R 把 512 方图垂直裁掉上下各 64 px）。
所以光流在 512×512 上得到的 (u,v) 要变成 (u, v-64)。
"""
import argparse
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flow_consistency import track_tracks
from flow_fusion import stack_metric
from flow_epipolar import build_obs


CROP_TOP = 64
H_MODEL, W_MODEL = 384, 512



def dense_flow_corres(gray_a, gray_b, step=8, fb_thr=1.5):
    """稠密光流（Farneback）生成对应点，网格采样到 step 像素。

    为什么需要稠密
    --------------
    MASt3R 的描述子匹配每对给出 ~7000 个对应点（subsample=8 的网格 × 双向互检）。
    稀疏 LK（GFTT 角点）每对只有 ~200 个，约束少 37 倍，优化严重欠定——
    实测层叠反而差 31 倍。
    要真正替代描述子匹配，对应点必须在**同一密度量级**。
    """
    import cv2

    H, W = gray_a.shape
    flow = cv2.calcOpticalFlowFarneback(
        gray_a, gray_b, None,
        pyr_scale=0.5, levels=4, winsize=21, iterations=5,
        poly_n=7, poly_sigma=1.5, flags=0)
    back = cv2.calcOpticalFlowFarneback(
        gray_b, gray_a, None,
        pyr_scale=0.5, levels=4, winsize=21, iterations=5,
        poly_n=7, poly_sigma=1.5, flags=0)

    ys, xs = np.mgrid[step // 2:H:step, step // 2:W:step]
    xs = xs.ravel().astype(np.float32)
    ys = ys.ravel().astype(np.float32)
    fx = flow[ys.astype(int), xs.astype(int)]
    x2 = xs + fx[:, 0]
    y2 = ys + fx[:, 1]
    ok = (x2 >= 0) & (x2 < W - 1) & (y2 >= 0) & (y2 < H - 1)
    xs, ys, x2, y2 = xs[ok], ys[ok], x2[ok], y2[ok]
    # 反向校验
    bx = back[y2.astype(int), x2.astype(int)]
    err = np.hypot(bx[:, 0] + (x2 - xs), bx[:, 1] + (y2 - ys))
    good = err < fb_thr
    xs, ys, x2, y2 = xs[good], ys[good], x2[good], y2[good]
    return xs, ys, x2, y2



def flow_corres_for_pair(tracks, idx1, idx2, conf=1.0):
    """生成一對图像的 flow 匹配 (xy1, xy2, confs)，xy 在 384x512 空间"""
    pts1, pts2 = [], []
    for tid, tr in tracks.items():
        a = next(((k, u, v) for (k, u, v) in tr if k == idx1), None)
        b = next(((k, u, v) for (k, u, v) in tr if k == idx2), None)
        if a is None or b is None:
            continue
        _, u1, v1 = a
        _, u2, v2 = b
        v1 -= CROP_TOP
        v2 -= CROP_TOP
        if not (0 <= v1 < H_MODEL and 0 <= v2 < H_MODEL):
            continue
        if not (0 <= u1 < W_MODEL and 0 <= u2 < W_MODEL):
            continue
        pts1.append((u1, v1))
        pts2.append((u2, v2))
    if len(pts1) < 8:
        return None
    # MASt3R 的 xy 是**整数像素索引**（merge_corres 用 unravel_index 产生），
    # 下游还会拿它们直接索引图像取颜色（im[y, x]），传 float 会 IndexError。
    xy1 = np.round(np.array(pts1, dtype=np.float64)).astype(np.int64)
    xy2 = np.round(np.array(pts2, dtype=np.float64)).astype(np.int64)
    # 像素唯一 + 按 xy1 排序（与 merge_corres 的 unique 语义一致）
    key = xy1[:, 0] * W_MODEL + xy1[:, 1]
    _, keep = np.unique(key, return_index=True)
    keep = np.sort(keep)
    xy1, xy2 = xy1[keep], xy2[keep]
    n = len(xy1)
    confs = np.full(n, float(conf), dtype=np.float32)
    # 转成 torch int64 并在 device 上——load_corres 之后会按 conf 过滤、参与索引
    return (torch.from_numpy(xy1).cuda(), torch.from_numpy(xy2).cuda(),
            torch.from_numpy(confs).cuda())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="/home/aaa/schoolwork/gsrun/sweep_room2/w04_1500")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--min-len", type=int, default=3)
    ap.add_argument("--max-pts", type=int, default=4000)
    ap.add_argument("--min-dist", type=int, default=4)
    ap.add_argument("--dense", action="store_true", help="用稠密光流而非稀疏 LK")
    ap.add_argument("--hybrid-gap", type=int, default=-1,
                    help=">=0 时启用混合：帧间隔 <= 该值用光流，否则回退描述子")
    ap.add_argument("--out", default="/home/aaa/schoolwork/gsrun/flow_corres")
    args = ap.parse_args()

    import mast3r.utils.path_to_dust3r  # noqa
    from mast3r.model import AsymmetricMASt3R
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    import mast3r.cloud_opt.sparse_ga as sga
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_numpy

    frames = sorted(os.path.join(args.run, "frames", f)
                    for f in os.listdir(os.path.join(args.run, "frames"))
                    if f.endswith(".jpg"))
    print(f"[data] {len(frames)} 帧")

    # ---- 1. 光流轨迹 ----
    tracks = track_tracks(frames, args.min_len, args.max_pts, 2.0, args.min_dist)
    print(f"[flow] {len(tracks)} 条轨迹")

    # ---- 2. 复现 MASt3R 的 imgs / pairs 顺序 ----
    imgs = load_images(frames, size=512, verbose=False)
    pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
    print(f"[pairs] {len(pairs)} 对")

    # 每对的 (idx1, idx2)，与 forward_mast3r 遍历顺序一致
    order = [(p[0]["idx"], p[1]["idx"]) for p in pairs]

    # ---- 3. 预生成 flow 匹配 ----
    if args.dense:
        import cv2
        grays = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in frames]
        _cache_dense = {}

        def flow_corres_dense(i1, i2):
            key = (i1, i2)
            if key in _cache_dense:
                return _cache_dense[key]
            xs, ys, x2, y2 = dense_flow_corres(grays[i1], grays[i2])
            # 512x512 -> 384x512（裁掉上下各 64）
            v1 = ys - CROP_TOP
            v2 = y2 - CROP_TOP
            ok = (v1 >= 0) & (v1 < H_MODEL) & (v2 >= 0) & (v2 < H_MODEL) \
                 & (xs < W_MODEL) & (x2 < W_MODEL)
            if ok.sum() < 50:
                _cache_dense[key] = None
                return None
            xy1 = np.stack([xs[ok], v1[ok]], 1).round().astype(np.int64)
            xy2 = np.stack([x2[ok], v2[ok]], 1).round().astype(np.int64)
            # 裁剪到合法范围：越界索引会触发 CUDA device-side assert
            xy1[:, 0] = np.clip(xy1[:, 0], 0, W_MODEL - 1)
            xy1[:, 1] = np.clip(xy1[:, 1], 0, H_MODEL - 1)
            xy2[:, 0] = np.clip(xy2[:, 0], 0, W_MODEL - 1)
            xy2[:, 1] = np.clip(xy2[:, 1], 0, H_MODEL - 1)
            # 像素去重（下游 anchor 逻辑依赖 xy1 唯一）
            keyv = xy1[:, 0] * W_MODEL + xy1[:, 1]
            _, keepi = np.unique(keyv, return_index=True)
            keepi = np.sort(keepi)
            xy1, xy2 = xy1[keepi], xy2[keepi]
            n = len(xy1)
            if n < 50:
                _cache_dense[key] = None
                return None
            c = (torch.from_numpy(xy1).cuda(), torch.from_numpy(xy2).cuda(),
                 torch.ones(n, dtype=torch.float32, device="cuda"))
            _cache_dense[key] = c
            return c

    queue = []
    stats = []
    for (i1, i2) in order:
        c = flow_corres_dense(i1, i2) if args.dense else flow_corres_for_pair(tracks, i1, i2)
        queue.append(c)
        stats.append(0 if c is None else len(c[0]))
    n_ok = sum(1 for s in stats if s > 0)
    print(f"[corres] 可用对 {n_ok}/{len(order)}，匹配点中位 "
          f"{np.median([s for s in stats if s > 0]) if n_ok else 0:.0f}")

    # ---- 4. 注入：替换 forward_mast3r，按图像身份生成 corres ----
    #
    # 为什么不 patch extract_correspondences：它拿不到图像身份，只能靠调用顺序，
    # 而 forward_mast3r 对对称对会复用缓存（实测只调用 45 次 / 90 对），
    # 顺序索引必然错位。这里换成按 idx 显式生成。
    orig_forward = sga.forward_mast3r

    def forward_flow(pairs_in, model, cache_path, desc_conf='desc_conf',
                     device='cuda', subsample=8, **kw):
        """按帧间隔决定用光流还是描述子。

        光流擅长**小位移**，描述子擅长**宽基线**——complete graph 的配对跨最多
        9 帧（0.45 s），Farneback 在这种位移下不可靠，硬用会让层叠差 4.5 倍。
        所以：间隔 <= gap 用光流，其余保留 MASt3R 原始匹配。
        """
        from mast3r.utils.misc import mkdir_for, hash_md5
        from mast3r.cloud_opt.sparse_ga import symmetric_inference, extract_correspondences
        from dust3r.utils.device import to_cpu

        res_paths = {}
        for img1, img2 in pairs_in:
            idx1 = hash_md5(img1['instance'])
            idx2 = hash_md5(img2['instance'])
            path1 = cache_path + f'/forward/{idx1}/{idx2}.pth'
            path2 = cache_path + f'/forward/{idx2}/{idx1}.pth'
            use_flow_pair = (args.hybrid_gap < 0) or \
                (abs(int(img1['idx']) - int(img2['idx'])) <= args.hybrid_gap)

            if use_flow_pair:
                pc_path = cache_path + f'/corres_conf={desc_conf}_{subsample=}/{idx1}-{idx2}.pth'
            else:
                pc_path = None

            c_ab = c_ba = None
            if not all(os.path.isfile(p) for p in (path1, path2)):
                with torch.no_grad():
                    res = symmetric_inference(model, img1, img2, device=device)
                X11, X21, X22, X12 = [r['pts3d'][0] for r in res]
                C11, C21, C22, C12 = [r['conf'][0] for r in res]
                descs = [r['desc'][0] for r in res]
                qonfs = [r[desc_conf][0] for r in res]
                torch.save(to_cpu((X11, C11, X21, C21)), mkdir_for(path1))
                torch.save(to_cpu((X22, C22, X12, C12)), mkdir_for(path2))
                if not use_flow_pair:
                    # 宽基线：直接在这里算描述子匹配，与原实现一致
                    c_ab = extract_correspondences(descs, qonfs, device=device, subsample=subsample)
                    c_ba = (c_ab[1], c_ab[0], c_ab[2])
                del res
                torch.cuda.empty_cache()
            else:
                descs = qonfs = None

            for (pa, pb, ka, kb, out_path, c_known, rev) in (
                    (img1, img2, idx1, idx2,
                     cache_path + f'/corres_conf={desc_conf}_{subsample=}/{idx1}-{idx2}.pth',
                     c_ab, False),
                    (img2, img1, idx2, idx1,
                     cache_path + f'/corres_conf={desc_conf}_{subsample=}/{idx2}-{idx1}.pth',
                     c_ba, True)):
                if os.path.isfile(out_path):
                    continue
                if use_flow_pair:
                    c = (flow_corres_dense(int(pa['idx']), int(pb['idx'])) if args.dense
                         else flow_corres_for_pair(tracks, int(pa['idx']), int(pb['idx'])))
                else:
                    c = c_known
                if c is None:
                    continue
                score = (1.0, float(c[2].sum()), len(c[2]))
                torch.save((score, (c[0].cpu(), c[1].cpu(), c[2].cpu())), mkdir_for(out_path))

            pc = cache_path + f'/corres_conf={desc_conf}_{subsample=}/{idx1}-{idx2}.pth'
            res_paths[img1['instance'], img2['instance']] = (path1, path2), pc
            if len(res_paths) % 10 == 0:
                torch.cuda.empty_cache()
        del model
        torch.cuda.empty_cache()
        return res_paths, cache_path

    sga.forward_mast3r = forward_flow

    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()
    cache = os.path.join(args.out, "cache")
    os.makedirs(cache, exist_ok=True)
    print("[opt] 用 flow 匹配跑全局优化 ...", flush=True)
    sc = sparse_global_alignment(
        frames, pairs, cache, model, subsample=8, desc_conf="desc_conf",
        kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=False,
        lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
        matching_conf_thr=5.0)
    sga.forward_mast3r = orig_forward

    cams = to_numpy(sc.get_im_poses())
    foc = to_numpy(sc.get_focals())
    pps = to_numpy(sc.get_principal_points())
    p3, _, cf = sc.get_dense_pts3d(clean_depth=True)
    h, w = to_numpy(cf[0]).shape[-2:]
    pts = [to_numpy(p).reshape(h, w, 3) for p in p3]
    cnf = [to_numpy(c).reshape(h, w) if to_numpy(c).ndim == 1 else to_numpy(c) for c in cf]

    poses_flow = dict(cams=np.asarray(cams),
                      pts=np.stack([np.asarray(x, np.float32) for x in pts]),
                      cnf=np.stack([np.asarray(x, np.float32) for x in cnf]),
                      focals=np.asarray(foc), pps=np.asarray(pps))
    np.savez_compressed(os.path.join(args.out, "flow_poses.npz"),
                        cams=cams, focals=foc, pps=pps,
                        pts=np.stack([np.asarray(p, np.float32) for p in pts]),
                        cnf=np.stack([np.asarray(c, np.float32) for c in cnf]))

    # ---- 5. 对比 ----
    print(f"\n{'='*74}")
    m_flow = stack_metric(poses_flow)
    print(f"[flow-matching]  跨视角深度分歧 median(|r|) = {m_flow:.4f}")

    base = os.path.join(args.run, "global_poses.npz")
    if os.path.exists(base):
        z = np.load(base, allow_pickle=True)
        poses_base = dict(cams=z["cams"], pts=z["pts"], cnf=z["cnf"],
                          focals=z["focals"], pps=z["pps"])
        m_base = stack_metric(poses_base)
        print(f"[desc-matching]  跨视角深度分歧 median(|r|) = {m_base:.4f}  （MASt3R 原版）")
        print(f"\n  比值 flow/desc = {m_flow/max(m_base,1e-9):.3f}")
        print(f"  → {'flow 更好' if m_flow < m_base else 'desc 更好'}")

    print(f"\n[out] {args.out}")


if __name__ == "__main__":
    main()
