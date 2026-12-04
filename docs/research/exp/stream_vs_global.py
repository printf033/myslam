#!/usr/bin/env python3
"""流式拼接 vs 全局优化：层叠体积对照。

假设：层叠是「增量/分块拼接」的病，而不是前馈模型本身的病。
若成立，同一段数据上流式的跨视角深度分歧应显著高于全局优化。

三种模式
--------
global   : complete graph，所有帧一次全局优化（MASt3R 的标准 SfM 模式）
stream   : 按 chunk 独立重建，chunk 间仅用重叠帧做 Sim(3) 链式对齐
           （这正是 VGGT-Long / MASt3R-SLAM 那类流式系统的做法：
            局部一致性靠 chunk 内优化，跨 chunk 只有相似变换）
global_si: complete graph + shared_intrinsics，用于排除内参漂移这个混杂因素

层叠度量
--------
把 i 的点云用位姿转到 j 的相机系并投影，与 j 自己的深度逐像素相减，
取相对深度 r=(z_pred-z_own)/z_own。为消除「内参漂移」的干扰，
深度一律由「点云 + 位姿」反算，不直接用 MASt3R 存的 depthmap。

注意 up-to-scale：不同模式的绝对尺度不可比，故只比无量纲的相对量。
"""
import argparse
import os

import numpy as np


def umeyama(src, dst):
    """估计 s, R, t 使 dst ≈ s*R*src + t。返回 (s, R, t)。"""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S, D = src - mu_s, dst - mu_d
    C = D.T @ S / len(src)
    U, d, Vt = np.linalg.svd(C)
    S_fix = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S_fix[-1, -1] = -1
    R = U @ S_fix @ Vt
    var_s = (S ** 2).sum() / len(src)
    s = np.trace(np.diag(d) @ S_fix) / var_s if var_s > 0 else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def depths_from_pts(pts, cam):
    """世界系点云 + cam2world -> (相机系深度图, 相机系点)"""
    H, W = pts.shape[:2]
    R, c = cam[:3, :3], cam[:3, 3]
    Pc = (pts.reshape(-1, 3) - c) @ R
    return Pc[:, 2].reshape(H, W), Pc


def stack_stats(cams, pts, cnf, focals, pps, min_conf=1.0, group_of=None):
    """对所有视角对算相对深度分歧。group_of(i)->标签，用于分层统计。"""
    H, W = pts[0].shape[:2]
    recs = []
    for i in range(len(pts)):
        for j in range(len(pts)):
            if i == j:
                continue
            depth_j, Pc_j = depths_from_pts(pts[j], cams[j])
            # i 的点转到 j 的相机系
            R, c = cams[j][:3, :3], cams[j][:3, 3]
            Pi = (pts[i].reshape(-1, 3) - c) @ R
            Z = Pi[:, 2]
            ok = Z > 0.05
            if ok.sum() < 500:
                continue
            f = focals[j]
            cx_, cy_ = pps[j]
            U = f * Pi[:, 0] / np.where(ok, Z, 1) + cx_
            V = f * Pi[:, 1] / np.where(ok, Z, 1) + cy_
            ui, vi = np.round(U).astype(int), np.round(V).astype(int)
            inb = ok & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            if inb.sum() < 500:
                continue
            ui, vi = ui[inb], vi[inb]
            z_pred = Pi[inb, 2]
            z_own = depth_j[vi, ui]
            good = (z_own > 0.05) & (cnf[j][vi, ui] > min_conf) & (cnf[i].reshape(-1)[inb] > min_conf)
            if good.sum() < 300:
                continue
            r = (z_pred[good] - z_own[good]) / z_own[good]
            base = float(np.linalg.norm(cams[i][:3, 3] - cams[j][:3, 3]))
            g = "all" if group_of is None else ("same" if group_of[i] == group_of[j] else "cross")
            recs.append(dict(i=i, j=j, base=base, n=int(good.sum()), grp=g,
                             mu=float(r.mean()), med=float(np.median(r)),
                             med_abs=float(np.median(np.abs(r))),
                             mad=float(np.median(np.abs(r - np.median(r)))),
                             vol1=float((np.abs(r) > 0.01).mean()),
                             vol2=float((np.abs(r) > 0.02).mean()),
                             vol5=float((np.abs(r) > 0.05).mean()),
                             vol10=float((np.abs(r) > 0.10).mean())))
    return recs


def summarize(name, recs, base_norm):
    if not recs:
        print(f"\n[{name}] 无有效 pair")
        return None
    med = np.array([abs(r["med"]) for r in recs])
    mabs = np.array([r.get("med_abs", abs(r["med"])) for r in recs])
    v5 = np.array([r["vol5"] for r in recs])
    base = np.array([r["base"] for r in recs]) / base_norm
    print(f"\n{'='*76}\n[{name}]  pairs={len(recs)}")
    print(f"  median(|r|) 均值      : {mabs.mean():.5f}   (中位 {np.median(mabs):.5f})  <- 典型层叠厚度")
    print(f"  |signed med| 均值     : {med.mean():.5f}                              <- 系统性偏置")
    print(f"  层叠体积 |r|>2%  均值 : {np.mean([r['vol2'] for r in recs]):.4f}")
    print(f"  层叠体积 |r|>5%  均值 : {v5.mean():.4f}   (中位 {np.median(v5):.4f})")
    print(f"  层叠体积 |r|>10% 均值 : {np.mean([r['vol10'] for r in recs]):.4f}")
    if len(base) > 2 and base.std() > 1e-9:
        print(f"  corr(归一化基线, |med|): {np.corrcoef(base, med)[0,1]:+.4f}")
        print(f"  corr(归一化基线, vol5) : {np.corrcoef(base, v5)[0,1]:+.4f}")
    return dict(n=len(recs), med_mean=float(med.mean()), med_max=float(med.max()),
                mabs_mean=float(mabs.mean()),
                vol2=float(np.mean([r['vol2'] for r in recs])),
                vol5=float(v5.mean()), vol10=float(np.mean([r['vol10'] for r in recs])),
                recs=recs)


def main():
    import torch
    import mast3r.utils.path_to_dust3r  # noqa: F401
    from mast3r.model import AsymmetricMASt3R
    from mast3r.image_pairs import make_pairs
    from mast3r.cloud_opt.sparse_ga import sparse_global_alignment
    from dust3r.utils.image import load_images
    from dust3r.utils.device import to_numpy

    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="/tmp/gs/tumvi_run/frames")
    ap.add_argument("--weights", default="/home/aaa/schoolwork/checkpoints/mast3r/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth")
    ap.add_argument("--workdir", default="/tmp/gs/stream")
    ap.add_argument("--chunk", type=int, default=3)
    ap.add_argument("--overlap", type=int, default=1)
    ap.add_argument("--modes", default="global,stream,global_si")
    args = ap.parse_args()

    paths = sorted(os.path.join(args.images, f) for f in os.listdir(args.images) if f.endswith(".jpg"))
    N = len(paths)
    print(f"[data] {N} frames")

    model = AsymmetricMASt3R.from_pretrained(args.weights).to("cuda").eval()
    results = {}

    def extract(scene):
        cams = to_numpy(scene.get_im_poses())
        focals = to_numpy(scene.get_focals())
        pps = to_numpy(scene.get_principal_points())
        pts3d, _, confs = scene.get_dense_pts3d(clean_depth=True)
        h, w = to_numpy(confs[0]).shape[-2:]
        pts = [to_numpy(p).reshape(h, w, 3) for p in pts3d]
        cnf = [to_numpy(c).reshape(h, w) if to_numpy(c).ndim == 1 else to_numpy(c) for c in confs]
        return cams, pts, cnf, focals, pps

    for mode in [m for m in args.modes.split(",") if m]:
        print(f"\n{'#'*76}\n# MODE: {mode}\n{'#'*76}")
        if mode in ("global", "global_si"):
            si = (mode == "global_si")
            imgs = load_images(paths, size=512, verbose=False)
            pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
            cache = os.path.join(args.workdir, f"cache_{mode}")
            os.makedirs(cache, exist_ok=True)
            sc = sparse_global_alignment(
                paths, pairs, cache, model, subsample=8, desc_conf="desc_conf",
                kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=si,
                lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
                matching_conf_thr=5.0)
            cams, pts, cnf, focals, pps = extract(sc)
            recs = stack_stats(cams, pts, cnf, focals, pps)
            span = float(np.linalg.norm(cams[:, :3, 3].max(0) - cams[:, :3, 3].min(0)))
            results[mode] = summarize(mode, recs, span)
            results[mode]["span"] = span

        else:  # stream
            # 切 chunk
            chunks, i = [], 0
            while i < N:
                end = min(i + args.chunk, N)
                chunks.append(list(range(i, end)))
                if end >= N:
                    break
                i = end - args.overlap
            print(f"[stream] {len(chunks)} chunks: {chunks}")

            sub = []
            for ci, ch in enumerate(chunks):
                sp = [paths[k] for k in ch]
                imgs = load_images(sp, size=512, verbose=False)
                pairs = make_pairs(imgs, scene_graph="complete", prefilter=None, symmetrize=True)
                cache = os.path.join(args.workdir, f"cache_stream_c{ci}")
                os.makedirs(cache, exist_ok=True)
                sc = sparse_global_alignment(
                    sp, pairs, cache, model, subsample=8, desc_conf="desc_conf",
                    kinematic_mode="hclust-ward", device="cuda", shared_intrinsics=True,
                    lr1=0.07, niter1=300, lr2=0.01, niter2=300, opt_depth=True,
                    matching_conf_thr=5.0)
                c, p, cf, fo, pp = extract(sc)
                sub.append(dict(idx=ch, cams=c, pts=p, cnf=cf, focals=fo, pps=pp))
                print(f"  chunk {ci}: frames {ch}  built")

            # 以 chunk 0 为基准，链式 Sim(3) 对齐。
            #
            # 关键：用重叠帧的**密集点对应**估 Sim(3)，而不是只用相机中心。
            # 重叠帧 f 在两个 chunk 里都被重建，二者对同一批像素给出 3D 点，
            # 这是上万对天然对应，远多于 1 帧相机中心那唯一的 1 对。
            # 只用相机中心会在 overlap=1 时退化成纯平移（无旋转、尺度取 1），
            # 那是本方法的缺陷，不是流式本身的困境。
            sims = [None]
            for ci in range(1, len(sub)):
                prev, cur = sub[ci - 1], sub[ci]
                ov = sorted(set(prev["idx"]) & set(cur["idx"]))
                src, dst = [], []
                for f in ov:
                    ip = prev["idx"].index(f)
                    ic = cur["idx"].index(f)
                    A = prev["pts"][ip].reshape(-1, 3)
                    B = cur["pts"][ic].reshape(-1, 3)
                    cA = prev["cnf"][ip].reshape(-1)
                    cB = cur["cnf"][ic].reshape(-1)
                    m = (cA > 1.0) & (cB > 1.0)
                    if m.sum() == 0:
                        continue
                    dst.append(A[m])
                    src.append(B[m])
                if not src:
                    print(f"  chunk {ci}: 无重叠帧，跳过 Sim(3)，直接拼接（会错）")
                    sims.append(None)
                    continue
                S = np.concatenate(src, 0)
                D = np.concatenate(dst, 0)
                if len(S) > 20000:  # 限采样，Umeyama 对点数不敏感
                    sel = np.random.default_rng(0).choice(len(S), 20000, replace=False)
                    S, D = S[sel], D[sel]
                s, R, t = umeyama(S, D)
                # 残差：对齐后点对的相对误差，作为 Sim(3) 本身的质量指标
                fit = D - (s * (S @ R.T) + t)
                rel = np.linalg.norm(fit, axis=1) / (np.linalg.norm(D, axis=1) + 1e-9)
                sims.append((s, R, t))
                print(f"  chunk {ci} <- {ci-1}: s={s:.4f} pts={len(S)} "
                      f"overlap={ov} sim3_relres_med={np.median(rel):.4f}")

            # 应用变换并拼接
            all_cams, all_pts, all_cnf, all_fo, all_pp, order = [], [], [], [], [], []
            for ci, sc_ in enumerate(sub):
                tr = sims[ci]
                for local_k, fidx in enumerate(sc_["idx"]):
                    cam = sc_["cams"][local_k].copy()
                    pts = sc_["pts"][local_k].copy()
                    if tr is not None:
                        s, R, t = tr
                        cam[:3, 3] = s * R @ cam[:3, 3] + t
                        cam[:3, :3] = R @ cam[:3, :3]
                        pts = (s * (pts.reshape(-1, 3) @ R.T)) + t
                        pts = pts.reshape(sc_["pts"][local_k].shape)
                    # 同一物理帧被多个 chunk 覆盖：保留第一次出现（基准 chunk 优先）
                    if fidx in order:
                        continue
                    all_cams.append(cam)
                    all_pts.append(pts)
                    all_cnf.append(sc_["cnf"][local_k])
                    all_fo.append(sc_["focals"][local_k])
                    all_pp.append(sc_["pps"][local_k])
                    order.append(fidx)

            print(f"[stream] 拼接后 {len(all_cams)} 个视角（去重前 {sum(len(s['idx']) for s in sub)}）")
            chunk_of = {}
            for ci_, sc_ in enumerate(sub):
                for f_ in sc_["idx"]:
                    chunk_of.setdefault(f_, ci_)
            grp = [chunk_of[f] for f in order]
            recs = stack_stats(all_cams, all_pts, all_cnf, all_fo, all_pp, group_of=grp)
            span = float(np.linalg.norm(np.array(all_cams)[:, :3, 3].max(0)
                                        - np.array(all_cams)[:, :3, 3].min(0)))
            results[mode] = summarize(mode, recs, span)
            results[mode]["span"] = span
            np.savez(os.path.join(args.workdir, "stream_poses.npz"),
                     cams=np.array(all_cams), focals=np.array(all_fo), pps=np.array(all_pp),
                     order=np.array(order))

    print(f"\n{'='*76}\n汇总（层叠体积，越大越糟）\n{'='*76}")
    print(f"{'mode':<12}{'pairs':>7}{'med|r|':>10}{'vol>2%':>10}{'vol>5%':>10}{'vol>10%':>10}")
    for k, v in results.items():
        if v is None:
            continue
        print(f"{k:<12}{v['n']:>7}{v.get('mabs_mean',0):>10.4f}"
              f"{v['vol2']:>10.4f}{v['vol5']:>10.4f}{v['vol10']:>10.4f}")

    # 分层：chunk 内 vs 跨 chunk
    if "stream" in results and results["stream"]:
        sr = results["stream"]["recs"]
        for g in ("same", "cross"):
            sub_ = [r for r in sr if r.get("grp") == g]
            if not sub_:
                continue
            med = np.array([r.get("med_abs", abs(r["med"])) for r in sub_])
            v5 = np.array([r["vol5"] for r in sub_])
            v10 = np.array([r["vol10"] for r in sub_])
            print(f"\n[stream/{g}] pairs={len(sub_)}  median(|r|)={med.mean():.5f}  "
                  f"vol5={v5.mean():.4f}  vol10={v10.mean():.4f}")
        sm = [r for r in sr if r.get("grp") == "same"]
        cr = [r for r in sr if r.get("grp") == "cross"]
        if sm and cr:
            a = np.mean([r["vol5"] for r in sm]); b = np.mean([r["vol5"] for r in cr])
            print(f"\n跨 chunk / chunk 内 的 vol5 比: {b:.4f} / {a:.4f} = {b/max(a,1e-9):.2f}x")

    if "global" in results and "stream" in results and results["global"] and results["stream"]:
        g, s = results["global"], results["stream"]
        print(f"\n流式 / 全局 的层叠体积比：")
        for key in ("vol2", "vol5", "vol10"):
            r = s[key] / g[key] if g[key] > 1e-9 else float("inf")
            print(f"  {key:>6}: {s[key]:.4f} / {g[key]:.4f} = {r:.2f}x")

    np.savez(os.path.join(args.workdir, "results.npz"),
             **{f"{k}_{kk}": vv for k, v in results.items() if v for kk, vv in v.items()
                if kk != "recs"})


if __name__ == "__main__":
    main()
