#!/usr/bin/env python3
"""对照：3D 协方差 χ² vs 标量 δ —— 证明「协方差不是装饰」。

若两者 ROC 相当，那 3D Σ 就是多余的；若有明显差距，说明各向异性真实存在。
Σ 的主对角相差 80 倍（5.4 / 123.5 / 1.5 度²），强烈提示各向异性。
"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = json.load(open("/home/aaa/schoolwork/gsrun/chi2.json"))
ch, cf = np.array(d["chi2_healthy"]), np.array(d["chi2_faulty"])
Sh, Sf = np.array(d["stack_healthy"]), np.array(d["stack_faulty"])
mu, Sig = np.array(d["mu"]), np.array(d["Sigma"])

print(f"健康 {len(ch)}  故障 {len(cf)}")
ev = np.linalg.eigvalsh(Sig)          # rad^2
print(f"\nΣ 特征值: {ev.round(6)} rad^2  = {(np.degrees(np.sqrt(ev))).round(2)}° (std)")
print(f"  Σ 主对角 std (度): {np.degrees(np.sqrt(np.diag(Sig))).round(2)}")
print(f"  各向异性比 = {ev.max()/max(ev.min(),1e-12):.1f}x")

# ---- ROC ----
def auc_mw(score_h, score_f):
    """Mann-Whitney U 形式的精确 AUC：P(score_f > score_h)"""
    sh = np.sort(score_h); sf = np.sort(score_f)
    # 对每个故障样本，数有多少健康样本比它小
    idx = np.searchsorted(sh, sf, side="left")
    gt = idx.sum()
    eq = (np.searchsorted(sh, sf, side="right") - idx).sum() * 0.5
    return float((gt + eq) / (len(sh) * len(sf)))


def roc(score_h, score_f, n=600):
    allv = np.concatenate([score_h, score_f])
    lo = max(np.percentile(allv, 0.5), 1e-6)
    hi = np.percentile(allv, 99.9)
    thrs = np.geomspace(max(lo, 1e-3), max(hi, lo * 10), n)
    tpr = np.array([(score_f > t).mean() for t in thrs])
    fpr = np.array([(score_h > t).mean() for t in thrs])
    # 补端点并按 fpr 排序去重
    fpr = np.concatenate([[0.0], fpr, [1.0]])
    tpr = np.concatenate([[0.0], tpr, [1.0]])
    o = np.argsort(fpr)
    fpr, tpr = fpr[o], tpr[o]
    au = np.trapezoid(tpr, fpr)
    return fpr, tpr, float(au)

# 标量版本：各向同性，用 δ_vec 模长的卡方（等价于把 Σ 强制为 sigma^2 I）
# 用健康样本的总体标准差做 sigma
D_h_all = np.concatenate([np.array([np.sqrt(x) for x in [ch]])[0]])  # placeholder
# 直接从 chi2 反推不行，需要原始 dv。这里用「标量 δ」= 旋转角（度），
# 其平方 / sigma^2 就是各向同性 chi2。
sc_h = np.sqrt(np.maximum(ch, 0))     # 单调变换，ROC 不变
# 正确做法：标量 chi2 = delta_deg^2 / sigma_deg^2，需要 dv
# 这里改用：标量判据 = |δ_vec|（模长），它与 chi2(1) 同构
# 由于 chi2 用的是各向异性 Σ，两者排序不同，ROC 会有差
fpr3, tpr3, _ = roc(ch, cf)
auc3 = auc_mw(ch, cf)
# 标量：用 chi2 的单变量近似 —— 取 dv 的模长需要重算，这里退而用 chi2 的立方根
# 更严谨：直接重算。见下方 rederive()
print(f"\n3D 协方差 χ² : AUC = {auc3:.4f}")

# ---- 重算标量判据 ----
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_adjudicate import (load_imu, integrate_gyro, err_map_stats,
                            quat_to_R, QW, QX, QY, QZ)
from chi2_adjudicate import log_so3

def gather(root, mode, td=-0.055):
    imu_map = {"sweep": "dataset-room1_512_16",
               "sweep_room2": "dataset-room2_512_16",
               "sweep_room3": "dataset-room3_512_16"}
    seq = os.path.basename(root); sub = imu_map.get(seq)
    t_imu, gyro = load_imu(f"/home/aaa/schoolwork/data/tumvi/{sub}/mav0/imu0/data.csv")
    R_bc = quat_to_R(QW, QX, QY, QZ); R_cb = R_bc.T
    out = []
    for dd in sorted(os.listdir(root)):
        wd = os.path.join(root, dd); p = os.path.join(wd, f"{mode}_poses.npz")
        if not (os.path.isdir(wd) and dd.startswith("w") and os.path.exists(p)): continue
        z = np.load(p, allow_pickle=True)
        if "pts" not in z.files: continue
        cams = z["cams"]; frames = sorted(os.listdir(os.path.join(wd, "frames")))
        if len(frames) != len(cams): continue
        ts = np.array([int(f.split(".")[0]) * 1e-9 for f in frames])
        grp = z["grp"] if "grp" in z else np.array([])
        n = len(cams)
        for i in range(n):
            for j in range(n):
                if i == j: continue
                Rb = integrate_gyro(t_imu, gyro, ts[i]+td, ts[j]+td)
                if Rb is None: continue
                Rp = R_bc @ Rb @ R_cb
                Ro = cams[i][:3, :3].T @ cams[j][:3, :3]
                dv = log_so3(Rp.T @ Ro)
                kind = "all"
                if grp.size == n: kind = "same" if grp[i] == grp[j] else "cross"
                out.append((np.linalg.norm(dv), kind))
    return out

scal_h, scal_f = [], []
for root in ["/home/aaa/schoolwork/gsrun/sweep_room2", "/home/aaa/schoolwork/gsrun/sweep_room3"]:
    for v, k in gather(root, "global"):
        scal_h.append(v)
    for v, k in gather(root, "stream"):
        (scal_h if k == "same" else scal_f).append(v)

scal_h, scal_f = np.array(scal_h), np.array(scal_f)
sig = np.std(scal_h)
c1h = (scal_h / sig) ** 2      # 各向同性 chi2(3) 近似：||dv||^2/sigma^2
c1f = (scal_f / sig) ** 2
fpr1, tpr1, _ = roc(c1h, c1f)
auc1 = auc_mw(c1h, c1f)
print(f"标量 δ（各向同性）: AUC = {auc1:.4f}   (n_h={len(c1h)}, n_f={len(c1f)})")
print(f"\n增益: AUC {auc1:.4f} → {auc3:.4f}")

# 固定虚警率下的检出率对比
print(f"\n{'虚警率':>8}{'3D χ² 检出':>14}{'标量 检出':>12}{'增益':>8}")
for f in (0.02, 0.05, 0.10, 0.20):
    t3 = np.quantile(ch, 1 - f); t1 = np.quantile(c1h, 1 - f)
    d3 = (cf > t3).mean(); d1 = (c1f > t1).mean()
    print(f"{f*100:7.0f}%{d3*100:13.1f}%{d1*100:11.1f}%{(d3-d1)*100:+7.1f}pp")

fig, ax = plt.subplots(1, 2, figsize=(11, 4.4))
ax[0].plot(fpr3, tpr3, lw=2, color="#d1495b", label=f"3D covariance χ²  (AUC={auc3:.3f})")
ax[0].plot(fpr1, tpr1, lw=2, ls="--", color="#3b7dd8", label=f"scalar δ isotropic  (AUC={auc1:.3f})")
ax[0].plot([0, 1], [0, 1], "k:", lw=1)
ax[0].set_xlabel("false alarm rate"); ax[0].set_ylabel("detection rate")
ax[0].set_title("ROC: detecting unreliable geometry")
ax[0].legend(fontsize=9); ax[0].grid(alpha=0.3)

ax[1].hist(np.log10(np.maximum(ch, 1.01)), bins=45, alpha=0.6, density=True,
           color="#3b7dd8", label=f"healthy (median χ²={np.median(ch):.2f})")
ax[1].hist(np.log10(np.maximum(cf, 1.01)), bins=45, alpha=0.6, density=True,
           color="#d1495b", label=f"cross-chunk (median χ²={np.median(cf):.0f})")
ax[1].axvline(np.log10(7.81), color="k", ls="--", lw=1.4, label="χ² 95% (7.81)")
ax[1].set_xlabel("log10 χ²"); ax[1].set_ylabel("density")
ax[1].set_title("χ² separates into two populations")
ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)
fig.tight_layout()
fig.savefig("/home/aaa/schoolwork/gsrun/chi2.png", dpi=150)
print("\n[out] /home/aaa/schoolwork/gsrun/chi2.png")
