#!/usr/bin/env python3
"""3-DoF 旋转 / 6-DoF 旋转+平移 / 仅平移 的判别力对比。"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = json.load(open("/home/aaa/schoolwork/gsrun/chi2_6dof.json"))

def auc_mw(a_h, a_f):
    sh_ = np.sort(a_h); sf_ = np.sort(a_f)
    idx = np.searchsorted(sh_, sf_, side="left")
    eq = (np.searchsorted(sh_, sf_, side="right") - idx) * 0.5
    return float((idx.sum() + eq.sum()) / (len(sh_) * len(sf_)))

def roc(a_h, a_f, n=400):
    allv = np.concatenate([a_h, a_f])
    thrs = np.geomspace(max(1e-3, np.percentile(allv, 0.3)),
                        max(np.percentile(allv, 99.9), 1), n)
    tpr = np.array([(a_f > t).mean() for t in thrs])
    fpr = np.array([(a_h > t).mean() for t in thrs])
    fpr = np.concatenate([[0.], fpr, [1.]]); tpr = np.concatenate([[0.], tpr, [1.]])
    o = np.argsort(fpr)
    return fpr[o], tpr[o]

sets = [
    ("3-DoF  rotation only", d["chi2_r_healthy"], d["chi2_r_faulty"], "#d1495b", "-"),
    ("6-DoF  rotation + translation", d["chi2_6_healthy"], d["chi2_6_faulty"], "#3b7dd8", "-"),
    ("3-DoF  translation only", d["chi2_t_healthy"], d["chi2_t_faulty"], "#7fb069", "--"),
]

fig, ax = plt.subplots(1, 2, figsize=(11.5, 4.6))
for name, h, f, c, ls in sets:
    fpr, tpr = roc(np.array(h), np.array(f))
    ax[0].plot(fpr, tpr, ls, lw=2.2, color=c,
               label=f"{name}  AUC={auc_mw(np.array(h),np.array(f)):.3f}")
ax[0].plot([0, 1], [0, 1], "k:", lw=1)
ax[0].set_xlabel("false alarm rate"); ax[0].set_ylabel("detection rate")
ax[0].set_title("Rotation carries the signal; translation adds little")
ax[0].legend(fontsize=9, loc="lower right"); ax[0].grid(alpha=0.3)

# 健康样本的 χ² 分布（看标定质量）
bins = np.linspace(-1.5, 3.5, 55)
for name, h, f, c, ls in sets:
    ax[1].hist(np.log10(np.maximum(np.array(h), 0.03)), bins=bins, alpha=0.55,
               density=True, color=c, label=f"{name.split()[0]} (mean={np.mean(h):.2f})")
ax[1].set_xlabel("log₁₀ χ²  (healthy samples only)")
ax[1].set_ylabel("density")
ax[1].set_title("Calibration on healthy data (theory: mean = DoF)")
ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)

fig.tight_layout()
fig.savefig("/home/aaa/schoolwork/gsrun/dof.png", dpi=150)
print("[out] dof.png")
for name, h, f, c, ls in sets:
    h, f = np.array(h), np.array(f)
    d5 = (f > np.quantile(h, 0.95)).mean()
    print(f"{name:32s} AUC={auc_mw(h,f):.4f}  健康均值={h.mean():5.2f}  FPR5%检出={d5*100:5.1f}%")
