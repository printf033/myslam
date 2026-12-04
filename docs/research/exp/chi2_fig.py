#!/usr/bin/env python3
"""χ² 裁决验证图（直接读 chi2.json，样本完全一致）。"""
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = json.load(open("/home/aaa/schoolwork/gsrun/chi2.json"))
ch, cf = np.array(d["chi2_healthy"]), np.array(d["chi2_faulty"])
sh, sf = np.array(d["scalar_healthy"]), np.array(d["scalar_faulty"])
Sig = np.array(d["Sigma"])

def auc_mw(a_h, a_f):
    sh_ = np.sort(a_h); sf_ = np.sort(a_f)
    idx = np.searchsorted(sh_, sf_, side="left")
    eq = (np.searchsorted(sh_, sf_, side="right") - idx) * 0.5
    return float((idx.sum() + eq.sum()) / (len(sh_) * len(sf_)))

def roc(a_h, a_f, n=500):
    allv = np.concatenate([a_h, a_f])
    thrs = np.geomspace(1e-2, max(np.percentile(allv, 99.9), 1), n)
    tpr = np.array([(a_f > t).mean() for t in thrs])
    fpr = np.array([(a_h > t).mean() for t in thrs])
    fpr = np.concatenate([[0.], fpr, [1.]]); tpr = np.concatenate([[0.], tpr, [1.]])
    o = np.argsort(fpr)
    return fpr[o], tpr[o]

fig, ax = plt.subplots(1, 3, figsize=(15.5, 4.5))

# 1) ROC
f3, t3 = roc(ch, cf); f1, t1 = roc(sh, sf)
ax[0].plot(f3, t3, lw=2.2, color="#d1495b",
           label=f"3D covariance χ²   AUC={auc_mw(ch,cf):.4f}")
ax[0].plot(f1, t1, lw=2.2, ls="--", color="#3b7dd8",
           label=f"scalar isotropic   AUC={auc_mw(sh,sf):.4f}")
ax[0].plot([0, 1], [0, 1], "k:", lw=1)
ax[0].set_xlabel("false alarm rate"); ax[0].set_ylabel("detection rate")
ax[0].set_title("ROC: which geometry to trust")
ax[0].legend(fontsize=9, loc="lower right"); ax[0].grid(alpha=0.3)

# 2) χ² 分布
bins = np.linspace(-1, 4.5, 60)
ax[1].hist(np.log10(np.maximum(ch, 0.1)), bins=bins, alpha=0.62, density=True,
           color="#3b7dd8", label=f"healthy  (n={len(ch)}, med={np.median(ch):.2f})")
ax[1].hist(np.log10(np.maximum(cf, 0.1)), bins=bins, alpha=0.62, density=True,
           color="#d1495b", label=f"cross-chunk  (n={len(cf)}, med={np.median(cf):.0f})")
ax[1].axvline(np.log10(7.815), color="k", ls="--", lw=1.5, label="χ²₃ 95% = 7.81")
ax[1].axvline(np.log10(2.366), color="k", ls=":", lw=1.2, label="χ²₃ median = 2.37")
ax[1].set_xlabel("log₁₀ χ²"); ax[1].set_ylabel("density")
ax[1].set_title("Two populations, one threshold")
ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)

# 3) 协方差各向异性 → 为什么 3D 更好
ev = np.linalg.eigvalsh(Sig)
std_deg = np.degrees(np.sqrt(ev))
ax[2].bar(range(3), std_deg, color=["#7fb069", "#f0a202", "#d1495b"], width=0.6)
ax[2].set_xticks(range(3))
ax[2].set_xticklabels([f"axis {i+1}\n({v:.1f}°)" for i, v in enumerate(std_deg)])
ax[2].set_ylabel("residual std [deg]")
ax[2].set_title(f"Residual is strongly anisotropic\n(max/min = {ev.max()/max(ev.min(),1e-12):.0f}×)")
ax[2].grid(axis="y", alpha=0.3)

fig.tight_layout()
fig.savefig("/home/aaa/schoolwork/gsrun/chi2.png", dpi=150)
print("[out] chi2.png")
print(f"Σ 特征值 std (deg): {std_deg.round(2)}   各向异性 {ev.max()/max(ev.min(),1e-12):.0f}x")
for f in (0.02, 0.05, 0.10):
    d3 = (cf > np.quantile(ch, 1-f)).mean(); d1 = (sf > np.quantile(sh, 1-f)).mean()
    print(f"  FPR {f*100:.0f}%: 3D {d3*100:.1f}%  scalar {d1*100:.1f}%  (+{(d3-d1)*100:.1f}pp)")
