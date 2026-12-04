#!/usr/bin/env python3
"""论文主图候选：三序列 × 21 窗口的层叠分布。"""
import json, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = json.load(open(sys.argv[1]))
out = sys.argv[2] if len(sys.argv) > 2 else "final.png"
seqs = ["room1", "room2", "room3"]

fig = plt.figure(figsize=(13, 5))
gs = fig.add_gridspec(1, 2, width_ratios=[1.15, 1])

# --- 左：三组箱线 ---
ax = fig.add_subplot(gs[0])
data, labels = [], []
for s in seqs:
    rs = [r for r in rows if r["seq"] == s]
    data.append([r["global_med_abs"] for r in rs]); labels.append(f"{s}\nbatch")
    data.append([r.get("stream_same_med_abs", np.nan) for r in rs]); labels.append(f"{s}\nwithin")
    data.append([r.get("stream_cross_med_abs", np.nan) for r in rs]); labels.append(f"{s}\ncross")
bp = ax.boxplot([np.array(v)[np.isfinite(v)] for v in data], tick_labels=labels,
                patch_artist=True, widths=0.6, showfliers=True,
                medianprops=dict(color="black", lw=1.4))
cols = ["#3b7dd8", "#7fb069", "#d1495b"]
for i, patch in enumerate(bp["boxes"]):
    patch.set_facecolor(cols[i % 3]); patch.set_alpha(0.68)
ax.set_yscale("log")
ax.set_ylabel("median(|relative depth error|)")
ax.set_title("Cross-view depth disagreement, 21 windows / 3 sequences", fontsize=11)
ax.grid(axis="y", alpha=0.3)
for x, c in [(3.5, "#999")]:
    ax.axvline(x, color=c, ls=":", lw=1)

# --- 右：batch vs cross 散点（配对） ---
ax2 = fig.add_subplot(gs[1])
mk = {"room1": "o", "room2": "s", "room3": "^"}
for s in seqs:
    rs = [r for r in rows if r["seq"] == s]
    g = np.array([r["global_med_abs"] for r in rs])
    c = np.array([r.get("stream_cross_med_abs", np.nan) for r in rs])
    m = np.isfinite(g) & np.isfinite(c)
    ax2.scatter(g[m], c[m], marker=mk[s], s=55, alpha=0.8, label=s, edgecolors="none")
lim = [3e-3, 6]
ax2.plot(lim, lim, "k--", lw=1, label="equal")
ax2.fill_between(lim, lim, [lim[1]]*2, color="#d1495b", alpha=0.07)
ax2.set_xscale("log"); ax2.set_yscale("log")
ax2.set_xlim(*lim); ax2.set_ylim(*lim)
ax2.set_xlabel("batch  median(|r|)")
ax2.set_ylabel("stream cross-chunk  median(|r|)")
ax2.set_title("Every window lies above the diagonal", fontsize=11)
ax2.legend(fontsize=9, loc="lower right")
ax2.grid(alpha=0.3, which="both")

fig.tight_layout()
fig.savefig(out, dpi=155)
print("[out]", out)

for s in seqs:
    rs = [r for r in rows if r["seq"] == s]
    g = np.array([r["global_med_abs"] for r in rs])
    sm = np.array([r.get("stream_same_med_abs", np.nan) for r in rs])
    cr = np.array([r.get("stream_cross_med_abs", np.nan) for r in rs])
    print(f"{s}: batch {np.median(g):.4f} | within {np.nanmedian(sm):.4f} "
          f"| cross {np.nanmedian(cr):.4f} | cross/batch {np.nanmedian(cr)/np.median(g):.1f}x")

G = np.array([r["global_med_abs"] for r in rows])
SM = np.array([r.get("stream_same_med_abs", np.nan) for r in rows])
CR = np.array([r.get("stream_cross_med_abs", np.nan) for r in rows])
S = np.array([r["stream_med_abs"] for r in rows])
print(f"\nALL n={len(rows)}")
print(f"  batch  median={np.median(G):.4f}  IQR={np.percentile(G,25):.4f}-{np.percentile(G,75):.4f}")
print(f"  within median={np.nanmedian(SM):.4f}  IQR={np.nanpercentile(SM,25):.4f}-{np.nanpercentile(SM,75):.4f}")
print(f"  cross  median={np.nanmedian(CR):.4f}  IQR={np.nanpercentile(CR,25):.4f}-{np.nanpercentile(CR,75):.4f}")
print(f"  stream>batch: {int((S>G).sum())}/{len(rows)}")
print(f"  cross/batch 逐窗中位 = {np.nanmedian(CR/G):.1f}x")
