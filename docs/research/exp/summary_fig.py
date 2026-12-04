#!/usr/bin/env python3
"""汇总图：跨窗口的层叠分布（论文主图候选）。"""
import json, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = json.load(open(sys.argv[1]))
rows = [r for r in d if r.get("global_med_abs") is not None
        and np.isfinite(r.get("global_med_abs", np.nan))
        and np.isfinite(r.get("stream_med_abs", np.nan))]

w = [r["window"] for r in rows]
g = np.array([r["global_med_abs"] for r in rows])
s = np.array([r["stream_med_abs"] for r in rows])
same = np.array([r.get("stream_same_med_abs", np.nan) for r in rows])
cross = np.array([r.get("stream_cross_med_abs", np.nan) for r in rows])

fig, ax = plt.subplots(1, 2, figsize=(12.5, 4.8))

x = np.arange(len(rows))
ax[0].bar(x - 0.26, g, 0.26, label="batch (global opt.)", color="#3b7dd8")
ax[0].bar(x, same, 0.26, label="stream / within-chunk", color="#7fb069")
ax[0].bar(x + 0.26, cross, 0.26, label="stream / cross-chunk", color="#d1495b")
ax[0].set_yscale("log")
ax[0].set_xticks(x); ax[0].set_xticklabels([f"w{i}\n@{r['start']}" for i, r in zip(w, rows)], fontsize=8)
ax[0].set_ylabel("median(|relative depth error|)")
ax[0].set_title("Layer thickness by time window (log scale)")
ax[0].legend(fontsize=8); ax[0].grid(axis="y", alpha=0.3)

data = [g, same, cross]
labels = ["batch", "within-chunk", "cross-chunk"]
bp = ax[1].boxplot([v[np.isfinite(v)] for v in data], labels=labels, patch_artist=True,
                   widths=0.55, showfliers=True)
for patch, c in zip(bp["boxes"], ["#3b7dd8", "#7fb069", "#d1495b"]):
    patch.set_facecolor(c); patch.set_alpha(0.65)
ax[1].set_yscale("log")
ax[1].set_ylabel("median(|relative depth error|)")
ax[1].set_title(f"Distribution over {len(rows)} windows")
ax[1].grid(axis="y", alpha=0.3)

for i, v in enumerate(cross):
    if np.isfinite(v) and np.isfinite(g[i]) and g[i] > 0:
        ax[0].annotate(f"{v/g[i]:.0f}x", (x[i] + 0.26, v), ha="center",
                       va="bottom", fontsize=7, color="#d1495b")

fig.tight_layout()
out = sys.argv[2] if len(sys.argv) > 2 else "summary.png"
fig.savefig(out, dpi=150)
print("[out]", out)
print(f"batch      : {np.nanmedian(g):.4f} (median over windows)")
print(f"within-chunk: {np.nanmedian(same):.4f}")
print(f"cross-chunk : {np.nanmedian(cross):.4f}")
