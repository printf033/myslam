#!/usr/bin/env python3
"""惯性裁决验证图：δ 的分级响应 + 剔除曲线。"""
import json, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = json.load(open(sys.argv[1]))
out = sys.argv[2] if len(sys.argv) > 2 else "imu.png"

def arr(rs, k): return np.array([r[k] for r in rs])

groups = [
    ("batch (global)", [r for r in rows if r["mode"] == "global"], "#3b7dd8"),
    ("stream / within-chunk", [r for r in rows if r["kind"] == "same"], "#7fb069"),
    ("stream / cross-chunk", [r for r in rows if r["kind"] == "cross"], "#d1495b"),
]

fig, ax = plt.subplots(1, 3, figsize=(15.5, 4.6))

# --- 1: δ vs 层叠 散点 ---
for name, rs, c in groups:
    if not rs:
        continue
    ax[0].scatter(arr(rs, "drot"), np.maximum(arr(rs, "stack"), 1e-4),
                  s=13, alpha=0.45, color=c, label=f"{name} (n={len(rs)})",
                  edgecolors="none")
ax[0].set_xscale("symlog", linthresh=1)
ax[0].set_yscale("log")
ax[0].set_xlabel("inertial inconsistency  δ [deg]")
ax[0].set_ylabel("layer thickness  median(|r|)")
ax[0].set_title("Inertial consistency predicts stacking")
ax[0].legend(fontsize=8, loc="upper left")
ax[0].grid(alpha=0.3, which="both")

# --- 2: 分级响应（各组的 δ 分布） ---
data = [arr(rs, "drot") + 1e-2 for _, rs, _ in groups if rs]
labs = [n for n, rs, _ in groups if rs]
bp = ax[1].boxplot(data, tick_labels=labs, patch_artist=True, widths=0.55,
                   showfliers=False, medianprops=dict(color="k", lw=1.5))
for p, (_, _, c) in zip(bp["boxes"], [g for g in groups if g[1]]):
    p.set_facecolor(c); p.set_alpha(0.7)
ax[1].set_yscale("log")
ax[1].set_ylabel("δ [deg] + 0.01")
ax[1].set_title("δ stays silent when geometry is sound")
ax[1].tick_params(axis="x", labelsize=8)
ax[1].grid(axis="y", alpha=0.3, which="both")

# --- 3: 剔除曲线（干净版：只在 cross 内部） ---
cross = [r for r in rows if r["kind"] == "cross"]
if len(cross) > 20:
    D = arr(cross, "drot"); S = arr(cross, "stack")
    pcts = np.linspace(0.05, 0.8, 16)
    keep_med, rand_med = [], []
    rng = np.random.default_rng(0)
    for p in pcts:
        thr = np.quantile(D, p)
        k = D <= thr
        if k.sum() < 8:
            break
        keep_med.append(np.median(S[k]))
        rr = [np.median(S[rng.choice(len(S), k.sum(), replace=False)]) for _ in range(80)]
        rand_med.append(np.median(rr))
    ax[2].plot(pcts[:len(keep_med)] * 100, keep_med, "o-", color="#d1495b",
               label="reject by δ")
    ax[2].plot(pcts[:len(rand_med)] * 100, rand_med, "s--", color="#888",
               label="reject at random")
    ax[2].axhline(np.median(S), color="k", ls=":", lw=1, label="no rejection")
    ax[2].set_xlabel("fraction of cross-chunk pairs rejected [%]")
    ax[2].set_ylabel("median(|r|) of survivors")
    ax[2].set_title("Within cross-chunk only (no confound)")
    ax[2].legend(fontsize=8)
    ax[2].grid(alpha=0.3)

fig.tight_layout()
fig.savefig(out, dpi=150)
print("[out]", out)

for name, rs, _ in groups:
    if not rs:
        continue
    S, D = arr(rs, "stack"), arr(rs, "drot")
    A, V = arr(rs, "ang_imu"), arr(rs, "ang_vis")
    rk = np.corrcoef(np.argsort(np.argsort(D)), np.argsort(np.argsort(S)))[0, 1]
    print(f"{name:24s} n={len(rs):3d}  δ中位={np.median(D):7.2f}°  "
          f"层叠中位={np.median(S):.4f}  视觉/IMU={np.median(V)/max(np.median(A),1e-9):.2f}x  "
          f"Spearman(δ,层叠)={rk:+.3f}")
