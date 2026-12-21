# -*- coding: utf-8 -*-
"""CoreS3 の自律走行の記録（*_nav.csv）を地図の上に描く。

    python plot_nav.py s3_20261214_*_nav.csv --map map_corridor.npz --route route_corridor.csv

左: MCL の推定軌跡（色 = 時刻）と経路。右: 指令・ドップラー速度・広がりの時系列。
"""
import argparse
import glob

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ap = argparse.ArgumentParser()
ap.add_argument("nav")
ap.add_argument("--map", default="map_corridor.npz")
ap.add_argument("--route", default="route_corridor.csv")
ap.add_argument("--out", default=None)
a = ap.parse_args()

path = sorted(glob.glob(a.nav))[-1]
d = pd.read_csv(path)
m = np.load(a.map)
R = np.loadtxt(a.route, delimiter=",", skiprows=1, ndmin=2)
occ, res, (ox, oy) = m["occ"], float(m["resolution"]), m["origin"]
ext = [ox, ox + occ.shape[1] * res, oy, oy + occ.shape[0] * res]
run = d[d.state == 4]   # NAV_RUN

fig, ax = plt.subplots(1, 2, figsize=(14, 7), gridspec_kw=dict(width_ratios=[1, 1.3]))
ax[0].imshow(np.where(occ, 1.0, np.nan), origin="lower", extent=ext, cmap="gray", vmin=0, vmax=2)
ax[0].plot(R[:, 0], R[:, 1], "-o", color="#2F7A5E", lw=3, alpha=0.6, label="route")
sc = ax[0].scatter(d.x, d.y, c=d.t_host, s=6, cmap="viridis", label="MCL")
ax[0].set_aspect("equal")
pad = 1.5
ax[0].set_xlim(min(R[:, 0].min(), d.x.min()) - pad, max(R[:, 0].max(), d.x.max()) + pad)
ax[0].set_ylim(min(R[:, 1].min(), d.y.min()) - pad, max(R[:, 1].max(), d.y.max()) + pad)
ax[0].legend(loc="upper right")
plt.colorbar(sc, ax=ax[0], shrink=0.7, label="t [s]")

t = d.t_host
ax[1].plot(t, d.cmd_vx, label="cmd vx [%]")
ax[1].plot(t, d.cmd_wz, label="cmd wz [%]")
ax[1].plot(t, d.v_dop.where(d.v_ok == 1) * 100, ".", ms=3, label="doppler v [cm/s]")
ax[1].plot(t, d.spread_m * 100, label="spread [cm]")
ax[1].plot(t, d.cross_m * 100, label="cross-track [cm]")
ax[1].plot(t, d.state * 10, "k:", lw=0.8, label="state x10")
ax[1].grid(alpha=0.3)
ax[1].legend(fontsize=8, ncol=2)
ax[1].set_xlabel("t [s]")
if len(run):
    v = run.v_dop[(run.v_ok == 1) & (run.cmd_vx > 1)]
    vx = run.cmd_vx[(run.v_ok == 1) & (run.cmd_vx > 1)]
    if len(v) > 10:
        k = float(np.median(v / vx))
        print(f"速度の目安: 前進スティック 1% あたり {k*100:.2f} cm/s（ドップラーの中央値, {len(v)} 点）")
    print(f"RUN {run.t_host.iloc[0]:.1f}〜{run.t_host.iloc[-1]:.1f} s, "
          f"横ずれ 平均 {run.cross_m.abs().mean()*100:.0f} cm / 最大 {run.cross_m.abs().max()*100:.0f} cm, "
          f"MCL 1 回 {d.ms.median():.0f} ms")
end = d.iloc[-1]
print(f"最後の推定 ({end.x:+.2f}, {end.y:+.2f}), 終点 ({R[-1,0]:+.2f}, {R[-1,1]:+.2f}) まで "
      f"{np.hypot(end.x - R[-1,0], end.y - R[-1,1]):.2f} m")
out = a.out or path.replace("_nav.csv", "_nav.png")
fig.tight_layout()
fig.savefig(out, dpi=110)
print("saved:", out)
