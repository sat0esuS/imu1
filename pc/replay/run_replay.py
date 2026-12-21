# -*- coding: utf-8 -*-
"""CoreS3 の走行記録を PC で MCL に流し直して、実機の推定と比べる図を作る。

replay（replay.cpp をビルドしたもの）を呼び、結果を 1 枚の図にする。
ロボットの動きは記録どおりのまま（経路追従はしない）で、推定だけを比べる。

    python run_replay.py <記録のフォルダ> <s3_YYYYMMDD_HHMMSS> [key=value ...]
        --map   ../../firmware_s3logger/sdcard/map.bin   使う地図（map.bin の形式）
        --npz   ../map_corridor_v2.npz                    図の背景にする地図
        --seeds 3                                         乱数の種を何通り試すか

例: 今の設定（odom_floor 0.03, r_max 3.5）と、前の設定を比べる
    python run_replay.py D:/runs s3_20261221_183709 odom_floor=0.03 r_max=3.5
    python run_replay.py D:/runs s3_20261221_183709 odom_floor=0.12 r_max=0 --map ../../firmware_s3logger/sdcard/map_v1.bin

key は nav.cfg と同じ名前（odom_floor, r_max, particles, z_min, z_max）。
図の紫の点線は「推測航法」＝ドップラー速度とジャイロだけで足し合わせた軌跡（地図を使わない）。
"""
import argparse
import glob
import os
import subprocess
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "replay.exe" if os.name == "nt" else "replay")


def find(folder, stem, suffix):
    hits = glob.glob(os.path.join(folder, "*" + stem + suffix))
    if not hits:
        sys.exit(f"見つかりません: {stem}{suffix}")
    return hits[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("stem")
    ap.add_argument("kv", nargs="*")
    ap.add_argument("--map", default=os.path.join(HERE, "../../firmware_s3logger/sdcard/map.bin"))
    ap.add_argument("--npz", default=os.path.join(HERE, "../map_corridor_v2.npz"))
    ap.add_argument("--route", default=os.path.join(HERE, "../route_corridor.csv"))
    ap.add_argument("--seeds", type=int, default=3)
    a = ap.parse_args()
    if not os.path.exists(EXE):
        sys.exit("replay がありません。README.md のとおりに replay.cpp をビルドしてください")

    f = {s: find(a.folder, a.stem, s) for s in (".dat", "_frames.csv", "_imu.csv", "_nav.csv")}
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    outs = []
    for seed in range(1, a.seeds + 1):
        out = os.path.join(HERE, "out", f"{a.stem}_seed{seed}.csv")
        subprocess.run([EXE, f[".dat"], f["_frames.csv"], f["_imu.csv"], f["_nav.csv"], a.map, out,
                        f"seed={seed}", *a.kv], check=True)
        outs.append(pd.read_csv(out))

    # ---- 図
    plt.rcParams["font.family"] = ["Yu Gothic", "Meiryo", "Noto Sans CJK JP", "sans-serif"]
    plt.rcParams["axes.unicode_minus"] = False
    m = np.load(a.npz)
    occ, free, org, res = m["occ"], m["free"], m["origin"], float(m["resolution"])
    H, W = occ.shape
    img = np.full(occ.shape, 0.88); img[free > 0] = 1.0; img[occ > 0] = 0.2
    rt = np.loadtxt(a.route, delimiter=",", skiprows=1)
    fig, ax = plt.subplots(figsize=(6.5, 8.5), dpi=130)
    ax.imshow(img, origin="lower", extent=[org[0], org[0] + W * res, org[1], org[1] + H * res],
              cmap="gray", vmin=0, vmax=1, interpolation="nearest")
    ax.plot(rt[:, 0], rt[:, 1], "--", color="#6B7280", lw=1.3)
    o = outs[0]
    th, d = o.gyaw.values, o.dist.values
    ax.plot(np.cumsum(d * np.cos(th)), np.cumsum(d * np.sin(th)), ":", color="#7C3AED", lw=2,
            label="推測航法（ドップラー＋ジャイロだけ）")
    nav = pd.read_csv(f["_nav.csv"])
    r = nav[(nav.state >= 3) & (nav.state <= 4)]
    ax.plot(r.x, r.y, "-", color="#DC2626", lw=2, label="実機の推定")
    for k, o in enumerate(outs):
        ax.plot(o.x, o.y, "-", color="#059669", lw=1.4, alpha=0.8, label="PC 再生" if k == 0 else None)
    ax.set_xlim(-8, 2.5); ax.set_ylim(-1.5, 13.3); ax.set_aspect("equal")
    ax.set_title(f"{a.stem}\n{' '.join(a.kv) or '（既定値）'}  地図: {os.path.basename(a.map)}", fontsize=10)
    ax.legend(loc="lower left", fontsize=8)
    png = os.path.join(HERE, "out", f"{a.stem}.png")
    fig.tight_layout(); fig.savefig(png)
    print("図:", png)


if __name__ == "__main__":
    main()
