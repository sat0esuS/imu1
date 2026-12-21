# -*- coding: utf-8 -*-
"""CoreS3 の自律走行（firmware_s3logger の NAV）用に、地図と経路を microSD 用の形式で書き出す。

    python export_nav.py --map map_corridor.npz --route route_corridor.csv \
        --out ../firmware_s3logger/sdcard

出力（microSD の一番上にそのままコピーする）
    map.bin    尤度場（各セルから最も近い壁までの距離 [cm]、1.5 m で頭打ち）
    route.csv  走る経路の頂点 (x,y)。先頭が出発点
    nav.cfg    走行の設定（無ければ雛形を作る。あれば上書きしない）

尤度場は mcl.py の LikelihoodField と同じ計算（距離変換 → max_dist で頭打ち）。
CoreS3 側では 1 cm 単位に丸めた値を使う。
"""
import argparse
import os
import shutil
import struct

import numpy as np
from scipy.ndimage import distance_transform_edt

ap = argparse.ArgumentParser()
ap.add_argument("--map", default="map_corridor.npz")
ap.add_argument("--route", default="route_corridor.csv")
ap.add_argument("--max-dist", type=float, default=1.5)
ap.add_argument("--out", default="../firmware_s3logger/sdcard")
a = ap.parse_args()

d = np.load(a.map)
occ = d["occ"]
res = float(d["resolution"])
ox, oy = (float(v) for v in d["origin"])
H, W = occ.shape
dist = np.minimum(distance_transform_edt(~occ) * res, a.max_dist)
cm = np.clip(np.rint(dist * 100), 0, 255).astype(np.uint8)

os.makedirs(a.out, exist_ok=True)
with open(os.path.join(a.out, "map.bin"), "wb") as f:
    f.write(b"NAVMAP1\0")
    f.write(struct.pack("<II4f", W, H, ox, oy, res, a.max_dist))
    f.write(cm.tobytes(order="C"))          # 行 = y、列 = x
print(f"map.bin   : {W} x {H} セル, {res*100:.0f} cm, 原点 ({ox:+.2f}, {oy:+.2f}), "
      f"{os.path.getsize(os.path.join(a.out, 'map.bin'))/1024:.0f} kB")

route = np.loadtxt(a.route, delimiter=",", skiprows=1, ndmin=2)
shutil.copy(a.route, os.path.join(a.out, "route.csv"))
L = np.sum(np.hypot(*np.diff(route, axis=0).T))
print(f"route.csv : {len(route)} 点, 全長 {L:.2f} m, 出発点 ({route[0,0]:+.2f}, {route[0,1]:+.2f})")

cfg = os.path.join(a.out, "nav.cfg")
if not os.path.exists(cfg):
    th0 = np.degrees(np.arctan2(route[1, 1] - route[0, 1], route[1, 0] - route[0, 0]))
    with open(cfg, "w", encoding="utf-8") as f:
        f.write(f"""# CoreS3 自律走行の設定（key = value、# 以降はコメント）
# 出発点の姿勢 [m, m, deg]。向きは地図の +x が 0、左回りが正
init_x = {route[0,0]:.3f}
init_y = {route[0,1]:.3f}
init_deg = {th0:.1f}

# --- 走り方（スティック量 [%]。S1 は速度を返さないので、実測で調整する）
vx_pct = 15          # 直進のスティック量。ドップラーの折り返し (0.49 m/s) を超えないこと
kp_pct_per_deg = 0.6 # 向きのずれ 1 度あたりの旋回スティック量
wz_max_pct = 25      # 旋回スティック量の上限
lookahead = 0.8      # 目標点を経路上でどれだけ先に取るか [m]
turn_in_place_deg = 45
goal_tol = 0.30      # 終点からこの距離で到着 [m]
wz_sign = -1         # 左回りの指令 → 旋回スティックの符号。逆に回ったら +1 に

# --- センサ
gyro_sign = 1        # 画面を上（天井）に向けて取り付けたら +1
z_min = -0.5         # 使う点の高さ [m]（センサ基準）。床の反射を拾うなら床より上に上げる
z_max = 0.5
v_max = 0.61         # cfg のドップラー最大速度 [m/s]

# --- MCL
particles = 4000
calib_s = 3          # GO を押してから静止してジャイロのバイアスを測る時間 [s]
settle_s = 2         # その後、走り出す前に MCL を収束させる時間 [s]

# --- 安全
spread_abort = 0.8   # パーティクルの広がりがこれを 2 秒超えたら停止 [m]
stop_dist = 0.30     # 正面 ±20 度・この距離以内に点があれば前進しない [m]。0 で無効
max_run_s = 180      # これより長く走ったら停止 [s]
""")
    print(f"nav.cfg   : 雛形を作りました（出発点 {route[0,0]:+.2f}, {route[0,1]:+.2f}, {th0:.0f}°）")
else:
    print("nav.cfg   : 既にあるので上書きしません")
