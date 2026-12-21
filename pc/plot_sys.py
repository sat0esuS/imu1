"""CoreS3 の状態ログ（<記録>_sys.csv）をグラフと要約にする。

使い方:
    python plot_sys.py s3_20261219_150000_sys.csv
    → 同じ場所に s3_..._sys.png を作り、要約を画面に出す

見るところ:
    - cpu0 / cpu1 : コアごとの CPU 使用率。MCL はコア 1 で動く。100% に張り付いていたら処理が足りない
    - mcl_ms      : MCL 1 回の計算時間。0.2 秒ごとに更新するので 200 ms より十分小さい必要がある
    - lat_ms      : 推定が出た時点で、使ったレーダーのデータが何 ms 前のものか（遅れ）
    - mcl_steps   : 1 秒あたりの MCL の更新回数。本来 5 回。下回ったら処理が追いついていない
    - navq_max / nav_drop : 処理待ちのフレームがたまっていないか、捨てていないか
"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def main(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    if d.size < 2:
        print("行が少なすぎます"); return
    t = d["t_host"]
    run = d["nav_state"] == 4
    act = d["mcl_steps"] > 0

    fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
    # 走行中（RUN）の区間に色をつける
    for a in ax:
        a.fill_between(t, 0, 1, where=run, transform=a.get_xaxis_transform(), color="#0F766E", alpha=0.08, lw=0)
        a.grid(alpha=0.3)

    if np.all(d["cpu0"] < 0):
        ax[0].text(0.5, 0.5, "CPU 使用率なし（sdkconfig を消してビルドし直す）", transform=ax[0].transAxes, ha="center")
    else:
        ax[0].plot(t, d["cpu0"], label="core0 (USB, IMU, S-BUS, UI)")
        ax[0].plot(t, d["cpu1"], label="core1 (MCL, SD)")
        ax[0].set_ylim(0, 105); ax[0].legend(loc="upper left", fontsize=8)
    ax[0].set_ylabel("CPU [%]")

    names = ["t_nav", "t_writer", "t_app", "t_sbus", "t_usb", "t_other"]
    if not np.all(d["t_nav"] < 0):
        ax[1].stackplot(t, *[np.clip(d[n], 0, None) for n in names], labels=[n[2:] for n in names], alpha=0.85)
        ax[1].legend(loc="upper left", fontsize=8, ncol=6)
    ax[1].set_ylabel("task [% of 1 core]")

    ax[2].plot(t, d["mcl_ms_mean"], label="MCL mean")
    ax[2].plot(t, d["mcl_ms_max"], label="MCL max")
    ax[2].plot(t, d["lat_ms_max"], label="latency max")
    ax[2].axhline(200, color="r", ls="--", lw=1, label="200 ms (update period)")
    ax[2].set_ylabel("[ms]"); ax[2].legend(loc="upper left", fontsize=8)

    ax[3].plot(t, d["mcl_steps"], label="MCL steps/s (5)")
    ax[3].plot(t, d["radar_fps"], label="radar fps (15)")
    ax[3].plot(t, d["navq_max"], label="nav queue max (6)")
    ax[3].set_ylabel("count"); ax[3].legend(loc="upper left", fontsize=8)

    ax[4].plot(t, d["heap_int_kb"], label="internal RAM free [kB]")
    ax[4].plot(t, d["temp_c"], label="chip temp [C]")
    ax[4].set_ylabel("kB / C"); ax[4].legend(loc="upper left", fontsize=8)
    ax[4].set_xlabel("time [s]")

    out = path.rsplit(".", 1)[0] + ".png"
    fig.tight_layout(); fig.savefig(out, dpi=110)
    print("図:", out)

    # ---- 要約（MCL が動いていた区間）
    def s(col, m=act):
        x = d[col][m]
        return (np.median(x), np.max(x)) if x.size else (np.nan, np.nan)
    print(f"記録 {t[-1]:.0f} 秒、MCL が動いていた {act.sum()} 秒、うち走行（RUN）{run.sum()} 秒")
    if act.any():
        print("MCL 1 回の計算時間  中央値 %.0f ms / 最大 %.0f ms" % (np.median(d["mcl_ms_mean"][act]), d["mcl_ms_max"][act].max()))
        print("推定の遅れ          中央値 %.0f ms / 最大 %.0f ms" % (np.median(d["lat_ms_mean"][act]), d["lat_ms_max"][act].max()))
        print("MCL の更新回数      中央値 %.1f 回/秒（本来 5）、最小 %d" % (np.median(d["mcl_steps"][act]), d["mcl_steps"][act].min()))
        print("制御の間隔の最大    %.0f ms（本来 100）" % d["ctrl_dt_max_ms"][act].max())
        if not np.all(d["cpu1"] < 0):
            print("CPU core0 中央値 %.0f%% / 最大 %.0f%%、core1 中央値 %.0f%% / 最大 %.0f%%" % (*s("cpu0"), *s("cpu1")))
        print("処理待ちフレーム最大 %d、捨てたフレーム %d" % (d["navq_max"][act].max(), d["nav_drop"][-1] - d["nav_drop"][act][0]))
        ok = d["mcl_ms_max"][act].max() < 150 and d["mcl_steps"][act].min() >= 4 and d["navq_max"][act].max() < 6
        print("判定:", "処理は間に合っている" if ok else "処理が足りない可能性あり（nav.cfg の particles を減らす）")
    print("SD の書き込みで止まった最大 %.0f ms、内部 RAM の空き最小 %.0f kB、温度 最大 %.0f C" %
          (d["sd_sync_max_ms"].max(), d["heap_int_min_kb"].min(), d["temp_c"].max()))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__); sys.exit(1)
    main(sys.argv[1])
