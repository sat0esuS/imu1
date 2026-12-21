// nav_task -- CoreS3 上でレーダー MCL を回し、その推定で S1 を経路に沿って走らせる
//
// microSD の一番上に置くファイル（pc/export_nav.py が作る）
//   map.bin    尤度場
//   route.csv  経路の頂点 (x,y)。先頭が出発点
//   nav.cfg    設定（出発点の姿勢、速度、ゲイン、安全の閾値）
//
// 流れ（GO ボタン）
//   CALIB  : 静止したままジャイロのバイアスを測る（calib_s 秒）
//   SETTLE : 出発点のまわりにパーティクルを撒き、止まったまま MCL を回して収束させる（settle_s 秒）
//   RUN    : MCL の推定で経路追従。終点に着いたら DONE
//   止まった後（DONE / STOP / 異常停止）も MCL は回り続ける（推定の記録用）
#pragma once
#include <stdint.h>
#include <stddef.h>

enum NavState : int { NAV_OFF = 0, NAV_IDLE, NAV_CALIB, NAV_SETTLE, NAV_RUN, NAV_HOLD };

struct NavStatus {
  int state;
  char msg[32];          // 状態の説明（異常停止の理由など）
  float x, y, yaw_deg;   // MCL の推定
  float spread, ess;
  float s, len;          // 経路上の進み具合 / 全長 [m]
  float alpha_deg;       // 目標点の方向と今の向きの差
  float v_dop;           // ドップラー速度 [m/s]
  float yaw_imu_deg;     // ジャイロを積分した向き（起動から。符号の確認用）
  float ms_step;         // 1 回の MCL 更新にかかった時間 [ms]
  float t_run;           // RUN の経過時間 [s]
  uint32_t drop_frames;
};

// 記録用（1 回の MCL 更新ごとに 1 行）
struct NavLog {
  int64_t t_us;
  int32_t state;
  float x, y, yaw, spread, ess;
  float v_dop; int32_t v_ok;
  float dyaw, dist;
  int32_t npts;
  float s, alpha_deg, cross;
  float cmd_vx, cmd_wz;
  float ms;
};

// microSD から nav.cfg / map.bin / route.csv を読む。失敗したら msg に理由
bool nav_setup(const char* mount, char* msg, size_t msg_len);
void nav_start_task();

// 他のタスクから呼ぶ
void nav_on_radar_bytes(const uint8_t* d, size_t n, int64_t t_us);   // 書き込みタスクから
void nav_on_gyro(int64_t t_us, float gz_dps);                         // IMU のタスクから
void nav_note(const char* m);                                         // 画面 2 行目に一言出す
// nav.cfg の値（読めなかったときは初期値）
int nav_cfg_log_mode();      // 2 = 走行中に書く / 1 = PSRAM にためて後で書く / 0 = 記録しない
int nav_cfg_writer_core();   // 書き込み・画面のタスクのコア
int nav_cfg_cmd_hold_ms();   // 指令の有効時間（0 = 無効）
float nav_cfg_odom_floor();  // 動作モデルの前進ばらつきの下限 [m]
float nav_cfg_r_max();       // MCL に使う点の最大距離 [m]（0 = 制限なし）
int nav_cfg_particles();     // パーティクルの数
bool nav_go();          // GO ボタン。始められなければ false
void nav_stop();        // STOP ボタン
bool nav_driving();     // S1 を動かしている最中か（TEST と取り合わないため）
void nav_status(NavStatus* s);
bool nav_pop_log(NavLog* out);

// 処理性能（前回取り出してからの集計。1 秒ごとに書き込みタスクが取り出す）
struct NavPerf {
  uint32_t steps;          // MCL の更新回数（本来 5 回/秒）
  float ms_sum, ms_max;    // MCL 1 回の計算時間 [ms]
  float lat_sum, lat_max;  // 推定が出た時点で、使った一番新しいレーダーのデータが何 ms 前のものか
  float ctrl_dt_max;       // 10 Hz の制御の間隔の最大 [ms]（本来 100）
  uint32_t q_max;          // 処理待ちのフレーム数の最大（キューは 6）
  uint32_t drop;           // キューが一杯で捨てたフレーム数（起動からの累計）
  uint32_t stack_min;      // nav タスクのスタックの残りの最小 [byte]
};
void nav_perf_take(NavPerf* out);
