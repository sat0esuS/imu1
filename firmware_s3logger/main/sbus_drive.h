// sbus_drive -- RoboMaster S1 を S-BUS で動かす
//
// S1 の車体（モーションコントローラー）の S-BUS ポートに、CoreS3 から
// ラジコン受信機と同じ信号（Futaba 方式 S-BUS）を出す。DJI 公式の機能なので改造は不要。
//
//   配線: CoreS3 Port C の TX（G17） → S-BUS「信号」、GND → S-BUS「GND」
//         S-BUS の「5V」は CoreS3 につながない
//
// 指令はスティック量 [%]（-100〜+100）。m/s ではない（S1 は速度を返さない）。
// スティック量と実際の速度の対応は実測して決める。
//
// 安全のため、指令には有効時間（hold_ms）があり、過ぎると自動で中立に戻る。
// 将来 MCL から制御するときは、推定のたびに drive_set() を呼び直す形にする。
#pragma once
#include <stdint.h>

enum DriveSrc : int32_t {
  DRV_NEUTRAL = 0,   // 中立（起動時・期限切れ）
  DRV_TEST    = 1,   // 画面の TEST ボタンの試験走行
  DRV_STOP    = 2,   // 画面の STOP ボタン
  DRV_EXT     = 3,   // 外部（将来の MCL 制御など）
};

struct DriveCmd {
  float vx;      // 前後 [%]  + = 前
  float vy;      // 左右 [%]  + = 右
  float wz;      // 旋回 [%]  + = 右回り（実機で向きを確認すること）
  int32_t src;
};

// 指令が変わったときに呼ばれる（記録用）。どのタスクから呼ばれても安全な処理にすること
typedef void (*drive_log_cb_t)(int64_t t_us, const DriveCmd& c);

// tx_pin: S-BUS を出すピン。invert: 信号反転（標準の S-BUS は true）
void sbus_start(int tx_pin, bool invert, drive_log_cb_t log_cb);

// 指令を出す。hold_ms 経過後は自動で中立に戻る
void drive_set(float vx, float vy, float wz, uint32_t hold_ms, int32_t src);
void drive_stop(int32_t src);

// ch6（モード）。+100 = ジンバル＋車体（ジンバルが水平を保ち車体とそろう、既定）、-100 = フリー
void  sbus_set_mode(float ch6);
float sbus_get_mode();

DriveCmd drive_get();             // 今出している指令
uint32_t sbus_frames_sent();      // 送ったフレーム数（動作確認用）
