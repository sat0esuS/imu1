// CoreS3 の状態（CPU 使用率・メモリ・温度）を 1 秒ごとに測る
#pragma once
#include <cstdint>

// CPU 使用率を内訳で出すタスク（名前は xTaskCreate の名前）
enum { SYS_T_NAV, SYS_T_WRITER, SYS_T_APP, SYS_T_SBUS, SYS_T_USB, SYS_T_OTHER, SYS_T_N };

struct SysSnap {
  bool  have_cpu;         // false = sdkconfig に実行時間の統計が入っていない（CPU 欄は -1）
  float cpu[2];           // コアごとの使用率 [%]（100 − アイドル）
  float task[SYS_T_N];    // タスクごとの使用率 [% of 1 コア]
  uint32_t heap_int;      // 内部 RAM の空き [byte]
  uint32_t heap_int_min;  // 起動以来の内部 RAM の空きの最小 [byte]
  uint32_t heap_psram;    // PSRAM の空き [byte]
  float temp_c;           // チップ温度 [°C]（取れなければ NAN）
};

void sysmon_init();
// 前回呼んだときからの差分で使用率を出す。1 秒おきくらいに 1 か所から呼ぶ
void sysmon_sample(SysSnap* out);
