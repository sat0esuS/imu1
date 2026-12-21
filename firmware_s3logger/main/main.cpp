// s3_logger -- CoreS3 単体でレーダー(IWR6843AOPEVM)と内蔵IMU(BMI270)を同じ時計で記録する
//
// 構成
//   レーダー : CoreS3 の USB-C をホストにして EVM の CP2105 につなぐ（Type-C→micro-B ケーブル）
//              CFG 口に cfg を送り、データ口のバイト列を受ける
//   IMU      : CoreS3 内蔵の BMI270 を M5Unified で読む
//   保存先   : CoreS3 の microSD
//   時計     : すべて esp_timer（起動からの µs）。レーダーも IMU も同じ時計で打刻する
//
// 出力（PC の pc/logger.py と同じ形式。pc/ の解析スクリプトがそのまま使える）
//   <prefix>.dat         レーダーの生バイト列（Visualizer と同一形式）
//   <prefix>_frames.csv  t_host,frame,n_bytes
//   <prefix>_imu.csv     t_host,t_dev_us,gx,gy,gz,ax,ay,az
//   <prefix>_sys.csv     1 秒ごとの CoreS3 の状態（CPU 使用率、MCL の計算時間と遅れ、メモリ、温度など）
//   <prefix>_meta.json   記録条件と取りこぼし数
//   frames.csv の t_host : 記録開始からの秒（esp_timer）
//   imu.csv    の t_host : 読み出し時刻から逆算した各サンプルの時刻（esp_timer、記録開始からの秒）
//              の t_dev_us: BMI270 のサンプル番号 × 5000 µs（センサ自身の時計。間隔が正確）
//   pc/imu.py の load_imu は t_host ≈ a·t_dev + b を当てはめるので、そのまま使える
//
// IMU は BMI270 の FIFO（ジャイロ＋加速度、200 Hz）からまとめて読むので、取りこぼさない
//
// ファイル名は RTC の日時（s3_YYYYMMDD_hhmmss）。RTC は「このファームをビルドした時刻」で
// 初回起動時に合わせる（数十秒〜数分ずれる。ファイル名用）
//
// 操作（画面下部の 3 つのボタン）
//   REC  : 記録の開始／停止
//   TEST : RoboMaster S1 を S-BUS で試験走行（前進 2 秒 → 停止 → 旋回 2 秒 → 停止）
//   GO   : 自律走行（MCL の推定で route.csv に沿って走る。nav_task.cpp）。記録も自動で始まる
//   STOP : S1 を即停止（中立）。自律走行も止まる（MCL の推定は続く）
//
// S1 への指令は sbus_drive.cpp。記録中は指令も <prefix>_cmd.csv に残す。
// EVM がつながっていなくても、S1 の試験走行はできる（レーダーなしで起動する）。
//
// EVM のスイッチは PC で使うときと同じ（すべて OFF）にすること。

#include <M5Unified.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <unistd.h>
#include <sys/stat.h>
#include <atomic>
#include <vector>
#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"
#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"
#include "usb/vcp_cp210x.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "sbus_drive.h"
#include "nav_task.h"
#include "sysmon.h"
#include "esp_heap_caps.h"
#include <ctime>

static constexpr int SCREEN_ROTATION = 0;   // 2 = カメラ前向き（CoreS3 の標準）、0 = カメラ後ろ向き（今の取り付け）
static const char* TAG = "s3log";

// ===================================================================== 設定
static constexpr uint32_t BAUD_CFG  = 115200;
static constexpr uint32_t BAUD_DATA = 921600;
static constexpr double   BYTES_PER_SEC = 921600.0 / 10.0;   // 8N1 → 1 バイト 10 ビット
static constexpr uint32_t BOOT_WAIT_MS = 3000;                // EVM の起動待ち

// microSD（CoreS3 は LCD と SPI バスを共有。バスは M5GFX が初期化する）
static constexpr int SD_CS   = 4;
static constexpr int SD_SCLK = 36;
static constexpr int SD_MOSI = 37;
static constexpr int SD_MISO = 35;
static const char* MOUNT = "/sdcard";

// S-BUS（RoboMaster S1）: Port C の TX = G17。信号が通らないときは SBUS_INVERT を false にして試す
static constexpr int  SBUS_TX_PIN = 17;
static constexpr bool SBUS_INVERT = true;

// TEST ボタンの試験走行（スティック量 [%]、時間 [ms]）
struct TestStep { float vx, vy, wz; uint32_t ms; };
static const TestStep TEST_SEQ[] = {
  {0, 0, 0, 1000},     // 中立
  {20, 0, 0, 2000},    // 前進
  {0, 0, 0, 2000},     // 停止
  {0, 0, 20, 2000},    // 旋回
  {0, 0, 0, 1000},     // 停止
};

// 送る cfg（imu1/cfg/corridor.cfg、廊下実験用、2026/08/21 Run1 と同一）
static const char* CFG_NAME = "corridor.cfg";
static const char* CFG_TEXT = R"CFG(
sensorStop
flushCfg
dfeDataOutputMode 1
channelCfg 15 7 0
adcCfg 2 1
adcbufCfg -1 0 1 1 1
profileCfg 0 60 483 7 200 0 0 20 1 384 2000 0 0 158
chirpCfg 0 0 0 0 0 0 0 1
chirpCfg 1 1 0 0 0 0 0 2
chirpCfg 2 2 0 0 0 0 0 4
frameCfg 0 2 16 0 66.667 1 0
lowPower 0 0
guiMonitor -1 1 1 0 0 0 1
cfarCfg -1 0 2 8 4 3 0 15 1
cfarCfg -1 1 0 4 2 3 1 15 1
multiObjBeamForming -1 1 0.5
clutterRemoval -1 0
calibDcRangeSig -1 0 -5 8 256
extendedMaxVelocity -1 0
lvdsStreamCfg -1 0 0 0
compRangeBiasAndRxChanPhase 0.0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0 1 0 -1 0
measureRangeBiasAndRxChanPhase 0 1.5 0.2
CQRxSatMonitor 0 3 19 125 0
CQSigImgMonitor 0 127 6
analogMonitor 0 0
aoaFovCfg -1 -90 90 -90 90
cfarFovCfg -1 0 0 12.00
cfarFovCfg -1 1 -0.61 0.61
calibData 0 0 0
sensorStart
)CFG";

// ===================================================================== 共有状態
static const uint8_t MAGIC[8] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07};

// 表示用の統計（コールバック側で数える。記録の有無に関係なく動く）
static std::atomic<uint32_t> g_rxBytes{0}, g_rxFrames{0}, g_imuN{0};
static int g_magicPos = 0;

// 取りこぼし（リングバッファ満杯）
static std::atomic<uint32_t> g_dropRadar{0}, g_dropImu{0};
static std::atomic<uint32_t> g_imuSkipped{0};   // BMI270 FIFO が溢れて捨てたフレーム数
static bool g_rtcValid = false;   // RTC の日時を信用してよいか（電源が切れて止まっていたら false）
static time_t  g_rtcBase = 0;      // 起動時に読んだ RTC の日時（画面表示用。I2C を IMU と取り合わないよう 1 回だけ読む）
static int64_t g_rtcBaseUs = 0;

// USB 受信 → 書き込みタスク
static RingbufHandle_t g_rbRadar = nullptr;   // 要素 = RadarHdr + データ
static RingbufHandle_t g_rbImu   = nullptr;   // 要素 = ImuSample
static RingbufHandle_t g_rbCmd   = nullptr;   // 要素 = CmdLog（S1 への指令）
struct CmdLog { int64_t t_us; DriveCmd c; };
static std::atomic<bool> g_radarOk{false};
static std::atomic<int> g_testStep{-1};       // 試験走行の段階（-1 = 走っていない）
struct RadarHdr { int64_t t_us; uint32_t len; };
struct ImuSample { int64_t t_us; int64_t t_dev_us; float g[3]; float a[3]; };

// cfg の応答
static char g_cfgLine[128];
static int g_cfgLen = 0;
static SemaphoreHandle_t g_cfgAck;
static std::atomic<bool> g_cfgError{false};
static char g_lastReply[64] = "";
static std::atomic<uint32_t> g_rxPort[2] = {0, 0};
static std::atomic<int> g_cfgIface{-1};

// 記録の開始／停止の要求（タッチ → 書き込みタスク）
static std::atomic<int> g_req{0};        // 1 = 開始, 2 = 停止
static char g_reqPrefix[64] = "";
static char g_reqIso[32] = "";
static std::atomic<bool> g_recording{false};
static std::atomic<bool> g_sdOk{false};
static char g_cfgStatus[40] = "";

// ===================================================================== 画面
static void status(int line, const char* fmt, ...) {
  char buf[64];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  M5.Display.fillRect(0, 8 + line * 23, 320, 23, TFT_BLACK);
  M5.Display.setCursor(6, 8 + line * 23);
  M5.Display.print(buf);
}

// レーダーの起動は別タスクで行うので、その状況は文字列に入れておき、書き込みタスクが画面に出す
static portMUX_TYPE g_msgMux = portMUX_INITIALIZER_UNLOCKED;
static char g_radarMsg[40] = "radar: starting";
static void radar_msg(const char* fmt, ...) {
  char buf[40];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  portENTER_CRITICAL(&g_msgMux);
  memcpy(g_radarMsg, buf, sizeof(buf));
  portEXIT_CRITICAL(&g_msgMux);
}
static void radar_msg_copy(char* out) {
  portENTER_CRITICAL(&g_msgMux);
  memcpy(out, g_radarMsg, sizeof(g_radarMsg));
  portEXIT_CRITICAL(&g_msgMux);
}

// ===================================================================== USB 受信
static void count_frames(const uint8_t* data, size_t len) {
  g_rxBytes += len;
  for (size_t i = 0; i < len; i++) {
    if (data[i] == MAGIC[g_magicPos]) {
      if (++g_magicPos == 8) { g_rxFrames++; g_magicPos = 0; }
    } else {
      g_magicPos = (data[i] == MAGIC[0]) ? 1 : 0;
    }
  }
}

static void parse_cfg(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    char c = (char)data[i];
    if (c == '\n' || c == '\r') {
      if (g_cfgLen > 0) {
        g_cfgLine[g_cfgLen] = 0;
        strncpy(g_lastReply, g_cfgLine, sizeof(g_lastReply) - 1);
        if (strstr(g_cfgLine, "Done")) xSemaphoreGive(g_cfgAck);
        if (strstr(g_cfgLine, "Error")) { g_cfgError = true; xSemaphoreGive(g_cfgAck); }
        g_cfgLen = 0;
      }
    } else if (g_cfgLen < (int)sizeof(g_cfgLine) - 1) {
      g_cfgLine[g_cfgLen++] = c;
    }
  }
}

// 両方の口で共通。user_arg に口の番号（0/1）
static bool rx_cb(const uint8_t* data, size_t len, void* arg) {
  int64_t t = esp_timer_get_time();      // 到着時刻はできるだけ早く取る
  int iface = (int)(intptr_t)arg;
  g_rxPort[iface] += len;
  int cfg = g_cfgIface;
  if (cfg < 0 || iface == cfg) { parse_cfg(data, len); return true; }

  count_frames(data, len);
  {  // 記録していなくても自律走行の MCL が使うので、常に書き込みタスクへ渡す
    void* p = nullptr;
    if (xRingbufferSendAcquire(g_rbRadar, &p, sizeof(RadarHdr) + len, 0) == pdTRUE) {
      RadarHdr h{t, (uint32_t)len};
      memcpy(p, &h, sizeof(h));
      memcpy((uint8_t*)p + sizeof(h), data, len);
      xRingbufferSendComplete(g_rbRadar, p);
    } else {
      g_dropRadar++;
    }
  }
  return true;
}

static void event_cb(const cdc_acm_host_dev_event_data_t* ev, void*) {
  if (ev->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) {
    ESP_LOGW(TAG, "device disconnected");
    // 記録中なら書き込みタスクにファイルを閉じさせてから再起動する
    if (g_recording) { g_req = 2; vTaskDelay(pdMS_TO_TICKS(1500)); }
    esp_restart();
  }
}

static void usb_lib_task(void*) {
  while (true) {
    uint32_t flags;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
  }
}

static void set_baud(cdc_acm_dev_hdl_t h, uint32_t baud) {
  cdc_acm_line_coding_t lc = {};
  lc.dwDTERate = baud; lc.bCharFormat = 0; lc.bParityType = 0; lc.bDataBits = 8;
  cdc_acm_host_line_coding_set(h, &lc);
}

static cdc_acm_dev_hdl_t open_port(uint8_t iface, uint32_t baud) {
  cdc_acm_host_device_config_t cfg = {};
  cfg.connection_timeout_ms = 5000;
  cfg.out_buffer_size = 256;
  cfg.in_buffer_size = 512;
  cfg.event_cb = event_cb;
  cfg.data_cb = rx_cb;
  cfg.user_arg = (void*)(intptr_t)iface;
  cdc_acm_dev_hdl_t h = nullptr;
  esp_err_t err = cp210x_vcp_open(CP2105_PID, iface, &cfg, &h);
  if (err != ESP_OK) { radar_msg("open if%d: %s", iface, esp_err_to_name(err)); return nullptr; }
  set_baud(h, baud);
  cdc_acm_host_set_control_line_state(h, true, true);  // PC の pyserial と同じ
  return h;
}

static bool send_cfg(cdc_acm_dev_hdl_t h) {
  const char* p = CFG_TEXT;
  int n = 0;
  while (*p) {
    const char* e = strchr(p, '\n');
    size_t len = e ? (size_t)(e - p) : strlen(p);
    if (len > 0 && p[0] != '%') {
      char line[160];
      size_t l = len < sizeof(line) - 2 ? len : sizeof(line) - 2;
      memcpy(line, p, l); line[l++] = '\n'; line[l] = 0;
      xSemaphoreTake(g_cfgAck, 0);
      cdc_acm_host_data_tx_blocking(h, (const uint8_t*)line, l, 1000);
      bool ok = xSemaphoreTake(g_cfgAck, pdMS_TO_TICKS(1500)) == pdTRUE;
      n++;
      radar_msg("cfg %d %s", n, ok ? "ok" : "timeout");
      if (g_cfgError) {
        snprintf(g_cfgStatus, sizeof(g_cfgStatus), "cfg ERROR line %d", n);
        radar_msg("cfg ERR: %.26s", g_lastReply);
        return false;
      }
    }
    if (!e) break;
    p = e + 1;
  }
  snprintf(g_cfgStatus, sizeof(g_cfgStatus), "cfg ok (%d lines)", n);
  return true;
}

// ===================================================================== microSD
static bool mount_sd(uint64_t* total_mb) {
  // バスは M5.begin() で M5GFX が初期化済み。念のため呼び、既に初期化済みなら無視する
  spi_bus_config_t bus = {};
  bus.mosi_io_num = SD_MOSI; bus.miso_io_num = SD_MISO; bus.sclk_io_num = SD_SCLK;
  bus.quadwp_io_num = -1; bus.quadhd_io_num = -1; bus.max_transfer_sz = 4096;
  esp_err_t e = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(e));
    return false;
  }

  sdmmc_host_t host = SDSPI_HOST_DEFAULT();
  host.slot = SPI2_HOST;
  host.max_freq_khz = 20000;
  sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
  slot.gpio_cs = (gpio_num_t)SD_CS;
  slot.host_id = SPI2_HOST;

  esp_vfs_fat_sdmmc_mount_config_t mc = {};
  mc.format_if_mount_failed = false;
  mc.max_files = 6;
  mc.allocation_unit_size = 16 * 1024;

  sdmmc_card_t* card = nullptr;
  e = esp_vfs_fat_sdspi_mount(MOUNT, &host, &slot, &mc, &card);
  if (e != ESP_OK) { ESP_LOGE(TAG, "sd mount: %s", esp_err_to_name(e)); return false; }
  *total_mb = (uint64_t)card->csd.capacity * card->csd.sector_size / (1024 * 1024);
  return true;
}

// ===================================================================== 書き込みタスク
// フレーム境界を探して frames.csv に時刻を付ける（pc/logger.py の RadarReader と同じ手順）
struct FrameParser {
  std::vector<uint8_t> buf;
  uint64_t buf_start = 0;   // buf[0] の絶対位置（記録開始からのバイト数）
  uint64_t stream_pos = 0;  // これまでに受けた総バイト数
  double t_prev = -1;
  bool synced = false;      // 最初のマジックワードを見つけたか
  uint32_t frames = 0;
  uint64_t dat_bytes = 0;

  void reset() { buf.clear(); buf_start = stream_pos = 0; t_prev = -1; synced = false; frames = 0; dat_bytes = 0; }

  long find_magic() const {
    auto it = std::search(buf.begin(), buf.end(), MAGIC, MAGIC + 8);
    return it == buf.end() ? -1 : (long)(it - buf.begin());
  }

  // t: チャンク到着時刻 [s]（記録開始から）
  void feed(const uint8_t* d, size_t n, double t, FILE* fdat, FILE* ffr) {
    uint64_t chunk_start = stream_pos;
    stream_pos += n;
    buf.insert(buf.end(), d, d + n);

    if (!synced) {
      // .dat はフレーム先頭から書き始める
      long i = find_magic();
      if (i < 0) {
        if (buf.size() > 7) { buf_start += buf.size() - 7; buf.erase(buf.begin(), buf.end() - 7); }
        t_prev = t;
        return;
      }
      synced = true;
      fwrite(buf.data() + i, 1, buf.size() - i, fdat);
      dat_bytes += buf.size() - i;
    } else {
      fwrite(d, 1, n, fdat);
      dat_bytes += n;
    }

    while (true) {
      long i = find_magic();
      if (i < 0 || buf.size() - i < 40) break;
      uint32_t tl, frame;
      memcpy(&tl, &buf[i + 8 + 4], 4);
      memcpy(&frame, &buf[i + 8 + 12], 4);
      uint64_t p_abs = buf_start + i;
      double t_frame;
      if (p_abs >= chunk_start) t_frame = t - (double)(stream_pos - p_abs) / BYTES_PER_SEC;
      else                      t_frame = (t_prev >= 0) ? t_prev : t;
      fprintf(ffr, "%.6f,%lu,%lu\n", t_frame, (unsigned long)frame, (unsigned long)tl);
      frames++;
      buf_start += i + 8;
      buf.erase(buf.begin(), buf.begin() + i + 8);
    }
    if (buf.size() > 65536) {
      buf_start += buf.size() - 4096;
      buf.erase(buf.begin(), buf.end() - 4096);
    }
    t_prev = t;
  }
};

static void write_meta(const char* prefix, const char* iso, double dur, const FrameParser& fp,
                       uint32_t nimu, uint32_t drop_radar, uint32_t drop_imu, const char* psram_json) {
  char path[96];
  snprintf(path, sizeof(path), "%s_meta.json", prefix);
  FILE* f = fopen(path, "w");
  if (!f) return;
  fprintf(f, "{\n  \"device\": \"cores3_s3_logger\",\n");
  fprintf(f, "  \"start_iso\": \"%s\",\n", iso);
  fprintf(f, "  \"clock\": \"radar/imu t_host: esp_timer since start; imu t_dev_us: BMI270 FIFO index x 5000 us\",\n");
  fprintf(f, "  \"imu_fifo_skipped\": %lu,\n", (unsigned long)g_imuSkipped.load());
  fprintf(f, "  \"cfg\": \"%s (embedded)\",\n", CFG_NAME);
  fprintf(f, "  \"duration_s\": %.3f,\n", dur);
  fprintf(f, "  \"radar_frames\": %lu,\n", (unsigned long)fp.frames);
  fprintf(f, "  \"radar_bytes\": %llu,\n", (unsigned long long)fp.dat_bytes);
  fprintf(f, "  \"imu_samples\": %lu,\n", (unsigned long)nimu);
  fprintf(f, "  \"sbus\": \"GPIO%d invert=%d\",\n", SBUS_TX_PIN, (int)SBUS_INVERT);
  fprintf(f, "  \"drop_radar_chunks\": %lu,\n", (unsigned long)drop_radar);   // 記録中だけ（保存中の分は含めない）
  fprintf(f, "  \"drop_imu_samples\": %lu,\n", (unsigned long)drop_imu);
  fprintf(f, "  \"log_mode\": %d,\n", nav_cfg_log_mode());
  fprintf(f, "  \"mcl\": {\"particles\": %d, \"odom_floor\": %.3f, \"r_max\": %.2f},\n",
          nav_cfg_particles(), nav_cfg_odom_floor(), nav_cfg_r_max());
  fprintf(f, "  \"psram_buffers\": %s\n}\n", psram_json && psram_json[0] ? psram_json : "null");
  fclose(f);
}

static void writer_task(void*) {
  FrameParser fp;
  FILE *fdat = nullptr, *ffr = nullptr, *fimu = nullptr, *fcmd = nullptr, *fnav = nullptr;
  FILE* fsys = nullptr;
  float sd_sync_max = 0; size_t ring_free_min = SIZE_MAX;
  uint32_t lastSb = 0;
  char prefix[64] = "", iso[32] = "";
  int64_t t0 = 0;
  uint32_t nimu = 0;
  int64_t lastSync = 0, lastDisp = 0;
  uint32_t lastB = 0, lastF = 0, lastI = 0;

  // log_mode = 1：走行中は PSRAM の中にファイルを作り（fmemopen）、記録を止めた後でまとめて microSD に書く
  // 大きさ：小さいファイルは固定、残りを .dat と _imu.csv に「同じ秒数でいっぱいになる」比で配る。
  //   実測（12/21 5回目）：.dat 約 20.7 kB/s、_imu.csv 約 12.7 kB/s → 62 % : 38 %
  //   share = 0 は固定サイズ（fixed_kb）。PSRAM の空きから PSRAM_MARGIN_KB は残す。
  struct MemFile { FILE** f; const char* suffix; size_t fixed_kb; float share; size_t cap; char* buf; bool full; };
  MemFile mem[] = {{&fdat, ".dat", 0, 0.62f, 0, nullptr, false},
                   {&fimu, "_imu.csv", 0, 0.38f, 0, nullptr, false},
                   {&fnav, "_nav.csv", 192, 0, 0, nullptr, false},
                   {&ffr, "_frames.csv", 128, 0, 0, nullptr, false},
                   {&fcmd, "_cmd.csv", 64, 0, 0, nullptr, false},
                   {&fsys, "_sys.csv", 48, 0, 0, nullptr, false}};
  static constexpr size_t PSRAM_MARGIN_KB = 256;
  bool deferred = false;
  char psram_json[400] = "";
  uint32_t dropR = 0, dropI = 0;
  // 使用率（いちばん埋まっているファイル）。full_name にいっぱいになったファイル名
  auto mem_fill = [&](const char** worst, const char** full_name) {
    double pmax = 0; *worst = ""; *full_name = nullptr;
    for (auto& m : mem) {
      if (!*m.f || !m.cap) continue;
      long u = ftell(*m.f);
      double p = (double)u / (double)(m.cap - 1);
      if (p >= 1.0 && !m.full) m.full = true;
      if (m.full && !*full_name) *full_name = m.suffix;
      if (p > pmax) { pmax = p; *worst = m.suffix; }
    }
    return pmax;
  };

  auto close_all = [&]() {
    double dur = (esp_timer_get_time() - t0) / 1e6;
    dropR = g_dropRadar.load(); dropI = g_dropImu.load();   // 保存中に溢れた分は数えない
    psram_json[0] = 0;
    if (deferred) {
      // _meta.json に各バッファの大きさと使った量を残す
      size_t o = snprintf(psram_json, sizeof psram_json, "{");
      for (auto& m : mem) {
        long u = *m.f ? ftell(*m.f) : 0;
        if ((size_t)u >= m.cap - 1) m.full = true;
        o += snprintf(psram_json + o, sizeof psram_json - o, "%s\"%s\": [%u, %ld, %s]",
                      o > 1 ? ", " : "", m.suffix, (unsigned)(m.cap / 1024), u / 1024, m.full ? "true" : "false");
        if (o >= sizeof psram_json) break;
      }
      if (o < sizeof psram_json - 2) strcat(psram_json, "}");
      else psram_json[0] = 0;
      status(7, "saving to microSD ...");
      for (auto& m : mem) {
        if (!*m.f) continue;
        fflush(*m.f);
        long n = ftell(*m.f);
        fclose(*m.f); *m.f = nullptr;
        char path[96]; snprintf(path, sizeof(path), "%s%s", prefix, m.suffix);
        FILE* o = fopen(path, "wb");
        if (o && n > 0) fwrite(m.buf, 1, (size_t)n, o);
        if (o) fclose(o);
        if (m.full) ESP_LOGW(TAG, "%s: PSRAM buffer full, tail lost", m.suffix);
        heap_caps_free(m.buf); m.buf = nullptr;
      }
      deferred = false;
    }
    if (fdat) { fclose(fdat); fdat = nullptr; }
    if (ffr)  { fclose(ffr);  ffr = nullptr; }
    if (fimu) { fclose(fimu); fimu = nullptr; }
    if (fcmd) { fclose(fcmd); fcmd = nullptr; }
    if (fnav) { fclose(fnav); fnav = nullptr; }
    if (fsys) { fclose(fsys); fsys = nullptr; }
    write_meta(prefix, iso, dur, fp, nimu, dropR, dropI, psram_json);
  };

  while (true) {
    // ---- 開始／停止の要求
    int req = g_req.exchange(0);
    if (req == 1 && !g_recording && g_sdOk) {
      strncpy(prefix, g_reqPrefix, sizeof(prefix) - 1);
      strncpy(iso, g_reqIso, sizeof(iso) - 1);
      char path[96];
      deferred = false;
      if (nav_cfg_log_mode() == 1) {          // PSRAM に確保できたら後で書く方式にする
        bool ok = true;
        size_t free_kb = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024, fixed = 0;
        for (auto& m : mem) fixed += m.fixed_kb;
        size_t rest = free_kb > fixed + PSRAM_MARGIN_KB + 1024 ? free_kb - fixed - PSRAM_MARGIN_KB : 1024;
        for (auto& m : mem) {   // 大きいものから順に確保（mem[] はその順）
          size_t kb = m.share > 0 ? ((size_t)(rest * m.share) & ~(size_t)3) : m.fixed_kb;
          m.cap = kb * 1024; m.full = false;
          m.buf = (char*)heap_caps_malloc(m.cap, MALLOC_CAP_SPIRAM);
          *m.f = m.buf ? fmemopen(m.buf, m.cap, "wb") : nullptr;
          if (!*m.f) ok = false;
          ESP_LOGI(TAG, "PSRAM %s %u kB %s", m.suffix, (unsigned)kb, *m.f ? "ok" : "FAILED");
        }
        if (ok) deferred = true;
        else {
          for (auto& m : mem) { if (*m.f) fclose(*m.f); *m.f = nullptr; heap_caps_free(m.buf); m.buf = nullptr; }
          ESP_LOGW(TAG, "PSRAM buffers not available, writing directly");
        }
      }
      if (!deferred) {
        snprintf(path, sizeof(path), "%s.dat", prefix);           fdat = fopen(path, "wb");
        snprintf(path, sizeof(path), "%s_frames.csv", prefix);    ffr  = fopen(path, "w");
        snprintf(path, sizeof(path), "%s_imu.csv", prefix);       fimu = fopen(path, "w");
        snprintf(path, sizeof(path), "%s_cmd.csv", prefix);       fcmd = fopen(path, "w");
        snprintf(path, sizeof(path), "%s_nav.csv", prefix);       fnav = fopen(path, "w");
        snprintf(path, sizeof(path), "%s_sys.csv", prefix);       fsys = fopen(path, "w");
      }
      if (fdat && ffr && fimu && fcmd) {
        static char b1[16384], b2[4096], b3[16384];
        if (!deferred) {
          setvbuf(fdat, b1, _IOFBF, sizeof(b1));
          setvbuf(ffr,  b2, _IOFBF, sizeof(b2));
          setvbuf(fimu, b3, _IOFBF, sizeof(b3));
        }
        fprintf(ffr, "t_host,frame,n_bytes\n");
        fprintf(fimu, "t_host,t_dev_us,gx,gy,gz,ax,ay,az\n");
        fprintf(fcmd, "t_host,vx,vy,wz,src\n");
        if (fsys) fprintf(fsys, "t_host,nav_state,cpu0,cpu1,t_nav,t_writer,t_app,t_sbus,t_usb,t_other,"
                                "mcl_steps,mcl_ms_mean,mcl_ms_max,lat_ms_mean,lat_ms_max,ctrl_dt_max_ms,navq_max,nav_drop,"
                                "radar_fps,imu_hz,sbus_hz,ring_free_min_kb,drop_radar,drop_imu,sd_sync_max_ms,"
                                "heap_int_kb,heap_int_min_kb,psram_kb,nav_stack_min,temp_c\n");
        if (fnav) fprintf(fnav, "t_host,state,x,y,yaw_rad,spread_m,ess,v_dop,v_ok,dyaw_rad,dist_m,npts,s_m,alpha_deg,cross_m,cmd_vx,cmd_wz,ms\n");
        fp.reset(); nimu = 0;
        g_dropRadar = 0; g_dropImu = 0; g_imuSkipped = 0;   // 起動直後（cfg 送信中）の溢れは数えない
        t0 = esp_timer_get_time();
        {  // 記録開始時点の指令を 1 行目に残す
          DriveCmd c = drive_get();
          fprintf(fcmd, "%.6f,%.1f,%.1f,%.1f,%ld\n", 0.0, c.vx, c.vy, c.wz, (long)c.src);
        }
        g_recording = true;
      } else {
        if (fdat) fclose(fdat);
        if (ffr) fclose(ffr);
        if (fimu) fclose(fimu);
        if (fcmd) fclose(fcmd);
        if (fnav) fclose(fnav);
        if (fsys) fclose(fsys);
        fdat = ffr = fimu = fcmd = fnav = fsys = nullptr;
        status(7, "file open FAILED");
      }
    } else if (req == 2 && g_recording) {
      g_recording = false;
      vTaskDelay(pdMS_TO_TICKS(20));
      // リングに残っている分を書き切ってから閉じる
      size_t sz; void* it;
      while ((it = xRingbufferReceive(g_rbRadar, &sz, 0))) {
        auto* h = (RadarHdr*)it;
        if (h->t_us >= t0) fp.feed((uint8_t*)it + sizeof(RadarHdr), h->len, (h->t_us - t0) / 1e6, fdat, ffr);
        vRingbufferReturnItem(g_rbRadar, it);
      }
      while ((it = xRingbufferReceive(g_rbImu, &sz, 0))) {
        auto* s = (ImuSample*)it;
        if (s->t_us >= t0) {
          fprintf(fimu, "%.6f,%lld,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", (s->t_us - t0) / 1e6,
                  (long long)s->t_dev_us, s->g[0], s->g[1], s->g[2], s->a[0], s->a[1], s->a[2]);
          nimu++;
        }
        vRingbufferReturnItem(g_rbImu, it);
      }
      while ((it = xRingbufferReceive(g_rbCmd, &sz, 0))) {
        auto* m = (CmdLog*)it;
        if (m->t_us >= t0)
          fprintf(fcmd, "%.6f,%.1f,%.1f,%.1f,%ld\n", (m->t_us - t0) / 1e6, m->c.vx, m->c.vy, m->c.wz, (long)m->c.src);
        vRingbufferReturnItem(g_rbCmd, it);
      }
      close_all();
    }

    // ---- レーダー
    size_t sz; void* it;
    int n = 0;
    while (n++ < 32 && (it = xRingbufferReceive(g_rbRadar, &sz, pdMS_TO_TICKS(n == 1 ? 5 : 0)))) {
      auto* h = (RadarHdr*)it;
      nav_on_radar_bytes((uint8_t*)it + sizeof(RadarHdr), h->len, h->t_us);
      if (g_recording && fdat && h->t_us >= t0)
        fp.feed((uint8_t*)it + sizeof(RadarHdr), h->len, (h->t_us - t0) / 1e6, fdat, ffr);
      vRingbufferReturnItem(g_rbRadar, it);
    }
    { size_t fr = xRingbufferGetCurFreeSize(g_rbRadar); if (fr < ring_free_min) ring_free_min = fr; }
    // ---- IMU
    while ((it = xRingbufferReceive(g_rbImu, &sz, 0))) {
      auto* s = (ImuSample*)it;
      if (g_recording && fimu && s->t_us >= t0) {
        fprintf(fimu, "%.6f,%lld,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", (s->t_us - t0) / 1e6,
                (long long)s->t_dev_us, s->g[0], s->g[1], s->g[2], s->a[0], s->a[1], s->a[2]);
        nimu++;
      }
      vRingbufferReturnItem(g_rbImu, it);
    }

    // ---- S1 への指令
    while ((it = xRingbufferReceive(g_rbCmd, &sz, 0))) {
      auto* m = (CmdLog*)it;
      if (g_recording && fcmd && m->t_us >= t0)
        fprintf(fcmd, "%.6f,%.1f,%.1f,%.1f,%ld\n", (m->t_us - t0) / 1e6, m->c.vx, m->c.vy, m->c.wz, (long)m->c.src);
      vRingbufferReturnItem(g_rbCmd, it);
    }

    // ---- 自律走行の記録（MCL の更新ごとに 1 行）
    NavLog nl;
    while (nav_pop_log(&nl)) {
      if (g_recording && fnav && nl.t_us >= t0)
        fprintf(fnav, "%.6f,%ld,%.4f,%.4f,%.5f,%.4f,%.0f,%.3f,%ld,%.5f,%.4f,%ld,%.3f,%.1f,%.3f,%.1f,%.1f,%.1f\n",
                (nl.t_us - t0) / 1e6, (long)nl.state, nl.x, nl.y, nl.yaw, nl.spread, nl.ess, nl.v_dop,
                (long)nl.v_ok, nl.dyaw, nl.dist, (long)nl.npts, nl.s, nl.alpha_deg, nl.cross,
                nl.cmd_vx, nl.cmd_wz, nl.ms);
    }

    int64_t now = esp_timer_get_time();
    // ---- 2 秒ごとにカードへ確定させる（電源が落ちても直前までは残る）
    if (g_recording && !deferred && now - lastSync > 2000000) {
      fflush(fdat); fflush(ffr); fflush(fimu); fflush(fcmd);
      fsync(fileno(fdat)); fsync(fileno(ffr)); fsync(fileno(fimu)); fsync(fileno(fcmd));
      if (fnav) { fflush(fnav); fsync(fileno(fnav)); }
      if (fsys) { fflush(fsys); fsync(fileno(fsys)); }
      float sm = (esp_timer_get_time() - now) / 1000.0f;   // カードへの書き込みで何 ms 止まったか
      if (sm > sd_sync_max) sd_sync_max = sm;
      lastSync = now;
    }
    // ---- 画面（SPI バスを SD と共有するので、このタスクだけが描く）
    if (now - lastDisp > 1000000) {
      double dt = (now - lastDisp) / 1e6;
      uint32_t b = g_rxBytes, f = g_rxFrames, ni = g_imuN;
      if (lastDisp > 0) {
        static const char* SN[] = {"off", "idle", "CALIB", "SETTLE", "RUN", "HOLD"};
        NavStatus ns; nav_status(&ns);
        // 0: CoreS3 の状態（CPU 使用率 コア0/コア1、MCL の遅れ、内部 RAM の空き、温度）
        SysSnap ss; sysmon_sample(&ss);
        NavPerf np; nav_perf_take(&np);
        uint32_t sb = sbus_frames_sent();
        float lat_mean = np.steps ? np.lat_sum / np.steps : 0, ms_mean = np.steps ? np.ms_sum / np.steps : 0;
        if (ss.have_cpu)
          status(0, "cpu%3.0f/%3.0f%% lat%4.0fms %3lukB %2.0fC", ss.cpu[0], ss.cpu[1], np.lat_max,
                 (unsigned long)(ss.heap_int / 1024), isnan(ss.temp_c) ? 0.0f : ss.temp_c);
        else
          status(0, "lat%4.0fms ram%3lukB %2.0fC", np.lat_max, (unsigned long)(ss.heap_int / 1024),
                 isnan(ss.temp_c) ? 0.0f : ss.temp_c);
        if (g_recording && fsys)
          fprintf(fsys, "%.3f,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%lu,%lu,"
                        "%.1f,%.1f,%.1f,%.1f,%lu,%lu,%.1f,%.1f,%.1f,%.0f,%lu,%.1f\n",
                  (now - t0) / 1e6, ns.state, ss.cpu[0], ss.cpu[1],
                  ss.task[SYS_T_NAV], ss.task[SYS_T_WRITER], ss.task[SYS_T_APP], ss.task[SYS_T_SBUS],
                  ss.task[SYS_T_USB], ss.task[SYS_T_OTHER],
                  (unsigned long)np.steps, ms_mean, np.ms_max, lat_mean, np.lat_max, np.ctrl_dt_max,
                  (unsigned long)np.q_max, (unsigned long)np.drop,
                  (f - lastF) / dt, (ni - lastI) / dt, (sb - lastSb) / dt,
                  ring_free_min == SIZE_MAX ? 0.0 : ring_free_min / 1024.0,
                  (unsigned long)g_dropRadar.load(), (unsigned long)g_dropImu.load(), sd_sync_max,
                  ss.heap_int / 1024.0, ss.heap_int_min / 1024.0, ss.heap_psram / 1024.0,
                  (unsigned long)np.stack_min, isnan(ss.temp_c) ? -99.0f : ss.temp_c);
        sd_sync_max = 0; ring_free_min = SIZE_MAX; lastSb = sb;
        bool navOn = ns.state != NAV_OFF;
        // 2: 自律走行の状態
        if (navOn) {
          M5.Display.setTextColor(ns.state == NAV_RUN ? TFT_GREEN : (ns.state == NAV_HOLD ? TFT_ORANGE : TFT_WHITE), TFT_BLACK);
          status(2, "NAV %-6s %s", SN[ns.state], ns.msg);
          M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        }
        // 3: レーダー
        if (g_radarOk) status(3, "radar %4.1ffps %4.1fkB/s d%lu", (f - lastF) / dt, (b - lastB) / dt / 1024.0,
                              (unsigned long)ns.drop_frames);
        else { char rm[40]; radar_msg_copy(rm); status(3, "%s", rm); }
        // 4: IMU（ヨー角は左回りで増えれば gyro_sign が正しい）
        status(4, "imu %3.0fHz yaw %+6.1f dr%lu/%lu", (ni - lastI) / dt, ns.yaw_imu_deg,
               (unsigned long)g_dropRadar.load(), (unsigned long)g_dropImu.load());
        // 5, 6: MCL の推定と経路
        if (navOn && ns.state >= NAV_SETTLE) {
          status(5, "%+5.2f %+5.2f %+4.0f sp%2.0fcm", ns.x, ns.y, ns.yaw_deg, ns.spread * 100);
          status(6, "s%4.1f/%4.1f a%+3.0f v%+.2f %3.0fms", ns.s, ns.len, ns.alpha_deg,
                 isnan(ns.v_dop) ? 0.0f : ns.v_dop, ns.ms_step);
        } else if (navOn) {
          status(5, "GO: start autonomous run");
          status(6, "");
        } else {
          char rm[40]; radar_msg_copy(rm);
          status(5, "%s", rm);
          status(6, "");
        }
        // 7: 記録
        if (g_recording) {
          M5.Display.setTextColor(TFT_RED, TFT_BLACK);
          if (deferred) {
            const char *worst, *fulln;
            double p = mem_fill(&worst, &fulln), el = (now - t0) / 1e6;
            if (fulln) {   // いっぱいになったら黄色で知らせる（それ以降のそのファイルは残らない）
              M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
              status(7, "REC %4.0fs PSRAM FULL %s", el, fulln + (fulln[0] == '_' ? 1 : 0));
            } else {
              double left = p > 0.02 ? el * (1 - p) / p : 0;   // 今のペースで埋まるまでの秒数
              status(7, "REC(PSRAM) %4.0fs %3.0f%% left%4.0fs", el, 100 * p, left);
            }
          } else {
            status(7, "REC %5.0fs %s", (now - t0) / 1e6, prefix + strlen(MOUNT) + 4);
          }
          M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        } else {
          // 記録していないときは RTC の日時を出す（合っているか確かめられるように）
          if (g_rtcValid) {
            time_t tn = g_rtcBase + (time_t)((esp_timer_get_time() - g_rtcBaseUs) / 1000000);
            struct tm tt; gmtime_r(&tn, &tt);
            status(7, "rec off  clock %02d/%02d %02d:%02d:%02d", tt.tm_mon + 1, tt.tm_mday,
                   tt.tm_hour, tt.tm_min, tt.tm_sec);
          } else {
            status(7, "rec off  clock NOT SET (files numbered)");
          }
        }
        // 8: S1 への指令
        DriveCmd c = drive_get();
        int ts = g_testStep;
        const char* src = ts >= 0 ? "TEST" : (c.src == DRV_EXT ? "NAV" : (c.src == DRV_STOP ? "STOP" : "idle"));
        if (ts >= 0 || c.src == DRV_EXT) M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
        status(8, "S1 %-4s %+.0f/%+.0f/%+.0f %s #%lu", src, c.vx, c.vy, c.wz, sbus_get_mode() > 0 ? "GIM" : "FREE", (unsigned long)sbus_frames_sent());
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
      }
      lastB = b; lastF = f; lastI = ni; lastDisp = now;
    }
  }
}

// ===================================================================== IMU（BMI270 FIFO）
// 参照: Bosch BMI270_SensorAPI (bmi2_defs.h / bmi2.c)
static constexpr uint32_t I2C_FREQ = 400000;
static constexpr int64_t  IMU_PERIOD_US = 5000;        // 200 Hz
static constexpr float    ARES = 8.0f / 32768.0f;      // ±8 g（M5Unified と同じ換算）
static constexpr float    GRES = 2000.0f / 32768.0f;   // ±2000 deg/s
static uint8_t g_bmiAddr = 0x69;
static bool imuOk = false;
static int64_t g_imuIdx = 0;                           // BMI270 のサンプル番号
static float g_lastAcc[3] = {0, 0, 0};

static bool bmi_w(uint8_t reg, uint8_t v) { return M5.In_I2C.writeRegister8(g_bmiAddr, reg, v, I2C_FREQ); }
static bool bmi_r(uint8_t reg, uint8_t* buf, size_t n) { return M5.In_I2C.readRegister(g_bmiAddr, reg, buf, n, I2C_FREQ); }

static bool setup_imu_fifo() {
  // M5.begin() が BMI270 を初期化済み。アドレスだけ確認する（CoreS3 は 0x69）
  uint8_t id = 0;
  for (uint8_t a : {0x69, 0x68}) {
    g_bmiAddr = a;
    if (bmi_r(0x00, &id, 1) && id == 0x24) break;
  }
  if (id != 0x24) return false;
  bool ok = true;
  ok &= bmi_w(0x40, 0xA9);   // ACC_CONF : 200 Hz（ジャイロと揃える）, normal, perf
  ok &= bmi_w(0x42, 0xA9);   // GYR_CONF : 200 Hz, normal, perf
  ok &= bmi_w(0x48, 0x00);   // FIFO_CONFIG_0 : 満杯時は古い方を捨てる, sensortime なし
  ok &= bmi_w(0x49, 0xD0);   // FIFO_CONFIG_1 : gyr_en | acc_en | header_en
  vTaskDelay(pdMS_TO_TICKS(5));
  ok &= bmi_w(0x7E, 0xB0);   // FIFO flush
  return ok;
}

static void push_imu(int64_t t_us, const int16_t* g, const float* a) {
  ImuSample s;
  s.t_us = t_us;
  s.t_dev_us = g_imuIdx * IMU_PERIOD_US;
  for (int i = 0; i < 3; i++) { s.g[i] = g[i] * GRES; s.a[i] = a[i]; }
  g_imuN++;
  nav_on_gyro(t_us, s.g[2]);   // ジャイロ Z（画面に垂直な軸）= ヨーレート
  if (g_recording && xRingbufferSend(g_rbImu, &s, sizeof(s), 0) != pdTRUE) g_dropImu++;
}

static void read_imu_fifo() {
  uint8_t lb[2];
  if (!bmi_r(0x24, lb, 2)) return;
  // 最新のフレームは読み出しの 0〜5 ms 前にできている。平均をとって半周期前とする
  int64_t t_read = esp_timer_get_time() - IMU_PERIOD_US / 2;
  size_t len = lb[0] | ((lb[1] & 0x3F) << 8);
  if (len == 0) return;
  static uint8_t buf[1024];
  if (len > sizeof(buf)) len = sizeof(buf);
  if (!bmi_r(0x26, buf, len)) return;

  // まず gyro を含むフレーム数を数える（最後のフレーム = t_read とし、前へ 5 ms ずつ戻す）
  int nGyr = 0;
  for (size_t i = 0; i < len;) {
    uint8_t h = buf[i++];
    if (h == 0x8C)      { nGyr++; i += 12; }
    else if (h == 0x88) { nGyr++; i += 6; }
    else if (h == 0x84) { i += 6; }
    else if (h == 0x40) { i += 1; }
    else if (h == 0x44) { i += 3; }
    else if (h == 0x48) { i += 4; }
    else break;          // 0x80 = データの終わり、その他 = 想定外
  }

  int k = 0;
  for (size_t i = 0; i < len;) {
    uint8_t h = buf[i++];
    if (h == 0x8C || h == 0x88) {             // ジャイロ(6) [+ 加速度(6)]
      size_t need = (h == 0x8C) ? 12 : 6;
      if (i + need > len) break;
      int16_t g[3];
      memcpy(g, &buf[i], 6);
      if (h == 0x8C) {
        int16_t a[3];
        memcpy(a, &buf[i + 6], 6);
        for (int j = 0; j < 3; j++) g_lastAcc[j] = a[j] * ARES;
      }
      push_imu(t_read - (int64_t)(nGyr - 1 - k) * IMU_PERIOD_US, g, g_lastAcc);
      g_imuIdx++;
      k++;
      i += need;
    } else if (h == 0x84) {                   // 加速度だけ
      if (i + 6 > len) break;
      int16_t a[3];
      memcpy(a, &buf[i], 6);
      for (int j = 0; j < 3; j++) g_lastAcc[j] = a[j] * ARES;
      i += 6;
    } else if (h == 0x40) {                   // スキップ（FIFO 溢れ）。中身 = 捨てたフレーム数
      if (i < len) { g_imuIdx += buf[i]; g_imuSkipped += buf[i]; }
      i += 1;
    } else if (h == 0x44) { i += 3; }         // センサ時刻
      else if (h == 0x48) { i += 4; }         // 設定変更
      else {
      if (h != 0x80) bmi_w(0x7E, 0xB0);       // 想定外のヘッダ → 同期し直す
      break;
    }
  }
}

// ===================================================================== RTC
static void rtc_snapshot() {
  auto d = M5.Rtc.getDateTime();
  struct tm t{};
  t.tm_year = d.date.year - 1900; t.tm_mon = d.date.month - 1; t.tm_mday = d.date.date;
  t.tm_hour = d.time.hours; t.tm_min = d.time.minutes; t.tm_sec = d.time.seconds;
  g_rtcBase = mktime(&t);            // TZ は未設定（UTC 扱い）なので、表示でも gmtime で戻せばそのまま
  g_rtcBaseUs = esp_timer_get_time();
}
#include "nvs_flash.h"
#include "nvs.h"
static void nvs_init() {
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
}

// このファームをビルドした日時（__DATE__ "Nov 24 2026", __TIME__ "12:34:56"、ビルドした PC の現地時刻）
static void set_rtc_from_build_time() {
  if (!M5.Rtc.isEnabled()) return;
  static const char* stamp = __DATE__ " " __TIME__;
  // 同じビルドで合わせるのは 1 回だけ（再起動のたびに戻さない）
  nvs_handle_t h;
  char saved[32] = "";
  size_t sz = sizeof(saved);
  bool sameBuild = false;
  if (nvs_open("s3log", NVS_READWRITE, &h) == ESP_OK) {
    if (nvs_get_str(h, "rtc_build", saved, &sz) == ESP_OK && strcmp(saved, stamp) == 0) sameBuild = true;
  } else {
    h = 0;
  }
  auto now = M5.Rtc.getDateTime();
  bool lost = M5.Rtc.getVoltLow();   // 電源が途切れて RTC が止まった印（日時を合わせ直すと消える）
  if (sameBuild) {
    // 前に合わせたのと同じビルド。途中で電源が切れていなければそのまま使える
    g_rtcValid = !lost && now.date.year >= 2025;
    if (h) nvs_close(h);
    rtc_snapshot();
    return;   // 切れていたら、古いビルド時刻に戻すと間違った日時になるので合わせない
  }

  static const char* mon = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char m[4] = {__DATE__[0], __DATE__[1], __DATE__[2], 0};
  int month = (int)((strstr(mon, m) - mon) / 3) + 1;
  int day = atoi(__DATE__ + 4), year = atoi(__DATE__ + 7);
  int hh = atoi(__TIME__), mm = atoi(__TIME__ + 3), ss = atoi(__TIME__ + 6);
  // 曜日（Sakamoto の方法、0 = 日曜）
  static const int tw[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  int y = year - (month < 3);
  int wd = (y + y / 4 - y / 100 + y / 400 + tw[month - 1] + day) % 7;

  m5::rtc_datetime_t dt;
  dt.date.year = year; dt.date.month = month; dt.date.date = day; dt.date.weekDay = wd;
  dt.time.hours = hh; dt.time.minutes = mm; dt.time.seconds = ss;
  M5.Rtc.setDateTime(dt);
  g_rtcValid = true;   // ビルドしてから書き込むまでの数分だけ遅れている
  rtc_snapshot();
  if (h) { nvs_set_str(h, "rtc_build", stamp); nvs_commit(h); nvs_close(h); }
}

// ===================================================================== 記録ファイル名
static void make_prefix() {
  auto dt = M5.Rtc.getDateTime();
  if (M5.Rtc.isEnabled() && g_rtcValid) {
    snprintf(g_reqPrefix, sizeof(g_reqPrefix), "%s/s3_%04d%02d%02d_%02d%02d%02d", MOUNT,
             dt.date.year, dt.date.month, dt.date.date, dt.time.hours, dt.time.minutes, dt.time.seconds);
    snprintf(g_reqIso, sizeof(g_reqIso), "%04d-%02d-%02dT%02d:%02d:%02d", dt.date.year,
             dt.date.month, dt.date.date, dt.time.hours, dt.time.minutes, dt.time.seconds);
    return;
  }
  // RTC が未設定なら連番
  for (int i = 1; i < 10000; i++) {
    char p[96];
    snprintf(g_reqPrefix, sizeof(g_reqPrefix), "%s/s3_%04d", MOUNT, i);
    snprintf(p, sizeof(p), "%s.dat", g_reqPrefix);
    struct stat st;
    if (stat(p, &st) != 0) break;
  }
  snprintf(g_reqIso, sizeof(g_reqIso), "unknown (RTC lost power)");
}

// ===================================================================== main
// ===================================================================== S1 指令の記録
static void log_cmd_cb(int64_t t_us, const DriveCmd& c) {
  if (!g_rbCmd) return;
  CmdLog m{t_us, c};
  xRingbufferSend(g_rbCmd, &m, sizeof(m), 0);   // 満杯なら捨てる（指令そのものには影響しない）
}

// ===================================================================== 画面下部のボタン
static void draw_buttons() {
  const char* lab[4] = {"REC", "TEST", "GO", "STOP"};
  uint16_t col[4] = {(uint16_t)(g_sdOk ? TFT_GREEN : TFT_DARKGREY), TFT_YELLOW, TFT_CYAN, TFT_RED};
  for (int i = 0; i < 4; i++) {
    int x = i * 80;
    M5.Display.drawRect(x + 2, 216, 76, 24, col[i]);
    M5.Display.setTextColor(col[i], TFT_BLACK);
    M5.Display.setCursor(x + 40 - (int)strlen(lab[i]) * 6, 220);
    M5.Display.print(lab[i]);
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

// ===================================================================== レーダーの起動
// EVM へ給電し、USB ホストで CP2105 を開いて cfg を送る。失敗しても false を返すだけ
static bool start_radar() {
  // 電池がなく、Port A（Grove）にも 5V が来ていないなら、いま USB-C（PC）から給電されている。
  // ここで USB-C を EVM 用（5V 出力）に切り替えると自分の電源が消えて再起動を繰り返すので、
  // レーダーは起動しない（画面とボタン、S-BUS はそのまま使える。COM5 も消えない）。
  float bus = M5.Power.Axp2101.getTSVoltage();   // Grove 側の 5V を分圧して測っている（約 2V 超 = 給電あり）
  bool bat = M5.Power.Axp2101.getBatState();
  if (!bat && bus < 2.0f) {
    radar_msg("radar OFF: no 5V on Port A");
    return false;
  }
  bool pw = M5.Power.setUsbOutput(true);
  if (!pw) radar_msg("USB 5V out FAILED");

  usb_host_config_t host_cfg = {};
  host_cfg.skip_phy_setup = false;
  host_cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
  ESP_ERROR_CHECK(usb_host_install(&host_cfg));
  xTaskCreate(usb_lib_task, "usb_lib", 4096, nullptr, 10, nullptr);
  ESP_ERROR_CHECK(cdc_acm_host_install(nullptr));

  radar_msg("radar: waiting for EVM");
  vTaskDelay(pdMS_TO_TICKS(BOOT_WAIT_MS));

  // CP2105 の 2 つの口のどちらが CFG かを判定（"version" に返事した方）
  cdc_acm_dev_hdl_t h[2] = {open_port(0, BAUD_CFG), open_port(1, BAUD_CFG)};
  if (!h[0] || !h[1]) { radar_msg("radar: EVM not found"); return false; }
  for (int attempt = 0; attempt < 5 && g_cfgIface < 0; attempt++) {
    for (int i = 0; i < 2 && g_cfgIface < 0; i++) {
      uint32_t before = g_rxPort[i];
      cdc_acm_host_data_tx_blocking(h[i], (const uint8_t*)"\nversion\n", 9, 1000);
      vTaskDelay(pdMS_TO_TICKS(500));
      if (g_rxPort[i] != before) g_cfgIface = i;
    }
  }
  if (g_cfgIface < 0) {
    radar_msg("radar: no reply (switches OFF?)");
    return false;
  }
  int ci = g_cfgIface, di = 1 - ci;
  radar_msg("radar: CFG=if%d DATA=if%d", ci, di);
  vTaskDelay(pdMS_TO_TICKS(300));
  set_baud(h[di], BAUD_DATA);
  bool ok = send_cfg(h[ci]);
  radar_msg("radar: %s", g_cfgStatus);
  return ok;
}

static void radar_task(void*) {
  g_radarOk = start_radar();
  vTaskDelete(nullptr);
}

// app_main のスタック（既定 3.5 kB）では足りない可能性があるので、大きめのタスクで動かす
static void app_task(void*);
extern "C" void app_main(void) {
  xTaskCreatePinnedToCore(app_task, "app", 16384, nullptr, 5, nullptr, 0);
}

static void app_task(void*) {
  auto mcfg = M5.config();
  mcfg.internal_imu = true;
  // Grove ポートの 5V を「入力」にする（Port A などからモバイルバッテリーで給電できるように）。
  // USB-C は EVM 用に setUsbOutput(true) で別に 5V を出すので影響しない。
  // Port C は S-BUS の信号だけで 5V は使っていないので、出力を止めても困らない。
  mcfg.output_power = false;
  ESP_LOGI(TAG, "M5.begin");
  M5.begin(mcfg);
  // CoreS3 の取り付け向き：画面を上（天井）に向け、カメラ側を S1 の後ろに向けている（2026-12-17〜）。
  // 後ろから見て文字が正立するよう表示を 180° 回す（タッチ座標も一緒に回る）。
  // カメラを前に向けて付けるときは 2 にする。ヨー（画面に垂直なジャイロ Z）の符号はどちらでも同じ。
  M5.Display.setRotation(SCREEN_ROTATION);
  M5.Display.setTextSize(2);
  M5.Display.setTextWrap(false);   // 長い行がボタンの上に回り込まないように
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.fillScreen(TFT_BLACK);
  status(0, "S3 LOGGER radar+IMU");
  sysmon_init();
  ESP_LOGI(TAG, "display ok");

  // ---- microSD
  uint64_t mb = 0;
  g_sdOk = mount_sd(&mb);
  {
    // 電源の様子：BAT = 内蔵電池あり、PortA = Grove から給電、USB-C = USB-C だけから給電
    bool bat = M5.Power.Axp2101.getBatState();
    float bus = M5.Power.Axp2101.getTSVoltage();
    const char* pwr = bat ? "BAT" : (bus >= 2.0f ? "PortA" : "USB-C");
    if (g_sdOk) status(1, "SD ok %lluMB pwr %s", (unsigned long long)mb, pwr);
    else        status(1, "SD NOT FOUND pwr %s", pwr);
  }

  // ---- RTC（初回だけビルド時刻に合わせる）と IMU の FIFO 設定
  // どこで止まるかが分かるよう、各段階を画面の最下行に出す
  status(8, "init: nvs");
  ESP_LOGI(TAG, "init: nvs");
  nvs_init();
  status(8, "init: rtc");
  ESP_LOGI(TAG, "init: rtc");
  set_rtc_from_build_time();
  status(8, "init: imu fifo");
  ESP_LOGI(TAG, "init: imu fifo");
  imuOk = M5.Imu.isEnabled() && setup_imu_fifo();
  status(8, imuOk ? "init: ok" : "init: IMU FIFO FAILED");

  // ---- 自律走行の準備（microSD の nav.cfg / map.bin / route.csv）。無ければ記録だけのロガーとして動く
  char navmsg[48] = "nav: no SD";
  bool navOk = g_sdOk && nav_setup(MOUNT, navmsg, sizeof(navmsg));
  status(2, "%s", navmsg);
  ESP_LOGI(TAG, "%s", navmsg);

  // ---- S1 への S-BUS 出力（起動直後から中立を出し続ける）
  g_cfgAck = xSemaphoreCreateBinary();
  g_rbRadar = xRingbufferCreate(96 * 1024, RINGBUF_TYPE_NOSPLIT);
  g_rbImu   = xRingbufferCreate(32 * 1024, RINGBUF_TYPE_NOSPLIT);
  g_rbCmd   = xRingbufferCreate(4 * 1024, RINGBUF_TYPE_NOSPLIT);
  sbus_start(SBUS_TX_PIN, SBUS_INVERT, log_cmd_cb);

  // ---- ここから画面は書き込みタスクだけが触る。ボタンはすぐ使える
  M5.Display.fillRect(0, 8 + 3 * 23, 320, 240 - (8 + 3 * 23), TFT_BLACK);
  draw_buttons();
  // microSD の書き込みと画面のタスク。既定はコア 0（MCL はコア 1）。nav.cfg の writer_core で変えられる
  xTaskCreatePinnedToCore(writer_task, "writer", 8192, nullptr, 4, nullptr, nav_cfg_writer_core());
  if (navOk) nav_start_task();

  // ---- レーダーは裏で起動する（EVM がなくても S1 は動かせる）
  xTaskCreatePinnedToCore(radar_task, "radar_init", 6144, nullptr, 3, nullptr, 0);

  // ---- IMU、タッチ、試験走行（I2C を使うものはこのタスクだけで扱う）
  int64_t lastFifo = 0;
  int64_t stepEnd = 0;
  while (true) {
    M5.update();
    int64_t now = esp_timer_get_time();
    // 10 ms ごとに FIFO をまとめて読む（200 Hz なら 1 回あたり約 2 サンプル）
    if (imuOk && now - lastFifo >= 10000) {
      lastFifo = now;
      read_imu_fifo();
    }

    // ---- ボタン（画面下部を 4 分割：REC / TEST / GO / STOP）
    auto t = M5.Touch.getDetail();
    if (t.wasPressed() && t.y > 200) {
      int b = t.x / 80;
      if (b == 0) {                                      // REC
        if (nav_cfg_log_mode() == 0) {
          status(7, "REC off (log_mode = 0)");
        } else if (g_sdOk) {
          if (!g_recording) { make_prefix(); g_req = 1; }
          else              { g_req = 2; }
        }
      } else if (b == 1) {                               // TEST（走行中に押すと中止）
        if (nav_driving()) { /* 自律走行中は受け付けない */ }
        else if (g_testStep < 0) { g_testStep = 0; stepEnd = 0; }
        else                { g_testStep = -1; drive_stop(DRV_STOP); }
      } else if (b == 2) {                               // GO（自律走行）
        NavStatus ns0; nav_status(&ns0);
        if (ns0.state == NAV_OFF) {
          status(2, "GO: nav not ready (check SD files)");
        } else if (g_testStep >= 0) {
          nav_note("GO: TEST running, press STOP");
        } else if (nav_go()) {
          if (g_sdOk && !g_recording && nav_cfg_log_mode() != 0) { make_prefix(); g_req = 1; }
        }
      } else {                                           // STOP：走行・MCL・記録をすべて止める
        g_testStep = -1;
        nav_stop();
        drive_stop(DRV_STOP);
        if (g_recording) g_req = 2;
      }
    }

    // ---- 試験走行を 1 段ずつ進める
    int ts = g_testStep;
    if (ts >= 0 && now >= stepEnd) {
      if (ts >= (int)(sizeof(TEST_SEQ) / sizeof(TEST_SEQ[0]))) {
        g_testStep = -1;
        drive_stop(DRV_STOP);
      } else {
        const TestStep& st = TEST_SEQ[ts];
        // 有効時間は段の長さ＋少し。次の段で上書きする。万一ここが止まっても自動で中立に戻る
        drive_set(st.vx, st.vy, st.wz, st.ms + 200, DRV_TEST);
        stepEnd = now + (int64_t)st.ms * 1000;
        g_testStep = ts + 1;
      }
    }
    vTaskDelay(1);
  }
}
