#include "sbus_drive.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char* TAG = "sbus";

// ===================================================================== 設定
static constexpr uart_port_t SBUS_UART = UART_NUM_1;   // UART0 はログ用
static constexpr uint32_t    FRAME_MS  = 10;           // 送信間隔（受信機は 7〜14 ms）
static constexpr uint16_t    CENTER    = 1024;         // スティック中立
static constexpr int16_t     FULL      = 672;          // ±100% の幅（Futaba の一般的な値）

// 向きが逆だったら -1 にする（実機で確認）
static constexpr float SIGN_VX = +1.0f;
static constexpr float SIGN_VY = +1.0f;
static constexpr float SIGN_WZ = +1.0f;

// S1 の固定割り当て（DJI フォーラム「How to Use S-BUS Ports」）
//   ch1 左右, ch2 前後, ch3 ジンバル上下, ch4 旋回,
//   ch5 速度 (+100 高 / 0 中 / -100 低), ch6 モード (+100 ジンバル＋車体 / -100 フリー),
//   ch7 車体制御 (+100 有効 / -100 無効)
// ch6 = +100 ではジンバルが働いたまま（ピッチは姿勢を保ち、ヨーは車体とそろう）。
// レーダーを砲塔に載せたので既定は +100。nav.cfg の sbus_ch6 で変えられる。
// ch3（ピッチ）は常に中立 = 今の角度を保つ。
static constexpr float CH5_SPEED = -100.0f;   // 低速
static constexpr float CH7_CTRL  = +100.0f;   // 車体制御を有効
static volatile float  s_ch6     = +100.0f;   // モード

void  sbus_set_mode(float ch6) { s_ch6 = ch6; ESP_LOGI(TAG, "ch6 = %+.0f", ch6); }
float sbus_get_mode() { return s_ch6; }

// ===================================================================== 状態
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static DriveCmd s_cmd = {0, 0, 0, DRV_NEUTRAL};
static int64_t  s_expire_us = 0;
static volatile uint32_t s_frames = 0;
static drive_log_cb_t s_log = nullptr;

static uint16_t pct(float p) {
  if (p > 100) p = 100;
  if (p < -100) p = -100;
  return (uint16_t)(CENTER + (int)(p / 100.0f * FULL));
}

static void build_frame(const DriveCmd& c, uint8_t* f) {
  uint16_t ch[16];
  for (int i = 0; i < 16; i++) ch[i] = CENTER;
  ch[0] = pct(SIGN_VY * c.vy);
  ch[1] = pct(SIGN_VX * c.vx);
  ch[3] = pct(SIGN_WZ * c.wz);
  ch[4] = pct(CH5_SPEED);
  ch[5] = pct(s_ch6);
  ch[6] = pct(CH7_CTRL);

  memset(f, 0, 25);
  f[0] = 0x0F;                       // ヘッダ
  uint32_t bit = 0;
  for (int i = 0; i < 16; i++) {     // 11 ビットずつ、下位ビットから詰める
    uint16_t v = ch[i] & 0x07FF;
    for (int b = 0; b < 11; b++, bit++)
      if (v & (1 << b)) f[1 + bit / 8] |= (1 << (bit % 8));
  }
  f[23] = 0x00;                      // フラグ（フレーム欠落・フェイルセーフなし）
  f[24] = 0x00;                      // フッタ
}

static void log_cmd(const DriveCmd& c) {
  if (s_log) s_log(esp_timer_get_time(), c);
}

static void sbus_task(void*) {
  uint8_t frame[25];
  TickType_t last = xTaskGetTickCount();
  while (true) {
    DriveCmd c;
    bool expired = false;
    portENTER_CRITICAL(&s_mux);
    if (s_cmd.src != DRV_NEUTRAL && s_cmd.src != DRV_STOP && esp_timer_get_time() > s_expire_us) {
      s_cmd = {0, 0, 0, DRV_NEUTRAL};   // 有効時間切れ → 中立
      expired = true;
    }
    c = s_cmd;
    portEXIT_CRITICAL(&s_mux);
    if (expired) log_cmd(c);

    build_frame(c, frame);
    uart_write_bytes(SBUS_UART, frame, sizeof(frame));
    s_frames = s_frames + 1;
    xTaskDelayUntil(&last, pdMS_TO_TICKS(FRAME_MS));
  }
}

void sbus_start(int tx_pin, bool invert, drive_log_cb_t log_cb) {
  s_log = log_cb;
  uart_config_t cfg = {};
  cfg.baud_rate = 100000;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_EVEN;
  cfg.stop_bits = UART_STOP_BITS_2;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  ESP_ERROR_CHECK(uart_driver_install(SBUS_UART, 256, 512, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(SBUS_UART, &cfg));
  ESP_ERROR_CHECK(uart_set_pin(SBUS_UART, tx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  if (invert) ESP_ERROR_CHECK(uart_set_line_inverse(SBUS_UART, UART_SIGNAL_TXD_INV));
  xTaskCreatePinnedToCore(sbus_task, "sbus", 3072, nullptr, 7, nullptr, 0);
  ESP_LOGI(TAG, "S-BUS on GPIO%d (invert=%d)", tx_pin, invert);
}

void drive_set(float vx, float vy, float wz, uint32_t hold_ms, int32_t src) {
  DriveCmd c = {vx, vy, wz, src};
  bool changed;
  portENTER_CRITICAL(&s_mux);
  changed = (s_cmd.vx != vx || s_cmd.vy != vy || s_cmd.wz != wz || s_cmd.src != src);
  s_cmd = c;
  s_expire_us = esp_timer_get_time() + (int64_t)hold_ms * 1000;
  portEXIT_CRITICAL(&s_mux);
  if (changed) log_cmd(c);
}

void drive_stop(int32_t src) {
  DriveCmd c = {0, 0, 0, src};
  portENTER_CRITICAL(&s_mux);
  s_cmd = c;
  portEXIT_CRITICAL(&s_mux);
  log_cmd(c);
}

DriveCmd drive_get() {
  portENTER_CRITICAL(&s_mux);
  DriveCmd c = s_cmd;
  portEXIT_CRITICAL(&s_mux);
  return c;
}

uint32_t sbus_frames_sent() { return s_frames; }
