// CoreS3 の状態を測る（sysmon.h を参照）
#include "sysmon.h"
#include <cmath>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/temperature_sensor.h"

static temperature_sensor_handle_t s_ts = nullptr;

void sysmon_init() {
  temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
  if (temperature_sensor_install(&cfg, &s_ts) == ESP_OK) temperature_sensor_enable(s_ts);
  else s_ts = nullptr;
}

#if (configUSE_TRACE_FACILITY == 1) && (configGENERATE_RUN_TIME_STATS == 1)
static int task_slot(const char* name) {
  if (!strcmp(name, "nav"))     return SYS_T_NAV;
  if (!strcmp(name, "writer"))  return SYS_T_WRITER;
  if (!strcmp(name, "app"))     return SYS_T_APP;
  if (!strcmp(name, "sbus"))    return SYS_T_SBUS;
  if (!strncmp(name, "usb", 3)) return SYS_T_USB;     // usb_lib、ホストのドライバ
  return SYS_T_OTHER;
}

static constexpr int MAXT = 40;
struct Prev { TaskHandle_t h; configRUN_TIME_COUNTER_TYPE rt; };
static Prev s_prev[MAXT];
static int s_nprev = 0;
static int64_t s_t_prev = 0;

static void sample_cpu(SysSnap* o) {
  static TaskStatus_t st[MAXT];
  configRUN_TIME_COUNTER_TYPE total;
  UBaseType_t n = uxTaskGetSystemState(st, MAXT, &total);
  int64_t now = esp_timer_get_time();
  double wall = (double)(now - s_t_prev);          // 実行時間の統計は esp_timer の µs で数えている
  TaskHandle_t idle[2] = {xTaskGetIdleTaskHandleForCore(0), xTaskGetIdleTaskHandleForCore(1)};
  for (int i = 0; i < SYS_T_N; i++) o->task[i] = 0;
  o->cpu[0] = o->cpu[1] = 0;
  float idle_pct[2] = {100, 100};
  Prev cur[MAXT]; int ncur = 0;
  for (UBaseType_t i = 0; i < n && ncur < MAXT; i++) {
    configRUN_TIME_COUNTER_TYPE prev = st[i].ulRunTimeCounter;   // 初めて見たタスクは 0 とみなさない
    for (int k = 0; k < s_nprev; k++) if (s_prev[k].h == st[i].xHandle) { prev = s_prev[k].rt; break; }
    cur[ncur++] = {st[i].xHandle, st[i].ulRunTimeCounter};
    if (s_t_prev == 0 || wall <= 0) continue;
    float pct = (float)((double)(st[i].ulRunTimeCounter - prev) / wall * 100.0);
    if (st[i].xHandle == idle[0]) { idle_pct[0] = pct; continue; }
    if (st[i].xHandle == idle[1]) { idle_pct[1] = pct; continue; }
    o->task[task_slot(st[i].pcTaskName)] += pct;
  }
  memcpy(s_prev, cur, sizeof(Prev) * ncur); s_nprev = ncur;
  bool first = s_t_prev == 0;
  s_t_prev = now;
  o->have_cpu = !first;
  for (int c = 0; c < 2; c++) o->cpu[c] = first ? -1 : fmaxf(0.0f, 100.0f - idle_pct[c]);
}
#else
static void sample_cpu(SysSnap* o) {
  o->have_cpu = false;
  o->cpu[0] = o->cpu[1] = -1;
  for (int i = 0; i < SYS_T_N; i++) o->task[i] = -1;
}
#endif

void sysmon_sample(SysSnap* o) {
  sample_cpu(o);
  o->heap_int = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  o->heap_int_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  o->heap_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  o->temp_c = NAN;
  float t;
  if (s_ts && temperature_sensor_get_celsius(s_ts, &t) == ESP_OK) o->temp_c = t;
}
