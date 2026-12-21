#include "nav_task.h"
#include "nav_core.h"
#include "sbus_drive.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <atomic>
#include <vector>
#include <algorithm>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"

static const char* TAG = "nav";
using namespace nav;

// ===================================================================== 設定（nav.cfg）
struct NavCfg {
  float init_x = 0, init_y = 0, init_deg = 90;
  float gyro_sign = 1;
  float z_min = -0.5f, z_max = 0.5f, v_max = 0.61f;
  int particles = 4000;
  float calib_s = 3, settle_s = 2;
  float spread_abort = 0.8f, stop_dist = 0.30f, max_run_s = 180;
  float sbus_ch6 = 100;         // S-BUS ch6（+100 ジンバル＋車体 / -100 フリー）
  float cmd_hold_ms = 400;      // 指令の有効時間 [ms]。これを過ぎて次の指令が来なければ S1 は中立。0 = 無効（止めない）
  float log_mode = 2;           // 記録 2 = 走行中に microSD へ書く / 1 = PSRAM にためて止めた後に書く / 0 = 記録しない
  float writer_core = 0;        // microSD の書き込みと画面のタスクを置くコア（0 または 1）
  float kv_fallback = 0;        // ドップラーが使えないとき 前進スティック 1% あたり何 m/s とみなすか（0 = 使わない）
  // 2026-12-21 追加（PC で記録を再生して決めた。pc/replay を参照）。既定値は今までと同じ動き
  float odom_floor = 0.12f;     // 動作モデル：0.2 秒ごとの前進量に足すばらつきの下限 [m]。小さいほどドップラーの速度を信じる
  float r_max = 0;              // MCL の観測に使う点の最大距離 [m]。0 = 制限なし（ドップラー速度と障害物の確認は全部の点）
  FollowParams follow;
};
static NavCfg C;

static void apply_kv(const char* k, float v) {
  FollowParams& f = C.follow;
  struct { const char* name; float* p; } tab[] = {
    {"init_x", &C.init_x}, {"init_y", &C.init_y}, {"init_deg", &C.init_deg},
    {"gyro_sign", &C.gyro_sign}, {"z_min", &C.z_min}, {"z_max", &C.z_max}, {"v_max", &C.v_max},
    {"calib_s", &C.calib_s}, {"settle_s", &C.settle_s}, {"spread_abort", &C.spread_abort},
    {"stop_dist", &C.stop_dist}, {"max_run_s", &C.max_run_s}, {"kv_fallback", &C.kv_fallback},
    {"sbus_ch6", &C.sbus_ch6}, {"cmd_hold_ms", &C.cmd_hold_ms}, {"log_mode", &C.log_mode},
    {"writer_core", &C.writer_core}, {"odom_floor", &C.odom_floor}, {"r_max", &C.r_max},
    {"vx_pct", &f.vx_pct}, {"kp_pct_per_deg", &f.kp_pct_per_deg}, {"wz_max_pct", &f.wz_max_pct},
    {"lookahead", &f.lookahead}, {"turn_in_place_deg", &f.turn_in_place_deg},
    {"goal_tol", &f.goal_tol}, {"ramp_pct_per_s", &f.ramp_pct_per_s}, {"wz_sign", &f.wz_sign},
  };
  if (!strcmp(k, "particles")) { C.particles = (int)v; return; }
  for (auto& t : tab) if (!strcmp(k, t.name)) { *t.p = v; return; }
  ESP_LOGW(TAG, "nav.cfg: unknown key %s", k);
}

static bool load_cfg(const char* path) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  char line[160];
  while (fgets(line, sizeof line, f)) {
    char* h = strchr(line, '#'); if (h) *h = 0;
    char* eq = strchr(line, '='); if (!eq) continue;
    *eq = 0;
    char key[48]; float v;
    if (sscanf(line, "%47s", key) == 1 && sscanf(eq + 1, "%f", &v) == 1) apply_kv(key, v);
  }
  fclose(f);
  return true;
}

// ===================================================================== 状態
struct NavFrame { double t; uint32_t frame; int n; ScanPoint pts[64]; };

static LikelihoodField g_lf;
static uint8_t* g_map = nullptr;
static float *g_P = nullptr, *g_T = nullptr, *g_W = nullptr;
static Mcl g_mcl;
static PathFollower g_follow;
static RadarFrameAssembler g_asm;     // 書き込みタスクだけが触る
static QueueHandle_t g_qFrames = nullptr, g_qLog = nullptr;
static bool g_ready = false;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
// ジャイロ（IMU のタスクが書き、ナビのタスクが読む）
static int64_t g_gyro_t = 0;
static double g_yaw_deg = 0;          // 符号・バイアス補正後の積分 [deg]
static float g_rate_dps = 0;          // ヨーレート（ローパス）[deg/s]
static float g_bias = 0;
static bool g_calib = false;
static double g_cal_sum = 0, g_cal_sum2 = 0;
static int g_cal_n = 0;
static std::atomic<int64_t> g_last_frame_us{0};
static std::atomic<uint32_t> g_drop{0};
static std::atomic<int> g_req{0};     // 1 = GO, 2 = STOP
static std::atomic<int> g_state{NAV_OFF};
static NavStatus g_st;                // g_mux で保護

static double yaw_now(float* rate = nullptr) {
  portENTER_CRITICAL(&g_mux);
  double y = g_yaw_deg; float r = g_rate_dps;
  portEXIT_CRITICAL(&g_mux);
  if (rate) *rate = r;
  return y;
}

// ===================================================================== 読み込み
static void* big_alloc(size_t n) {
  void* p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_malloc(n, MALLOC_CAP_8BIT);
  return p;
}

bool nav_setup(const char* mount, char* msg, size_t ml) {
  char path[96];
  snprintf(path, sizeof path, "%s/nav.cfg", mount);
  if (!load_cfg(path)) { snprintf(msg, ml, "nav: no nav.cfg"); return false; }
  sbus_set_mode(C.sbus_ch6);

  snprintf(path, sizeof path, "%s/map.bin", mount);
  FILE* f = fopen(path, "rb");
  if (!f) { snprintf(msg, ml, "nav: no map.bin"); return false; }
  uint8_t hdr[MAP_HEADER_SIZE];
  if (fread(hdr, 1, sizeof hdr, f) != sizeof hdr || !parse_map_header(hdr, sizeof hdr, g_lf)) {
    fclose(f); snprintf(msg, ml, "nav: bad map.bin"); return false;
  }
  size_t cells = (size_t)g_lf.W * g_lf.H;
  g_map = (uint8_t*)big_alloc(cells);
  if (!g_map || fread(g_map, 1, cells, f) != cells) {
    fclose(f); snprintf(msg, ml, "nav: map load failed"); return false;
  }
  fclose(f);
  g_lf.dist_cm = g_map;

  snprintf(path, sizeof path, "%s/route.csv", mount);
  f = fopen(path, "r");
  if (!f) { snprintf(msg, ml, "nav: no route.csv"); return false; }
  std::vector<float> xs, ys;
  char line[96];
  while (fgets(line, sizeof line, f)) {
    float x, y;
    if (sscanf(line, "%f,%f", &x, &y) == 2) { xs.push_back(x); ys.push_back(y); }
  }
  fclose(f);
  if (xs.size() < 2) { snprintf(msg, ml, "nav: route.csv < 2 pts"); return false; }
  g_follow.prm = C.follow;
  g_follow.set_route(xs, ys);

  const int N = C.particles;
  g_P = (float*)big_alloc(sizeof(float) * 3 * N);
  g_T = (float*)big_alloc(sizeof(float) * 3 * N);
  g_W = (float*)big_alloc(sizeof(float) * N);
  if (!g_P || !g_T || !g_W) { snprintf(msg, ml, "nav: no memory (N=%d)", N); return false; }

  g_asm.cfg.z_min = C.z_min;
  g_asm.cfg.z_max = C.z_max;
  g_qFrames = xQueueCreate(6, sizeof(NavFrame));
  g_qLog = xQueueCreate(32, sizeof(NavLog));
  g_ready = true;
  g_state = NAV_IDLE;
  snprintf(msg, ml, "nav ok %dx%d route %.1fm", g_lf.W, g_lf.H, g_follow.length());
  ESP_LOGI(TAG, "map %dx%d in %s, particles in %s", g_lf.W, g_lf.H,
           esp_ptr_external_ram(g_map) ? "PSRAM" : "internal", esp_ptr_external_ram(g_P) ? "PSRAM" : "internal");
  return true;
}

// ===================================================================== 入力
void nav_on_radar_bytes(const uint8_t* d, size_t n, int64_t t_us) {
  if (!g_ready) return;
  static std::vector<RadarFrame> out;
  out.clear();
  g_asm.feed(d, n, t_us / 1e6, out);
  for (auto& fr : out) {
    static NavFrame nf;
    nf.t = fr.t; nf.frame = fr.frame;
    nf.n = std::min<int>((int)fr.pts.size(), 64);
    std::copy(fr.pts.begin(), fr.pts.begin() + nf.n, nf.pts);
    g_last_frame_us = (int64_t)(fr.t * 1e6);
    if (xQueueSend(g_qFrames, &nf, 0) != pdTRUE) g_drop++;
  }
}

void nav_on_gyro(int64_t t_us, float gz) {
  portENTER_CRITICAL(&g_mux);
  if (g_gyro_t > 0) {
    float dt = (t_us - g_gyro_t) * 1e-6f;
    if (dt < 0) dt = 0;
    if (dt > 0.02f) dt = 0.02f;
    float w = C.gyro_sign * (gz - g_bias);
    g_yaw_deg += w * dt;
    g_rate_dps += 0.1f * (w - g_rate_dps);   // 約 50 ms のローパス
  }
  if (g_calib) { g_cal_sum += gz; g_cal_sum2 += (double)gz * gz; g_cal_n++; }
  g_gyro_t = t_us;
  portEXIT_CRITICAL(&g_mux);
}

static void set_msg(const char* m);
bool nav_go() {
  if (!g_ready) return false;
  int s = g_state;
  if (s == NAV_CALIB || s == NAV_SETTLE || s == NAV_RUN) { set_msg("GO: already running"); return false; }
  int64_t age = esp_timer_get_time() - g_last_frame_us.load();
  if (g_last_frame_us.load() == 0) { set_msg("GO: no radar frame yet"); return false; }
  if (age > 1000000) {                                   // レーダーが来ていない
    char m[48]; snprintf(m, sizeof m, "GO: radar stale %.1fs", age / 1e6);
    set_msg(m); return false;
  }
  g_req = 1;
  return true;
}

void nav_stop() {
  g_req = 2;
  drive_stop(DRV_STOP);
}

bool nav_driving() {
  int s = g_state;
  return s == NAV_CALIB || s == NAV_SETTLE || s == NAV_RUN;
}

void nav_status(NavStatus* s) {
  portENTER_CRITICAL(&g_mux);
  *s = g_st;
  portEXIT_CRITICAL(&g_mux);
  s->state = g_state;
  s->drop_frames = g_drop;
  s->yaw_imu_deg = (float)yaw_now();
}

bool nav_pop_log(NavLog* out) {
  return g_qLog && xQueueReceive(g_qLog, out, 0) == pdTRUE;
}

// ===================================================================== ナビのタスク
static NavPerf g_perf{};        // g_mux で守る

void nav_perf_take(NavPerf* out) {
  portENTER_CRITICAL(&g_mux);
  *out = g_perf;
  g_perf = NavPerf{};
  portEXIT_CRITICAL(&g_mux);
  out->drop = g_drop;
}

static void set_msg(const char* m) {
  portENTER_CRITICAL(&g_mux);
  strncpy(g_st.msg, m, sizeof(g_st.msg) - 1);
  g_st.msg[sizeof(g_st.msg) - 1] = 0;
  portEXIT_CRITICAL(&g_mux);
}

static void nav_task(void*) {
  MclParams mp;
  mp.n = C.particles;
  mp.odom_floor_fw = C.odom_floor;
  g_mcl.init(&g_lf, mp, g_P, g_T, g_W, (uint32_t)esp_timer_get_time() | 1);

  bool mcl_on = false;
  int64_t t_state = 0, t_run0 = 0, last_ctrl = 0;
  std::vector<ScanPoint> stepbuf, mclbuf;
  int nstep_frames = 0;
  double t_last_step = -1, yaw_last_step = 0, yaw_at_pose = 0;
  float front_min = 99, front_t = 0;
  float bad_spread_t = 0, bad_dir_t = 0;
  float last_cmd_vx = 0, last_cmd_wz = 0;
  FollowOut fo;

  auto hold = [&](const char* why) {
    drive_stop(DRV_STOP);
    last_cmd_vx = last_cmd_wz = 0;
    g_state = mcl_on ? NAV_HOLD : NAV_IDLE;
    set_msg(why);
    ESP_LOGW(TAG, "hold: %s", why);
  };

  set_msg("ready (GO)");
  while (true) {
    int64_t now = esp_timer_get_time();
    // ---- ボタンの要求
    int req = g_req.exchange(0);
    if (req == 2 && (nav_driving() || mcl_on || g_state == NAV_HOLD)) {
      // STOP：走行を止め、MCL も止めて待機に戻る（HOLD で止まった後に押しても同じ）
      drive_stop(DRV_STOP);
      last_cmd_vx = last_cmd_wz = 0;
      mcl_on = false;
      stepbuf.clear(); nstep_frames = 0;
      g_state = NAV_IDLE;
      set_msg("stopped (STOP)");
      ESP_LOGW(TAG, "STOP button");
    }
    if (req == 1) {
      portENTER_CRITICAL(&g_mux);
      g_cal_sum = g_cal_sum2 = 0; g_cal_n = 0; g_calib = true;
      portEXIT_CRITICAL(&g_mux);
      g_state = NAV_CALIB; t_state = now;
      set_msg("calib: keep still");
    }

    // ---- レーダーのフレーム
    NavFrame fr;
    {
      uint32_t qw = uxQueueMessagesWaiting(g_qFrames);
      uint32_t sk = uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t);
      portENTER_CRITICAL(&g_mux);
      if (qw > g_perf.q_max) g_perf.q_max = qw;
      if (g_perf.stack_min == 0 || sk < g_perf.stack_min) g_perf.stack_min = sk;
      portEXIT_CRITICAL(&g_mux);
    }
    if (xQueueReceive(g_qFrames, &fr, pdMS_TO_TICKS(20)) == pdTRUE) {
      // 正面の一番近い点（障害物での一時停止用）
      float fm = 99;
      for (int i = 0; i < fr.n; i++)
        if (fabsf(fr.pts[i].th) < 0.35f && fr.pts[i].r < fm) fm = fr.pts[i].r;
      front_min = fm; front_t = (float)fr.t;

      if (mcl_on) {
        stepbuf.insert(stepbuf.end(), fr.pts, fr.pts + fr.n);
        if (++nstep_frames >= 3) {           // 3 フレーム（0.2 秒）ごとに 1 回更新（run_mcl.py と同じ）
          double yn = yaw_now();
          float dyaw = (float)((yn - yaw_last_step) * M_PI / 180.0);
          float dt = t_last_step > 0 ? (float)(fr.t - t_last_step) : 0.2f;
          dt = std::min(std::max(dt, 0.05f), 1.0f);
          VelEst ve = estimate_velocity(stepbuf, C.v_max, 50, 0.06f, 4, (uint32_t)now | 1);
          float v = ve.ok ? ve.vx : (C.kv_fallback > 0 ? C.kv_fallback * last_cmd_vx : 0.0f);
          int64_t c0 = esp_timer_get_time();
          g_mcl.update_particles(v * dt, dyaw);
          // MCL の観測には r_max より近い点だけを使う（ドップラー速度は遠くの止まった壁も役に立つので全部の点で出す）
          if (C.r_max > 0) {
            mclbuf.clear();
            for (auto& q : stepbuf) if (q.r <= C.r_max) mclbuf.push_back(q);
            if (!mclbuf.empty()) g_mcl.calculate_weights(mclbuf);
          } else if (!stepbuf.empty()) {
            g_mcl.calculate_weights(stepbuf);
          }
          g_mcl.estimate_robot_pose();
          g_mcl.resample_particles();
          int64_t c1 = esp_timer_get_time();
          float ms = (c1 - c0) / 1000.0f;
          float lat = (float)((c1 - (int64_t)(fr.t * 1e6)) / 1000.0);
          portENTER_CRITICAL(&g_mux);
          g_perf.steps++;
          g_perf.ms_sum += ms;   if (ms > g_perf.ms_max) g_perf.ms_max = ms;
          g_perf.lat_sum += lat; if (lat > g_perf.lat_max) g_perf.lat_max = lat;
          portEXIT_CRITICAL(&g_mux);
          float sxy, sth;
          g_mcl.spread(&sxy, &sth);
          Pose p = g_mcl.pose();
          yaw_at_pose = yn;
          portENTER_CRITICAL(&g_mux);
          g_st.x = p.x; g_st.y = p.y; g_st.yaw_deg = p.yaw * 180.0f / (float)M_PI;
          g_st.spread = sxy; g_st.ess = g_mcl.ess(); g_st.v_dop = ve.ok ? ve.vx : NAN;
          g_st.ms_step = ms;
          portEXIT_CRITICAL(&g_mux);
          NavLog L{};
          L.t_us = (int64_t)(fr.t * 1e6); L.state = g_state;
          L.x = p.x; L.y = p.y; L.yaw = p.yaw; L.spread = sxy; L.ess = g_mcl.ess();
          L.v_dop = ve.vx; L.v_ok = ve.ok; L.dyaw = dyaw; L.dist = v * dt;
          L.npts = (int)stepbuf.size(); L.s = fo.s; L.alpha_deg = fo.alpha_deg; L.cross = fo.cross;
          L.cmd_vx = last_cmd_vx; L.cmd_wz = last_cmd_wz; L.ms = ms;
          xQueueSend(g_qLog, &L, 0);
          stepbuf.clear(); nstep_frames = 0;
          t_last_step = fr.t; yaw_last_step = yn;
        }
      }
    }

    // ---- 10 Hz の制御
    if (now - last_ctrl < 100000) continue;
    float dtc = last_ctrl ? (now - last_ctrl) / 1e6f : 0.1f;
    portENTER_CRITICAL(&g_mux);
    if (dtc * 1000.0f > g_perf.ctrl_dt_max) g_perf.ctrl_dt_max = dtc * 1000.0f;
    portEXIT_CRITICAL(&g_mux);
    last_ctrl = now;
    int st = g_state;
    float ts = (now - t_state) / 1e6f;

    if (st == NAV_CALIB && ts >= C.calib_s) {
      portENTER_CRITICAL(&g_mux);
      int n = g_cal_n; double m = n ? g_cal_sum / n : 0, v = n ? g_cal_sum2 / n - m * m : 1e9;
      g_calib = false;
      portEXIT_CRITICAL(&g_mux);
      if (n < 100 || v > 1.0) {                // 動いていた → やり直し
        portENTER_CRITICAL(&g_mux);
        g_cal_sum = g_cal_sum2 = 0; g_cal_n = 0; g_calib = true;
        portEXIT_CRITICAL(&g_mux);
        t_state = now;
        set_msg(n < 100 ? "calib: no IMU" : "calib: moved, retry");
        continue;
      }
      portENTER_CRITICAL(&g_mux);
      g_bias = (float)m;
      portEXIT_CRITICAL(&g_mux);
      g_mcl.reset_particles({C.init_x, C.init_y, C.init_deg * (float)M_PI / 180.0f},
                            0.2f, 0.2f, 8.0f * (float)M_PI / 180.0f);
      g_follow.reset();
      fo = FollowOut();
      mcl_on = true;
      stepbuf.clear(); nstep_frames = 0; t_last_step = -1;
      yaw_last_step = yaw_at_pose = yaw_now();
      g_state = NAV_SETTLE; t_state = now;
      char b[32]; snprintf(b, sizeof b, "settle (bias %+.2f)", m);
      set_msg(b);
    } else if (st == NAV_SETTLE && ts >= C.settle_s) {
      float sp; { NavStatus s; nav_status(&s); sp = s.spread; }
      if (sp > C.spread_abort) { hold("not converged"); continue; }
      g_state = NAV_RUN; t_state = t_run0 = now;
      bad_spread_t = bad_dir_t = 0;
      set_msg("RUN");
    } else if (st == NAV_RUN) {
      NavStatus s; nav_status(&s);
      // --- 安全の確認
      if (now - g_last_frame_us.load() > 1000000) { hold("radar lost"); continue; }
      bad_spread_t = s.spread > C.spread_abort ? bad_spread_t + dtc : 0;
      if (bad_spread_t > 2.0f) { hold("lost (spread)"); continue; }
      if ((now - t_run0) / 1e6f > C.max_run_s) { hold("max_run_s"); continue; }

      // --- 経路追従。向きは MCL の推定に、その後ジャイロで回った分を足して先読みする
      float rate;
      double yn = yaw_now(&rate);
      Pose p{s.x, s.y, (float)((s.yaw_deg + (yn - yaw_at_pose)) * M_PI / 180.0)};
      fo = g_follow.step(p, dtc);
      if (fo.done) { hold("GOAL"); continue; }
      float vx = fo.vx_pct, wz = fo.wz_pct;
      bool obst = C.stop_dist > 0 && front_min < C.stop_dist && (now / 1e6 - front_t) < 0.5;
      if (obst) vx = 0;

      // --- 旋回の向きの確認（指令と逆に回っていたら止める）
      float want = wz / C.follow.wz_sign;    // + = 左回りを指令している
      if (fabsf(wz) >= 10 && fabsf(rate) > 8 && (want > 0) != (rate > 0)) bad_dir_t += dtc;
      else bad_dir_t = 0;
      if (bad_dir_t > 1.5f) { hold("turn dir? flip wz_sign"); continue; }

      // cmd_hold_ms 以内に次が来なければ S1 は自動で中立（0 なら止めない。STOP や異常停止は別に効く）
      drive_set(vx, 0, wz, C.cmd_hold_ms > 0 ? (int)C.cmd_hold_ms : 3600000, DRV_EXT);
      last_cmd_vx = vx; last_cmd_wz = wz;
      portENTER_CRITICAL(&g_mux);
      g_st.s = fo.s; g_st.len = g_follow.length(); g_st.alpha_deg = fo.alpha_deg;
      g_st.t_run = (now - t_run0) / 1e6f;
      portEXIT_CRITICAL(&g_mux);
      set_msg(obst ? "RUN (obstacle)" : "RUN");
    }
  }
}

void nav_start_task() {
  if (!g_ready) return;
  portENTER_CRITICAL(&g_mux);
  g_st.len = g_follow.length();
  portEXIT_CRITICAL(&g_mux);
  xTaskCreatePinnedToCore(nav_task, "nav", 8192, nullptr, 3, nullptr, 1);
}

void nav_note(const char* m) { if (g_ready) set_msg(m); }

int nav_cfg_log_mode()    { return (int)C.log_mode; }
int nav_cfg_writer_core() { return C.writer_core >= 1 ? 1 : 0; }
int nav_cfg_cmd_hold_ms() { return (int)C.cmd_hold_ms; }
float nav_cfg_odom_floor() { return C.odom_floor; }
float nav_cfg_r_max()      { return C.r_max; }
int nav_cfg_particles()    { return C.particles; }
