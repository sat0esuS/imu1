// 自律走行の閉ループ模擬（PC 上で実行）。nav_core の MCL と経路追従を、
// 地図の上の仮想ロボット・仮想レーダー・仮想ジャイロとつないで走らせる。
// nav_task.cpp と同じ手順（3 フレームごとに MCL、10 Hz で制御、向きはジャイロで先読み）。
//
//   g++ -O2 -std=c++17 -I../main sim.cpp ../main/nav_core.cpp -o sim
//   ./sim ../sdcard/map.bin ../sdcard/route.csv [seed] [kv] [kw] [out.csv]
//
// kv: 前進スティック 1% あたりの速度 [m/s/%]、kw: 旋回スティック 1% あたりの角速度 [deg/s/%]
// （S1 の実際の値は未測定。いくつか変えて、ゲインがどの範囲で動くかを見る）
#include "nav_core.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <random>

using namespace nav;

int main(int argc, char** argv) {
  const char* mapf = argc > 1 ? argv[1] : "../sdcard/map.bin";
  const char* routef = argc > 2 ? argv[2] : "../sdcard/route.csv";
  int seed = argc > 3 ? atoi(argv[3]) : 1;
  float kv = argc > 4 ? atof(argv[4]) : 0.012f;    // 15% → 0.18 m/s
  float kw = argc > 5 ? atof(argv[5]) : 1.5f;      // 20% → 30 deg/s
  const char* outf = argc > 6 ? argv[6] : nullptr;

  FILE* m = fopen(mapf, "rb");
  std::vector<uint8_t> mb; { uint8_t b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, m)) > 0) mb.insert(mb.end(), b, b + n); fclose(m); }
  LikelihoodField lf; parse_map_header(mb.data(), mb.size(), lf); lf.dist_cm = mb.data() + MAP_HEADER_SIZE;
  std::vector<float> rx, ry;
  { FILE* f = fopen(routef, "r"); char line[96]; while (fgets(line, sizeof line, f)) { float x, y; if (sscanf(line, "%f,%f", &x, &y) == 2) { rx.push_back(x); ry.push_back(y); } } fclose(f); }

  std::mt19937 g(seed);
  std::normal_distribution<float> N01(0, 1);
  std::uniform_real_distribution<float> U(0, 1);
  const float PI = 3.14159265f;

  auto occ = [&](float x, float y) { return lf.query(x, y) < 0.005f; };
  auto ray = [&](float x, float y, float a, float rmax) {
    for (float r = 0.05f; r < rmax; r += 0.02f) if (occ(x + r * cosf(a), y + r * sinf(a))) return r;
    return -1.0f;
  };

  // 真の状態（出発点から少しずらす）
  float X = rx[0] + 0.05f * N01(g), Y = ry[0] + 0.05f * N01(g);
  float TH = atan2f(ry[1] - ry[0], rx[1] - rx[0]) + 3 * PI / 180 * N01(g);
  float V = 0, Wd = 0;              // 実際の速度 [m/s]、角速度 [deg/s]（指令に遅れて追従）
  const float tau = 0.4f;           // 一次遅れ [s]
  const float dead = 0.3f;          // 無駄時間 [s]

  MclParams mp;
  std::vector<float> P(3 * mp.n), T(3 * mp.n), W(mp.n);
  Mcl mcl; mcl.init(&lf, mp, P.data(), T.data(), W.data(), seed * 101u + 7);
  float init_deg = atan2f(ry[1] - ry[0], rx[1] - rx[0]) * 180 / PI;
  mcl.reset_particles({rx[0], ry[0], init_deg * PI / 180}, 0.2f, 0.2f, 8 * PI / 180);
  PathFollower pf; pf.set_route(rx, ry);
  FollowParams fp; pf.prm = fp;

  const double dt = 0.001;
  double t = 0, next_frame = 0, next_ctrl = 0;
  int nfr = 0;
  std::vector<ScanPoint> buf;
  double yaw_imu = 0, yaw_last_step = 0, yaw_at_pose = 0, t_last_step = -1;
  float bias = 0.1f;               // 推定しきれなかったバイアス [deg/s]
  std::vector<std::pair<double, std::pair<float, float>>> cmdq;   // 無駄時間用
  float cmd_vx = 0, cmd_wz = 0;
  FollowOut fo;
  const double settle = 2.0;
  double max_cross = 0, sum_cross = 0; int nc = 0;
  bool done = false;
  FILE* out = outf ? fopen(outf, "w") : nullptr;
  if (out) fprintf(out, "t,x,y,th,ex,ey,eth,cmd_vx,cmd_wz\n");

  while (t < 200 && !done) {
    // ---- 指令を無駄時間だけ遅らせてロボットへ
    float vx_now = 0, wz_now = 0;
    for (auto& c : cmdq) if (c.first <= t - dead) { vx_now = c.second.first; wz_now = c.second.second; }
    while (cmdq.size() > 1 && cmdq[1].first <= t - dead) cmdq.erase(cmdq.begin());
    float v_tgt = kv * vx_now;
    float w_tgt = -kw * wz_now;                     // S-BUS の旋回スティック + は右回り
    V += (v_tgt - V) * dt / tau;
    Wd += (w_tgt - Wd) * dt / tau;
    TH += Wd * PI / 180 * dt;
    X += V * cosf(TH) * dt; Y += V * sinf(TH) * dt;
    if (occ(X, Y)) { printf("seed %d: hit wall at t=%.1f\n", seed, t); break; }
    yaw_imu += (Wd + bias + 0.2f * N01(g)) * dt;   // ジャイロ（雑音とバイアスの残り）

    // ---- 15 Hz のレーダー
    if (t >= next_frame) {
      next_frame += 0.0667;
      int k = 3 + g() % 5;
      for (int i = 0; i < k; i++) {
        float a = (U(g) - 0.5f) * 2.0f;             // ±57°
        float r = ray(X, Y, TH + a, 6.0f);
        if (r < 0) continue;
        ScanPoint p;
        p.r = r + 0.04f * N01(g); p.th = a + 0.03f * N01(g);
        p.snr = 12 + 15 * U(g); p.doppler = -V * cosf(a) + 0.02f * N01(g);
        buf.push_back(p);
      }
      if (U(g) < 0.3f) {                             // ゴースト点
        ScanPoint p{1.0f + 4 * U(g), (U(g) - 0.5f) * 2, 10 + 5 * U(g), 0.3f * N01(g)};
        buf.push_back(p);
      }
      if (++nfr >= 3) {                              // ---- MCL（nav_task と同じ）
        float dyaw = (float)((yaw_imu - bias - yaw_last_step) * PI / 180);
        float stepdt = t_last_step > 0 ? (float)(t - t_last_step) : 0.2f;
        VelEst ve = estimate_velocity(buf, 0.61f, 50, 0.06f, 4, g());
        float vv = ve.ok ? ve.vx : 0;
        mcl.update_particles(vv * stepdt, dyaw);
        if (!buf.empty()) mcl.calculate_weights(buf);
        mcl.estimate_robot_pose();
        mcl.resample_particles();
        yaw_last_step = yaw_imu - bias; yaw_at_pose = yaw_imu - bias;
        t_last_step = t; buf.clear(); nfr = 0;
        bias -= 0.0f;
      }
    }
    // ---- 10 Hz の制御
    if (t >= next_ctrl) {
      next_ctrl += 0.1;
      Pose e = mcl.pose();
      if (t > settle) {
        Pose p{e.x, e.y, (float)(e.yaw + (yaw_imu - bias - yaw_at_pose) * PI / 180)};
        fo = pf.step(p, 0.1f);
        if (fo.done) { cmd_vx = cmd_wz = 0; done = true; }
        else { cmd_vx = fo.vx_pct; cmd_wz = fo.wz_pct; }
        cmdq.push_back({t, {cmd_vx, cmd_wz}});
        // 真の位置の経路からの距離
        float best = 1e9;
        for (size_t i = 1; i < rx.size(); i++) {
          float vx = rx[i] - rx[i - 1], vy = ry[i] - ry[i - 1], L2 = vx * vx + vy * vy;
          float u = fminf(fmaxf(((X - rx[i - 1]) * vx + (Y - ry[i - 1]) * vy) / L2, 0), 1);
          best = fminf(best, hypotf(X - rx[i - 1] - u * vx, Y - ry[i - 1] - u * vy));
        }
        max_cross = fmax(max_cross, best); sum_cross += best; nc++;
      }
      if (out) fprintf(out, "%.2f,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%.1f,%.1f\n", t, X, Y, TH, e.x, e.y, e.yaw, cmd_vx, cmd_wz);
    }
    t += dt;
  }
  float d_end = hypotf(X - rx.back(), Y - ry.back());
  Pose e = mcl.pose();
  printf("seed %d kv %.3f kw %.1f: %s t=%.1fs  end err %.2f m (est-true %.2f m)  route dev mean %.2f max %.2f m\n",
         seed, kv, kw, done ? "GOAL" : "NOT DONE", t, d_end, hypotf(e.x - X, e.y - Y),
         nc ? sum_cross / nc : 0, max_cross);
  if (out) fclose(out);
  return done ? 0 : 2;
}
