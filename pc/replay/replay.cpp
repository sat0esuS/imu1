// replay -- CoreS3 の記録（.dat / _frames.csv / _imu.csv）を、実機と同じ nav_core.cpp の MCL に流し直す
//
// 実機（nav_task.cpp）と同じ手順：
//   ・ジャイロ Z を積分してヨー角（バイアスは SETTLE に入る前の calib_s 秒の平均）
//   ・3 フレーム（0.2 秒）ごとに：ドップラーで前進速度 → 動作モデル → 観測モデル → 推定 → リサンプル
//   ・MCL は実機の nav.csv で state=3（SETTLE）が始まった時刻から、state=4（RUN）が終わる時刻まで
// 実機とちがうところ：乱数の種、処理の遅れ（PC は全フレームを遅れなく使う）。経路追従はしない
// （ロボットは記録どおりに動いたので、推定だけを比べる）。
//
// 使い方: replay <.dat> <_frames.csv> <_imu.csv> <_nav.csv> <map.bin> <out.csv> [key=value ...]
//   key 名は nav.cfg と同じにしてある（odom_floor, r_max, particles, z_min, z_max）
//   key: particles odom1 odom2 odom3 odom4 odom_floor(=floor_fw) meas_var z_hit z_rand use_snr z_min z_max
//        seed v_inlier frames_per_step gyro_sign init_sx init_sy init_syaw vscale r_max
#include "nav_core.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
using namespace nav;

static std::vector<std::vector<double>> read_csv(const char* path) {
  std::vector<std::vector<double>> rows;
  FILE* f = fopen(path, "r");
  if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(1); }
  char line[512];
  if (!fgets(line, sizeof line, f)) { fclose(f); return rows; }  // ヘッダ
  while (fgets(line, sizeof line, f)) {
    std::vector<double> r;
    char* p = line;
    while (*p) {
      char* e; double v = strtod(p, &e);
      if (e == p) break;
      r.push_back(v);
      p = e; if (*p == ',') p++;
    }
    if (!r.empty()) rows.push_back(r);
  }
  fclose(f);
  return rows;
}

int main(int argc, char** argv) {
  if (argc < 7) { fprintf(stderr, "usage: replay <dat> <frames.csv> <imu.csv> <nav.csv> <map.bin> <out.csv> [k=v]\n"); return 1; }
  const char *dat = argv[1], *frs = argv[2], *imus = argv[3], *navs = argv[4], *mapp = argv[5], *outp = argv[6];
  MclParams mp; ScanCfg sc;
  unsigned seed = 1; float v_inlier = 0.06f; int fps = 3; float gyro_sign = 1;
  float isx = 0.2f, isy = 0.2f, isyaw = 8.0f, v_max = 0.61f, calib_s = 3;
  float vscale = 1.0f, r_max = 99.0f;
  for (int i = 7; i < argc; i++) {
    char k[64]; float v;
    if (sscanf(argv[i], "%63[^=]=%f", k, &v) != 2) continue;
    std::string s(k);
    if (s == "particles") mp.n = (int)v;
    else if (s == "odom1") mp.odom_noise1 = v; else if (s == "odom2") mp.odom_noise2 = v;
    else if (s == "odom3") mp.odom_noise3 = v; else if (s == "odom4") mp.odom_noise4 = v;
    else if (s == "floor_fw" || s == "odom_floor") mp.odom_floor_fw = v; else if (s == "meas_var") mp.meas_var = v;
    else if (s == "z_hit") mp.z_hit = v; else if (s == "z_rand") mp.z_rand = v;
    else if (s == "use_snr") mp.use_snr = v != 0; else if (s == "resample") mp.resample_threshold = v;
    else if (s == "z_min") sc.z_min = v; else if (s == "z_max") sc.z_max = v; else if (s == "r_min") sc.r_min = v;
    else if (s == "seed") seed = (unsigned)v; else if (s == "v_inlier") v_inlier = v;
    else if (s == "frames_per_step") fps = (int)v; else if (s == "gyro_sign") gyro_sign = v;
    else if (s == "init_sx") isx = v; else if (s == "init_sy") isy = v; else if (s == "init_syaw") isyaw = v;
    else if (s == "vscale") vscale = v;
    else if (s == "r_max") r_max = v;
    else fprintf(stderr, "unknown key %s\n", k);
  }

  // ---- 地図
  FILE* f = fopen(mapp, "rb");
  uint8_t hdr[MAP_HEADER_SIZE];
  if (fread(hdr, 1, sizeof hdr, f) != sizeof hdr) { fprintf(stderr, "bad map\n"); return 1; }
  LikelihoodField lf;
  if (!parse_map_header(hdr, sizeof hdr, lf)) { fprintf(stderr, "bad map\n"); return 1; }
  std::vector<uint8_t> cells((size_t)lf.W * lf.H);
  if (fread(cells.data(), 1, cells.size(), f) != cells.size()) { fprintf(stderr, "bad map\n"); return 1; }
  fclose(f);
  lf.dist_cm = cells.data();

  // ---- 実機の状態の時刻
  auto nav = read_csv(navs);
  double t_settle = -1, t_end = -1;
  for (auto& r : nav) {
    if (r[1] >= 3 && t_settle < 0) t_settle = r[0];
    if (r[1] == 3 || r[1] == 4) t_end = r[0];
  }
  t_settle -= 0.2;   // nav.csv の最初の行は SETTLE に入って最初の更新（3 フレーム後）

  // ---- レーダー：フレームを組み立てる
  auto fr = read_csv(frs);
  FILE* fd = fopen(dat, "rb");
  RadarFrameAssembler as; as.cfg = sc;
  std::vector<RadarFrame> frames;
  std::vector<uint8_t> buf;
  for (auto& r : fr) {
    size_t n = (size_t)r[2];
    buf.resize(n);
    if (fread(buf.data(), 1, n, fd) != n) break;
    as.feed(buf.data(), n, r[0], frames);
  }
  fclose(fd);

  // ---- IMU：ジャイロ Z [deg/s]
  auto imu = read_csv(imus);   // t_host,t_dev_us,gx,gy,gz,...
  double bias = 0; int nb = 0;
  for (auto& r : imu) if (r[0] >= t_settle - calib_s && r[0] < t_settle) { bias += r[4]; nb++; }
  bias = nb ? bias / nb : 0;
  size_t ii = 0; double yaw_deg = 0, tg = -1;
  auto yaw_until = [&](double t) {
    while (ii < imu.size() && imu[ii][0] <= t) {
      if (tg > 0) { double dt = std::min(std::max(imu[ii][0] - tg, 0.0), 0.02); yaw_deg += gyro_sign * (imu[ii][4] - bias) * dt; }
      tg = imu[ii][0]; ii++;
    }
    return yaw_deg;
  };

  // ---- MCL
  std::vector<float> P(3 * mp.n), T(3 * mp.n), W(mp.n);
  Mcl mcl; mcl.init(&lf, mp, P.data(), T.data(), W.data(), seed);
  mcl.reset_particles({0, 0, (float)M_PI / 2}, isx, isy, isyaw * (float)M_PI / 180);
  FILE* fo = fopen(outp, "w");
  fprintf(fo, "t,x,y,yaw,spread,ess,v,v_ok,dist,npts,gyaw\n");
  const double yaw0 = yaw_until(t_settle);
  std::vector<ScanPoint> step, mstep; int nsf = 0;
  double t_last = -1, yaw_last = yaw0;
  for (auto& F : frames) {
    if (F.t < t_settle) { yaw_until(F.t); continue; }
    if (F.t > t_end + 0.05) break;
    step.insert(step.end(), F.pts.begin(), F.pts.end());
    if (++nsf < fps) continue;
    double yn = yaw_until(F.t);
    float dyaw = (float)((yn - yaw_last) * M_PI / 180);
    float dt = t_last > 0 ? (float)(F.t - t_last) : 0.2f;
    dt = std::min(std::max(dt, 0.05f), 1.0f);
    VelEst ve = estimate_velocity(step, v_max, 50, v_inlier, 4, (uint32_t)(F.frame * 2654435761u) | 1);
    float v = ve.ok ? ve.vx * vscale : 0.0f;
    mcl.update_particles(v * dt, dyaw);
    // 実機（nav_task.cpp）と同じ：観測には r_max より近い点だけ、速度は全部の点
    mstep.clear();
    for (auto& q : step) if (q.r <= r_max) mstep.push_back(q);
    if (!mstep.empty()) mcl.calculate_weights(mstep);
    mcl.estimate_robot_pose();
    mcl.resample_particles();
    float sxy, sth; mcl.spread(&sxy, &sth);
    Pose p = mcl.pose();
    fprintf(fo, "%.4f,%.4f,%.4f,%.5f,%.4f,%.0f,%.3f,%d,%.4f,%d,%.5f\n", F.t, p.x, p.y, p.yaw, sxy, mcl.ess(), ve.vx, ve.ok ? 1 : 0, v * dt, (int)mstep.size(), M_PI / 2 + (yn - yaw0) * M_PI / 180);
    step.clear(); nsf = 0; t_last = F.t; yaw_last = yn;
  }
  fclose(fo);
  fprintf(stderr, "frames %zu  settle %.2f end %.2f bias %.3f\n", frames.size(), t_settle, t_end, bias);
  return 0;
}
