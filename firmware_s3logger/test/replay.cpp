// 記録データ（.dat）を nav_core の MCL に流して軌跡を書き出す（PC 上で実行）。
// pc/run_mcl.py と同じ手順なので、Python の結果と比べて移植が正しいかを確かめられる。
//
//   g++ -O2 -std=c++17 -I../main replay.cpp ../main/nav_core.cpp -o replay
//   ./replay run.dat dtheta.csv map.bin X Y DEG SEED out.csv
//
// dtheta.csv : frame,dtheta（imu.dtheta_per_frame の出力。IMU を使わないなら "-"）
#include "nav_core.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <map>
#include <vector>
#include <chrono>
#include <string>

using namespace nav;

int main(int argc, char** argv) {
  if (argc < 9) { fprintf(stderr, "usage\n"); return 1; }
  FILE* f = fopen(argv[1], "rb");
  std::vector<uint8_t> dat;
  { uint8_t b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) dat.insert(dat.end(), b, b + n); fclose(f); }

  std::map<uint32_t, float> dth;
  if (std::string(argv[2]) != "-") {
    FILE* g = fopen(argv[2], "r"); char line[256]; fgets(line, sizeof line, g);
    unsigned fr; float v;
    while (fscanf(g, "%u,%f", &fr, &v) == 2) dth[fr] = v;
    fclose(g);
  }

  FILE* m = fopen(argv[3], "rb");
  std::vector<uint8_t> mb;
  { uint8_t b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, m)) > 0) mb.insert(mb.end(), b, b + n); fclose(m); }
  LikelihoodField lf;
  if (!parse_map_header(mb.data(), mb.size(), lf)) { fprintf(stderr, "bad map\n"); return 1; }
  lf.dist_cm = mb.data() + MAP_HEADER_SIZE;

  // バイト列を 64 バイトずつ流す（USB の転送単位に近い）
  RadarFrameAssembler as;
  std::vector<RadarFrame> frames;
  for (size_t p = 0; p < dat.size(); p += 64) {
    size_t n = std::min<size_t>(64, dat.size() - p);
    as.feed(&dat[p], n, (p + n) / 92160.0, frames);
  }
  // run_mcl.py の frames = 高さの帯に 1 点以上あったフレーム
  std::vector<RadarFrame*> fl;
  for (auto& fr : frames) if (fr.n_band > 0) fl.push_back(&fr);
  size_t npts = 0; for (auto* fr : fl) npts += fr->pts.size();
  fprintf(stderr, "frames %zu (with points %zu), points %zu\n", frames.size(), fl.size(), npts);

  MclParams prm;
  std::vector<float> P(3 * prm.n), T(3 * prm.n), W(prm.n);
  Mcl mcl;
  mcl.init(&lf, prm, P.data(), T.data(), W.data(), (uint32_t)atoi(argv[7]) * 7919u + 1);
  const float PI = 3.14159265f;
  mcl.reset_particles({(float)atof(argv[4]), (float)atof(argv[5]), (float)atof(argv[6]) * PI / 180}, 0.2f, 0.2f, 8 * PI / 180);

  FILE* o = fopen(argv[8], "w");
  fprintf(o, "x,y,yaw_rad,ess,spread_m,frame\n");
  const int step = 3;
  auto t0 = std::chrono::steady_clock::now();
  int nstep = 0;
  for (size_t i = 0; i + step < fl.size(); i += step) {
    std::vector<ScanPoint> sc;
    float rot = 0;
    for (int k = 0; k < step; k++) {
      sc.insert(sc.end(), fl[i + k]->pts.begin(), fl[i + k]->pts.end());
      auto it = dth.find(fl[i + k]->frame); if (it != dth.end()) rot += it->second;
    }
    if (sc.empty()) continue;
    VelEst e = estimate_velocity(sc, 0.61f, 50, 0.06f, 4, (uint32_t)i + 1);
    float dist = (e.ok ? e.vx : 0.0f) * step * 0.0667f;
    mcl.update_particles(dist, rot);
    mcl.calculate_weights(sc);
    mcl.estimate_robot_pose();
    mcl.resample_particles();
    Pose p = mcl.pose(); float sxy, sth; mcl.spread(&sxy, &sth);
    fprintf(o, "%.4f,%.4f,%.5f,%.1f,%.4f,%u\n", p.x, p.y, p.yaw, mcl.ess(), sxy, fl[i]->frame);
    nstep++;
  }
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  fclose(o);
  fprintf(stderr, "steps %d, %.2f ms/step on this PC\n", nstep, ms / nstep);
  return 0;
}
