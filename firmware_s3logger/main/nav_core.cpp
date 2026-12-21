#include "nav_core.h"
#include <math.h>
#include <string.h>
#include <algorithm>

namespace nav {

static const uint8_t MAGIC[8] = {0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07};
static constexpr float PI_F = 3.14159265358979f;

float wrap_pi(float a) {
  while (a > PI_F) a -= 2 * PI_F;
  while (a < -PI_F) a += 2 * PI_F;
  return a;
}

// ===================================================================== レーダー
void RadarFrameAssembler::reset() {
  buf_.clear();
  buf_start_ = stream_pos_ = 0;
  have_t_ = false;
}

int RadarFrameAssembler::feed(const uint8_t* d, size_t n, double t, std::vector<RadarFrame>& out) {
  const uint64_t chunk_start = stream_pos_;
  stream_pos_ += n;
  buf_.insert(buf_.end(), d, d + n);
  int made = 0;
  while (true) {
    if (!have_t_) {
      auto it = std::search(buf_.begin(), buf_.end(), MAGIC, MAGIC + 8);
      if (it == buf_.end()) {          // マジックワードがまだ無い。境目で切れた分だけ残す
        if (buf_.size() > 7) {
          buf_start_ += buf_.size() - 7;
          buf_.erase(buf_.begin(), buf_.end() - 7);
        }
        break;
      }
      size_t i = it - buf_.begin();
      buf_start_ += i;
      buf_.erase(buf_.begin(), it);
      // フレーム先頭の到着時刻 = チャンク到着時刻 − 先頭より後ろのバイトを送るのにかかった時間
      if (buf_start_ >= chunk_start) t_frame_ = t - (double)(stream_pos_ - buf_start_) / bps_;
      else                           t_frame_ = t;   // 前のチャンクで既に届いていた（近似）
      have_t_ = true;
    }
    if (buf_.size() < 40) break;
    uint32_t tl;
    memcpy(&tl, &buf_[12], 4);
    if (tl < 40 || tl > 65536) {        // 壊れたヘッダ。マジックワードを捨てて探し直す
      buf_start_ += 8;
      buf_.erase(buf_.begin(), buf_.begin() + 8);
      have_t_ = false;
      continue;
    }
    if (buf_.size() < tl) break;
    RadarFrame f;
    f.t = t_frame_;
    if (parse(buf_.data(), tl, f)) { out.push_back(std::move(f)); made++; }
    buf_start_ += tl;
    buf_.erase(buf_.begin(), buf_.begin() + tl);
    have_t_ = false;
  }
  if (buf_.size() > 200000) reset();   // 念のため
  return made;
}

bool RadarFrameAssembler::parse(const uint8_t* f, size_t len, RadarFrame& out) const {
  uint32_t h[8];
  memcpy(h, f + 8, 32);
  out.frame = h[3];
  uint32_t nobj = h[5], ntlv = h[6];
  const uint8_t* P = nullptr;
  const uint8_t* S = nullptr;
  size_t tp = 40;
  for (uint32_t k = 0; k < ntlv; k++) {
    if (tp + 8 > len) return false;
    uint32_t type, l;
    memcpy(&type, f + tp, 4);
    memcpy(&l, f + tp + 4, 4);
    if (tp + 8 + l > len) return false;
    if (type == 1 && nobj && l >= nobj * 16) P = f + tp + 8;
    if (type == 7 && nobj && l >= nobj * 4) S = f + tp + 8;
    tp += 8 + l;
  }
  out.n_raw = P ? (int)nobj : 0;
  if (!P) return true;   // 点が 0 個のフレームも 1 フレームとして返す
  const float ct = cosf(-cfg.tilt_deg * PI_F / 180), st = sinf(-cfg.tilt_deg * PI_F / 180);
  for (uint32_t i = 0; i < nobj; i++) {
    float v[4];
    memcpy(v, P + i * 16, 16);
    float x = v[0], y = v[1], z = v[2];
    float r3 = sqrtf(x * x + y * y + z * z);
    float sc = r3 > 1e-6f ? (r3 - cfg.range_bias) / r3 : 0.0f;   // 距離バイアス
    x *= sc; y *= sc; z *= sc;
    float y2 = y * ct - z * st, z2 = y * st + z * ct;           // 仰角チルト
    if (z2 < cfg.z_min || z2 > cfg.z_max) continue;             // 高さの帯
    out.n_band++;
    float r = hypotf(x, y2);
    if (r <= cfg.r_min) continue;
    ScanPoint p;
    p.r = r;
    p.th = atan2f(-x, y2);                                      // 前方 0、左が正
    if (S) { int16_t s; memcpy(&s, S + i * 4, 2); p.snr = s * 0.1f; }
    else   p.snr = 20.0f;
    p.doppler = v[3];
    out.pts.push_back(p);
  }
  return true;
}

// ===================================================================== 自己速度
VelEst estimate_velocity(const std::vector<ScanPoint>& pts, float v_max, int n_iter,
                         float inlier_th, int min_points, uint32_t seed) {
  VelEst e;
  const int n = (int)pts.size();
  if (n < min_points) return e;
  uint32_t s = seed ? seed : 1;
  auto rnd = [&]() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; };
  // v_d = -v cos θ  →  a = -cos θ
  int best = -1; float bestv = 0;
  for (int it = 0; it < n_iter; it++) {
    int i = rnd() % n, j = rnd() % n;
    if (i == j) j = (j + 1) % n;
    float ai = -cosf(pts[i].th), aj = -cosf(pts[j].th);
    float den = ai * ai + aj * aj;
    if (den < 1e-9f) continue;
    float v = (ai * pts[i].doppler + aj * pts[j].doppler) / den;
    int cnt = 0;
    for (int k = 0; k < n; k++) if (fabsf(-cosf(pts[k].th) * v - pts[k].doppler) < inlier_th) cnt++;
    if (cnt > best) { best = cnt; bestv = v; }
  }
  if (best < min_points) return e;
  float num = 0, den = 0; int cnt = 0;   // インライアで再推定
  for (int k = 0; k < n; k++) {
    float a = -cosf(pts[k].th);
    if (fabsf(a * bestv - pts[k].doppler) < inlier_th) { num += a * pts[k].doppler; den += a * a; cnt++; }
  }
  if (den < 1e-9f) return e;
  e.vx = num / den;
  e.n_inliers = cnt;
  e.ratio = (float)cnt / n;
  e.ok = e.ratio > 0.5f && fabsf(e.vx) < v_max * 0.8f;
  return e;
}

// ===================================================================== 地図
bool parse_map_header(const uint8_t* hdr, size_t n, LikelihoodField& lf) {
  if (n < MAP_HEADER_SIZE || memcmp(hdr, "NAVMAP1", 7) != 0) return false;
  uint32_t W, H; float f[4];
  memcpy(&W, hdr + 8, 4); memcpy(&H, hdr + 12, 4); memcpy(f, hdr + 16, 16);
  if (W == 0 || H == 0 || W > 4000 || H > 4000) return false;
  lf.W = (int)W; lf.H = (int)H; lf.ox = f[0]; lf.oy = f[1]; lf.res = f[2]; lf.max_dist = f[3];
  return true;
}

// ===================================================================== MCL
float Mcl::uniform() {   // xorshift64*
  rng_ ^= rng_ >> 12; rng_ ^= rng_ << 25; rng_ ^= rng_ >> 27;
  return ((rng_ * 2685821657736338717ULL) >> 40) * (1.0f / 16777216.0f);
}
float Mcl::normal() {    // Box-Muller（1 回で 2 個作れるので、2 個目は次の呼び出しに回す）
  if (has_spare_) { has_spare_ = false; return spare_; }
  float u1 = uniform(), u2 = uniform();
  if (u1 < 1e-7f) u1 = 1e-7f;
  float r = sqrtf(-2.0f * logf(u1)), a = 2 * PI_F * u2;
  spare_ = r * sinf(a); has_spare_ = true;
  return r * cosf(a);
}

void Mcl::init(const LikelihoodField* lf, const MclParams& p, float* particles, float* tmp,
               float* weights, uint32_t seed) {
  lf_ = lf; prm_ = p; p_ = particles; tmp_ = tmp; w_ = weights;
  rng_ = seed ? seed : 1;
  // 観測モデルを距離 [cm] ごとに前計算（mcl.py calculate_weights と同じ式）
  const float var = prm_.meas_var;
  const float norm = 1.0f / sqrtf(2.0f * PI_F * var);
  const float floor_ = prm_.meas_floor > 0 ? prm_.meas_floor : 1.0f / lf->max_dist;
  for (int k = 0; k < 256; k++) {
    float d = std::min(k * 0.01f, lf->max_dist);
    float g = norm * expf(-0.5f * d * d / (2.0f * var));   // 分母 2*(2var) は原典のまま
    float pr = prm_.z_hit * g + prm_.z_rand * floor_;
    pr = std::min(pr * prm_.meas_resolution, 1.0f);
    logp_[k] = logf(std::max(pr, 1e-30f));
  }
}

void Mcl::reset_particles(Pose c, float sx, float sy, float syaw) {
  pose_ = c;
  const int N = prm_.n;
  for (int i = 0; i < N; i++) {
    p_[3 * i]     = c.x + sx * normal();
    p_[3 * i + 1] = c.y + sy * normal();
    p_[3 * i + 2] = wrap_pi(c.yaw + syaw * normal());
    w_[i] = 1.0f / N;
  }
  ess_ = (float)N;
}

void Mcl::update_particles(float dd, float dy) {
  float s_d = prm_.odom_noise1 * dd * dd + prm_.odom_noise2 * dy * dy;
  float s_y = prm_.odom_noise3 * dd * dd + prm_.odom_noise4 * dy * dy;
  s_d = std::max(std::max(s_d, prm_.odom_floor_fw), 1e-12f);
  s_y = std::max(s_y, 1e-12f);
  for (int i = 0; i < prm_.n; i++) {
    float d = dd + s_d * normal();
    float y = dy + s_y * normal();
    float th = p_[3 * i + 2];
    p_[3 * i]     += d * cosf(th);
    p_[3 * i + 1] += d * sinf(th);
    p_[3 * i + 2] = wrap_pi(th + y);
  }
}

void Mcl::calculate_weights(const std::vector<ScanPoint>& pts) {
  const int M = (int)pts.size();
  if (M == 0) return;
  const int N = prm_.n;
  // 点ごとの重み（SNR が高い点ほど強く効く）。合計 1 に正規化
  std::vector<float> wp(M), px(M), py(M);
  float ws = 0;
  for (int j = 0; j < M; j++) {
    wp[j] = prm_.use_snr ? 1.0f / (1.0f + expf(-(pts[j].snr - 13.0f) / 1.6f)) : 1.0f;
    ws += wp[j];
    px[j] = pts[j].r * cosf(pts[j].th);
    py[j] = pts[j].r * sinf(pts[j].th);
  }
  for (int j = 0; j < M; j++) wp[j] /= std::max(ws, 1e-12f);

  const LikelihoodField& lf = *lf_;
  const float inv = 1.0f / lf.res;
  const int far = std::min(255, (int)lrintf(lf.max_dist * 100));
  float Lmax = -1e30f;
  // まず対数尤度を tmp_ に入れる（tmp_ はリサンプル用の作業領域を借りる）
  for (int i = 0; i < N; i++) {
    const float x = p_[3 * i], y = p_[3 * i + 1], th = p_[3 * i + 2];
    const float c = cosf(th), s = sinf(th);
    float L = 0;
    for (int j = 0; j < M; j++) {
      float gx = x + c * px[j] - s * py[j];
      float gy = y + s * px[j] + c * py[j];
      float fx = (gx - lf.ox) * inv, fy = (gy - lf.oy) * inv;
      int k = far;
      if (fx >= 0 && fy >= 0) {
        int cc = (int)fx, rr = (int)fy;
        if (cc < lf.W && rr < lf.H) k = lf.dist_cm[(size_t)rr * lf.W + cc];
      }
      L += wp[j] * logp_[k];
    }
    tmp_[i] = L;
    if (L > Lmax) Lmax = L;
  }
  float sum = 0;   // ESP32-S3 は double がソフトウェア計算で遅いので float で足す
  for (int i = 0; i < N; i++) { w_[i] *= expf(tmp_[i] - Lmax); sum += w_[i]; }
  if (!(sum > 1e-30f)) {           // 全部潰れたら平らに戻す
    for (int i = 0; i < N; i++) w_[i] = 1.0f / N;
    ess_ = (float)N;
    return;
  }
  float sq = 0, inv_s = 1.0f / sum;
  for (int i = 0; i < N; i++) { w_[i] *= inv_s; sq += w_[i] * w_[i]; }
  ess_ = 1.0f / sq;
}

void Mcl::estimate_robot_pose() {
  float mx = 0, my = 0, dyaw = 0;
  const float prev = pose_.yaw;
  for (int i = 0; i < prm_.n; i++) {
    mx += p_[3 * i] * w_[i];
    my += p_[3 * i + 1] * w_[i];
    dyaw += wrap_pi(prev - p_[3 * i + 2]) * w_[i];
  }
  pose_.x = mx; pose_.y = my;
  pose_.yaw = wrap_pi(prev - dyaw);
}

bool Mcl::resample_particles() {
  const int N = prm_.n;
  if (ess_ > N * prm_.resample_threshold) return false;
  // 系統リサンプリング（原典は一様乱数の矢 N 本。等間隔の矢にしたほうがばらつきが小さい）
  const float step = 1.0f / N;
  float u = uniform() * step, c = w_[0];
  int k = 0;
  for (int i = 0; i < N; i++) {
    while (u > c && k < N - 1) c += w_[++k];
    tmp_[3 * i] = p_[3 * k]; tmp_[3 * i + 1] = p_[3 * k + 1]; tmp_[3 * i + 2] = p_[3 * k + 2];
    u += step;
  }
  memcpy(p_, tmp_, sizeof(float) * 3 * N);
  for (int i = 0; i < N; i++) w_[i] = 1.0f / N;
  ess_ = (float)N;
  return true;
}

void Mcl::spread(float* sxy, float* sth) const {
  float mx = 0, my = 0;
  for (int i = 0; i < prm_.n; i++) { mx += p_[3 * i] * w_[i]; my += p_[3 * i + 1] * w_[i]; }
  float v = 0, c = 0, s = 0;
  for (int i = 0; i < prm_.n; i++) {
    float dx = p_[3 * i] - mx, dy = p_[3 * i + 1] - my;
    v += w_[i] * (dx * dx + dy * dy);
    c += w_[i] * cosf(p_[3 * i + 2]);
    s += w_[i] * sinf(p_[3 * i + 2]);
  }
  *sxy = sqrtf(v);
  float R = std::max(hypotf(c, s), 1e-12f);
  *sth = sqrtf(std::max(-2.0f * logf(R), 0.0f));
}

// ===================================================================== 経路追従
void PathFollower::set_route(const std::vector<float>& xs, const std::vector<float>& ys) {
  x_ = xs; y_ = ys;
  cum_.assign(x_.size(), 0.0f);
  for (size_t i = 1; i < x_.size(); i++)
    cum_[i] = cum_[i - 1] + hypotf(x_[i] - x_[i - 1], y_[i] - y_[i - 1]);
  reset();
}

void PathFollower::point_at(float s, float* px, float* py) const {
  if (x_.empty()) { *px = *py = 0; return; }
  if (s <= 0) { *px = x_[0]; *py = y_[0]; return; }
  for (size_t i = 1; i < x_.size(); i++) {
    if (s <= cum_[i]) {
      float L = cum_[i] - cum_[i - 1];
      float u = L > 1e-6f ? (s - cum_[i - 1]) / L : 0;
      *px = x_[i - 1] + u * (x_[i] - x_[i - 1]);
      *py = y_[i - 1] + u * (y_[i] - y_[i - 1]);
      return;
    }
  }
  *px = x_.back(); *py = y_.back();
}

FollowOut PathFollower::step(Pose p, float dt) {
  FollowOut o;
  if (x_.size() < 2) { o.done = true; return o; }
  // 経路上で今いちばん近い点を、今の進み具合の前後だけで探す（廊下の別の区間に飛ばないように）
  const float lo = s_ - 0.5f, hi = s_ + 1.5f;
  float best_d = 1e9f, best_s = s_, best_cross = 0;
  for (size_t i = 1; i < x_.size(); i++) {
    if (cum_[i] < lo || cum_[i - 1] > hi) continue;
    float vx = x_[i] - x_[i - 1], vy = y_[i] - y_[i - 1];
    float L2 = vx * vx + vy * vy;
    if (L2 < 1e-9f) continue;
    float u = ((p.x - x_[i - 1]) * vx + (p.y - y_[i - 1]) * vy) / L2;
    u = std::min(std::max(u, 0.0f), 1.0f);
    float qx = x_[i - 1] + u * vx, qy = y_[i - 1] + u * vy;
    float d = hypotf(p.x - qx, p.y - qy);
    float s = cum_[i - 1] + u * sqrtf(L2);
    if (s < lo || s > hi) continue;
    if (d < best_d) {
      best_d = d; best_s = s;
      best_cross = (vx * (p.y - qy) - vy * (p.x - qx)) / sqrtf(L2);   // 左が正
    }
  }
  s_ = std::max(s_, best_s);   // 後戻りはしない
  o.s = s_;
  o.cross = best_cross;

  const float Ltot = cum_.back();
  const float d_end = hypotf(x_.back() - p.x, y_.back() - p.y);
  if (d_end < prm.goal_tol && s_ > Ltot - 1.0f) {
    o.done = true; vx_prev_ = 0;
    return o;
  }
  float tx, ty;
  point_at(std::min(s_ + prm.lookahead, Ltot), &tx, &ty);
  float alpha = wrap_pi(atan2f(ty - p.y, tx - p.x) - p.yaw);
  float alpha_deg = alpha * 180.0f / PI_F;
  o.alpha_deg = alpha_deg;

  float turn = std::min(std::max(prm.kp_pct_per_deg * alpha_deg, -prm.wz_max_pct), prm.wz_max_pct);
  float vt = 0;
  if (fabsf(alpha_deg) < prm.turn_in_place_deg) {
    vt = prm.vx_pct * cosf(alpha);
    float slow = d_end / 1.0f;                   // 終点の手前 1 m で減速
    if (s_ > Ltot - 1.5f) vt *= std::min(1.0f, std::max(0.4f, slow));
  }
  // 前進は少しずつ上げる。下げるのはすぐ
  float up = prm.ramp_pct_per_s * dt;
  vx_prev_ = vt > vx_prev_ ? std::min(vt, vx_prev_ + up) : vt;
  o.vx_pct = vx_prev_;
  o.wz_pct = prm.wz_sign * turn;
  return o;
}

}  // namespace nav
