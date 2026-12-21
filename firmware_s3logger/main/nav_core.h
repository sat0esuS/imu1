// nav_core -- レーダー MCL と経路追従（ESP-IDF に依存しない部分）
//
// pc/ の Python 実装をそのまま C++ に移したもの。PC 上でも同じコードをビルドして、
// 記録データで Python と結果を比べられる（test/ を参照）。
//
//   RadarFrameAssembler : バイト列 → フレーム → 2D スキャン（preprocess.py の parse_dat + to_scan）
//   estimate_velocity   : ドップラーから前進速度（egomotion.py）
//   Mcl                 : 尤度場 MCL（mcl.py。pyloc が土台）
//   PathFollower        : 経路（折れ線）に沿って走る指令を作る
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <vector>

namespace nav {

// ===================================================================== レーダー
struct ScanCfg {
  float range_bias = 0.16f;   // [m]   A-1 実測（preprocess.py RANGE_BIAS）
  float tilt_deg   = 3.58f;   // [deg] A-1 実測（preprocess.py TILT_DEG）
  float z_min = -0.5f;        // センサ高さ基準の水平帯 [m]
  float z_max = +0.5f;
  float r_min = 0.2f;         // これより近い点は捨てる
};

struct ScanPoint { float r, th, snr, doppler; };   // th: 前方 0、左が正 [rad]

struct RadarFrame {
  double t;                    // フレームの到着時刻 [s]（呼び出し側の時計）
  uint32_t frame;              // フレーム番号
  std::vector<ScanPoint> pts;  // 補正・フィルタ後の点
  int n_raw = 0;               // フィルタ前の点数
  int n_band = 0;              // 高さの帯に入った点数（r_min で捨てる前）
};

// USB で届いたバイト列を受け取り、完成したフレームを 1 つずつ返す。
// 時刻は pc/logger.py と同じ考え方（チャンク到着時刻から、そのチャンク内での位置ぶん戻す）
class RadarFrameAssembler {
 public:
  explicit RadarFrameAssembler(double bytes_per_sec = 92160.0) : bps_(bytes_per_sec) {}
  ScanCfg cfg;
  void reset();
  // 戻り値: このチャンクで完成したフレームの数。完成したフレームは out に足される
  int feed(const uint8_t* d, size_t n, double t_arrive, std::vector<RadarFrame>& out);

 private:
  double bps_;
  std::vector<uint8_t> buf_;
  uint64_t buf_start_ = 0, stream_pos_ = 0;
  bool have_t_ = false; double t_frame_ = 0;   // いま組み立て中のフレームの時刻
  bool parse(const uint8_t* f, size_t len, RadarFrame& out) const;
};

// ===================================================================== 自己速度
struct VelEst { float vx = 0; int n_inliers = 0; float ratio = 0; bool ok = false; };
// egomotion.py estimate_velocity（前進成分のみ、RANSAC）
VelEst estimate_velocity(const std::vector<ScanPoint>& pts, float v_max = 0.61f,
                         int n_iter = 50, float inlier_th = 0.06f, int min_points = 4,
                         uint32_t seed = 1);

// ===================================================================== 地図（尤度場）
struct LikelihoodField {
  int W = 0, H = 0;
  float ox = 0, oy = 0, res = 0.05f, max_dist = 1.5f;
  const uint8_t* dist_cm = nullptr;   // 各セルから最も近い壁までの距離 [cm]（max_dist で頭打ち）
  float query(float x, float y) const {
    int c = (int)((x - ox) / res), r = (int)((y - oy) / res);
    if (x < ox || y < oy || c >= W || r >= H) return max_dist;
    return dist_cm[(size_t)r * W + c] * 0.01f;
  }
};

// map.bin を読む（export_nav.py が書く）。buf は呼び出し側が確保して渡す
// 形式: "NAVMAP1\0" W(u32) H(u32) ox oy res max_dist (f32×4) dist_cm[W*H] (u8、行 = y)
bool parse_map_header(const uint8_t* hdr, size_t n, LikelihoodField& lf);
constexpr size_t MAP_HEADER_SIZE = 8 + 4 * 2 + 4 * 4;

// ===================================================================== MCL
struct MclParams {
  int n = 4000;
  float odom_noise1 = 20.0f, odom_noise2 = 0.5f, odom_noise3 = 2.0f, odom_noise4 = 0.3f;
  float odom_floor_fw = 0.12f;          // 前進方向ノイズの下限 [m]
  float meas_var = 0.01f;               // 観測分散 [m^2]
  float meas_resolution = 0.1f;
  float z_hit = 0.9f, z_rand = 0.1f;
  float meas_floor = -1;                // <0 なら 1/max_dist
  bool use_snr = true;
  float resample_threshold = 0.5f;
};

struct Pose { float x, y, yaw; };

class Mcl {
 public:
  // particles: 3*n 個の float、tmp: 3*n 個の float、weights: n 個の float を呼び出し側が用意する
  void init(const LikelihoodField* lf, const MclParams& p, float* particles, float* tmp,
            float* weights, uint32_t seed = 12345);
  void reset_particles(Pose center, float sx, float sy, float syaw);
  void update_particles(float delta_dist, float delta_yaw);         // 動作モデル
  void calculate_weights(const std::vector<ScanPoint>& pts);        // 観測モデル
  void estimate_robot_pose();
  bool resample_particles();                                        // 撒き直したら true
  Pose pose() const { return pose_; }
  float ess() const { return ess_; }
  void spread(float* sxy, float* sth) const;
  const float* particles() const { return p_; }
  int n() const { return prm_.n; }

 private:
  const LikelihoodField* lf_ = nullptr;
  MclParams prm_;
  float *p_ = nullptr, *tmp_ = nullptr, *w_ = nullptr;
  Pose pose_{0, 0, 0};
  float ess_ = 0;
  float logp_[256];   // 距離 [cm] → 1 点の対数確率（観測モデルを前計算した表）
  uint64_t rng_ = 1;
  bool has_spare_ = false;
  float spare_ = 0;
  float uniform();
  float normal();
};

// ===================================================================== 経路追従
struct FollowParams {
  float vx_pct = 15.0f;        // 直進時のスティック量 [%]
  float kp_pct_per_deg = 0.6f; // 向きのずれ 1° あたりの旋回スティック量 [%]
  float wz_max_pct = 25.0f;    // 旋回スティック量の上限 [%]
  float lookahead = 0.8f;      // 目標点を経路上でどれだけ先に取るか [m]
  float turn_in_place_deg = 45.0f;  // 向きのずれがこれを超えたら止まって旋回
  float goal_tol = 0.30f;      // 終点からこの距離以内で到着 [m]
  float ramp_pct_per_s = 15.0f;     // 前進スティック量の変化の上限
  float wz_sign = -1.0f;       // 左回り指令 → S-BUS 旋回スティックの符号（+ が右回りなら -1）
};

struct FollowOut {
  float vx_pct = 0, wz_pct = 0;   // S-BUS に出す値
  float alpha_deg = 0;            // 目標点の方向と今の向きの差（左が正）
  float s = 0;                    // 経路上の進み具合 [m]
  float cross = 0;                // 経路からの横ずれ [m]（左が正）
  bool done = false;
};

class PathFollower {
 public:
  FollowParams prm;
  void set_route(const std::vector<float>& xs, const std::vector<float>& ys);
  void reset() { s_ = 0; vx_prev_ = 0; }
  FollowOut step(Pose p, float dt);
  float length() const { return cum_.empty() ? 0 : cum_.back(); }
  int n_points() const { return (int)x_.size(); }

 private:
  std::vector<float> x_, y_, cum_;
  float s_ = 0, vx_prev_ = 0;
  void point_at(float s, float* px, float* py) const;
};

float wrap_pi(float a);

}  // namespace nav
