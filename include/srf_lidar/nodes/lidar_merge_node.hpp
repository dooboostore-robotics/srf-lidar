#pragma once

// lidar_merge: 2D 라이다 여럿 (앞 · 뒤 …) 의 LaserScan 을 TF 로 한 프레임 · 한 시각에 모아 하나로 낸다. 3D 라이다 (PointCloud2) 는 srf-point-cloud 의 point_cloud_merge 로.
//   스캔 하나만 받는 곳 (화면 · scan 을 읽는 노드) 을 위한 것이다. 합친 스캔의 원점은 output_frame 하나라 광선이 실제 라이다 자리에서 나가지 않는다:
//   costmap · collision_monitor 는 라이다를 따로 받고 (observation_sources), cartographer (지도 만들기 · 위치 잡기) 에도 쓰지 않는다.
//
//   묶음: 스캔은 시각이 가장 가까운 (timeout_sec 안) 묶음 — 그 입력이 아직 없는 — 에 들고, 없으면 새 묶음을 연다. 입력이 다 온 묶음만 낸다.
//     하나라도 빠지면 그 묶음은 버린다: 남은 것만 내면 빈 각이 "비었다" 로 읽힌다. 이미 낸 시각보다 이른 스캔도 버린다 (크게 이르면 — 녹화를 다시 틂 · 시계 맞추기 — 처음부터 다시).
//   기준 시각 = 묶음에서 가장 늦은 스캔 시각. 움직임 보정 (fixed_frame 이 있으면): 스캔마다 자기 시각의 자기 프레임 → fixed_frame → 기준 시각의
//     output_frame. TF 가 아직 그 시각까지 안 왔으면 timeout_sec 까지 다시 해 보고, 그래도 없으면 그 묶음은 버린다.
//     한 바퀴 안의 움직임은 못 고친다 (LaserScan 에 time_increment · scan_time 이 없다).
//   각: 점마다 output_frame 원점에서 본 가장 가까운 칸. 한 칸에 여럿이면 가까운 것, 없으면 inf. 높이는 버린다 (평면에 내린다).
//
//   받는 것   input_topics 의 LaserScan · TF
//   내는 것   <output_topic> LaserScan — frame <output_frame>, stamp = 기준 시각, intensities 는 비운다
//             diagnostics — 합친 것 하나 (빈도 · 버린 묶음) + 입력마다 하나 (빈도 · 빠진 묶음). 끊긴 입력은 WARN
//
// Parameters (defaults; body_* · timeout_sec · enable_scan · diagnostics_period 말고는 읽기 전용):
//   input_topics (필수, 문자열 목록), output_topic "merged/scan" ("scan" 이면 costmap · collision_monitor 의 기본 입력에 저절로 들어간다),
//   output_frame "base_link", fixed_frame "odom" ("" = 움직임 보정 없이 스캔마다 자기 시각의 TF 로만), timeout_sec 0.1, enable_scan true,
//   angle_min -π, angle_max π, angle_increment π/180 (rad), range_min 0.0, range_max 0.0 (m, 0 = 입력의 range_max + 붙은 자리까지의 거리 중 가장 큰 것),
//   body_filter false, body_box [] (x_min, x_max, y_min, y_max — output_frame 에서, 이 안의 점은 로봇 몸), diagnostics_period 1.0 (s)
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_lidar {

class LidarMergeNode final : public srf_engine::Node {
 public:
  explicit LidarMergeNode(srf_engine::Context& context, std::string name = "lidar_merge", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~LidarMergeNode() override;

 private:
  struct Input {
    std::string topic;
    std::uint64_t received = 0, misses = 0;
    std::uint64_t received_at_report = 0;  // 지난 diagnostics 때의 received (빈도)
    std::string tf_error{};                // 지난 diagnostics 뒤의 마지막 TF 실패
  };
  struct Group {  // 한 시각의 묶음
    double stamp = 0.0;   // 처음 든 스캔 시각 (짝 찾기)
    double opened = 0.0;  // 연 노드 시각 (timeout)
    std::vector<std::optional<srf_engine::msgs::LaserScan>> scans;  // 입력마다
    [[nodiscard]] bool complete() const;
  };

  void on_scan(std::size_t input, const srf_engine::msgs::LaserScan& scan);
  // 다 온 묶음을 시각 차례로 내고, 채워질 수 없는 묶음을 버린다
  void publish_ready();
  void drop_front();
  // nullopt = TF 가 모자라다 (까닭은 입력의 tf_error)
  std::optional<srf_engine::msgs::LaserScan> merge(const Group& group);
  void publish_diagnostics();

  std::string output_topic_, output_frame_, fixed_frame_;
  double angle_min_ = 0.0, angle_increment_ = 0.0, range_min_ = 0.0, range_max_ = 0.0;
  std::size_t beams_ = 0;
  bool full_circle_ = false;
  srf_engine::Parameter<double> timeout_;
  srf_engine::Parameter<bool> body_filter_;
  srf_engine::Parameter<std::vector<double>> body_box_;
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  srf_engine::Publisher<srf_engine::msgs::LaserScan> publisher_;

  // 콜백은 노드의 strand 에서 차례로 돈다 — 잠금이 없다
  std::vector<Input> inputs_;
  std::deque<Group> groups_;               // 시각 차례
  std::optional<double> published_stamp_;  // 마지막으로 낸 기준 시각
  double reported_at_ = -1.0;
  std::uint64_t published_ = 0, published_at_report_ = 0, dropped_ = 0;
  bool warned_ = false;

  srf_engine::Timer timer_, diagnostics_timer_;
  std::vector<srf_engine::Subscription<srf_engine::msgs::LaserScan>> subscriptions_;  // 마지막: 먼저 끊긴다
};

}  // namespace srf_lidar
