// LidarMergeNode (lidar_merge): 앞 · 뒤 라이다의 스캔 → output_frame 하나 (기하 · 가까운 값), 움직임 보정, 끊긴 입력, 몸 상자
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_lidar/nodes/lidar_merge_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine;
using Params = std::map<std::string, ParamValue>;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr double kDegree = math::kPi / 180.0;

msgs::Transform pose(double x, double y, double yaw) {
  msgs::Transform t;
  t.translation = {x, y, 0.2};
  t.rotation = math::from_rpy(0.0, 0.0, yaw);
  return t;
}

struct Rig {
  std::shared_ptr<SimulatedTimeSource> clock = std::make_shared<SimulatedTimeSource>(10.0);
  Context context{[this] {
    Context::Options o;
    o.time_source = clock;
    return o;
  }()};
  Node io{context, "io"};
  srf_tf::StaticTransformBroadcaster statics{io};
  srf_tf::TransformBroadcaster tf{io};
  std::vector<msgs::LaserScan> out;
  std::vector<msgs::DiagnosticStatus> status;  // 마지막 보고 (합친 것 · 입력마다)
  Subscription<msgs::LaserScan> sub;
  Subscription<msgs::DiagnosticArray> diagnostics;

  Rig() {
    sub = io.subscribe<msgs::LaserScan>("merged/scan", [this](const msgs::LaserScan& m) { out.push_back(m); });
    diagnostics = io.subscribe<msgs::DiagnosticArray>("diagnostics", [this](const msgs::DiagnosticArray& m) {
      if (!m.status.empty() && m.status[0].name == "lidar_merge") status = m.status;
    });
    // 몸 앞 · 뒤 0.2 m. 뒤 라이다는 180° 돌았다
    send_static("front_scan", pose(0.2, 0.0, 0.0));
    send_static("rear_scan", pose(-0.2, 0.0, math::kPi));
  }
  void send_static(const std::string& child, const msgs::Transform& t) {
    msgs::TransformStamped s;
    s.header.frame_id = "base_link", s.child_frame_id = child, s.transform = t;
    statics.send_transform(s);
  }
  void send_odom(double stamp, const msgs::Transform& t) {
    msgs::TransformStamped s;
    s.header = {stamp, "odom"}, s.child_frame_id = "base_link", s.transform = t;
    tf.send_transform(s);
  }
  // 1° 마다 360 빔, 적은 각 (도) 에만 값이 있다
  void scan(const std::string& where, double stamp, const std::vector<std::pair<int, float>>& hits) {
    msgs::LaserScan s;
    s.header = {stamp, where + "_scan"};
    s.angle_max = 359 * kDegree, s.angle_increment = kDegree;
    s.range_min = 0.05, s.range_max = 10.0;
    s.ranges.assign(360, kInf);
    for (const auto& [degree, range] : hits) s.ranges[static_cast<std::size_t>(degree)] = range;
    io.publish("scan/" + where, s, QOS_SENSOR_DATA);
  }
};

Params params(Params more = {}) {
  more.insert({"input_topics", std::vector<std::string>{"scan/front", "scan/rear"}});
  more.insert({"fixed_frame", std::string()});
  return more;
}
float at(const msgs::LaserScan& scan, int degree) { return scan.ranges.at(static_cast<std::size_t>(degree + 180)); }
std::size_t hits(const msgs::LaserScan& scan) {
  return static_cast<std::size_t>(std::count_if(scan.ranges.begin(), scan.ranges.end(), [](float r) { return std::isfinite(r); }));
}
}  // namespace

SRF_TEST(lidar_merge_puts_front_and_rear_into_base_link) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params());
  rig.scan("front", 10.00, {{0, 1.0F}, {90, 0.2F}});
  CHECK(rig.out.empty());  // 다른 입력을 기다린다
  rig.scan("rear", 10.02, {{0, 1.0F}, {90, 0.2F}, {45, 0.01F}, {46, 11.0F}, {47, std::numeric_limits<float>::quiet_NaN()}});  // 뒤 셋은 range_min ~ range_max 밖 · NaN
  CHECK_EQ(1u, rig.out.size());
  if (rig.out.empty()) return;
  const auto& merged = rig.out[0];
  CHECK_EQ(std::string("base_link"), merged.header.frame_id);
  CHECK_NEAR(10.02, merged.header.stamp, 1e-12);  // 기준 시각 = 늦은 쪽
  CHECK_EQ(360u, merged.ranges.size());           // -180° 와 180° 는 같은 각: 한 번만
  CHECK_NEAR(-math::kPi, merged.angle_min, 1e-12);
  CHECK_NEAR(179 * kDegree, merged.angle_max, 1e-9);
  CHECK_NEAR(0.0, merged.range_min, 1e-12);
  CHECK_NEAR(10.2, merged.range_max, 1e-9);  // 입력의 10 m + 붙은 자리 0.2 m
  CHECK_EQ(4u, hits(merged));
  CHECK_NEAR(1.2, at(merged, 0), 1e-6);                    // 앞 라이다의 앞 1 m
  CHECK_NEAR(1.2, at(merged, -180), 1e-6);                 // 뒤 라이다의 앞 1 m = 몸 뒤
  CHECK_NEAR(std::sqrt(0.08), at(merged, 45), 1e-6);       // 앞 라이다의 왼쪽 0.2 m → (0.2, 0.2)
  CHECK_NEAR(std::sqrt(0.08), at(merged, -135), 1e-6);     // 뒤 라이다의 왼쪽 = 몸의 오른쪽 → (-0.2, -0.2)
}

SRF_TEST(lidar_merge_keeps_the_nearer_of_two_values) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params());
  rig.scan("front", 10.0, {{180, 2.4F}, {0, 1.0F}});  // 뒤쪽 2.2 m · 앞쪽 1.2 m
  rig.scan("rear", 10.0, {{0, 1.0F}, {180, 2.4F}});   // 뒤쪽 1.2 m · 앞쪽 2.2 m
  CHECK_EQ(1u, rig.out.size());
  if (rig.out.empty()) return;
  CHECK_NEAR(1.2, at(rig.out[0], -180), 1e-6);
  CHECK_NEAR(1.2, at(rig.out[0], 0), 1e-6);
}

SRF_TEST(lidar_merge_compensates_motion_through_the_fixed_frame) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"fixed_frame", std::string("odom")}, {"body_filter", true}, {"body_box", std::vector<double>{-0.5, 0.5, -0.5, 0.5}}}));
  // 1 m/s 로 앞으로 가며 90°/s 로 돈다. 뒤 라이다가 0.1 s 늦다
  rig.send_odom(10.0, pose(0.0, 0.0, 0.0));
  rig.scan("front", 10.0, {{0, 1.8F}, {90, 0.49F}});  // (2, 0) 의 물체 · (0.2, 0.49) 는 그때의 몸 상자 안
  rig.scan("rear", 10.1, {{0, 1.0F}});
  CHECK(rig.out.empty());  // 10.1 s 의 odom 이 아직 없다
  rig.send_odom(10.1, pose(0.1, 0.0, 9 * kDegree));
  rig.clock->set(10.02);
  CHECK_EQ(1u, rig.out.size());
  if (rig.out.empty()) return;
  CHECK_NEAR(10.1, rig.out[0].header.stamp, 1e-12);
  CHECK_NEAR(1.9, at(rig.out[0], -9), 1e-6);  // 0.1 m 다가갔고 왼쪽으로 9° 돌았다
  CHECK_NEAR(1.2, at(rig.out[0], -180), 1e-6);  // 기준 시각에 찍은 것은 그대로
  CHECK_EQ(2u, hits(rig.out[0]));               // 몸은 보정 전의 자리로 걸렀다
}

SRF_TEST(lidar_merge_says_why_when_the_fixed_frame_never_arrives) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"fixed_frame", std::string("odom")}}));
  for (int k = 0; k < 20; ++k) {
    rig.clock->set(10.1 + 0.1 * k);
    rig.scan("front", 10.1 + 0.1 * k, {{0, 1.0F}});
    rig.scan("rear", 10.1 + 0.1 * k, {{0, 1.0F}});
  }
  CHECK(rig.out.empty());
  CHECK_EQ(3u, rig.status.size());
  if (rig.status.size() != 3) return;
  CHECK_EQ(1, static_cast<int>(rig.status[0].level));
  CHECK(rig.status[0].message.find("odom") != std::string::npos);
}

SRF_TEST(lidar_merge_publishes_nothing_while_an_input_is_silent) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params());
  const auto run = [&rig](double from, int count, bool rear) {  // 10 Hz, 뒤 라이다는 40 ms 늦게 찍는다
    for (int k = 0; k < count; ++k) {
      const double t = from + 0.1 * k;
      rig.clock->set(t);
      rig.scan("front", t, {{0, 1.0F}});
      rig.clock->set(t + 0.04);
      if (rear) rig.scan("rear", t + 0.04, {{0, 1.0F}});
    }
  };
  run(10.1, 20, true);
  CHECK_EQ(20u, rig.out.size());
  CHECK_EQ(3u, rig.status.size());
  if (rig.status.size() != 3) return;
  CHECK_EQ(0, static_cast<int>(rig.status[0].level));
  run(12.1, 30, false);
  CHECK_EQ(20u, rig.out.size());  // 앞 라이다만으로는 내지 않는다
  CHECK_EQ(1, static_cast<int>(rig.status[0].level));
  CHECK(rig.status[0].message.find("scan/rear") != std::string::npos);
  CHECK_EQ(0, static_cast<int>(rig.status[1].level));
  CHECK_EQ(1, static_cast<int>(rig.status[2].level));
  run(15.1, 20, true);
  CHECK_EQ(40u, rig.out.size());  // 돌아오면 바로
  CHECK_EQ(0, static_cast<int>(rig.status[0].level));
}

SRF_TEST(lidar_merge_follows_the_slowest_input) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"timeout_sec", 0.05}}));
  for (int k = 0; k < 10; ++k) {  // 앞 10 Hz · 뒤 5 Hz
    const double t = 10.1 + 0.1 * k;
    rig.clock->set(t);
    rig.scan("front", t, {{0, 1.0F}});
    if (k % 2 == 0) rig.scan("rear", t, {{0, 1.0F}});
  }
  CHECK_EQ(5u, rig.out.size());
}

SRF_TEST(lidar_merge_matches_scans_by_stamp_when_one_arrives_in_bursts) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"timeout_sec", 0.15}}));
  for (const double t : {10.0, 10.1, 10.2}) rig.scan("front", t, {{0, static_cast<float>(t - 9.0)}});
  rig.scan("rear", 10.1, {});  // 10.0 의 것은 오지 않았다: 그 묶음은 채워질 수 없다
  rig.scan("rear", 10.2, {});
  CHECK_EQ(2u, rig.out.size());
  if (rig.out.size() != 2) return;
  CHECK_NEAR(1.3, at(rig.out[0], 0), 1e-5);
  CHECK_NEAR(1.4, at(rig.out[1], 0), 1e-5);
  rig.scan("rear", 10.0, {});  // 이미 낸 시각보다 이르다
  rig.clock->set(11.0);
  CHECK_EQ(2u, rig.out.size());
}

SRF_TEST(lidar_merge_starts_over_when_the_stamps_go_back) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"fixed_frame", std::string("odom")}}));
  const auto play = [&rig](double from) {  // 녹화 2 초. 스탬프는 녹화의 것, 노드의 시계는 계속 앞으로 간다
    for (int k = 0; k < 20; ++k) {
      const double t = from + 0.1 * k;
      rig.clock->advance(0.1);
      rig.send_odom(t, pose(0.0, 0.0, 0.0));
      rig.scan("front", t, {{0, 1.0F}});
      rig.scan("rear", t, {{0, 1.0F}});
    }
  };
  play(100.0);
  CHECK_EQ(20u, rig.out.size());
  play(100.0);  // 처음부터 다시
  CHECK_EQ(40u, rig.out.size());
  play(5.0);  // 시계를 맞췄다
  CHECK_EQ(60u, rig.out.size());
}

SRF_TEST(lidar_merge_leaves_out_the_robot_body) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"body_filter", true}, {"body_box", std::vector<double>{-0.3, 0.3, -0.15, 0.15}}}));
  rig.scan("front", 10.0, {{180, 0.3F}, {0, 0.5F}});  // 앞 라이다가 몸 (-0.1, 0) 을 본다
  rig.scan("rear", 10.0, {{90, 0.1F}, {91, 0.2F}});   // (-0.2, -0.1) 은 몸 안, (-0.2, -0.2) 는 밖
  CHECK_EQ(1u, rig.out.size());
  if (rig.out.empty()) return;
  CHECK_EQ(2u, hits(rig.out[0]));
  CHECK_NEAR(0.7, at(rig.out[0], 0), 1e-6);
}

SRF_TEST(lidar_merge_puts_every_direction_into_its_nearest_bin) {
  Rig rig;
  srf_lidar::LidarMergeNode half(rig.context, "lidar_merge", params({{"angle_min", -90 * kDegree}, {"angle_max", 90 * kDegree}, {"range_max", 2.0}}));
  rig.send_static("front_scan", pose(0.0, 0.0, 0.4 * kDegree));  // 빔이 칸 사이로 간다
  rig.scan("front", 10.0, {{0, 1.0F}, {90, 1.1F}, {91, 1.2F}, {180, 1.3F}, {270, 1.4F}, {10, 2.1F}});
  rig.scan("rear", 10.0, {});
  CHECK_EQ(1u, rig.out.size());
  if (rig.out.empty()) return;
  const auto& ranges = rig.out[0].ranges;
  CHECK_EQ(181u, ranges.size());
  CHECK_NEAR(1.4, ranges[0], 1e-6);
  CHECK_NEAR(1.0, ranges[90], 1e-6);
  CHECK_NEAR(1.1, ranges[180], 1e-6);
  CHECK_EQ(3u, hits(rig.out[0]));  // 91° · 180° 는 밖, 2.1 m 는 range_max 밖
}

SRF_TEST(lidar_merge_can_be_switched_off) {
  Rig rig;
  srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", params({{"enable_scan", false}}));
  rig.scan("front", 10.0, {{0, 1.0F}});
  rig.scan("rear", 10.0, {{0, 1.0F}});
  rig.clock->set(12.0);
  CHECK(rig.out.empty());
  CHECK(!rig.status.empty() && rig.status[0].level == 0);
}

SRF_TEST(lidar_merge_refuses_settings_that_cannot_work) {
  const auto make = [](Params p) {
    Rig rig;  // 노드 이름은 Context 마다 하나
    srf_lidar::LidarMergeNode node(rig.context, "lidar_merge", std::move(p));
  };
  CHECK_THROWS_AS(make({}), std::invalid_argument);
  CHECK_THROWS_AS(make(params({{"output_topic", std::string("scan/front")}})), std::invalid_argument);  // 자기 출력을 다시 받는다
  CHECK_THROWS_AS(make(params({{"angle_increment", 0.0}})), std::invalid_argument);
  CHECK_THROWS_AS(make(params({{"angle_min", 2.0}, {"angle_max", 1.0}})), std::invalid_argument);
  CHECK_THROWS_AS(make(params({{"range_min", 2.0}, {"range_max", 1.0}})), std::invalid_argument);
  CHECK_THROWS_AS(make(params({{"body_filter", true}})), std::invalid_argument);
}
