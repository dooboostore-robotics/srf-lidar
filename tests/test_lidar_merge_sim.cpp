// 시뮬 월드에서 앞 · 뒤 두 자리로 쏜 스캔을 합친다: 몸 가운데에서 바로 쏜 것과 견준다.
//   빠진 것: 로봇 몸 (라이다를 가리는 것), URDF 의 TF, 라이다 잡음, 두 라이다의 시각 어긋남
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_lidar/nodes/lidar_merge_node.hpp"
#include "srf_simulator/world.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine;
constexpr double kHeight = 0.15;

msgs::LaserScan cast(const srf_simulator::World& world, const std::string& frame, double x, double y, double yaw) {
  msgs::LaserScan scan;
  scan.header = {10.0, frame};
  scan.angle_increment = math::kPi / 180.0;
  scan.angle_max = 359 * scan.angle_increment;
  scan.range_min = 0.05, scan.range_max = 12.0;
  std::vector<double> angles;
  for (int i = 0; i < 360; ++i) angles.push_back(yaw + i * scan.angle_increment);
  world.ray_distances(x, y, angles, kHeight, scan.ranges);
  return scan;
}

struct Result {
  double median = 0.0, worst = 0.0;  // 몸 가운데에서 바로 쏜 거리와의 차이 (m)
  std::size_t beams = 0, empty = 0, beyond = 0;  // 값이 있는 칸 · 빈 칸 · 참값보다 0.1 m 넘게 멀리 간 칸 (광선이 물체를 뚫는다)
};

Result run(const srf_simulator::World& world) {
  Context context;
  Node io(context, "io");
  srf_tf::StaticTransformBroadcaster statics(io);
  std::vector<msgs::LaserScan> out;
  const auto sub = io.subscribe<msgs::LaserScan>("merged/scan", [&out](const msgs::LaserScan& m) { out.push_back(m); });
  for (const auto& [name, x, yaw] : {std::tuple{"front_scan", 0.2, 0.0}, std::tuple{"rear_scan", -0.2, math::kPi}}) {
    msgs::TransformStamped s;
    s.header.frame_id = "base_link", s.child_frame_id = name;
    s.transform.translation = {x, 0.0, kHeight}, s.transform.rotation = math::from_rpy(0.0, 0.0, yaw);
    statics.send_transform(s);
  }
  srf_lidar::LidarMergeNode node(context, "lidar_merge", {{"input_topics", std::vector<std::string>{"scan/front", "scan/rear"}}, {"fixed_frame", std::string()}});
  io.publish("scan/front", cast(world, "front_scan", 0.2, 0.0, 0.0), QOS_SENSOR_DATA);
  io.publish("scan/rear", cast(world, "rear_scan", -0.2, 0.0, math::kPi), QOS_SENSOR_DATA);
  Result result;
  CHECK_EQ(1u, out.size());
  if (out.empty()) return result;
  std::vector<double> errors;
  for (std::size_t i = 0; i < out[0].ranges.size(); ++i) {
    const double truth = world.ray_distance(0.0, 0.0, out[0].angle_min + static_cast<double>(i) * out[0].angle_increment, kHeight), merged = out[0].ranges[i];
    if (!std::isfinite(merged)) {
      ++result.empty;
      continue;
    }
    errors.push_back(std::abs(merged - truth));
    result.beyond += merged > truth + 0.1;
  }
  std::sort(errors.begin(), errors.end());
  result.beams = errors.size();
  if (!errors.empty()) result.median = errors[errors.size() / 2], result.worst = errors.back();
  return result;
}

void add_room(srf_simulator::World& world) {  // 6 m x 5 m, 몸은 가운데서 조금 벗어났다
  for (const auto& [x, y, hx, hy] : {std::tuple{3.5, 0.5, 0.05, 2.5}, std::tuple{-2.5, 0.5, 0.05, 2.5}, std::tuple{0.5, 3.0, 3.0, 0.05}, std::tuple{0.5, -2.0, 3.0, 0.05}})
    world.add_wall({.center_x = x, .center_y = y, .half_x = hx, .half_y = hy, .height = 1.0});
}
}  // namespace

SRF_TEST(lidar_merge_of_a_simulated_room_matches_the_walls) {
  srf_simulator::World world;
  add_room(world);
  const auto r = run(world);
  std::printf("빈 방: 칸 %zu, 빈 칸 %zu, 중앙값 %.4f m, 최대 %.4f m, 물체를 뚫은 칸 %zu\n", r.beams, r.empty, r.median, r.worst, r.beyond);
  CHECK(r.beams >= 350);
  CHECK(r.median < 0.02);
  CHECK(r.worst < 0.06);  // 칸 반 (0.5°) 만큼의 각 오차가 비스듬한 벽에서 만드는 거리
  CHECK_EQ(0u, r.beyond);
}

// 합친 스캔을 장애물 지도에 쓰면 안 되는 까닭: 몸 가운데에서 그은 광선은 어느 라이다도 쏘지 않은 것이라, 못 본 물체를 지나간다
SRF_TEST(lidar_merge_ray_passes_through_a_box_that_both_lidars_could_not_see) {
  srf_simulator::World world;
  add_room(world);
  // 옆의 다리 둘 (0.3 m) 이 그 뒤의 상자 (0.6 m) 를 앞 라이다에게도 뒤 라이다에게도 가린다. 벽은 다리 옆으로 보인다
  for (const double x : {-0.1, 0.1}) world.add_wall({.center_x = x, .center_y = 0.3, .half_x = 0.03, .half_y = 0.03, .height = 1.0});
  world.add_wall({.center_x = 0.0, .center_y = 0.6, .half_x = 0.05, .half_y = 0.05, .height = 1.0});
  const auto r = run(world);
  std::printf("가려진 상자: 칸 %zu, 빈 칸 %zu, 중앙값 %.4f m, 최대 %.4f m, 물체를 뚫은 칸 %zu\n", r.beams, r.empty, r.median, r.worst, r.beyond);
  CHECK(r.median < 0.02);
  CHECK(r.beyond > 0);
}
