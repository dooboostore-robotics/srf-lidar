#include "srf_lidar/nodes/lidar_merge_node.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/strings.hpp"

namespace srf_lidar {

using namespace srf_engine;

namespace {
constexpr double kTwoPi = 2.0 * math::kPi;
constexpr double kRestart = 1.0;  // s: 시각이 timeout_sec 에 이만큼 더 넘게 뒤로 가면 처음부터 (녹화를 다시 틂 · 시뮬레이터 리셋 · 시계 맞추기). 그보다 작으면 늦게 온 것
}

bool LidarMergeNode::Group::complete() const {
  return std::all_of(scans.begin(), scans.end(), [](const auto& scan) { return scan.has_value(); });
}

LidarMergeNode::LidarMergeNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters) : Node(context, std::move(name), std::move(parameters)) {
  msgs::rcl_interfaces::ParameterDescriptor read_only;
  read_only.read_only = true;
  const auto positive = [](const double& v) { return v > 0.0; };
  const std::vector<std::string> topics = declare_parameter<std::vector<std::string>>("input_topics", std::vector<std::string>{}, read_only);
  output_topic_ = declare_parameter<std::string>("output_topic", "merged/scan", read_only);
  output_frame_ = declare_parameter<std::string>("output_frame", "base_link", read_only);
  fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom", read_only);
  timeout_ = declare_parameter<double>("timeout_sec", 0.1, positive);
  angle_min_ = declare_parameter<double>("angle_min", -math::kPi, read_only);
  const double angle_max = declare_parameter<double>("angle_max", math::kPi, read_only);
  angle_increment_ = declare_parameter<double>("angle_increment", math::kPi / 180.0, read_only);
  range_min_ = declare_parameter<double>("range_min", 0.0, read_only);
  range_max_ = declare_parameter<double>("range_max", 0.0, read_only);
  body_filter_ = declare_parameter<bool>("body_filter", false);
  body_box_ = declare_parameter<std::vector<double>>("body_box", std::vector<double>{}, [](const std::vector<double>& box) {
    return box.empty() || (box.size() == 4 && box[0] < box[1] && box[2] < box[3]);
  });
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, positive, [this](const double& period) {
    diagnostics_timer_.cancel();
    diagnostics_timer_ = create_timer(period, [this] { publish_diagnostics(); });
  });

  if (topics.empty()) throw std::invalid_argument("LidarMergeNode: input_topics 가 비었다 — 합칠 LaserScan 토픽을 적는다");
  if (output_frame_.empty()) throw std::invalid_argument("LidarMergeNode: output_frame 이 비었다");
  for (const auto& topic : topics)
    if (resolve_name(topic) == resolve_name(output_topic_)) throw std::invalid_argument("LidarMergeNode: output_topic " + output_topic_ + " 이 input_topics 에도 있다");
  const double span = angle_max - angle_min_;
  if (!(span > 0.0 && span <= kTwoPi + 1e-6 && angle_increment_ >= 1e-4 && angle_increment_ <= span))
    throw std::invalid_argument("LidarMergeNode: angle_min < angle_max (한 바퀴까지), 0.0001 <= angle_increment <= angle_max - angle_min 이어야 한다");
  if (!(range_min_ >= 0.0 && (range_max_ == 0.0 || range_max_ > range_min_))) throw std::invalid_argument("LidarMergeNode: 0 <= range_min < range_max (range_max 0 = 입력을 따른다) 이어야 한다");
  if (body_filter_.value() && body_box_.value().empty()) throw std::invalid_argument("LidarMergeNode: body_filter 를 켰는데 body_box 가 비었다");
  full_circle_ = span > kTwoPi - 0.5 * angle_increment_;  // 처음과 끝이 같은 각이면 한 번만 낸다
  beams_ = static_cast<std::size_t>((full_circle_ ? kTwoPi : span) / angle_increment_ + 1e-6) + (full_circle_ ? 0 : 1);

  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  switch_topic(output_topic_, {.parameter = "enable_scan", .warning = "합친 스캔을 받는 노드 · 화면이 라이다를 못 본다"});
  publisher_ = create_publisher<msgs::LaserScan>(output_topic_, QOS_SENSOR_DATA);
  for (const auto& topic : topics) inputs_.push_back(Input{.topic = topic});
  timer_ = create_timer(0.01, [this] { publish_ready(); });  // shortcut: 10 ms 마다 묶음 시간을 본다 — timeout_sec 이 10 ms 보다 작으면 그만큼 늦게 버린다
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
  for (std::size_t i = 0; i < topics.size(); ++i)
    subscriptions_.push_back(subscribe<msgs::LaserScan>(topics[i], [this, i](const msgs::LaserScan& m) { on_scan(i, m); }, QOS_SENSOR_DATA));
  logger().info("LidarMergeNode: %zu 입력 → %s (%s, 움직임 보정 %s)", topics.size(), output_topic_.c_str(), output_frame_.c_str(),
                fixed_frame_.empty() ? "끔" : fixed_frame_.c_str());
}

LidarMergeNode::~LidarMergeNode() {
  shutdown();  // 구독 · 타이머가 아래 멤버를 더 만지지 못하게
}

void LidarMergeNode::on_scan(std::size_t input, const msgs::LaserScan& scan) {
  ++inputs_[input].received;
  if (!publishes(output_topic_)) {
    groups_.clear();
    return;
  }
  const double stamp = scan.header.stamp;
  if (published_stamp_ && stamp < *published_stamp_ - timeout_.value() - kRestart) {
    logger().warn("LidarMergeNode: %s 의 시각이 %.2f s 뒤로 갔다: 처음부터 다시", inputs_[input].topic.c_str(), *published_stamp_ - stamp);
    groups_.clear(), published_stamp_.reset();
  }
  if (published_stamp_ && stamp <= *published_stamp_) return;
  // 이 입력이 아직 없는 묶음 가운데 시각이 가장 가까운 것 (timeout_sec 안)
  Group* best = nullptr;
  for (auto& g : groups_)
    if (!g.scans[input] && std::abs(g.stamp - stamp) <= timeout_.value() && (best == nullptr || std::abs(g.stamp - stamp) < std::abs(best->stamp - stamp))) best = &g;
  if (best == nullptr) {
    const auto at = std::find_if(groups_.begin(), groups_.end(), [stamp](const Group& g) { return g.stamp > stamp; });
    best = &*groups_.insert(at, Group{stamp, now(), std::vector<std::optional<msgs::LaserScan>>(inputs_.size())});
  }
  best->scans[input] = scan;
  publish_ready();
}

void LidarMergeNode::drop_front() {
  ++dropped_;
  for (std::size_t i = 0; i < inputs_.size(); ++i) inputs_[i].misses += !groups_.front().scans[i];
  groups_.pop_front();
}

void LidarMergeNode::publish_ready() {
  const auto expired = [t = now(), timeout = timeout_.value()](const Group& g) { return t - g.opened >= timeout || t < g.opened; };  // 시계가 뒤로 갔으면 (시각 맞추기) 바로 버린다
  while (true) {
    const auto ready = std::find_if(groups_.begin(), groups_.end(), [](const Group& g) { return g.complete(); });
    if (ready == groups_.end()) break;
    // 앞의 덜 찬 묶음: 빠진 입력이 더 늦은 묶음에 이미 들었다 (토픽마다 차례로 오니 다시 안 온다)
    for (auto older = std::distance(groups_.begin(), ready); older > 0; --older) drop_front();
    auto merged = merge(groups_.front());
    if (!merged) {
      if (!expired(groups_.front())) return;  // TF 가 그 시각까지 아직 안 왔다: 다음 차례에 다시
      drop_front();
      continue;
    }
    groups_.pop_front();
    published_stamp_ = merged->header.stamp;
    ++published_;
    publisher_.publish(std::move(*merged));
  }
  while (!groups_.empty() && expired(groups_.front())) drop_front();
}

std::optional<msgs::LaserScan> LidarMergeNode::merge(const Group& group) {
  msgs::LaserScan out;
  out.header.frame_id = output_frame_;
  out.header.stamp = group.scans[0]->header.stamp;
  for (const auto& scan : group.scans) out.header.stamp = std::max(out.header.stamp, scan->header.stamp);
  out.angle_min = angle_min_;
  out.angle_increment = angle_increment_;
  out.angle_max = angle_min_ + static_cast<double>(beams_ - 1) * angle_increment_;
  out.range_min = range_min_;
  out.range_max = range_max_;
  out.ranges.assign(beams_, std::numeric_limits<float>::infinity());
  const auto box = body_filter_.value() ? body_box_.value() : std::vector<double>{};

  for (std::size_t i = 0; i < inputs_.size(); ++i) {
    const auto& scan = *group.scans[i];
    msgs::Transform mount, move;  // output_frame ← 라이다: 스캔 시각의 몸에서 · 기준 시각의 몸에서
    try {
      mount = tf_buffer_.lookup_transform(output_frame_, scan.header.frame_id, scan.header.stamp).transform;
      move = fixed_frame_.empty() ? mount : tf_buffer_.lookup_transform(output_frame_, out.header.stamp, scan.header.frame_id, scan.header.stamp, fixed_frame_).transform;
    } catch (const srf_tf::TransformException& e) {
      inputs_[i].tf_error = e.what();
      return std::nullopt;
    }
    if (range_max_ == 0.0) out.range_max = std::max(out.range_max, scan.range_max + std::hypot(move.translation.x, move.translation.y));
    for (std::size_t k = 0; k < scan.ranges.size(); ++k) {
      const double range = static_cast<double>(scan.ranges[k]);
      if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) continue;
      const double beam = scan.angle_min + static_cast<double>(k) * scan.angle_increment;
      const msgs::Vector3 seen{range * std::cos(beam), range * std::sin(beam), 0.0};
      if (!box.empty()) {  // 몸은 로봇과 같이 움직인다: 움직임 보정을 하기 전의 자리로 본다
        const auto p = math::apply(mount, seen);
        if (p.x >= box[0] && p.x <= box[1] && p.y >= box[2] && p.y <= box[3]) continue;
      }
      const auto p = math::apply(move, seen);
      const double distance = std::hypot(p.x, p.y);
      if (distance < range_min_ || (range_max_ > 0.0 && distance > range_max_)) continue;
      double turn = std::fmod(std::atan2(p.y, p.x) - angle_min_, kTwoPi);
      if (turn < 0.0) turn += kTwoPi;
      auto bin = static_cast<std::size_t>(std::lround(turn / angle_increment_));
      if (bin >= beams_ && kTwoPi - turn <= 0.5 * angle_increment_) bin = 0;  // angle_min 바로 아래
      if (bin >= beams_ && full_circle_) bin = beams_ - 1;                    // angle_increment 가 한 바퀴를 나누어떨어지게 하지 않을 때 남는 틈
      if (bin >= beams_) continue;
      out.ranges[bin] = std::min(out.ranges[bin], static_cast<float>(distance));
    }
  }
  return out;
}

void LidarMergeNode::publish_diagnostics() {
  msgs::DiagnosticArray array;
  const double t = now(), span = reported_at_ >= 0.0 && t > reported_at_ ? t - reported_at_ : 0.0;
  array.header.stamp = reported_at_ = t;
  const auto hz = [span](std::uint64_t fresh) { return strings::fixed(span > 0.0 ? static_cast<double>(fresh) / span : 0.0); };
  const bool on = publishes(output_topic_);
  const std::uint64_t made = published_ - published_at_report_;
  published_at_report_ = published_;

  msgs::DiagnosticStatus whole;
  whole.name = whole.hardware_id = name();
  whole.values = {{"rate_hz", hz(made)}, {"scans", std::to_string(published_)}, {"dropped", std::to_string(dropped_)}};
  array.status.push_back(whole);
  std::string reason;
  for (auto& in : inputs_) {
    msgs::DiagnosticStatus status;
    status.name = name() + ": " + in.topic;
    status.hardware_id = name();
    const std::uint64_t fresh = in.received - in.received_at_report;
    in.received_at_report = in.received;
    if (in.received == 0) status.level = 1, status.message = "no scan yet";
    else if (fresh == 0) status.level = 1, status.message = "no scan since the last report";
    else if (made == 0 && !in.tf_error.empty()) status.level = 1, status.message = in.tf_error;
    else status.message = "ok";
    if (status.level != 0 && reason.empty()) reason = in.topic + ": " + status.message;
    in.tf_error.clear();
    status.values = {{"rate_hz", hz(fresh)}, {"messages", std::to_string(in.received)}, {"misses", std::to_string(in.misses)}};
    array.status.push_back(std::move(status));
  }
  auto& head = array.status.front();
  if (!on) head.message = "off (enable_scan)";
  else if (made > 0) head.message = "ok";
  else head.level = 1, head.message = "no output since the last report — " + (reason.empty() ? "the stamps of the inputs are more than timeout_sec apart" : reason);
  if (head.level != 0 && !warned_) logger().warn("LidarMergeNode: %s: %s", output_topic_.c_str(), head.message.c_str());
  warned_ = head.level != 0;
  publish(DIAGNOSTICS_TOPIC_NAME, std::move(array));
}

}  // namespace srf_lidar
