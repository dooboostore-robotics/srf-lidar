[English](README.md) · 한국어

# srf-lidar — 2D 라이다 스캔 여럿을 하나로

**앞 라이다, 뒤 라이다. 스캔은 하나.** 2D 라이다 여럿으로 로봇 둘레의 `LaserScan` 하나를 만든다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-lidar).

```mermaid
flowchart LR
    A["앞 라이다<br/>LaserScan"] --> M["lidar_merge<br/>같은 시각<br/>같은 프레임<br/>가까운 값"]
    B["뒤 라이다<br/>LaserScan"] --> M
    T["tf · tf_static<br/>라이다마다 붙은 자리<br/>로봇의 움직임"] --> M
    M -->|merged/scan| V["화면<br/>스캔 하나를<br/>읽는 노드"]
    M -->|diagnostics| D["끊긴 라이다<br/>알림"]
    A --> N["costmap<br/>collision_monitor"]
    B --> N
```

| 읽을 스캔은 하나 | 어디에 달려 있든 | 반쪽 스캔은 없다 |
|---|---|---|
| `LaserScan` 하나만 읽는 화면이나 노드가 로봇 둘레를 다 본다. | 라이다마다 보는 쪽이 달라도 된다. 어디 있는지는 TF가 알려 주고, 스캔 사이에 로봇이 움직인 만큼도 TF로 맞춘다. | 라이다 하나가 조용해지면 아무것도 내지 않는다. 그쪽이 비었다고 읽히지 않게 하려는 것이다. 어느 것인지 `diagnostics`에 적는다. |

## 해 보기: 앞에 하나, 뒤에 하나

라이다 하나는 앞을, 하나는 뒤를 본다. 둘 다 로봇 가운데에서 0.2 m 떨어져 있다. 앞 라이다는 2 m, 뒤 라이다는 1 m에서 무언가를 본다. 스캔 30번 뒤에 뒤 라이다의 케이블이 빠진다:

```text
scan 10: ahead 2.2 m, behind 1.2 m
scan 20: ahead 2.2 m, behind 1.2 m
scan 30: ahead 2.2 m, behind 1.2 m
30 scans came out of 40
```

```cpp
#include <cstdio>
#include <limits>
#include <thread>
#include "srf_lidar/nodes/lidar_merge_node.hpp"

using srf_engine::msgs::LaserScan;

LaserScan ahead(const char* frame, double stamp, float range) {  // 360 beams, 1° apart
  LaserScan scan;
  scan.header = {stamp, frame};
  scan.angle_increment = 3.14159265 / 180, scan.angle_max = 359 * scan.angle_increment;
  scan.range_min = 0.05, scan.range_max = 10;
  scan.ranges.assign(360, std::numeric_limits<float>::infinity());
  scan.ranges[0] = range;  // one thing, straight ahead of this lidar
  return scan;
}

int main() {
  srf_engine::Context context;
  srf_lidar::LidarMergeNode merge(context, "lidar_merge",
      {{"input_topics", std::vector<std::string>{"scan/front", "scan/rear"}},
       {"fixed_frame", std::string()}});  // the robot stands still
  srf_engine::Node node(context, "lidars");
  srf_tf::StaticTransformBroadcaster mounts(node);
  srf_engine::msgs::TransformStamped front, rear;
  front.header.frame_id = rear.header.frame_id = "base_link";
  front.child_frame_id = "front", front.transform.translation.x = 0.2;
  rear.child_frame_id = "rear", rear.transform.translation.x = -0.2;
  rear.transform.rotation = {0, 0, 1, 0};  // looks back
  mounts.send_transform(front), mounts.send_transform(rear);
  int count = 0;
  node.subscribe<LaserScan>("merged/scan", [&](const LaserScan& scan) {  // from -180° on, 1° apart
    if (++count % 10 == 0)
      std::printf("scan %d: ahead %.1f m, behind %.1f m\n", count, scan.ranges[180], scan.ranges[0]);
  });
  for (int i = 0; i < 40; ++i) {
    const double now = node.now();
    node.publish("scan/front", ahead("front", now, 2.0f));
    if (i < 30) node.publish("scan/rear", ahead("rear", now, 1.0f));  // then its cable comes off
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::printf("%d scans came out of 40\n", count);
}
```

거리는 로봇 가운데(`base_link`)에서 잰 것이고, 뒤 라이다가 없으면 스캔이 나오지 않는다. 여기서는 두 라이다를 지어냈고, 진짜 라이다 두 대를 단 로봇에서는 아직 돌려 보지 않았다. 지도와 장애물에는 라이다를 따로 준다: [합친 스캔을 어디에 쓰면 되고 안 되나](#합친-스캔을-어디에-쓰면-되고-안-되나). [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: 여러 2D 라이다의 스캔을 받아 새 스캔 하나를 만든다. **lidar_merge** 가 (앞 · 뒤 …) 한 프레임 · 한 시각의 `LaserScan` 하나로 내므로, 스캔을 하나만 받는 노드나 화면이 로봇 둘레를 다 본다. 같은 방향의 값은 가까운 것을 남기고 평균 내지 않는다. IMU 는 [srf-imu](https://github.com/dooboostore-robotics/srf-imu/blob/main/README_KO.md) (무게 평균), 점구름은 [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud/blob/main/README_KO.md) (점을 모음) 가 같은 일을 한다.

**3D 라이다** 는 `PointCloud2` 를 내므로 여기가 아니라 srf-point-cloud 의 [point_cloud_merge](https://github.com/dooboostore-robotics/srf-point-cloud/blob/main/README_KO.md) 로 합친다.

## 합친 스캔을 어디에 쓰면 되고 안 되나

합친 스캔은 원점이 `base_link` 하나다. 광선이 실제 라이다 자리에서 나가지 않는다.

| 받는 쪽 | 써도 되나 | 까닭 |
|---|---|---|
| 화면, `scan` 하나를 읽는 노드 | 된다 | |
| srf-cartographer 의 지도 만들기 | **안 된다**, 라이다 한 대로 한다 | 빈 칸 광선이 라이다가 아니라 `base_link` 에서 나간다 |
| srf-cartographer 의 위치 잡기 | **안 된다**, 지도를 만든 그 라이다로 한다 | 빈 칸 광선은 안 쏘지만, 지도와 스캔이 같은 입력에서 나와야 한다 |
| 장애물 지도 (srf-nav 의 costmap) | **안 된다**, 라이다를 따로 준다 | 어느 라이다도 못 본 물체를 광선이 지나가고, 값이 없는 각은 비었다고 읽힌다. `observation_sources` 가 스캔 여럿을 받는다 |
| 충돌 감시 (srf-nav 의 collision_monitor) | **안 된다**, 라이다를 따로 준다 | 하나라도 끊기면 로봇을 세우는 것이 이 노드의 일이다. `observation_sources` 가 스캔 여럿을 받는다 |

[srf 가족](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리) 의 하나: 정적 라이브러리 `srf_lidar` (CMake 타깃 `srf_lidar::srf_lidar`) 하나로, [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 선다.

| 헤더 | 내용 |
|---|---|
| `srf_lidar/nodes/lidar_merge_node.hpp` | `LidarMergeNode` — [문서](docs/lidar_merge_KO.md) |

## 흐름

짜임 · 합친 스캔 하나가 나오는 차례: [architecture](docs/architecture_KO.md). 규칙 · 파라미터 · 잰 값: [lidar_merge](docs/lidar_merge_KO.md). 진짜 라이다 두 대를 단 로봇에서는 아직 안 돌려 봤다.

## 빌드

srf-engine 과 srf-tf 를 이 저장소 옆에 둔다 (또는 `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; 둘 다 없으면 GitHub 에서 한 번 받는다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-lidar.git && cd srf-lidar
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_lidar_tests
```

쓰는 프로젝트에서는 srf-engine · srf-tf 뒤에:

```cmake
add_subdirectory(../srf-lidar srf_lidar)
target_link_libraries(my_robot PRIVATE srf_lidar::srf_lidar)
```

## 쓰기

라이다마다 `output_frame` (`base_link`) 에서 그 프레임까지 TF 가 있어야 하고, 스캔 사이의 움직임을 보정하려면 `odom` → `base_link` 도 있어야 한다 (`fixed_frame` `""` = 보정 안 함).

```cpp
#include "srf_lidar/nodes/lidar_merge_node.hpp"

nodes.push_back(std::make_unique<srf_lidar::LidarMergeNode>(
    context, "lidar_merge",
    std::map<std::string, srf_engine::ParamValue>{{"input_topics", std::vector<std::string>{"scan/front", "scan/rear"}}}));  // → merged/scan
```

## 라이선스

MIT — [LICENSE](LICENSE).
