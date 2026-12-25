English · [한국어](README_KO.md)

# srf-lidar — one 2D lidar scan out of several

**Front and rear lidar. One scan.** It makes one `LaserScan` around the robot out of several 2D lidars. [See it on the site](https://dooboostore-robotics.github.io/package/srf-lidar).

```mermaid
flowchart LR
    A["front lidar<br/>LaserScan"] --> M["lidar_merge<br/>same moment · same frame<br/>nearer value"]
    B["rear lidar<br/>LaserScan"] --> M
    T["tf · tf_static<br/>where each lidar is,<br/>how the robot moved"] --> M
    M -->|merged/scan| V["screen · nodes that<br/>read one scan"]
    M -->|diagnostics| D["which lidar is silent"]
    A --> N["costmap ·<br/>collision_monitor"]
    B --> N
```

| One scan to read | Each where it sits | No half scan |
|---|---|---|
| A screen or node that reads a single `LaserScan` sees all around the robot. | The lidars may look in different directions. TF tells where they are, and corrects how far the robot moved between the scans. | When one lidar goes silent, nothing is published, so that its side is not taken for free. `diagnostics` names it. |

## Try it: one in front, one behind

One lidar looks ahead and one looks back, each 0.2 m from the middle of the robot. The front one sees something at 2 m, the rear one at 1 m. After 30 scans the cable of the rear lidar comes off:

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

The distances are from the middle of the robot (`base_link`), and without the rear lidar no scan comes out. The two lidars are made up here; it has not run on a robot with two real lidars yet. For maps and obstacles give each lidar on its own: [where to use the merged scan](#where-to-use-the-merged-scan). Build it as in [Build](#build).

## What is inside

> **Summary**: Takes the scans of several 2D lidars and makes one new scan. **lidar_merge** turns them (front, rear, …) into one `LaserScan` in one frame at one time, so that a node or screen that reads a single scan sees all around the robot. For one direction the nearer value is kept; nothing is averaged. [srf-imu](https://github.com/dooboostore-robotics/srf-imu) does the same for IMUs (weighted average) and [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud) for point clouds (points collected).

**3D lidars** publish `PointCloud2`: merge those with [point_cloud_merge](https://github.com/dooboostore-robotics/srf-point-cloud) of srf-point-cloud, not here.

## Where to use the merged scan

A merged scan has one origin, `base_link`. Its rays do not start where the real lidars are.

| Reader | Use it? | Why |
|---|---|---|
| Screens, nodes that read one `scan` | Yes | |
| Map making of srf-cartographer | **No**, use one lidar | The free-space rays would leave from `base_link`, not from the lidar |
| Localization of srf-cartographer | **No**, use the lidar the map was made with | It casts no free-space rays, but the map and the scan have to come from the same input |
| Obstacle map (costmap of srf-nav) | **No**, give it each lidar | The rays pass through boxes no lidar could see, and an empty direction is read as free. `observation_sources` takes several scans |
| Collision monitor of srf-nav | **No**, give it each lidar | It stops the robot when one source goes silent. `observation_sources` takes several scans |

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_lidar` (CMake target `srf_lidar::srf_lidar`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf).

| Header | Contents |
|---|---|
| `srf_lidar/nodes/lidar_merge_node.hpp` | `LidarMergeNode` — [docs](docs/lidar_merge.md) |

## Flow

Parts and one merged scan from start to end: [architecture](docs/architecture.md). Rules, parameters and what was measured: [lidar_merge](docs/lidar_merge.md). Not tried on a robot with two real lidars yet.

## Build

Put srf-engine and srf-tf next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; without either they are fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-lidar.git && cd srf-lidar
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_lidar_tests
```

In your project, after srf-engine and srf-tf:

```cmake
add_subdirectory(../srf-lidar srf_lidar)
target_link_libraries(my_robot PRIVATE srf_lidar::srf_lidar)
```

## Use

Each lidar needs a TF from `output_frame` (`base_link`) to its frame, and `odom` → `base_link` for the motion between the scans (`fixed_frame` `""` = without).

```cpp
#include "srf_lidar/nodes/lidar_merge_node.hpp"

nodes.push_back(std::make_unique<srf_lidar::LidarMergeNode>(
    context, "lidar_merge",
    std::map<std::string, srf_engine::ParamValue>{{"input_topics", std::vector<std::string>{"scan/front", "scan/rear"}}}));  // → merged/scan
```

## License

MIT — [LICENSE](LICENSE).
