English · [한국어](lidar_merge_KO.md)

# lidar_merge — several 2D lidar scans into one

> **Summary**: Scans taken at about the same time are moved into `output_frame` at one time and written into one `LaserScan`, the nearer value for each direction. While a lidar is missing, nothing is published.

Where the result may and may not be used: [the table in the README](../README.md#where-to-use-the-merged-scan).

## How it works

1. **Grouping**: a scan joins the group whose stamp is nearest, within `timeout_sec`, and that has no scan of the same input yet; otherwise it opens a new group. A group is published as soon as every input is in it.
2. **A missing input**: the group is dropped after `timeout_sec`, or as soon as a later group is complete. Publishing the rest would leave directions without a value, which readers take for free space. `diagnostics` warns and names the silent input.
3. **Time and motion**: the output has the stamp of the latest scan in the group. Each scan is moved from its own time to that time through `fixed_frame`. If the TF has not arrived, the node waits up to `timeout_sec`.
4. **Robot body**: with `body_filter`, points inside `body_box` are left out. They are compared before the motion correction, because the body moves with the robot.
5. **Directions**: each point goes to the nearest bin as seen from the origin of `output_frame`. The nearer of two values wins; a bin without a point is `inf`. Height is dropped: the points are laid on the plane.

## Topics

| Direction | Topic | Type |
|---|---|---|
| in | `input_topics` | `sensor_msgs/LaserScan` |
| in | `tf`, `tf_static` | `tf2_msgs/TFMessage` |
| out | `output_topic` | `sensor_msgs/LaserScan`. `intensities` is empty |
| out | `diagnostics` | one status for the output (`rate_hz`, `scans`, `dropped` groups) and one per input (`rate_hz`, `messages`, `misses`) |

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `input_topics` | (required) | Topics to merge (read-only) |
| `output_topic` | `merged/scan` | (read-only). Not `scan`: that is what costmap and collision_monitor read by default |
| `output_frame` | `base_link` | (read-only) |
| `fixed_frame` | `odom` | Frame for the motion between the scans. `""` = no correction (read-only) |
| `timeout_sec` | 0.1 | Largest stamp difference in a group, and the longest wait for the rest of it |
| `enable_scan` | true | Switch the output off and on |
| `angle_min`, `angle_max` | −π, π | rad. For a full circle the last direction is one step before `angle_max` (read-only) |
| `angle_increment` | π/180 | rad (read-only) |
| `range_min` | 0.0 | m. Nearer points are left out (read-only) |
| `range_max` | 0.0 | m. Farther points are left out. 0 = the largest `range_max` of the inputs plus the distance to that lidar (read-only) |
| `body_filter` | false | Leave out points on the robot |
| `body_box` | `[]` | m in `output_frame`: x_min, x_max, y_min, y_max |
| `diagnostics_period` | 1.0 | s |

`timeout_sec` means the same as in point_cloud_merge. In imu_merge it is the silence after which an input counts as gone.

## Measured

From `srf_lidar_sim_tests`, 2026-12-24: in a simulated 6 m × 5 m room two scans of 360 beams are cast from 0.2 m in front of and behind `base_link`, merged, and compared with rays cast from `base_link` itself.

| Case | Median difference | Largest | Rays through a box |
|---|---|---|---|
| Empty room | 0.4 cm | 5.2 cm | 0 of 360 |
| Two posts beside the robot hide a box from both lidars | 0.4 cm | 2.80 m | **13 of 360** |

The second row is why the merged scan must not clear an obstacle map.

**Not covered**: there is no simulated robot with two lidars. The rays are cast in the simulated world, so the robot body blocking a lidar, a TF tree from a URDF, lidar noise and scans taken at different times are not in this test. The body box, the motion correction and the time differences are tested with hand-made scans only. No test on a real robot, and CPU load is not measured.

## Caveats and limitations

- **Motion during one turn of a lidar is not corrected**: `LaserScan` of srf-engine has no `time_increment` and `scan_time`. A 10 Hz lidar on a robot turning at 1 rad/s smears by 5.7° in one turn, about 30 cm at 3 m (calculated).
- When one lidar dies, the output stops. The output is as fast as the slowest input.
- All inputs must be stamped on one clock. Stamps are trusted. When they go back by more than 1 s + `timeout_sec` (a recording played again, a clock set), the node starts over; a smaller step back is skipped until the old time is passed.
- Directions are rounded to `angle_increment`: with 1°, up to 5 cm sideways at 6 m.
- Lidars at different heights see different things; the merged scan does not show which one saw a point.

## Related docs

- [Architecture](architecture.md) — parts and flow

## Source locations

- [`include/srf_lidar/nodes/lidar_merge_node.hpp`](../include/srf_lidar/nodes/lidar_merge_node.hpp)
- [`src/nodes/lidar_merge_node.cpp`](../src/nodes/lidar_merge_node.cpp)
