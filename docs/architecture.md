English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: One node, `lidar_merge`. It reads several `sensor_msgs/LaserScan` topics and the TF, and publishes one `merged/scan`. Parameters and topics are in [lidar_merge](lidar_merge.md).

## Parts

```mermaid
flowchart LR
    A["scan/front"] --> G
    B["scan/rear"] --> G
    T["tf · tf_static"] --> MV
    subgraph N["lidar_merge"]
        G["group by stamp"] --> MV["move to one<br/>time and frame"]
        MV --> BIN["nearer value<br/>per direction"]
    end
    BIN --> OUT["merged/scan"]
    N --> D["diagnostics"]
```

| Part | Code | What it does |
|---|---|---|
| group | `on_scan` | Puts each scan into the group of the nearest stamp, or opens a new one |
| publish or drop | `publish_ready`, `drop_front` | Publishes complete groups in the order of time, drops those that cannot be completed. Also runs every 10 ms for the timeout |
| merge | `merge` | Leaves out the body, moves the points through `fixed_frame`, keeps the nearer value of each direction |

## Threads

The node starts no thread. All its callbacks (the inputs, the TF, the timers) run one after another on the node's strand, on the executor of srf-engine, so its members need no lock.

## Flow

One merged scan, and what happens when the rear lidar goes silent:

```mermaid
sequenceDiagram
    participant F as scan/front
    participant M as lidar_merge
    participant B as scan/rear
    participant V as reader
    F->>M: scan at t
    Note over M: opens a group, waits for the rear
    B->>M: scan at t + 40 ms
    Note over M: moves the front points<br/>to t + 40 ms, merges
    M->>V: merged/scan at t + 40 ms
    F->>M: scan at t + 100 ms
    Note over M: the rear is silent for timeout_sec:<br/>the group is dropped
    M->>V: nothing, diagnostics warns
```

## Messages

This repository defines no message. It uses `sensor_msgs/LaserScan`, `tf2_msgs/TFMessage` and `diagnostic_msgs/DiagnosticArray` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`). They have the fields of the ROS 2 messages, except that `LaserScan` has no `time_increment` and `scan_time`.
