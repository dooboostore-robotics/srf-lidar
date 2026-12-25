[English](lidar_merge.md) · 한국어

# lidar_merge — 2D 라이다 스캔 여럿을 하나로

> **요약**: 비슷한 때에 찍은 스캔들을 한 시각의 `output_frame` 으로 옮겨 `LaserScan` 하나에 적는다. 방향마다 가까운 값을 남긴다. 라이다가 하나라도 빠져 있는 동안은 아무것도 내지 않는다.

결과를 어디에 쓰면 되고 안 되나: [README 의 표](../README_KO.md#합친-스캔을-어디에-쓰면-되고-안-되나).

## 동작 원리

1. **묶기**: 스캔은 시각이 `timeout_sec` 안에서 가장 가깝고 같은 입력의 스캔이 아직 없는 묶음에 든다. 없으면 새 묶음을 연다. 모든 입력이 들면 바로 낸다.
2. **빠진 입력**: 그 묶음은 `timeout_sec` 이 지나거나 더 늦은 묶음이 다 차면 버린다. 남은 것만 내면 값이 없는 각이 생기고, 받는 쪽은 그것을 빈 곳으로 읽는다. `diagnostics` 가 끊긴 입력의 이름을 들어 경고한다.
3. **시각과 움직임**: 출력의 스탬프는 묶음에서 가장 늦은 스캔의 것이다. 스캔마다 자기 시각에서 그 시각으로 `fixed_frame` 을 거쳐 옮긴다. TF 가 아직 없으면 `timeout_sec` 까지 기다린다.
4. **로봇 몸**: `body_filter` 를 켜면 `body_box` 안의 점을 뺀다. 몸은 로봇과 같이 움직이므로 움직임을 보정하기 전의 자리로 본다.
5. **방향**: 점마다 `output_frame` 원점에서 본 가장 가까운 칸에 든다. 값이 둘이면 가까운 것이 남고, 점이 없는 칸은 `inf` 다. 높이는 버린다: 점을 평면에 내린다.

## 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| 입력 | `input_topics` | `sensor_msgs/LaserScan` |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` |
| 출력 | `output_topic` | `sensor_msgs/LaserScan`. `intensities` 는 비어 있다 |
| 출력 | `diagnostics` | 출력의 상태 하나 (`rate_hz`, `scans`, 버린 묶음 `dropped`) 와 입력마다 하나 (`rate_hz`, `messages`, `misses`) |

## 파라미터

| 파라미터 | 기본값 | 뜻 |
|---|---|---|
| `input_topics` | (필수) | 합칠 토픽들 (읽기 전용) |
| `output_topic` | `merged/scan` | (읽기 전용). `scan` 이 아닌 까닭: costmap 과 collision_monitor 가 기본으로 읽는 이름이다 |
| `output_frame` | `base_link` | (읽기 전용) |
| `fixed_frame` | `odom` | 스캔 사이의 움직임을 볼 프레임. `""` = 보정 안 함 (읽기 전용) |
| `timeout_sec` | 0.1 | 한 묶음 안의 가장 큰 시각 차이이자, 나머지를 기다리는 가장 긴 시간 |
| `enable_scan` | true | 출력을 끄고 켠다 |
| `angle_min`, `angle_max` | −π, π | rad. 한 바퀴면 마지막 각은 `angle_max` 한 칸 앞이다 (읽기 전용) |
| `angle_increment` | π/180 | rad (읽기 전용) |
| `range_min` | 0.0 | m. 이보다 가까운 점은 뺀다 (읽기 전용) |
| `range_max` | 0.0 | m. 이보다 먼 점은 뺀다. 0 = 입력의 `range_max` 에 그 라이다까지의 거리를 더한 것 중 가장 큰 값 (읽기 전용) |
| `body_filter` | false | 로봇 몸의 점을 뺀다 |
| `body_box` | `[]` | `output_frame` 에서 m: x_min, x_max, y_min, y_max |
| `diagnostics_period` | 1.0 | 초 |

`timeout_sec` 의 뜻은 point_cloud_merge 와 같다. imu_merge 에서는 이만큼 조용하면 끊긴 것으로 보는 시간이다.

## 잰 값

`srf_lidar_sim_tests` 로 쟀다, 2026-12-24: 시뮬의 6 m × 5 m 방에서 `base_link` 의 앞 0.2 m 와 뒤 0.2 m 에서 360 빔씩 쏘아 합치고, `base_link` 에서 바로 쏜 거리와 견주었다.

| 경우 | 차이의 중앙값 | 최대 | 상자를 뚫은 광선 |
|---|---|---|---|
| 빈 방 | 0.4 cm | 5.2 cm | 360 중 0 |
| 옆의 다리 둘이 상자를 두 라이다 모두에게서 가림 | 0.4 cm | 2.80 m | **360 중 13** |

둘째 줄이 합친 스캔으로 장애물 지도를 비우면 안 되는 까닭이다.

**빠진 것**: 라이다 두 대를 단 시뮬 로봇은 없다. 시뮬 월드에서 광선을 쏜 것이라, 라이다를 가리는 로봇 몸, URDF 의 TF, 라이다 잡음, 서로 다른 때에 찍은 스캔은 이 시험에 없다. 몸 상자 · 움직임 보정 · 시각 차이는 만든 스캔으로만 시험했다. 진짜 로봇에서는 안 돌려 봤고, CPU 부하도 안 쟀다.

## 주의와 한계

- **라이다가 한 바퀴 도는 동안의 움직임은 못 고친다**: srf-engine 의 `LaserScan` 에는 `time_increment` 와 `scan_time` 이 없다. 1 rad/s 로 도는 로봇의 10 Hz 라이다는 한 바퀴에 5.7° 번지고, 3 m 앞에서는 약 30 cm 다 (계산한 값).
- 라이다 하나가 죽으면 출력이 멈춘다. 출력은 가장 느린 입력만큼 나온다.
- 모든 입력의 스탬프는 한 시계여야 한다. 스탬프는 그대로 믿는다. 스탬프가 1 초 + `timeout_sec` 넘게 뒤로 가면 (녹화를 다시 틂, 시계를 맞춤) 처음부터 다시 시작하고, 그보다 조금 뒤로 가면 옛 시각을 지날 때까지 버린다.
- 방향은 `angle_increment` 로 맞춰진다: 1° 면 6 m 에서 옆으로 최대 5 cm.
- 높이가 다른 라이다는 서로 다른 것을 본다. 합친 스캔에는 어느 라이다가 본 점인지 남지 않는다.

## 관련 문서

- [구조](architecture_KO.md) — 부분, 흐름

## 소스 위치

- [`include/srf_lidar/nodes/lidar_merge_node.hpp`](../include/srf_lidar/nodes/lidar_merge_node.hpp)
- [`src/nodes/lidar_merge_node.cpp`](../src/nodes/lidar_merge_node.cpp)
