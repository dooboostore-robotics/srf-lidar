[English](architecture.md) · 한국어

# 구조

> **요약**: 노드는 `lidar_merge` 하나다. `sensor_msgs/LaserScan` 토픽 여럿과 TF 를 읽어 `merged/scan` 하나를 낸다. 파라미터와 토픽은 [lidar_merge](lidar_merge_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    A["scan/front"] --> G
    B["scan/rear"] --> G
    T["tf · tf_static"] --> MV
    subgraph N["lidar_merge"]
        G["시각으로 묶기"] --> MV["한 시각 ·<br/>한 프레임으로"]
        MV --> BIN["방향마다<br/>가까운 값"]
    end
    BIN --> OUT["merged/scan"]
    N --> D["diagnostics"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 묶기 | `on_scan` | 스캔을 시각이 가장 가까운 묶음에 넣거나 새 묶음을 연다 |
| 내기 · 버리기 | `publish_ready`, `drop_front` | 다 찬 묶음을 시각 차례로 내고, 채워질 수 없는 것을 버린다. 시간이 지난 것을 보려고 10 ms 마다도 돈다 |
| 합치기 | `merge` | 몸을 빼고, `fixed_frame` 을 거쳐 점을 옮기고, 방향마다 가까운 값을 남긴다 |

## 스레드

이 노드는 스레드를 만들지 않는다. 콜백 (입력들, TF, 타이머) 은 모두 srf-engine 의 executor 위, 노드의 strand 에서 하나씩 차례로 돈다. 그래서 멤버에 잠금이 필요 없다.

## 흐름

합친 스캔 하나가 나오기까지, 그리고 뒤 라이다가 끊겼을 때:

```mermaid
sequenceDiagram
    participant F as scan/front
    participant M as lidar_merge
    participant B as scan/rear
    participant V as 받는 쪽
    F->>M: t 의 스캔
    Note over M: 묶음을 열고 뒤를 기다린다
    B->>M: t + 40 ms 의 스캔
    Note over M: 앞의 점을 t + 40 ms 로<br/>옮겨 합친다
    M->>V: t + 40 ms 의 merged/scan
    F->>M: t + 100 ms 의 스캔
    Note over M: 뒤가 timeout_sec 동안 조용하다:<br/>묶음을 버린다
    M->>V: 아무것도 안 낸다, diagnostics 가 경고
```

## 메시지

이 저장소는 메시지를 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `sensor_msgs/LaserScan`, `tf2_msgs/TFMessage`, `diagnostic_msgs/DiagnosticArray` (`srf_engine/msgs.hpp`) 를 쓴다. 필드는 ROS 2 메시지와 같고, `LaserScan` 에 `time_increment` 와 `scan_time` 만 없다.
