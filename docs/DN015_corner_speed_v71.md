# P4 DN015 · 창고 코너 감속 v7.1

## 적용 범위

Isaac Sim Nova Carter, ROS 2 Jazzy, 단일 로봇과 단일 Nav2 인스턴스를 대상으로 한다. 기존 P255, AMCL, 지도, 충돌 감시, MPPI YAML을 유지한다. 새 노드는 목적지를 지정하거나 Twist를 발행하지 않는다. 창고 위치나 목표 좌표를 하드코딩하지 않는다. 지도 프레임은 map, 차체는 chassis_link, 오도메트리는 odom을 사용한다.

## 실행

P4 프로젝트 루트에서 명령 하나를 선택한다. 별도 colcon 빌드는 필요 없다. 기존 P3 환경 스크립트, NumPy, ROS 2와 Nav2 패키지가 필요하다. Isaac Sim을 Play하고 위치 추정 및 필터를 먼저 실행한다.

| 명령 | 용도 |
|---|---|
| `bash scripts/p4_corner_speed.sh check` | 이미 실행 중인 Nav2와 연결, 설정, 시각 및 정지 상태를 확인하고 종료 |
| `bash scripts/p4_corner_speed.sh observe` | 판단 결과만 출력하고 기록 |
| `bash scripts/p4_corner_speed.sh run` | 실행 중인 Nav2에 연결해 감속 적용 |
| `bash scripts/p4_corner_speed.sh navigation` | 다음 부팅 시 기존 navigation 터미널을 대체해 Nav2와 노드를 함께 실행 |

실행 모드는 한 번에 하나만 사용한다. run과 navigation을 동시에 쓰지 않는다. navigation은 기존 scripts/p4_navigation.sh를 그대로 호출하며 자체적으로 위치 추정을 실행하지 않는다. 이미 실행된 Nav2가 있다면 run을 선택한다. 새로운 목표를 보내기 전 [READY] run을 확인한다. RViz에서 평소대로 Nav2 Goal을 지정한다.

## 제어 방식

1. /follow_path/_action/status에서 실제 FollowPath 활성 상태를 확인한다. /odom의 시각에 맞춰 /tf의 map → odom 변환을 보간하고 차체 위치를 계산한다.
2. /plan 선분에 로봇을 투영하고 앞쪽 최대 2.2 m를 네 구간으로 나눈다. 구간별 방향을 연속 각도로 펼치고 최대·최소 방향의 차이를 계산해 S자에서도 좌우 변화가 상쇄되지 않게 한다. 0.45 m 넘게 경로에서 벗어나거나 남은 경로가 0.85 m보다 짧으면 새 결정을 유보한다.
3. 35° 이상이 0.10초 유지되면 /speed_limit에 70%를 발행한다. 직선에서 vx_max는 1.0 m/s다. 이 입력은 MPPI의 속도 제한 비율이며 실제 선속도의 보장값이 아니다. 회전 제한에도 영향을 줄 수 있다.
4. 전방 방향 변화가 14° 미만이고 큰 회전이 끝난 후 전진 거리를 적분한다. 3.0 m 이후 경로와 차체 방향 차이가 25° 이내이고, |wz|가 0.18 rad/s 미만이며, 0.06 m/s 이상 전진하는 상태가 0.15초 유지되면 0%로 해제한다. 최소 1 m 경로가 남아 있어야 한다. 다시 14° 이상으로 굽거나 |wz|가 0.35 rad/s 이상이면 거리를 다시 센다. 3.0 m는 기존 좌회전 기록에 맞춘 값으로 짧은 통로에서는 감속이 길어질 수 있다.
5. 짧은 경로, 누락된 경로 또는 센서 중단 중에는 기존 제한을 임의로 풀지 않는다. 새 감속도 판단하지 못할 수 있다. FollowPath 종료 후 정지가 0.5초간 확인되면 남은 자체 제한을 해제한다. 근접한 다음 코너에서는 해제 없이 이어갈 수 있다. 이 기능은 충돌 방지나 비상 정지를 수행하지 않는다.

## 검증과 기록

동일 출발점과 목표를 이용한 기존 12개 로그 및 좌우 반전 경로에서 각각 1회 감속과 1회 해제를 확인했다. DN015_corner_replay_v71.csv에 시점을 기록했다. 기존 v7 3회와 비교한 감속 차이는 최대 0.02초, 해제 차이는 최대 0.20초였다. 기존 12개 궤적 중 일부로 해제 거리를 정했으므로 독립적인 실시간 검증은 남아 있다. 반전 경로는 수학적으로 생성한 우회전이다.

- 직선, 좌회전, 우회전, 연속 코너, 코너 직후 목표 순으로 주행한다. 직선에서는 불필요한 감속이 없는지 본다.
- [SPEED] limit 70%와 [SPEED] release 0% 또는 idle_release를 확인한다. 직선과 코너에서 [TRACK] vx와 실제 움직임을 확인한다. 0%는 제한 해제다. 정지 신호로 사용하지 않는다.
- 명령의 자체 수신은 컨트롤러 적용을 증명하지 않는다. CSV의 vx는 /odom 값이고 last_vx_nav는 마지막으로 관측한 /cmd_vel_nav 값이다. CSV의 path_distance_m은 현재 경로에 투영한 수평 거리이며 장애물과의 거리는 별도다.
- 목표가 종료되고 제한이 풀린 뒤 Ctrl+C로 종료하면 results/dn015/corner_warehouse_v71/ 아래에 CSV와 노드 소스를 담은 ZIP이 생성된다. 새 주행의 충돌 여부와 목표 도착은 RViz 및 Isaac Sim에서 확인한다.

## 중단 및 복귀

/speed_limit을 사용 중인 route 작업, 속도 제한 필터, 별도 주행 실험 스크립트와 병용하지 않는다. 실행 전 이미 외부 제한이 걸려 있는 상태는 알 수 없다. 외부 명령을 관측하면 노드가 제어권을 양보하고 종료한다. [HOLD]가 지속되면 RViz 목표를 취소하고 시뮬레이터와 Nav2를 확인한다. [LIMIT UNCONFIRMED], 강제 종료, 시뮬레이션 시간 초기화가 발생하면 목표 취소와 정지 확인 후 Nav2를 재시작한다. 노드 종료만으로는 이동 중인 목표가 취소되지 않는다. 기존 동작으로 돌아가려면 다음에 bash scripts/p4_navigation.sh만 사용한다.

## 재현과 저장소 관리

외부 지도·장면 파일에 변경을 가하지 않는다. 아래 검증 명령에서 ZIP 경로는 해당 실험의 파일 경로로 바꾼다. replay_corner.py는 기존 단일 좌회전 실험용 points.csv, map_odom.csv, odom.csv, result.json을 읽는다. 실시간 노드의 새 CSV는 별도 형식이다.

```bash
python3 -B tests/test_p4_corner.py
python3 -B tests/replay_corner.py path/to/DN015_CornerPreview_v7_test_*.zip
```

주행 검증 후 변경 내용을 확인하여 의도한 파일만 커밋한다. config/nav2_mppi_p4.yaml과 scripts/p4_navigation.sh가 미추적 상태라면 필요한 파일인지 함께 확인한다.

```bash
git status --short
git add -- scripts/p4_bt_trace.py scripts/p4_corner_speed.py scripts/p4_corner_speed.sh launch/p4_corner_navigation.launch.py tests/test_p4_corner.py tests/replay_corner.py docs/DN015_corner_speed_v71.md docs/DN015_corner_replay_v71.csv
git diff --cached --stat
```

ROS 2 Jazzy 참고 자료

- [SpeedLimit 메시지](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/msg/SpeedLimit.msg)
- [Controller Server의 speedLimitCallback](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_controller/src/controller_server.cpp)

## DN016 시작 · 실행 흐름 관찰

다른 터미널에서 `bash scripts/p4_corner_speed.sh trace`를 실행한다. observer READY가 표시된 후 RViz에서 새 목표를 보낸다. 정상 도착을 관찰한 뒤 두 번째 목표는 진행 중 RViz에서 취소해 본다. 목표 ID별로 navigate_to_pose, compute_path_to_pose, follow_path와 복구 행동의 상태 변화를 기록한다. 선택 토픽 /behavior_tree_log가 발행될 때만 개별 BT 이벤트가 추가된다. ROS 액션의 상태는 결과 코드나 BT 내부 분기 전체를 담지 않는다. first_seen에는 구독 직전의 이전 목표가 포함될 수 있으므로 새 목표 ID로 구분한다. 시각은 수신 시점의 최근 /clock이다. Ctrl+C로 종료하면 results/dn016/에 ZIP이 저장된다. 실패 및 복구 분기 실험은 별도로 진행한다. 코너 제어와 독립적인 관찰용 파일 scripts/p4_bt_trace.py도 저장소에 포함한다.
