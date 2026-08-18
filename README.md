# ROS 2 Parking Competition

제공된 Occupancy Grid Map을 이용해 다음 순서를 자동 수행하는 ROS 2 패키지입니다.

1. 출발지에서 A 진입점까지 Nav2 주행
2. A 구역으로 직선 후진(T자 주차)
3. A 진입점으로 전진 출차
4. B 진입점까지 Nav2 주행
5. B 구역으로 S자 후진(평행 주차)
6. B 진입점으로 전진 출차 후 출발지 복귀

## 좌표

PGM의 왼쪽 아래 화소가 맵 월드에서 `(-2.15, -1.05)`이며, 도면의 `(0, 0)`은
ROS `map` 프레임의 `(0, 0)`과 같습니다. 따라서 아래 좌표에 YAML origin을 더하지
않습니다. 모든 거리는 m, 각도는 rad입니다.

| 위치 | x | y | yaw |
| --- | ---: | ---: | ---: |
| 출발 | 1.8 | 0.9 | 3.14 |
| A 진입 | 0.9 | 4.2 | 0.0 |
| A 중심 | 0.0 | 4.2 | 0.0 |
| B 진입 | 2.75 | 2.55 | -1.57 |
| B 중심 | 2.1 | 3.3 | -1.57 |

A/B 중심과 출발 Pose는 제공값이고, 두 진입 Pose는 제공된 맵을 기준으로 선정한
초기값입니다. `0.7 x 0.3 m`는 출발 영역 크기이며 차량 실측 크기가 아닙니다.
진입 Pose와 Nav2 footprint은 실차 치수로 반드시 조정해야 합니다.

## 구성

```text
/scan --------------------------> AMCL + Nav2 ----> /cmd_vel_nav ----+
                                                                     |
precision path ------------------------------> /cmd_vel_parking -----+
                                                                     v
mission: start -> A reverse -> B reverse -> start       mux -> safety -> /cmd_vel
                                                                        |
/imu + /vesc/state -> xycar_odometry -> /odom + TF                      v
                                                         xycar_motor_bridge
                                                                        |
                                                                        v
                                                       /xycar_motor [angle, speed]
```

- `mission`: Nav2 목표와 A/B 정밀 주차 경로를 순서대로 실행합니다.
- `path_controller`: 진입/중심 Pose의 방향을 맞춘 베지어 경로를 저속 순수추종합니다.
- `command_mux`: Nav2와 정밀 주차 속도 명령 중 현재 미션 소스만 선택합니다.
- `safety`: watchdog, LiDAR/초음파 전·후방 정지, 비상정지와 속도 제한을 적용합니다.
- `xycar_odometry`: IMU yaw와 VESC eRPM으로 `/odom`, `odom -> base_link` TF를 만듭니다.
- `xycar_motor_bridge`: Ackermann 기구학으로 `/cmd_vel`을 Xycar 조향/속도로 변환합니다.

원본 FSD 저장소의 경로 추종, 명령 선택, 안전 필터 구조를 재사용했습니다. 차선 감지,
카메라, V2V, LED, SLAM 실험 코드와 기존 build/install/log 산출물은 이 브랜치에서
제거했습니다.

## Xycar 하드웨어 계약

`C:/Users/smko1/바탕 화면/src`의 드라이버와 주행 코드에서 다음 계약을 적용했습니다.

| 인터페이스 | 타입/형식 | 이 패키지의 사용 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan`, `laser_frame` | AMCL, costmap, 안전정지 |
| `/imu` | `sensor_msgs/Imu`, `base_imu_link` | yaw와 yaw rate |
| `/vesc/state` | `Float32MultiArray` | `[전압, 전류, eRPM, duty, tacho, fault]` |
| `/xycar_ultrasonic` | `Int32MultiArray` | `L, FL, FM, FR, R, BR, BM, BL` cm |
| `/xycar_motor` | `Float32MultiArray` | `[조향 출력, 속도 출력]`, 20 Hz |
| `/parking/emergency_stop` | `std_msgs/Bool` | `true`면 즉시 정지 |

LiDAR와 IMU 드라이버는 기본 launch에 포함했습니다. 포트는 각각 `/dev/ttyLIDAR`,
`/dev/ttyIMU`이며 초음파 드라이버는 `/dev/ttySonic`을 사용합니다. 제공된 `src`에는
`/xycar_motor`를 실제 VESC로 전달하는 모터 패키지가 없으므로, 차량에 설치된 기존
Xycar/VESC 모터 노드가 이 토픽을 구독해야 합니다.

`xycar_imu`의 현재 구현은 `(w,x,y,z)`를 ROS 필드 `(x,y,z,w)`에 기록하므로
`legacy_quaternion_order: true`로 보정합니다. IMU 드라이버를 수정하면 이 값을
`false`로 바꿔야 합니다. VESC가 없을 때 명령 속도로 odom을 추정하는 폴백은 오차가
크므로 기본 비활성화했습니다.

## 빌드와 실행

ROS 2 Humble과 Nav2가 설치된 Ubuntu 환경을 기준으로 합니다. 같은 colcon workspace에
`parking_competition`, `xycar_lidar`, `xycar_imu`, `xycar_ultrasonic` 패키지가 있어야 합니다.

```bash
colcon build --symlink-install --packages-up-to parking_competition
source install/setup.bash
ros2 launch parking_competition parking_competition.launch.py
```

이미 별도 bringup에서 센서를 실행한다면 중복 드라이버만 끕니다.

```bash
ros2 launch parking_competition parking_competition.launch.py \
  use_xycar_drivers:=false use_ultrasonic:=false
```

맵, TF, LaserScan이 정상인지 RViz에서 확인한 뒤 미션을 시작합니다.

```bash
ros2 service call /parking/start_mission std_srvs/srv/Trigger "{}"
ros2 topic echo /parking/mission_status
```

실행 중 취소는 다음과 같습니다.

```bash
ros2 service call /parking/cancel_mission std_srvs/srv/Trigger "{}"
ros2 topic pub --once /parking/emergency_stop std_msgs/msg/Bool "{data: true}"
```

## 실차 조정 순서

1. `config/xycar_hardware.yaml`의 `wheelbase_m`, 최대 조향각, 조향 방향과 트림을 측정합니다.
2. launch의 `lidar_*`, `imu_*` 인자로 `base_link` 기준 센서 장착 위치를 입력합니다.
3. `config/nav2_params.yaml`의 footprint와 `minimum_turning_radius`를 실차에 맞춥니다.
4. 바퀴를 띄운 상태에서 직진/좌/우/전진/후진과 비상정지를 먼저 확인합니다.
5. 수동으로 A/B 진입 Pose에 놓고 AMCL 오차와 초음파 인덱스를 확인합니다.
6. A 단독, B 단독 검증 후 전체 미션을 시험합니다.

실측 전 초기값은 휠베이스 `0.26 m`, 최대 조향각 `0.45 rad`입니다. Xycar 소스에서
확인된 값은 직진 트림 `-20`, 조향 스케일 `0.42`, 속도 환산 `0.08 m/s/command`,
eRPM 환산 `4614 eRPM/(m/s)`, 최소 구동 명령 `4`입니다. 좌우 조향 한계가 비대칭이라
Nav2 최소 회전반경 초기값은 보수적으로 `0.75 m`를 사용합니다.
