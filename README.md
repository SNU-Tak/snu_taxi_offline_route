# snu_taxi_offline_route

SNU Taxi 스택의 오프라인 지도와 전역 경로 계획입니다. CARLA에서 한 번 뽑아 둔 lane 지도로
경로를 계산하므로, 주행 중 planner 쪽이 CARLA HD map에 직접 묻지 않습니다.

## Packages

- `snu_taxi_offline_map/`: `OfflineMap` 데이터 구조(lane, named goal)와 YAML loader, 지도 도구
  (lane 추출, 그림, 좌표 확인), 지도 데이터 `assets/<map>/`.
- `snu_taxi_route_planner/`: ROS 2 노드 `route_planner_node`. offline map + ego odometry + goal request
  → `/perception/<ego>/route/{center,left,right,...}`, 지도 lane marker. RViz 2D Goal Pose용
  `rviz_goal_adapter.py`도 이 패키지에 있습니다.

## 지도 폴더

지도는 `snu_taxi_offline_map/assets/<map>/`에 있고 `share/snu_taxi_offline_map/assets`로 설치됩니다.
둘 다 CARLA level `snu_eng_upper`에서 뽑았습니다.

| 폴더 | 내용 | 쓰는 곳 |
|---|---|---|
| `snu_upper_eng_v1` | Driving 차선만 | bringup launch 기본(town 이름으로 고름, `_TOWN_MAP_DIRS`) |
| `snu_upper_eng_v1_sp` | Driving + Shoulder·Parking 차선(이웃으로만, 경로 탐색은 Driving) | 평가 하네스 기본(`map_dir:=snu_upper_eng_v1_sp`) |

| 파일 | 내용 | `OfflineMap` 필드 |
|---|---|---|
| `lanes/graph.yaml` | lane centerline, 왼쪽 이웃, 후속 lane | `lanes` |
| `lanes/metadata.yaml` | 추출 도구·CARLA 빌드·설정 기록 | — |
| `goals/named.yaml` | (선택) 이름 붙인 goal | `named_goals` |

- `snu_taxi::offline_map::load_offline_map(map_dir)`가 있는 레이어만 읽습니다. `map_id`는 폴더 이름입니다.
  경로 상수는 `snu_taxi_offline_map/include/snu_taxi_offline_map/loader.hpp`에 있습니다.
- route_planner는 `map_dir` 파라미터를 받습니다(lane이 없으면 시작 실패).
- 좌표는 map frame입니다(CARLA 대비 y 반전: `carla_x = x`, `carla_y = -y`).

## Scripts

명령은 workspace root 기준입니다. `MAP`은 `snu_taxi_offline_map/assets/` 아래 지도 폴더 이름 또는 경로입니다.

### CARLA → lane 추출

해당 CARLA 빌드를 띄우고 지도가 로드된 상태에서 실행합니다(`carla` python 패키지는 user
site-packages 또는 `CARLA_ROOT`에서 찾음). CARLA 패키지나 지도를 바꾸면 lane을 다시 뽑아야 합니다.

```bash
CARLA_ROOT=<CARLA 패키지> ros2 run snu_taxi_offline_map export_offline_map.py \
    --map-dir src/snu_taxi_offline_route/snu_taxi_offline_map/assets/MAP
```

- 출력: `MAP/lanes/graph.yaml`, `MAP/lanes/metadata.yaml`.
- Shoulder·Parking 차선까지 넣으려면 `--config snu_taxi_offline_map/config/map_export_shoulder_parking.yaml`
  (`generate_waypoints()`는 Driving만 돌려주므로 OpenDRIVE에서 `get_waypoint_xodr`로 뽑습니다. `--xodr`로
  xodr 파일을 직접 줄 수도 있습니다).
- 설정: `snu_taxi_offline_map/config/map_export.yaml`(`--config`로 변경). `carla.town`이 비어 있으면 지금 로드된
  world에서 뽑습니다. 에디터 PIE 지도(`snu_eng_upper`)는 `load_world`가 안 되므로 비워 둡니다.
- `MAP/goals/named.yaml`이 있으면 `entry_lane_id`가 추출된 lane에 있는지 검사합니다.

### 지도 그림

`matplotlib`, `PyYAML`이 필요하고 CARLA는 필요 없습니다.

```bash
ros2 run snu_taxi_offline_map visualize_offline_map.py src/snu_taxi_offline_route/snu_taxi_offline_map/assets/MAP
```

`MAP/lanes/preview.png`와 `MAP/overview.png`(lane centerline + 진행 방향 화살표, named goal)를 씁니다.

### 지도 좌표 확인

지도의 x, y 좌표나 특정 지점의 nearest lane / yaw / goal publish 명령을 얻을 때 씁니다.

```bash
# 인터랙티브: 지도를 띄우고 클릭하면 터미널에 좌표/차선 정보 출력
ros2 run snu_taxi_offline_map inspect_map_point.py MAP --show

# 좌표를 알고 있을 때 바로 조회 (창 없이)
ros2 run snu_taxi_offline_map inspect_map_point.py MAP --query 110.8 -19.0
```

- `--show`: 클릭한 지점의 nearest lane id, 거리, yaw, 그대로 쓸 수 있는 `spawn_x/spawn_y/spawn_yaw`
  launch 인자와 `goal_request` publish 명령을 출력합니다.
- `--output <path>`: 지도를 이미지로 저장(`--labels`로 lane id 표시).

## 출처·라이선스

INRoL 연구실의 `INRoL-HSB/carla_offline_route_mockup`(비공개)을 가져와 SNU Taxi 프로젝트에 맞게 수정해
사용했습니다. 패키지 이름을 바꾸고 SNU 캠퍼스 지도를 넣었으며, 연구실 전용 레이어와 도구는 뺐습니다.
라이선스는 Apache-2.0입니다([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)).
