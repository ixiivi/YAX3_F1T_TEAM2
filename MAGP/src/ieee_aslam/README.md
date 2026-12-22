# ieee_aslam: Cartographer 위치 추정 (IEEE 2027)

AMCL 대신 **Cartographer 순수 위치 추정(pure localization)**을 써요. 제어판의 "위치 추정 = Active SLAM"이 이 패키지를 실행해요.

- 기존 slam_toolbox 맵(.pgm/.yaml), 웨이포인트, pure pursuit, MPPI는 **그대로** 써요.
- Cartographer 맵(.pbstream)은 위치 추정에만 쓰고, 기존 맵 위 어디에 있는지 정렬값(`<맵>.carto.yaml`)으로 맞춰요.

## 구조
```
map ──(정적, <맵>.carto.yaml)──> carto_map ──(Cartographer 50 Hz)──> odom ──(vesc_to_odom)──> base_link
```
| 노드 | 역할 |
|---|---|
| `cartographer_node` | `.pbstream`을 불러와 위치만 추정, `carto_map → odom` TF |
| `static_transform_publisher` | `map → carto_map` (정렬값) |
| `carto_bridge` | `/tracked_pose` → `/amcl_pose` (pure pursuit 호환), `/initialpose` → 그 위치에서 다시 시작, `/request_nomotion_update`는 무시 |
| `map_server` | 기존 `.yaml` 맵을 `/map`으로 (AMCL 때와 같음) |
| `global_localize` | 시작 위치를 스캔 매칭으로 찾아 `/initialpose`로 보냄 (`auto:=false`로 끔) |

## 맵 준비 (트랙마다 한 번)
**방법 A: 차에서 바로**
```bash
# bringup만 켠 상태에서 (slam_toolbox, AMCL은 끄기: 둘 다 map -> odom을 내보냄)
ros2 launch ieee_aslam carto_mapping_launch.py
# 트랙을 천천히 1~2바퀴 돌고
~/MAGP/MAGP/save_carto_map.sh DLAB_carto DLAB     # maps/DLAB_carto.pbstream + maps/DLAB.carto.yaml
```

**방법 B: 녹화(rosbag)에서** (추천: 한 번 녹화하면 slam_toolbox, Cartographer 맵을 둘 다 다시 만들 수 있어요)
```bash
~/MAGP/MAGP/record_bag.sh dlab_map      # 주행하는 동안 녹화, Ctrl+C로 끝
ros2 launch ieee_aslam carto_mapping_launch.py from_bag:=true use_sim_time:=true
ros2 bag play ~/MAGP/MAGP/bags/dlab_map --clock --topics /scan /odom /tf_static
~/MAGP/MAGP/save_carto_map.sh DLAB_carto DLAB
```

`align_map`의 결과를 확인하세요.
- `walls: mean distance`는 몇 cm 이하여야 하고, `within 10 cm` 비율이 높아야 해요.
- `WARNING: runner-up`이 나오면 대칭 트랙이라 반대로 맞췄을 수 있어요. RViz로 확인하세요.

## 실행
```bash
ros2 launch ieee_aslam active_slam_launch.py map:=$HOME/MAGP/MAGP/maps/DLAB.yaml
```
그다음 pure pursuit나 MPPI를 평소처럼 켜면 돼요.

## 설치 (젯슨에 한 번)
`sudo apt install ros-humble-cartographer-ros`

이 젯슨은 apt 설정에 `jammy-updates`가 빠져 있어서 `libabsl-dev` 버전 충돌이 나요. 2026-12-22에 그 저장소를 잠깐 켜서 설치했어요.

## 참고
- 설정은 ForzaETH race stack(ros2-humble)의 Cartographer 설정을 우리 차에 맞춘 거예요(`config/*.lua`).
- 시뮬 검증: `tools/sim/carto_sim.sh`
