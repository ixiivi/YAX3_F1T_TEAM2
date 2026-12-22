# ieee_aslam: Cartographer 위치 추정 (IEEE 2027)

AMCL 대신 **Cartographer 순수 위치 추정(pure localization)**을 써요. 제어판의 "위치 추정 = Cartographer (IEEE)"가 이 패키지를 실행해요.

- 기존 slam_toolbox 맵(.pgm/.yaml), 웨이포인트, pure pursuit, MPPI는 **그대로** 써요.
- Cartographer 맵(`maps/carto/<맵>.pbstream`)은 위치 추정에만 쓰고, 기존 맵 위 어디에 있는지 정렬값(`maps/carto/<맵>.yaml`)으로 맞춰요.
  - `maps/` 바로 아래에 두지 않는 이유: 맵 목록(`maps/*.yaml`)에 섞여 보이지 않게 하려는 거예요.
  - 정렬값에는 기준 맵의 원점과 크기도 적어 둬요. 같은 이름으로 맵을 다시 만들면 실행할 때 알려 줘요.

## 구조
```
map ──(정적, carto/<맵>.yaml)──> carto_map ──(Cartographer 50 Hz)──> odom ──(vesc_to_odom)──> base_link
```
| 노드 | 역할 |
|---|---|
| `cartographer_node` | `.pbstream`을 불러와 위치만 추정, `carto_map → odom` TF |
| `static_transform_publisher` | `map → carto_map` (정렬값) |
| `carto_bridge` | `/tracked_pose` → `/amcl_pose` (pure pursuit 호환), `/initialpose` → 그 위치에서 다시 시작, `/request_nomotion_update`는 무시 |
| `map_server` | 기존 `.yaml` 맵을 `/map`으로 (AMCL 때와 같음) |
| `global_localize` | 시작 위치를 스캔 매칭으로 찾아 `/initialpose`로 보냄 (`auto:=false`로 끔) |

## 맵 준비 (트랙마다 한 번)
**제어판 (기본)**
1. SLAM을 켜면 주행 녹화가 같이 시작돼요(`bags/slam_<시각>/seg_01`).
2. "맵 저장"을 누르면 평소처럼 기준 맵을 저장해요. 그다음 **Carto 탭에서 Cartographer 맵을 자동으로 만들고 정렬까지 해요.**
   - 걸리는 시간은 주행한 시간과 비슷해요.
   - ROS 도메인 88에서 녹화를 다시 틀기 때문에, 차의 노드와는 섞이지 않아요.
3. 저장한 뒤에도 SLAM을 계속하면 다음 구간(`seg_02`)을 이어서 녹화해요. 다시 저장하면 **처음부터의 모든 구간**으로 다시 만들어요.

**터미널 (녹화 파일이 있을 때)**
```bash
ros2 run ieee_aslam carto_from_bag.sh DLAB ~/MAGP/MAGP/bags/slam_1222_1500/seg_01 [seg_02 ...]
```

**차에서 Cartographer로 바로 만들기**
```bash
# bringup만 켠 상태에서 (slam_toolbox, AMCL은 끄기: 둘 다 map -> odom을 내보내요)
ros2 launch ieee_aslam carto_mapping_launch.py
~/MAGP/MAGP/save_carto_map.sh DLAB      # 기준 맵 DLAB.yaml에 맞춰 저장, 정렬
```

`align_map` 결과를 확인하세요.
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
