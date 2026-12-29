# VESC 설정 백업

VESC 60 MK6 HP, 펌웨어 v7.00, 모터 Traxxas Velineon 3500 기준.
**다른 차의 파일을 넣지 않는다.** 모터 감지값과 회전 방향이 차마다 다르다.

| 차 | 모터 설정 (MCConfiguration) | 앱 설정 (APPConfiguration) |
|---|---|---|
| 2호차 = 붕붕이 (모듈 2팀) | `car2_boongboong/motor_foc_20261113.xml` | `car2_boongboong/app_20261113.xml` |
| 1호차 | `car1/motor_foc_20261114.xml` | `car1/app_20261114.xml` |

11/13~14에 저장한 값이다. 그 뒤 차에서 바꾼 값이 있는지는 확인하지 않았다.

## 주요 값

| 항목 | 2호차 (붕붕이) | 1호차 |
|---|---|---|
| 구동 모드 | FOC | FOC |
| R / L / Flux | 6.6 mΩ / 2.63 µH / 0.765 mWb | 7.4 mΩ / 2.66 µH / 0.737 mWb |
| Speed PID Kp / Ki / Kd | 0.003 / 0.005 / 0.0002 | 0.003 / 0.005 / 0.0002 |
| 모터 전류 | 60 / -60 A | 60 / -60 A |
| 저전압 차단 (시작 / 끝) | 10 / 8 V | 10 / 8 V |
| 파일에 적힌 배터리 셀 수 | 4 | 3 |
| 회전 방향 반전 | 끔 | 켬 |

## 복구 방법

VESC Tool은 Jetson(ARM)에서 돌아가지 않으므로 노트북에서 한다.

1. 바퀴를 띄우고 VESC를 USB로 연결한다. 펌웨어가 v7.00인지 확인한다.
2. 덮어쓰기 전에 지금 설정을 먼저 저장한다 (Motor, App 둘 다).
3. File → Load Motor Configuration XML → 그 차의 `motor_...xml` → Write Motor Configuration
4. File → Load App Configuration XML → 그 차의 `app_...xml` → Write App Configuration
5. 다시 Read 해서 값과 Enable Servo Output = True를 확인한다.

## 주의

- 저전압 차단 10 / 8 V는 3S용이다. **4S를 꽂기 전에는 차단 전압을 먼저 올린다.**
- 저장할 때 Motor와 App을 구분한다. 파일 첫 부분이 `<MCConfiguration>`이면 모터, `<APPConfiguration>`이면 앱 설정이다.
