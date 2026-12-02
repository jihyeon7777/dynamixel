# DYNAMIXEL 그리퍼 ROS 2 셋업 기록

작성일: 2026-10-07

DYNAMIXEL XC430-T240BB-T 2개로 손가락 2개짜리 대칭 그리퍼를 만들고, ROS 2 Jazzy의 ros2_control로 구동한다. 그리퍼는 로봇팔에 달지 않고 단독으로 쓴다.

**현재 상태:** XC430 1개로 실제 구동 테스트까지 끝냈다. 두 번째 모터가 도착하면 연결, 영점 보정, 대칭 동작 확인, 잡는 힘 튜닝을 진행한다.

**모터 후보 추가 (같은 날):** XC330-M288-T(ID 3)도 테스트했다. 이 모터는 전류 센서가 있어서 잡는 힘을 mA 단위로 정할 수 있다. 그리퍼용으로는 이쪽이 유리하다(9장). 패키지는 두 모델을 모두 지원한다(`dxl_series` 인자).

**2026-10-26:** XC330-M288-T 2개(ID 1, 2)를 이어서 연결했다. 명령 한 번(`move_deg <각도>`)으로 두 모터를 동시에 구동하는 데 성공했다(10장).

**2026-12-01:** 그리퍼를 조립했다([open_adaptive_2finger_gripper](https://github.com/co1one/open_adaptive_2finger_gripper) 설계 그대로). 영점 보정, 방향, 관절 범위를 정해서 launch 기본값에 넣었다. 이제 **옵션 없이 `ros2 launch dxl_gripper gripper.launch.py`만 하면 된다.** 0°(끝끼리 살짝 닿음) ~ 51.6°(최대 벌림) 사이에서 두 손가락이 대칭으로 움직이는 것을 확인했다. 18.3 mm 원통으로 잡기 테스트를 해서 잡는 힘(400 mA)과 잡힘 판정 기준을 정했다(11장).

**현재 상태 (2026-12-01):** 시연용 조종 창을 만들었다. **`ros2 launch dxl_gripper demo.launch.py` 한 줄이면 그리퍼와 조종 창이 같이 뜬다(12장).**

---

## 1. 하드웨어 / 환경

| 항목 | 내용 |
|---|---|
| 모터 | XC430-T240BB-T (모델번호 1080). T240 기어비이고 볼베어링(BB)이 들어갔으며 TTL(-T) 통신 |
| 프로토콜 | DYNAMIXEL Protocol 2.0 |
| 공장 기본값 | ID 1, 57600 bps |
| 전압 | 6.5 ~ 14.8 V (권장 12 V), 측정값 12.0 V |
| 해상도 | 4096 pulse/rev, 위치 범위 0 ~ 4095 |
| USB 변환기 | U2D2 (FTDI FT232H, `0403:6014`) |
| 포트 (launch 기본값) | `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT7WB92T-if00-port0` |
| OS | Ubuntu 24.04.4 LTS |
| ROS | ROS 2 Jazzy (`/opt/ros/jazzy`) |
| 권한 | 사용자 `jh`가 `dialout` 그룹에 들어 있어 sudo 없이 포트 접근 가능 |

포트 경로는 `ttyUSB0` 대신 by-id 경로를 쓴다. 처음에는 U2D2가 `ttyUSB0`이었다. 그런데 PL2303 시리얼 케이블(`ttyUSB1`, Dynamixel과 관계없음)이 함께 꽂히면서 U2D2가 `ttyUSB2`로 바뀌었다. by-id 경로는 USB 번호가 바뀌어도 그대로다.

모터 매뉴얼: <https://docs.robotis.com/docs/dxl/model_reference/x_series/xc_series/xc430-t240bb>

**XC430의 중요한 특징: 전류 센서가 없다.**

- Present Current와 Goal Current 항목이 없고, 대신 Present Load(주소 126, 0.1 % 단위)만 있다.
- 그래서 그리퍼에 흔히 쓰는 전류 기반 위치제어(모드 5)를 쓸 수 없다.
- 잡는 힘은 PWM Limit(주소 36, 0 ~ 885)으로만 제한한다.

**드라이버 호환:** ROBOTIS 드라이버는 모델번호 1080을 `xc430_w240.model`로 인식한다. 제어 테이블이 같아서 그대로 쓸 수 있다.

### 주요 제어 테이블 주소

| 주소 | 이름 | 비고 |
|---|---|---|
| 7 | ID | EEPROM |
| 10 | Drive Mode | bit0 = 회전 방향 반전 |
| 11 | Operating Mode | 1 속도, 3 위치, 4 확장위치, 16 PWM |
| 20 | Homing Offset | ±1024 pulse (±90°) |
| 36 | PWM Limit | 0 ~ 885 |
| 48 / 52 | Max / Min Position Limit | 위치 모드에서 하드웨어 범위 제한 |
| 64 | Torque Enable | |
| 108 / 112 | Profile Acceleration / Velocity | |
| 116 | Goal Position | |
| 126 | Present Load | 0.1 %, signed |
| 132 | Present Position | |
| 146 | Present Temperature | |

---

## 2. 모터 설정

### 모터 A (현재 연결된 1번째 모터)

| 항목 | 받았을 때 | 현재 |
|---|---|---|
| ID | 1 | **2** |
| Baud rate | 57600 | 57600 |
| Operating Mode | **16 (PWM)** | **3 (위치)** |
| PWM Limit | - | 300 |
| Drive Mode | - | 0 |
| Homing Offset | - | 0 |
| Profile Velocity / Acceleration | - | 50 / 20 |
| 위치 | 1053 | 2048 (0 rad) |
| 하드웨어 에러 | 없음 | 없음 |

- 받았을 때 Operating Mode가 공장 기본값(3)이 아닌 16(PWM)이었다. 누가 바꿔둔 것으로 보인다.
- ID 2로 바꾼 이유: 새 모터는 기본값이 ID 1이라 그대로 이어서 연결할 수 있다.
- Operating Mode, PWM Limit, Drive Mode, Homing Offset, Profile 값은 **launch 할 때마다 드라이버가 xacro 설정값으로 다시 쓴다.**

### 모터 B (미도착)

- 기본값 ID 1로 연결할 예정이다.
- xacro 설정상 `dxl1_id=1`, `dxl2_id=2`다. 어느 쪽 손가락을 어느 ID에 둘지는 조립할 때 정한다.

---

## 3. 소프트웨어 구성

```
~/Desktop/Dynamixel/
├── gripper_setup.md                      ← 이 문서
└── ros2_ws/
    └── src/
        ├── dynamixel_hardware_interface/ ← ROBOTIS 드라이버 (jazzy 브랜치, v1.5.2, commit 3375b3d)
        ├── dynamixel_interfaces/         ← 드라이버 메시지/서비스 (v1.0.1)
        └── dxl_gripper/                  ← 그리퍼 패키지 (직접 작성)
            ├── urdf/dxl_gripper.urdf.xacro           모델 + 설정값(ID, 방향, 영점, 힘, 속도)
            ├── urdf/dxl_gripper.ros2_control.xacro   모터 2개 ↔ 관절 1개 매핑
            ├── config/controllers.yaml               GripperActionController 설정
            ├── launch/gripper.launch.py              그리퍼만 실행
            ├── launch/demo.launch.py                 그리퍼 + 조종 창 (12장)
            ├── scripts/move_deg.py                   ros2 run dxl_gripper move_deg <각도>
            ├── scripts/dxl_monitor.py                토크 OFF 상태에서 위치 읽기 (보정용)
            └── scripts/gripper_gui.py                시연용 조종 창 (12장)
```

- 드라이버 2개를 apt 대신 소스로 빌드한 이유: 작업 당시 sudo를 쓸 수 없었다.
- **드라이버 소스를 한 곳 수정했다** (`src/dynamixel/dynamixel_info.cpp`, 펌웨어별 모델 파일 선택 로직, 9장 참고). XC330을 구 펌웨어(V53 미만) 그대로 쓰려면 이 수정이 필요하다. 그래서 apt 버전으로 바꾸려면 먼저 모터 펌웨어를 업데이트해야 한다.
- 펌웨어를 업데이트했거나 XC430만 쓴다면 `sudo apt install ros-jazzy-dynamixel-hardware-interface`로 바꿔도 된다. 그러면 소스 폴더 2개는 지운다.
- apt로 이미 설치되어 있던 것: `ros-jazzy-dynamixel-sdk` 4.0.3, `gripper_controllers`, `parallel_gripper_controller`, ros2_control 4.44.

빌드:

```bash
cd ~/Desktop/Dynamixel/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

---

## 4. 설계 결정

### ros2_control을 쓴 이유
- 그리퍼 표준 액션(`control_msgs/action/GripperCommand`)으로 열고 닫을 수 있다.
- joint_states, TF, RViz 연동이 자동으로 된다.
- 지금은 단독 그리퍼지만, 나중에 다른 ROS 노드나 MoveIt에서 그대로 쓸 수 있다.

### 관절 1개로 모터 2개 구동 (transmission matrix)

```
GripperActionController  ──position──▶  gripper_joint (1개)
                                           │ joint_to_transmission   = [1, 1]
                                           │ transmission_to_joint   = [0.5, 0.5]
                                  ┌────────┴────────┐
                              dxl1 (ID 1)       dxl2 (ID 2)
                              Drive Mode 0      Drive Mode 1 (반대 방향)
```

- `gripper_joint`의 단위는 rad다. **0 = 완전히 닫힘, 값이 클수록 벌어짐**이 되도록 보정한다.
- 두 모터는 같은 값을 명령받는다. 2번 모터는 Drive Mode로 방향을 뒤집어서 대칭으로 움직인다.
- 상태값(위치, 속도, 부하)은 두 모터의 평균이다.
- 단위 기준: 모터 raw 2048 = 0 rad, 1 pulse = 0.001534 rad.

### 잡는 힘 처리 (전류 센서가 없어서)
- 최대 출력은 `PWM Limit`으로 제한한다. 기본값 300/885, 약 34 %다.
- 잡는 방법: 물체보다 더 닫힌 위치를 명령한다. 그러면 손가락이 물체에 막혀 멈추고, 그 상태로 PWM Limit만큼의 힘으로 계속 누른다.
- 컨트롤러는 `allow_stalling: true`로 설정했다. 0.5초 동안 속도가 0.05 rad/s보다 작으면 잡은 것으로 보고 액션을 성공 처리한다(`stalled: true`).
- `effort` 상태값에 Present Load(%)를 매핑했다. 잡았는지 판단하는 데 쓸 수 있다.

---

## 5. 실행 방법

```bash
cd ~/Desktop/Dynamixel/ros2_ws && source install/setup.bash

# 조립한 그리퍼 (XC330 × 2). 보정값이 기본값이라 인자가 필요 없다 (11장)
ros2 launch dxl_gripper gripper.launch.py
ros2 launch dxl_gripper gripper.launch.py goal_current:=200   # 잡는 힘만 바꾸기 (mA)

# (예전 테스트용) 모터 1개만. 기본값이 그리퍼 보정값이라 방향/영점을 0으로 되돌린다
ros2 launch dxl_gripper gripper.launch.py single_motor:=true dxl1_id:=3 dxl1_drive_mode:=0 dxl1_homing_offset:=0
ros2 launch dxl_gripper gripper.launch.py dxl_series:=xc430 single_motor:=true dxl1_id:=2 dxl1_drive_mode:=0 dxl1_homing_offset:=0

# 실제 모터 없이 테스트
ros2 launch dxl_gripper gripper.launch.py use_mock_hardware:=true
```

다른 터미널에서 명령:

```bash
source ~/Desktop/Dynamixel/ros2_ws/install/setup.bash

# 각도 명령 (deg, -180 ~ 180). 모든 모터가 이 각도로 같이 움직이고, 도착하면 결과를 출력한다
ros2 run dxl_gripper move_deg 90

# 같은 명령을 rad로 액션에 직접 보내기
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 1.0}}"

# 상태 보기
ros2 topic echo /joint_states
ros2 control list_controllers

# 드라이버 서비스 (에러 복구 등)
ros2 service list | grep dynamixel_hardware_interface   # reboot_dxl, set_dxl_torque, get/set_dxl_data
```

### launch 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `port_name` | U2D2 by-id 경로 | 시리얼 포트 |
| `baud_rate` | `57600` | 통신 속도 |
| `use_mock_hardware` | `false` | true면 가상 하드웨어 |
| `single_motor` | `false` | true면 모터 1개(dxl1만) |
| `dxl_series` | `xc330` | `xc430`이면 위치 모드(3), effort = Present Load %. `xc330`이면 전류 기반 위치 모드(5), effort = Present Current mA |
| `goal_current` | `400` | xc330 전용. 잡는 힘 상한 (mA, 최대 2352). 400은 11장 잡기 테스트로 정함 |
| `dxl1_id` / `dxl2_id` | `1` / `2` | 모터 ID |
| `dxl1_drive_mode` / `dxl2_drive_mode` | `1` / `0` | 회전 방향 (2026-12-01 보정값) |
| `dxl1_homing_offset` / `dxl2_homing_offset` | `1158` / `-1154` | 영점 보정 (pulse, 2026-12-01 보정값) |
| `min_position_limit` / `max_position_limit` | `0` / `4095` | 모터 쪽 위치 범위 제한 (pulse). 위치 모드(3, xc430)에서만 쓰인다. xc330(모드 5)에서는 무시된다 |
| `pwm_limit` | `300` | 최대 출력 (0 ~ 885), 잡는 힘 |
| `profile_velocity` | `50` | 이동 속도 (0.229 rpm 단위, 50 = 약 1.2 rad/s) |
| `profile_acceleration` | `20` | 가속도 |

컨트롤러 설정(`config/controllers.yaml`): update_rate 50 Hz, goal_tolerance 0.02 rad, stall_velocity_threshold 0.05 rad/s, stall_timeout 0.5 s.

---

## 6. 테스트 결과 (2026-10-07)

| 테스트 | 결과 |
|---|---|
| ping 스캔 | ID 1, 57600, 모델 1080 응답. 12.0 V, 34 °C, 에러 없음 |
| mock 하드웨어 | 컨트롤러 2개 active. 0.8 rad 명령 성공, 반대 손가락이 대칭으로 따라 움직임 |
| ID 변경 1 → 2 | 성공 (ping 확인) |
| 실제 구동 1차 (USB 지연 16 ms) | 목표 4개 모두 도달. 단, 읽기 실패(FastSyncRead -3002) 259건, 50 Hz overrun, 실제 37 Hz |
| 실제 구동 2차 (USB 지연 1 ms) | 목표 3개(1.5, -1.5, 0.0 rad) 모두 도달. **50.0 Hz, 읽기 실패 0건, overrun 0건** |
| 부하 (Present Load) | 아무것도 안 잡고 움직일 때 -1.2 ~ 3.5 % |

XC330 테스트 결과는 9장에 있다.

### USB 지연(latency_timer) 문제
FTDI 기본 지연은 16 ms다. 이 값이면 드라이버의 읽기가 한 번에 약 20 ms 걸려서 50 Hz를 못 맞추고 패킷이 깨진다. **반드시 1 ms로 설정해야 한다.**

- 영구 설정: `/etc/udev/rules.d/99-dynamixel-latency.rules`를 만들어 두었다.
  ```
  ACTION=="add", SUBSYSTEM=="usb-serial", DRIVERS=="ftdi_sio", ATTR{latency_timer}="1"
  ```
  이 규칙은 USB를 꽂을 때만 적용된다. 규칙을 만든 직후에는 USB를 한 번 다시 꽂아야 한다.
- 확인 방법: `cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer` → `1`이 나와야 한다.

---

## 7. 주의사항

- **영점 보정 전에는 모터 2개 모드로 실행하지 않는다.** 드라이버는 시작할 때 두 모터 위치의 평균을 목표로 잡는다. 그래서 두 모터의 영점이 다르면 켜자마자 손가락이 움직인다.
- **launch를 종료하면 토크가 꺼진다.** 잡고 있던 물체를 놓는다.
- Homing Offset이 ±1024(±90°)로 제한되는 것은 위치 모드(3)에서만이다. XC330(모드 5)은 ±1,044,479까지 된다(11장).
- URDF 관절 범위는 보정 후 −0.1 ~ 0.90 rad로 좁혔다(11장). ros2_control이 명령을 이 범위로 자른다. 모드 5에서는 모터 쪽 위치 제한이 작동하지 않아서 이 범위가 유일한 범위 제한이다.
- 물체에 막힌 채 계속 누르면 Overload 에러로 토크가 꺼질 수 있다. 그때는 `reboot_dxl` 서비스로 복구한다.
- **XC330-M은 5 V 모터다(최대 6 V).** 12 V를 쓰는 XC430과 같은 전원 버스에 절대 연결하지 않는다. 두 모델을 섞어 쓰는 구성은 피한다.
- **아직 확인하지 못한 것:**
  - 물체를 잡았을 때의 동작: stall 판정, 적절한 PWM Limit 값, Overload 발생 여부
  - 2번 모터의 Present Load 부호가 방향 반전과 함께 뒤집히는지 여부. 평균값이 맞게 나오는지 확인이 필요하다.

---

## 8. 다음 단계 (2번 모터가 오면)

- [ ] 그리퍼에 쓸 모터 결정: XC430-T240BB-T 또는 XC330-M288-T (9장 비교). 2026-10-26 기준 XC330 2개로 진행 중
- [ ] (XC330을 쓴다면) 두 모터 모두 DYNAMIXEL Wizard 2.0으로 펌웨어 업데이트. 하지 않으면 드라이버 수정본을 계속 써야 한다
- [x] 2번 모터를 이어서 연결하고 ping으로 두 ID가 모두 보이는지 확인 (XC330 ID 1, 2, 2026-10-26)
- [x] 명령 한 번으로 두 모터 동시 구동 (10장)
- [x] 그리퍼 조립 (2026-12-01)
- [x] 영점 보정 (11장. 반전 모드에서는 이 식의 부호가 반대라서 주의)
- [x] 방향 확인: + = 벌림 (ID1 Drive Mode 1, ID2 Drive Mode 0)
- [x] 완전히 벌린 위치 측정 → URDF 관절 범위 −0.1 ~ 0.90 rad
- [x] 측정한 값을 launch 기본값(`XACRO_ARGS`)과 xacro 기본값에 반영
- [ ] 실제 물체로 잡기 테스트: `goal_current` 튜닝, 잡힘 판정 기준, Overload 여부 확인 (11장 남은 일)
- [ ] (선택) URDF의 임시 박스 형상을 실제 치수나 메쉬로 교체

---

## 9. XC330-M288-T 테스트 (모터 후보)

### 스펙과 현재 상태

| 항목 | 내용 |
|---|---|
| 모델 | XC330-M288-T (모델번호 1240), 기어비 288.35:1, 23 g |
| 전압 | **3.7 ~ 6.0 V (권장 5.0 V)**, 측정값 5.0 V |
| 정지 토크 | 5.0 V에서 0.93 N·m (1.80 A) |
| 무부하 속도 | 5.0 V에서 81 rpm |
| 동작 모드 | 전류, 속도, 위치, 확장위치, **전류 기반 위치(5)**, PWM |
| 전류 | Current Limit(38) 기본 2352 mA, Goal Current(102), Present Current(126). 모두 1 mA 단위 |
| ID / Baud | **3** / 57600 |
| 펌웨어 | **49** (V53 미만) |
| 현재 설정 | Operating Mode 5, Goal Current 300, PWM Limit 300, 토크 OFF, 에러 없음 |

매뉴얼: <https://docs.robotis.com/docs/dxl/model_reference/x_series/xc_series/xc330-m288>

### XC430과 비교 (그리퍼 관점)

| | XC430-T240BB-T | XC330-M288-T |
|---|---|---|
| 전원 | 12 V | 5 V |
| 잡는 힘 제어 | PWM Limit으로 대략 제한 | **Goal Current로 mA 단위 제한** |
| effort 값 | Present Load (%) | Present Current (mA) |
| 계속 누를 때 | Overload 에러 위험 | 전류가 제한돼서 안정적 |
| 크기 / 무게 | 더 큼 | 23 g, 작음 |

### 드라이버 버그와 수정

**증상:** 처음 실행했을 때 위치가 계속 -3.14159(raw 0), 전류가 0으로 나왔다. 명령을 보내도 모터가 움직이지 않았다. 통신 에러는 없었다.

**원인:**
- XC330의 Indirect Data 주소는 펌웨어마다 다르다. V53 미만은 208 ~ 227이고, V53 이상은 224 ~ 251이다.
- 드라이버에는 구 펌웨어용 `xc330_m288_fw52.model`(208 기준)이 들어 있다.
- 그런데 선택 로직이 "기기 펌웨어 **이하**의 fw 파일 중 가장 높은 것"을 찾는다. 그래서 펌웨어가 정확히 52인 기기만 이 파일을 쓰고, 49인 이 모터는 기본 파일(224 기준)로 떨어졌다.
- 그 결과 엉뚱한 주소를 읽고 썼다. 모터 레지스터를 직접 읽어 208번지에 올바른 값이 있는 것을 확인했다.
- upstream(main, jazzy 브랜치)도 같은 코드라서 아직 고쳐지지 않았다(2026-10-07 기준).

**수정:** `dynamixel_info.cpp`에서 "기기 펌웨어 **이상**의 fw 파일 중 가장 낮은 것"을 고르도록 바꿨다. 그 결과:
- 펌웨어 49 → `xc330_m288_fw52.model`
- 펌웨어 53 이상 → 기본 파일
- XC430처럼 fw 파일이 없는 모델은 영향 없음

**근본 해결:** DYNAMIXEL Wizard 2.0으로 모터 펌웨어를 최신으로 업데이트한다. 그러면 원본 드라이버(apt 버전 포함)로도 동작한다.

### 테스트 결과 (드라이버 수정 후)

| 테스트 | 결과 |
|---|---|
| 모델 파일 선택 | `Device FW: 49, Selected Model: xc330_m288_fw52.model` |
| 시작 위치 읽기 | 0.566 rad (raw 2417, 직접 읽은 값과 일치) |
| 위치 명령 1.5 / -0.5 / 0.5 rad | 모두 도달 (도달값 1.483 / -0.488 / 0.485) |
| 움직이는 중 전류 | -109 ~ 103 mA (Goal Current 300 mA) |
| 통신 | 50.0 Hz, 읽기/쓰기 실패 0, overrun 0 |
| 전류 제한 + stall (Goal Current 10 mA) | 전류가 최대 12 mA로 묶임. 거의 못 움직이고 약 2초 만에 `stalled: true`, 액션 성공 |

---

## 10. 모터 2개 동시 구동 (XC330 × 2, 2026-10-26)

명령 한 번으로 두 모터가 같은 각도로 동시에 움직인다. 출발과 도착 시점의 차이는 기록 해상도(20 ms) 안이다.

### 연결된 모터

| ID | 모델 | 펌웨어 | 전압 | 연결 직후 위치 |
|---|---|---|---|---|
| 1 | XC330-M288-T (1240) | 49 | 4.9 V | raw 2966 (+80.7°) |
| 2 | XC330-M288-T (1240) | 49 | 4.9 V | raw 3427 (+121.2°) |

- 두 모터 모두 57600 bps, Drive Mode 0, Homing Offset 0, 에러 없음.
- 9장에서 ID 3이던 XC330과 같은 모터인지는 확인하지 않았다. 사용자는 ID를 1, 3으로 알고 있었지만, 버스에서 실제로 찾은 ID는 1, 2였다.
- U2D2는 이번에 `ttyUSB1`로 잡혔다. by-id 경로를 쓰기 때문에 상관없다.

### 동시에 움직이는 원리
- `gripper_joint` 관절 1개의 목표가 transmission `[1, 1]`을 거쳐 두 모터에 같은 값으로 들어간다.
- 드라이버는 두 모터의 Goal Position을 **SyncWrite 패킷 하나**로 보낸다. 그래서 두 모터가 같은 순간에 명령을 받는다.
- Profile Velocity와 Acceleration이 같으니 같은 거리를 같은 속도로 움직인다.

### 실행

```bash
# 터미널 1
cd ~/Desktop/Dynamixel/ros2_ws && source install/setup.bash
ros2 launch dxl_gripper gripper.launch.py dxl_series:=xc330 dxl1_id:=1 dxl2_id:=2 dxl2_drive_mode:=0

# 터미널 2
source ~/Desktop/Dynamixel/ros2_ws/install/setup.bash
ros2 run dxl_gripper move_deg 90
ros2 run dxl_gripper move_deg -45
```

- `dxl2_drive_mode:=0`으로 두 모터가 **같은 방향**으로 돈다. 그리퍼처럼 마주 보게 달아서 반대로 돌아야 하면 이 인자를 빼면 된다(기본값 1 = 2번 모터 반전).
- 각도 기준: 0° = raw 2048(정중앙), 범위 -180 ~ 180°. 영점을 보정한 뒤에는 0° = 손가락이 닫힌 위치가 된다.
- `move_deg`가 출력하는 "now" 값은 액션이 끝난 시점의 두 모터 평균이다. 허용 오차(goal_tolerance 0.02 rad ≈ 1.1°) 안에 들어오면 끝나서, 89°처럼 1° 정도 덜 간 값이 찍힌다. 모터는 그 뒤에 목표까지 마저 정착한다(측정 최종값 89.9 / 90.0°).
- 스크립트: `ros2_ws/src/dxl_gripper/scripts/move_deg.py`. `/gripper_controller/gripper_cmd` 액션(GripperCommand)에 rad로 바꿔서 보낸다.

### 측정 결과
각 모터 위치는 `/controller_manager/introspection_data/full`(best-effort QoS)의 `state_interface.dxl1/Present Position`, `dxl2/Present Position`에서 50 Hz로 기록했다.

| 명령 | 출발 (모터1 / 모터2) | 도착 (모터1 / 모터2) | 최종 위치 (모터1 / 모터2) | 이동 중 최대 차이 |
|---|---|---|---|---|
| 90° | 100 / 100 ms | 2200 / 2180 ms | 89.9 / 90.0° | 1.4° |
| -90° | 80 / 80 ms | 2660 / 2660 ms | -90.0 / -90.0° | 0.9° |
| 30° | 100 / 100 ms | 1960 / 1960 ms | 30.0 / 30.0° | 0.7° |

- 출발과 도착은 명령을 받은 시점부터 잰 시간이다.
- 통신은 50 Hz였고, 읽기/쓰기 실패와 overrun은 0건이었다.

### 주의
- **켤 때 두 모터가 서로의 중간 위치로 맞춰진다.** 드라이버는 시작 목표를 두 모터 위치의 평균으로 잡는다. 이번에는 위치가 약 40° 차이 나서, launch 직후 각 모터가 약 20°씩 움직였다. 그리퍼로 조립한 뒤에는 영점 보정(Homing Offset)으로 두 모터의 0°를 맞춰야 한다(8장).
- 한 모터가 막혀도 다른 모터는 계속 목표로 간다. 컨트롤러가 보는 값은 두 모터의 평균이다.

---

## 11. 조립 후 영점 보정과 첫 구동 (2026-12-01)

### 그리퍼 설계
- <https://github.com/co1one/open_adaptive_2finger_gripper> 를 그대로 만들었다. Robotiq 2F-85 계열의 적응형 2지 그리퍼이고, X330 크기 서보(XL330/XC330)용이다.
- 저장소에는 CAD(STEP)와 BOM만 있다. 제어 코드, DYNAMIXEL 설정, 치수, 잡는 힘 데이터는 없다(README의 Control Notes가 비어 있음).
- 손가락마다 안쪽/바깥쪽 링크와 토션 스프링이 있다. 스프링에 예압이 걸려 있어서 평소에는 손가락이 한 덩어리처럼 움직인다. 둥근 물체에 닿으면 스프링이 휘면서 손가락이 물체를 감싼다(사용자 설명).

### 연결
- U2D2는 `ttyUSB1`로 잡혔다(PL2303이 `ttyUSB0`). by-id 경로를 쓰므로 상관없다. latency 1 ms 확인.
- ID 1, 2 모두 XC330-M288-T(1240), FW 49, 4.5 ~ 4.8 V, 에러 없음.
- 받았을 때 두 모터 모두 Operating Mode 3, Goal Current 2352(기본값)였다. launch할 때 드라이버가 다시 쓰므로 상관없다.

### 측정 (토크 OFF, 손으로 움직임)
읽는 도구: `ros2 run dxl_gripper dxl_monitor` (읽기만 한다. launch 중에는 포트가 겹쳐서 못 쓴다)

Drive Mode 0, Homing Offset 0 상태의 raw 값:

| | 끝까지 벌림 (기구 끝) | 닫힘 (첫 측정, 살짝 조인 상태) | 이동 범위 |
|---|---|---|---|
| ID1 | 277 | 928 | 57.2° |
| ID2 | 3816 | 3164 | 57.3° |

- 닫으면 ID1 raw는 커지고 ID2 raw는 작아진다. "+ = 벌림"이 되도록 ID1을 반전(Drive Mode 1)했다.
- 이동 범위 안에서 엔코더 경계(0 ↔ 4095)를 넘지 않는다(양쪽 여유 약 24°). 그래서 혼을 다시 끼울 필요가 없다.
- "끝끼리 살짝 닿음"을 손으로 다시 재면 두 각도의 합이 +6.7°였다(두 번 측정해서 6.8°, 6.7°). 첫 닫힘 측정은 손으로 조여서 스프링이 휜 값이었다. 그래서 양쪽을 3.4°(38 pulse)씩 옮겨 **0° = 끝끼리 살짝 닿음**으로 정했다.
- 두 손가락은 따로 움직이기 때문에 손으로 닫으면 맞닿는 위치가 매번 조금씩 다르다. 손가락별 기준으로는 기구 끝(벌림 끝)이 더 정확하다.

### 보정 결과 (launch와 xacro 기본값에 반영)

| | Drive Mode | Homing Offset | 벌림 끝 |
|---|---|---|---|
| ID1 | 1 (반전) | +1158 | 약 53.9° |
| ID2 | 0 | −1154 | 약 53.9° |

- URDF 관절 범위: −0.1 ~ 0.90 rad (−5.7° ~ 51.6°). 음수 범위는 닫힌 뒤 더 조일 여유이고, 위쪽은 기구 끝에서 약 2° 안쪽이다.
- `dxl_series` 기본값을 `xc330`으로 바꿨다. 이제 인자 없이 launch하면 된다.

### XC330에서 직접 확인한 것 (중요)
- **반전 모드(Drive Mode 1)에서 위치 = 4096 − (엔코더값 + Homing Offset).** 오프셋이 반전 전에 더해져서 부호가 직관과 반대다. 처음에 ID1에 −1120을 썼더니 +254°로 읽혀서 +1120으로 고쳤다.
- **전원을 켜거나 Reboot하면 위치가 한 바퀴 범위로 다시 계산된다.** 토크 OFF 상태에서 Drive Mode만 바꾸면 −277로 읽히지만, Reboot 후에는 3819(= 4096 − 277)가 된다. 그래서 보정은 Reboot한 뒤의 값을 기준으로 했다. 이걸 무시하면 다음 전원 투입 때 360°가 틀어진다.
- Homing Offset 범위는 ±1,044,479다. ±1024 제한은 위치 모드(3)에서만 적용된다(e-Manual).
- 모드 5에서는 Min/Max Position Limit가 무시된다(e-Manual). URDF 관절 범위가 유일한 범위 제한이다.
- 드라이버는 Operating Mode → 이름에 "Limit"가 들어간 항목 → 나머지 순서로 쓴다. 나머지 항목끼리의 순서는 일정하지 않다.

### 첫 구동 (Goal Current 100 mA, 빈손)

```bash
ros2 launch dxl_gripper gripper.launch.py goal_current:=100
ros2 run dxl_gripper move_deg 40   # 이어서 20, 0, 40
```

| 명령 | ID1 | ID2 | 정지 후 전류 |
|---|---|---|---|
| 40° | 40.2° | 39.0° | 0 ~ 9 mA |
| 20° | 19.9° | 19.1° | 0 mA |
| 0° | −0.2° | −0.5° | 약 −17 mA (끝끼리 살짝 누름) |
| 40° | 40.1° | 38.9° | 0 ~ 8 mA |

- 네 명령 모두 `reached_goal=True`. 시작할 때 손가락이 범위 위쪽 끝(51.6°)으로 2° 정도 들어왔다(범위 밖에서 시작했기 때문, 정상).
- 빈손으로 움직일 때 전류는 최대 85 ~ 95 mA다. 100 mA 상한에 거의 닿는다. 전류 부호는 닫는 쪽이 −, 여는 쪽이 +다.
- 20° → 0° 이동에 약 0.45 s 걸렸다.
- `move_deg`를 실행하고 실제로 움직이기까지 약 2 s가 걸린다. `ros2 run`으로 파이썬 노드가 시작되는 시간이다.
- 모터별 위치와 전류는 `/controller_manager/introspection_data/full`(best-effort, `pal_statistics_msgs/Statistics`)의 `state_interface.dxl1/Present Position`, `dxl1/Present Current` 등에서 읽었다.

### 컨트롤러 동작 (소스 확인, gripper_controllers 4.39.0)
- stall로 성공 처리한 뒤에도 **목표 위치를 그대로 둔다.** 그래서 물체를 잡은 뒤에도 Goal Current만큼 계속 누른다.
- 액션을 취소(Ctrl+C)하면 "현재 위치 유지"로 바뀐다. 그러면 조이는 힘이 거의 0이 된다.
- `GripperCommand`의 `max_effort`는 위치 인터페이스에서 무시된다. 잡는 힘은 launch 인자 `goal_current`로만 정한다.
- `position_controllers/GripperActionController`는 deprecated 경고가 나온다(`parallel_gripper_controllers/GripperActionController`로 대체 예정). 새 컨트롤러는 max_effort 명령 인터페이스를 지원하므로, 나중에 명령마다 힘을 바꾸고 싶으면 이쪽으로 옮긴다.

### 물건 잡는 방법 (원리)
- 모드 5는 **명령은 각도, 힘은 전류 상한(Goal Current)**이다. 모터는 목표 각도로 가려 하지만 전류가 상한을 넘지 못한다.
- 물체보다 더 안쪽 각도를 목표로 준다. 손가락이 물체에 막혀 멈추고, 그 자리에서 상한만큼의 힘으로 계속 누른다. 목표가 물체에 너무 가까우면 위치 오차가 작아서 상한까지 힘이 안 올라간다.

```bash
ros2 run dxl_gripper move_deg 50   # 벌리기 (범위 때문에 51.6°까지만 간다)
# 물체를 집게 사이에 둔다
ros2 run dxl_gripper move_deg -5   # 잡기
#  → reached_goal=True면 빈손, stalled=True면 잡은 것 (아래 잡힘 판정 기준)
ros2 run dxl_gripper move_deg 50   # 놓기
```

- 힘의 감: 정격 기준 0.52 N·m/A다(0.93 N·m / 1.80 A). 300 mA면 모터 축에서 약 0.15 N·m. 손가락 끝 힘은 링크 구조와 닿는 위치에 따라 달라서 저울로 직접 재는 것이 정확하다.
- 마찰로 들기 때문에, 들 수 있는 무게는 대략 2 × 손가락 끝 힘 × 마찰계수다.
- XC330은 입력 전원 쪽 전류를 잰다(e-Manual). 그래서 대기 전류(약 17 mA)도 섞여 있다.

### 잡기 테스트 (18.3 mm 원통, 2026-12-01)
물체: 펜보다 두껍고 딱풀보다 얇은 원통, 지름 약 18.3 mm. 사용자가 집게 정가운데에 대고 있는 상태에서 `move_deg -5`로 잡았다.

| 놓은 위치 | Goal Current | 멈춘 각도 (ID1 / ID2) | 잡고 있는 전류 | 결과 |
|---|---|---|---|---|
| 집게 끝 | 100 mA | 4.8° / 5.0° | 100 / 99 mA | 손을 떼도 버틴다. 집게가 끝으로 갈수록 넓어지는 V자가 되어 위로 들면 바로 빠진다 |
| 깊이 (몸체 쪽) | 200 mA | 6.2° / 7.0° | 200 / 200 mA | 처음엔 V자, 물체를 살짝 움직이면 평행해진다. 위로 당기면 빠진다 |
| 깊이 (몸체 쪽) | 400 mA | −1.3° / 3.6° | 약 310 / 305 mA | **집게 끝이 앞에서 닫혀 물체를 가둔다.** 매달아도 버티고, 평행한 부분에서는 위아래로 조금 움직이지만 끝 쪽으로 당겨도 집게가 벌어지지 않아 안 빠진다 |
| 빈손 | 400 mA | −5.2° / −4.7° | 33 / 82 mA | 목표(−5°)에 도달 (`reached_goal=True`) |

- **둥근 물체는 깊이 넣어서 잡는다.** 끝으로 집으면 끝 링크가 스프링을 이기고 바깥으로 젖혀져 V자가 된다(추정). V자에서는 세게 쥘수록 물체가 열린 쪽으로 밀려 나간다.
- 물체에 처음 닿은 각도는 약 11 ~ 12°였다. 그 뒤로 스프링이 휘면서 더 닫혔다(200 mA에서 약 5°, 400 mA에서 약 10°).
- 400 mA로 설정해도 실제 전류는 약 310 mA였다. 목표(−5°)가 멈춘 위치와 가까워서 위치 제어 출력이 상한까지 올라가지 않기 때문이다. 더 두꺼운 물체는 멈추는 각도가 커서 위치 오차도 커지므로 상한까지 올라간다. 얇은 물체를 더 세게 잡으려면 URDF 하한을 넓혀서 더 안쪽을 목표로 주거나 Position P Gain을 올려야 한다. 단, 그러면 빈손일 때도 stall이 되어 아래 판정 기준을 바꿔야 한다.
- 빈손이면 집게 끝끼리 닿은 뒤(0°)에도 스프링이 휘면서 −5°까지 간다.

### 닫혔을 때 끝판이 V자로 벌어짐 (2026-12-01)
- 사용자 사진(−5°, 빈손): 끝판 아래쪽은 맞닿고 위쪽으로 갈수록 벌어지는 V자다. 사진상 위쪽 틈은 몇 mm 정도다. 안쪽 세로 링크의 윗부분(핀 있는 둥근 끝)도 서로 맞닿아 있다.
- 0°로 벌리면 아래쪽도 벌어지지만 위쪽 V자는 그대로 남는다. 그래서 −5°로 밀어서 생긴 것이 아니라 링크 구조나 조립, 유격 때문이다.
- 원본 CAD 이미지(`assets/2dof_gripper.png`)에서는 벌린 상태의 끝판이 수직으로 평행하다.
- 끝판 각도는 링크 구조가 정하고 모터는 벌림 정도만 정한다. 그래서 **제어로는 고칠 수 없다.** 대책은 아래와 같다.
  1. 유격 확인: 0°에서 끝판 윗부분을 손으로 살짝 모아 본다. 쉽게 모였다가 다시 벌어지면 유격이나 스프링 쪽이다. 뻣뻣하면 링크 구조 쪽이다.
  2. 고무 패드나 미끄럼 방지 테이프(2 ~ 3 mm, 말랑한 것)를 끝판 안쪽에 붙인다. 잡을 때 눌려서 틈을 메우고, 마찰도 커진다(빠지는 문제에도 효과). 위쪽을 더 두껍게 붙이면 V자를 직접 보정할 수 있다.
  3. 근본 대책: 끝판(fingertip) 부품의 안쪽 면을 V자만큼 안쪽으로 기울여 다시 출력한다.
- 영향: 둥근 물체를 깊이 넣어 잡을 때는 문제가 없었다. 얇거나 납작한 물체(카드, 종이)를 끝으로 집을 때 영향이 크다.

### 작은 물체를 깊이 잡으면 끝판이 엇갈림 (2026-12-01, 조종 창 시험)
- 18.3 mm 원통(4.6 g)을 깊이 넣고 400 mA로 잡으면, 한쪽 끝판만 안쪽으로 크게 접혀서 다른 쪽 끝판 위로 비스듬히 넘어간다(사용자 사진). 물체는 안쪽 링크 사이에 갇혀 있어서 빠지지는 않는다.
- 원인(추정): 손가락마다 모터 1개와 스프링 1개라서, 안쪽 링크가 물체에 막혀도 모터가 더 돌면 스프링이 휘면서 끝판이 접힌다(감싸기). 물체가 작으면 끝판이 물체에 닿지 않고 가운데에서 서로 부딪친다. 이때 두 쪽이 조금만 달라도(스프링 예압, 유격, 마찰) 한쪽이 이기고 넘어간다. 앞선 400 mA 시험에서도 ID1 −1.3°, ID2 +3.6°로 이미 비대칭이었다. 200 mA에서는 스프링이 덜 휘어서 끝판이 평행에 가까웠다.
- 대책: 작은 물체는 힘을 낮춘다(`goal_current:=200`). 4.6 g 물체는 100 mA로도 매달려 버텼다. 이 그리퍼의 감싸기를 보여주려면 끝판이 물체에 닿을 만큼 큰 물체(지름 40 ~ 60 mm 캔, 컵, 스펀지)를 쓴다. 원본 데모 영상도 큰 병과 스펀지 큐브를 잡는다.

### 잡힘 판정 기준 (Goal Current 400 mA, 목표 −5°)

| | `move_deg` 결과 | 멈춘 각도 (평균) | 전류 |
|---|---|---|---|
| 빈손 | `reached_goal=True` | 약 −5° | 100 mA 이하 |
| 잡음 | `stalled=True` | −3° 이상 (18 mm 원통을 감싸면 약 +1°) | 150 mA 이상 |

- 빈손으로 움직일 때도 전류는 최대 85 ~ 100 mA까지 나온다. 그래서 전류만으로 판정하려면 150 mA 이상을 기준으로 한다.

### 실행 중에 잡는 힘 바꾸기 (주의)
- `set_dxl_data` 서비스로 Goal Current를 바꿀 수 있다. 하지만 **드라이버가 값을 쓰기 전에 토크를 끄고 다시 켜지 않는다**(`Dynamixel::WriteItemBuf`). 그래서 잡고 있던 물체를 놓는다.
- 토크를 다시 켜기 전에 **반드시 목표를 현재 위치 근처로 바꾼다**(예: `move_deg 50`). 드라이버는 토크를 켤 때 명령값을 현재 위치로 맞추지만, 다음 주기에 그리퍼 컨트롤러가 마지막 목표를 다시 보낸다. 마지막 목표가 −5°였다면 켜자마자 닫힌다.

```bash
ros2 run dxl_gripper move_deg 50
ros2 service call /dynamixel_hardware_interface/set_dxl_data dynamixel_interfaces/srv/SetDataToDxl "{id: 1, item_name: 'Goal Current', item_data: 400}"
ros2 service call /dynamixel_hardware_interface/set_dxl_data dynamixel_interfaces/srv/SetDataToDxl "{id: 2, item_name: 'Goal Current', item_data: 400}"
ros2 service call /dynamixel_hardware_interface/set_dxl_torque std_srvs/srv/SetBool "{data: true}"
```

- `get_dxl_data` 서비스는 쓰지 않는다. 이번에 매번 1초 타임아웃이 나서 0을 돌려줬고, 그동안 제어 루프가 1초씩 멈췄다(overrun 51 cycles).

### 남은 일
- [x] 실제 물체로 잡기: 18.3 mm 원통, 100 / 200 / 400 mA
- [x] 잡힘 판정 기준 (위 표)
- [ ] 다른 물체로 확인: 더 두꺼운 원통(컵 등), 납작한 상자, 무른 물체
- [ ] 집게 안쪽 면에 고무 패드나 미끄럼 방지 테이프를 붙이고 다시 테스트 (마찰이 커져서 같은 힘으로 더 잘 잡힌다)
- [ ] 손가락 끝 힘을 저울로 측정해서 mA ↔ N 환산
- [ ] 오래 잡고 있을 때 온도와 Overload 에러 확인 (Present Temperature를 state interface에 추가하면 launch 중에도 볼 수 있다)
- [ ] 전원 확인: 오늘 4.8 V에서 4.5 V로 떨어졌다(사양 3.7 ~ 6.0 V)
- [ ] (선택) 드라이버 수정: RAM 항목(주소 64 이상)을 쓸 때는 토크를 끄지 않게 해서, 잡은 채로 힘을 바꿀 수 있게 하기
- [ ] (선택) 펌웨어 업데이트 후 드라이버 패치 제거, 컨트롤러를 parallel_gripper_controllers로 교체

---

## 12. 시연용 조종 창 (2026-12-01)

터미널에 각도를 치는 대신 버튼으로 조종하고, 잡았는지를 화면에 크게 보여준다. 시연(2026-12-02)용으로 만들었다.

### 실행

```bash
source ~/Desktop/Dynamixel/ros2_ws/install/setup.bash
ros2 launch dxl_gripper demo.launch.py                       # 실제 그리퍼, 잡는 힘 400 mA
ros2 launch dxl_gripper demo.launch.py goal_current:=300     # 힘 바꾸기
ros2 launch dxl_gripper demo.launch.py use_mock_hardware:=true   # 모터 없이 연습
```

- **창을 닫으면 그리퍼도 같이 꺼진다.** 토크가 꺼지므로 잡고 있던 물건을 놓는다. 터미널에서 Ctrl+C를 해도 같다.
- 다른 터미널에서 `gripper.launch.py`나 `dxl_monitor`가 돌고 있으면 포트가 겹쳐서 안 뜬다.

### 화면 구성

| 부분 | 내용 |
|---|---|
| 상단 배너 | 상태를 큰 글씨와 색으로 표시. 준비 완료(회색), 움직이는 중(파랑), **잡았습니다 ✓**(초록), **빈손입니다**(노랑), **물건을 놓쳤습니다**(빨강), 연결 끊김(진한 빨강) |
| 실시간 상태 | 손가락 1, 2(ID 1, 2)의 벌림 각도와 전류(mA). ros2_control introspection 토픽에서 읽는다. mock에서는 평균값을 두 줄에 같이 표시 |
| 버튼 | **벌리기(O)** = 50°, **잡기(Space)** = −5°, **정지(S)** = 지금 위치를 목표로(움직임을 멈추고 조이는 힘도 푼다) |
| 각도 슬라이더 | 0 ~ 50°. 놓는 순간 그 각도로 이동 |

판정은 11장 기준을 그대로 쓴다.
- 잡기 결과가 `stalled`면 "잡았습니다"(멈춘 각도와 전류 표시), `reached_goal`이면 "빈손입니다".
- 잡은 뒤 평균 각도가 −3° 아래로 내려가면 "물건을 놓쳤습니다"로 바뀐다(물체가 빠져서 집게가 끝까지 닫힌 경우).
- 벌리기나 슬라이더 이동 중에 막히면 "무언가에 막혀 멈춤".

### 시연 순서 (추천)
1. `demo.launch.py`를 실행하고 창이 "준비 완료"가 되는지 본다.
2. 슬라이더를 움직여 두 손가락이 대칭으로 같이 움직이는 것을 보여준다(실시간 각도 두 줄이 같이 변함).
3. 빈손으로 **잡기** → "빈손입니다". 아무것도 없는 것을 그리퍼가 스스로 판단한다는 점을 설명한다.
4. **벌리기** → 원통 물체를 두 집게 정가운데에 깊숙이 넣고 **잡기** → "잡았습니다 ✓". 전류가 올라간 것을 보여준다.
5. 그리퍼를 들어서 물체가 매달려도 안 떨어지는 것을 보여준다.
6. 물체를 손으로 빼내면 → "물건을 놓쳤습니다".
7. **벌리기**로 마무리. 문제가 생기면 **정지(S)**.

- 작은 물체(지름 20 mm 이하)를 400 mA로 깊이 잡으면 끝판이 엇갈려 비스듬해진다(11장). 시연에는 큰 물체(캔, 컵, 스펀지)를 쓰거나, 작은 물체만 쓸 거면 `goal_current:=200`으로 실행한다.

### 시험 결과
- 실제 그리퍼(실행 중)에 붙여서 화면만 띄움: 손가락별 각도와 전류가 들어오고 "준비 완료" 표시. 명령은 보내지 않음.
- mock 하드웨어로 버튼 순서 시험: 벌리기 → "50° 도착", 잡기 → "빈손입니다", 슬라이더 25 → "25° 도착", 정지 → "정지 (25.0°)". 모두 정상.
- `demo.launch.py`(mock): 그리퍼, 컨트롤러, 조종 창이 같이 뜨고 Ctrl+C로 같이 종료됨. 종료 때 나오는 `pal_statistics ... context cannot be slept` 오류는 ros2_control 종료 시 항상 나오는 메시지다.
- **실제 그리퍼로 버튼 조종(특히 "잡았습니다" 판정)은 사용자가 직접 확인해야 한다.**

### 시연 전 확인할 것
- 5 V 전원(오늘 4.5 V까지 떨어졌다)과 U2D2 USB 연결
- 새 터미널이면 `source ~/Desktop/Dynamixel/ros2_ws/install/setup.bash`
- 모터가 에러로 멈추면(LED 깜빡임, 연결 끊김 표시) 창을 닫고 다시 실행한다. 드라이버가 시작할 때 설정을 다시 쓴다.

