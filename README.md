# DYNAMIXEL 2지 그리퍼 (ROS 2 Jazzy)

DYNAMIXEL XC330-M288-T 2개로 구동하는 적응형 2지 그리퍼를 ROS 2 `ros2_control`로 조종한다.
그리퍼 기구는 [open_adaptive_2finger_gripper](https://github.com/co1one/open_adaptive_2finger_gripper)를 그대로 출력해서 조립했다.

- 모터: XC330-M288-T × 2 (ID 1, 2, 5 V), 전류 기반 위치 제어(모드 5)
- 통신: U2D2, 57600 bps
- 제어: `dynamixel_hardware_interface` + `GripperActionController`. 관절 1개(`gripper_joint`)로 두 모터를 대칭으로 움직인다
- 각도: 0° = 집게 끝이 살짝 닿음, 약 51° = 최대로 벌림. 잡는 힘은 Goal Current(기본 400 mA)

자세한 셋업, 보정 과정, 측정값, 주의사항은 [gripper_setup.md](gripper_setup.md)에 있다.

## 구성

```
gripper_setup.md                         셋업/보정/테스트 기록
patches/                                 ROBOTIS 드라이버 수정 (XC330 펌웨어 53 미만용)
ros2_ws/src/
├── dxl_gripper/                         그리퍼 패키지
│   ├── launch/gripper.launch.py         그리퍼만 실행
│   ├── launch/demo.launch.py            그리퍼 + 조종 창
│   ├── scripts/gripper_gui.py           시연용 조종 창 (PyQt5)
│   ├── scripts/move_deg.py              각도 명령 한 번 보내기
│   └── scripts/dxl_monitor.py           토크 OFF 상태에서 위치 읽기 (보정용)
├── dynamixel_hardware_interface/        ROBOTIS 드라이버 (서브모듈, jazzy)
└── dynamixel_interfaces/                ROBOTIS 메시지 (서브모듈, jazzy)
```

## 빌드

```bash
git clone --recursive https://github.com/jihyeon7777/dynamixel.git
cd dynamixel

# 모터 펌웨어가 53 미만이면 드라이버 수정 적용 (이 그리퍼의 XC330은 펌웨어 49)
git -C ros2_ws/src/dynamixel_hardware_interface apply ../../../patches/dynamixel_hardware_interface-fw49-model-select.patch

cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

U2D2의 USB 지연(latency_timer)은 1 ms여야 한다. 설정 방법은 `gripper_setup.md` 6장에 있다.

## 실행

```bash
source ros2_ws/install/setup.bash

ros2 launch dxl_gripper demo.launch.py                          # 그리퍼 + 조종 창
ros2 launch dxl_gripper demo.launch.py goal_current:=200        # 잡는 힘 바꾸기 (mA)
ros2 launch dxl_gripper demo.launch.py use_mock_hardware:=true  # 모터 없이 연습

ros2 launch dxl_gripper gripper.launch.py    # 그리퍼만
ros2 run dxl_gripper move_deg 50             # 벌리기
ros2 run dxl_gripper move_deg -5             # 잡기 (stalled=True면 잡음, reached_goal=True면 빈손)
```

영점(Homing Offset)과 방향(Drive Mode)은 이 그리퍼에서 잰 값이 launch 기본값으로 들어가 있다.
다른 그리퍼에 쓰려면 `gripper_setup.md` 11장 순서대로 다시 보정한다.
