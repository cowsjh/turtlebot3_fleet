# sim

Isaac Sim에서 로봇 여러 대를 이 레포의 Nav2 설정 그대로 돌린다. 실물의 하드웨어 자리(바퀴, LiDAR)만 Isaac이 맡는다. PC 전용이다.

## 준비

- Isaac Sim 6.2. Python이 `~/IsaacSim_venv/bin/python`이 아니면 `ISAAC_SIM_PYTHON`에 경로를 넣는다.
- `ros_ws` 빌드: `cd ros_ws && source /opt/ros/lyrical/setup.bash && colcon build`

## 실행

```bash
sim/start.sh              # 3대: Isaac + 로봇마다 Nav2
sim/start.sh 1            # 1대
sim/start.sh 3 --headless # 창 없이
```

`Ctrl+C` 한 번이면 모두 꺼진다. 로그 위치는 시작할 때 나온다.

다른 터미널에서 로봇 하나를 볼 때:

```bash
source sim/env.sh waffle1
ros2 topic list
rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true
```

RViz의 **Nav2 Goal**로 목표를 준다. 시작 위치는 AMCL에 이미 들어가 있다.

## 로봇과 domain

[`robots.yaml`](robots.yaml)에 로봇마다 시작 위치와 domain이 있다. sim domain은 실물 domain + 20이고 이 PC 안에서만 보인다.

| | waffle1 | waffle2 | waffle3 |
| --- | --- | --- | --- |
| sim `ROS_DOMAIN_ID` | 83 | 84 | 85 |

topic은 실물과 같다: `/cmd_vel`, `/odom`, `/joint_states`, `/scan`, `/tf`. sim에만 있는 것은 `/clock`과 `/sim/pose`(map frame의 참 위치, 오차를 잴 때 쓴다)다.

## 파일

| 파일 | 내용 |
| --- | --- |
| `big_maze.usda` | 실험실 미로, 바닥, 물리 설정. world frame이 `maps/arena_1216_final.yaml`의 map frame과 같다 |
| `assets/waffle.usda` | 팔과 카메라가 없는 Waffle Pi. 관절, 질량, LiDAR 값을 여기서 고친다 |
| `assets/big_maze.usda` | 미로 벽과 기둥의 배치, 재질 |
| `assets/geo/` | 위 두 파일이 읽는 mesh (binary) |
| `run.py` | Isaac 실행. 로봇을 놓고 topic을 잇는다 |
| `robot.launch.py` | 로봇 한 대의 `robot_state_publisher`와 Nav2 |

## 실물과 다른 점

- OpenCR 펌웨어와 `ros2_control`을 거치지 않는다. 모터 지연이 없다.
- `/imu`와 배터리가 없다.
