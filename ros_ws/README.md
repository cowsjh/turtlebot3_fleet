# ros_ws

로봇(Pi)에서 bringup(바퀴, IMU, LiDAR)과 Nav2를 켜고 끄는 스크립트.

## 처음 한 번

```bash
echo 'export WAFFLE_NAME=waffle1' >> ~/.bashrc   # 로봇마다 다른 이름
source ~/.bashrc
cd ~/git/turtlebot3_fleet/ros_ws
source /opt/ros/lyrical/setup.bash && colcon build
```

이름이 ROS domain을 정한다. `~/.bashrc`에 다른 `ROS_DOMAIN_ID`가 있으면 지운다.

| `WAFFLE_NAME` | waffle1 | waffle2 | waffle3 | waffle4 |
| --- | --- | --- | --- | --- |
| `ROS_DOMAIN_ID` | 63 | 64 | 65 | 66 |

## start.sh: 켜기

```bash
./start.sh                      # bringup + Nav2 (maps/arena_1216_final.yaml)
./start.sh map:=/경로/map.yaml  # 다른 map
./start.sh map:=none            # bringup만, Nav2 없음
./start.sh mode:=mock           # 하드웨어 없이 테스트
```

인자는 함께 쓸 수 있다.

부품마다 `OK`나 `FAIL`이 나오고, 다 되면 `==== BRINGUP READY ====`가 뜬다. 안 된 것이 있으면 `==== PROBLEMS: ... ====`에 이름이 나온다.

켠 뒤 RViz의 **2D Pose Estimate**로 로봇의 시작 위치를 지정한다.

## stop.sh: 끄기

```bash
./stop.sh
```

이 로봇의 domain에서 도는 ROS 프로세스를 모두 끈다(Nav2, RViz 포함).

## env.sh: 다른 터미널에서 ROS 명령 쓰기

```bash
source env.sh
ros2 topic list
```

PC에서 특정 로봇을 볼 때:

```bash
WAFFLE_NAME=waffle1 bash -c 'source env.sh; ros2 topic list'
```

## 배터리

`/battery_state`(`sensor_msgs/BatteryState`)가 1초에 한 번 나온다. `percentage`는 0~1이고 전압에서 환산한다(10.5 V = 0, 12.3 V = 1). 충전 중인지는 알 수 없다. `mode:=mock`에서는 나오지 않는다.

```bash
ros2 topic echo --once /battery_state
```
