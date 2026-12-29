# ros_ws

로봇(Pi)에서 bringup과 Nav2를 켜고 끄는 스크립트.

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
./start.sh                      # 팔 없는 로봇 + Nav2 (maps/arena_1216_final.yaml)
./start.sh arm:=true            # 팔 있는 로봇
./start.sh map:=/경로/map.yaml  # 다른 map
./start.sh map:=none            # bringup만, Nav2 없음
./start.sh mode:=mock           # 하드웨어 없이 테스트
```

인자는 함께 쓸 수 있다. 팔이 달린 로봇은 `arm:=true`가 없으면 팔에 torque가 들어가지 않는다.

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
