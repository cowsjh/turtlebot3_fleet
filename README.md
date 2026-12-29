# turtlebot3_fleet

TurtleBot3 Waffle Pi 편대 주행 레포. 로봇마다 라즈베리 파이에서 bringup과 Nav2를 돌린다. 팔과 카메라는 쓰지 않는다.

편대 주행, 충전 복귀, Open-RMF 관제는 아직 없다.

| 폴더 | 내용 |
| --- | --- |
| [`ros_ws/`](ros_ws/README.md) | ROS 2 Lyrical 패키지와 켜고 끄는 스크립트 |
| [`firmware/`](firmware/README.md) | OpenCR 펌웨어 빌드·업로드 |
| `maps/` | Nav2 map |
| [`sim/`](sim/README.md) | Isaac Sim에서 여러 대 돌려 보기 (PC 전용) |

## 시작

로봇(Pi)에서:

```bash
git clone -b pi https://github.com/cowsjh/turtlebot3_fleet.git ~/git/turtlebot3_fleet
```

이어서 [ros_ws/README.md](ros_ws/README.md)의 "처음 한 번"을 따라 한다.

커밋과 브랜치 규약은 [CONTRIBUTING.md](CONTRIBUTING.md)에 있다.
