# dashboard

노트북에서 편대의 네트워크, 배터리, 위치, 간격을 한 화면으로 본다. 토픽을 받기만 하고 로봇에 명령을 보내지 않는다.

```bash
dashboard/start.sh sim                                       # sim/robots.yaml의 로봇
dashboard/start.sh real waffle1=<IP> waffle2=<IP>            # 실제 로봇
```

<http://localhost:3030>을 연다. 로봇은 달리는 순서로 쓴다(선두 먼저). 간격은 바로 앞에 쓴 로봇과의 중심 거리다.
`--low 25`로 배터리 부족 기준(%)을 바꾼다. 기본값은 30이다.

| 표시 | 뜻 |
| --- | --- |
| 정상 | odom이 끊기지 않고 온다 |
| 느림 | odom 공백 0.4초 초과, 핑(95%) 100 ms 초과, 패킷 손실 2% 초과 중 하나 |
| 끊김 | odom이 1초 넘게 안 온다 |
| 수신 없음 | 켠 뒤로 odom을 받은 적이 없다 |

핑과 지연은 실제 로봇에서만 나온다. 지연에는 두 기기의 시계 차이가 섞여 있다.

0.5초마다 `dashboard/logs/<시각>-<sim|real>.csv`에 기록한다(git 제외).

## 시뮬레이션 배터리

sim에는 배터리가 없어서 따로 켠다. 실제 로봇과 같은 `/battery_state`로 나온다.

```bash
source sim/env.sh waffle1 && python3 sim/battery.py          # 달리면 300초에 바닥남
```

## 시험

```bash
cd dashboard && python3 -m unittest test_dashboard
```
