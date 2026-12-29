# 커밋·브랜치 규약

## 커밋 형식

```
<type>(<scope>): <subject>

- <body>
```

예:

```
feat(ros_ws): add start/stop scripts

- start.sh: bringup + Nav2
- stop.sh: 같은 ROS domain의 스택 종료
```

## type

| type | 용도 |
| --- | --- |
| `feat` | 새 기능 |
| `fix` | 버그 수정 |
| `docs` | 문서 |
| `refactor` | 동작은 그대로, 구조만 변경 |
| `perf` | 성능 개선 |
| `test` | 테스트 |
| `build` | 빌드 설정, 의존성 |
| `chore` | 그 밖의 작은 변경 |

## scope

바뀐 곳을 쓴다. 여러 곳이면 생략한다.

`firmware`, `ros_ws`, `bringup`, `nav2`, `hardware`, `description`, `maps`, `sim`

## 규칙

- 제목은 영어로 50자 이내, 동사원형으로 시작하고 마침표를 찍지 않는다. (`add`, `fix`)
- 본문은 한국어로 짧게, 무엇을 왜 바꿨는지 쓴다. 제목으로 충분하면 생략한다.
- 한 커밋에는 한 가지 변경만 담는다.
- Pi용 변경과 노트북(관제)용 변경은 커밋을 나눈다. `pi` 브랜치에는 Pi용 커밋만 옮긴다.

## 브랜치

| 브랜치 | 내용 |
| --- | --- |
| `main` | 동작을 확인한 버전 |
| `develop` | 개발. 노트북용 Open-RMF 관제도 여기에 둔다 |
| `pi` | 라즈베리 파이용 패키지만. 편대 주행도 Pi에서 돌므로 여기에 포함 |

### 작업 브랜치 이름

```
<type>/<내용>
```

예: `feat/fleet-bridge`, `fix/nav2-start-pose`, `docs/readme`

- `develop`에서 따고, 끝나면 `develop`에 합친 뒤 지운다.
- type은 커밋과 같은 것을 쓴다.
- 내용은 영어 소문자로 2~4단어, 단어 사이는 `-`로 잇는다.
