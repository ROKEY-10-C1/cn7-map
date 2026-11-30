# 녹화·재생 (replay)

레일 셀(omnigraph) 시뮬레이션을 물리 결과 그대로 기록해 두었다가 **실제 시간(1.0배)** 으로 다시 보는 기록 파일을 둔다.
시뮬레이션은 정밀 조립 검증용이라 실시간보다 느리다(실시간 0.15–0.35배, [성능 기록](../troubleshooting/performance.md)).

## 녹화

```bash
# 터미널 1: 녹화하며 시뮬레이션 → 공정 끝(충전 칸 주차)에 이 폴더에 <날짜-시각>.npz로 저장하고 바로 실시간 재생(반복)
CN7_RECORD=1 CN7_ROS_DOMAIN=177 ./omnigraph/run_fabric.sh --build --gui --play
# 터미널 2: 시퀀서
CN7_ROS_DOMAIN=177 ./omnigraph/tools/cell_sequencer.sh --loop
```

## 저장된 파일 재생

```bash
CN7_ROS_DOMAIN=177 ./omnigraph/run_fabric.sh --build --gui --play --replay-file docs/replay/<파일>.npz
```

- 장면을 열고 설비(물리 차·로봇)가 만들어지면 물리를 멈추고 파일을 재생한다. 시퀀서는 필요 없다.
- 녹화 때와 같은 구성(`CN7_TWO_AMR` 등)으로 빌드해야 같은 물체가 있다. 파일의 `meta`에 녹화 때 `CN7_*`·`MOUNT_*` 환경값이 있다.
- `CN7_REPLAY_SPEED=2.0`: 2배속. 재생 중 Play/Stop을 누르면 재생을 끝내고 장면을 되돌린다.

## 파일 내용 (`omnigraph/replay.py save/load`)

| 키 | 내용 |
|---|---|
| `t` | 시뮬 시각(N, 30 Hz) |
| `paths`, `mats` | 강체·관절 링크(PhysX 자세)와 AMR·차(USD)의 경로, World 행렬(N, P, 4, 4, 없으면 NaN) |
| `vpaths`, `vis` | 공정 중 숨기고 보이는 prim(바퀴·차·바퀴 사본), 1 보임 / 0 숨김 / 255 없음 |
| `meta` | 녹화 설정(JSON) |

녹화 파일(10–20 MB)은 기본으로 git에 올리지 않는다(`.gitignore`). 공유할 것은 `git add -f`로 올린다.
