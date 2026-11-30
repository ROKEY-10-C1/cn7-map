# collectors — 수집기

ROS2 토픽을 받아 중앙 PostgreSQL(이 PC 10.10.0.4, DB `cell`)에 쌓는다. Isaac 시뮬과 따로 돈다.

## 셀 수집기 (`collector.py`)

운영 셀 PC(10.10.0.2)가 도메인 102로 내는 레일 셀 토픽 → PostgreSQL 요약. 고주파 원본(관절/F-T/pose)은 DB에 넣지 않고 MinIO의 MCAP 파일로 두며, DB에는 `recordings` 메타데이터만 남긴다.

| 표 | 무엇 |
|---|---|
| `runs` | 실행 1회. `/clock`이 뒤로 가면 새 실행, AMR `charging`(ok)·`fault`에서 끝. `complete` = 처음부터 끝까지 받았나 |
| `step_results` | 로봇 칸 명령(`FL:pick`, `P+:move`)과 답(`…:done`, `…:fail:<이유>`) 짝 1개 = 1줄. 실패·재시도(`attempt`)도. `metrics`(JSONB)는 단계 요약용. AMR 구간도 `actor=amr`로: `inbound`(집기→도킹), `cell_work`(도킹→언도크), `outbound`(언도크→출고 칸), `return`(출고 칸→충전 칸) |
| `wheel_results` | 실행 끝에 바퀴마다: 장착(`judge` done), 체결(`tighten` done), 재시도 수 |
| `events` | AMR 상태, 정차·출발 허가, 셀 이벤트, 짝 없는 답·형식이 틀린 메시지 |
| `recordings` | MinIO MCAP 메타데이터(`bucket`, `object_key`, 토픽, 시간 범위, 크기, sha256). `reason`은 `fail`(실패 전부)·`sample`(성공 장착·체결 약 10회에 1번)·`manual`(수동). 원본 파일 본문은 MinIO에 저장 |

MCAP 원본 저장소(MinIO) 설치·키 규칙·보관 기간: [minio/README.md](minio/README.md).

규칙: [설계 4.1절](../docs/superpowers/specs/2026-11-30-cell-data-collector-design.md). 토픽 이름은 `cn7_common/contract.py`.

```bash
cd ~/project/cn7-map
source /opt/ros/jazzy/setup.bash; set -a; . ./.env; set +a  # CELL_DB_URL (.env, 커밋 제외)
collectors/run_collector.sh                                  # 손으로 띄울 때(평소에는 pm2가 띄움). 도메인은 ecosystem.config.js(지금 177)
```
- 처음 켜면 표가 없을 때 만든다. 같은 줄이 다시 와도 중복이 생기지 않는다.
- DB 연결이 끊기면 종료한다. 꺼져 있던 동안의 실행은 기록되지 않는다.

### 상시 실행 (pm2, sudo 없이)

늘 떠 있어야 한다(꺼져 있는 동안 10.10.0.2의 실행은 기록 안 됨). 꺼지면 pm2가 다시 켜고, 컴퓨터를 켜면 자동으로 올라온다.
관제 PC(10.10.0.4)에는 2026-11-30에 이렇게 설치했다(모두 사용자 홈, sudo 없음):

| 무엇 | 어디 |
|---|---|
| collector Python(psycopg) | `~/.cn7/collector-venv` (`python3 -m venv --system-site-packages`, ROS 패키지는 시스템 것) |
| Node.js 20.18.1 + pm2 | `~/.cn7/node/bin` |
| 재부팅 자동 시작 | 사용자 crontab `@reboot … pm2 resurrect` (로그 `~/.pm2/reboot.log`) |

```bash
export PATH=$HOME/.cn7/node/bin:$PATH
pm2 ls                              # cell-collector online
pm2 logs cell-collector             # 10 s마다 "받음 …, 쓴 줄 …"
pm2 restart cell-collector          # 코드를 고친 뒤
pm2 save                            # 목록을 바꾼 뒤(재부팅 때 이 목록을 복원)
```
처음부터 다시 설치할 때:
```bash
/usr/bin/python3 -m venv --system-site-packages ~/.cn7/collector-venv
~/.cn7/collector-venv/bin/python -m pip install "psycopg[binary]" pytest
# Node: nodejs.org의 node-v20.18.1-linux-x64.tar.xz를 ~/.cn7에 풀고 ~/.cn7/node로 링크, npm install -g pm2
pm2 start collectors/ecosystem.config.js && pm2 save
(crontab -l; echo '@reboot sleep 20 && PATH=/home/rokey/.cn7/node/bin:/usr/bin:/bin /home/rokey/.cn7/node/bin/pm2 resurrect >> /home/rokey/.pm2/reboot.log 2>&1') | crontab -
```
- 토픽에 없어서 남기지 못하는 것: seed·설정·git 커밋. 압입 힘·거리·바퀴 간격·기울기 같은 단계 요약은 `step_results.metrics`(JSONB)로 붙이고, 관절/F-T/pose 원본은 MinIO MCAP + `recordings` 메타데이터로 남긴다.

## 시험

```bash
set -a; . ./.env; set +a
~/.cn7/collector-venv/bin/python -m pytest collectors/tests -q   # DB 시험은 cell_test_<임의> 스키마에 쓰고 지운다
```
ROS 구독까지는 실제 셀 실행(10.10.0.2, 도메인 102)으로 확인한다. 셀 없이 볼 때는 다른 도메인에서 `ros2 topic pub --once /mount_robot/left/cmd std_msgs/String "{data: 'FL:pick'}"`처럼 몇 개만 보낸다.
