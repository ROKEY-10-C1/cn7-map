# MCAP 원본 저장소 (MinIO, 관제 PC 10.10.0.4)

고주파 원본(관절·F-T·pose)을 담은 MCAP 파일을 두는 S3 저장소다. 어떤 파일이 있는지는 PostgreSQL `recordings` 표에 적는다(`collectors/db.py`의 `insert_recording`). 녹화 기준은 [RUNTIME_STRATEGY](../../docs/RUNTIME_STRATEGY.md)의 "MCAP 원본 관리" 절을 따른다.

- MinIO 커뮤니티판은 2025-10부터 공식 바이너리·이미지를 내지 않는다. 저장소도 2026-02에 보관됐다.
- 그래서 MinIO를 그대로 잇는 커뮤니티 포크 [pgsty/silo](https://github.com/pgsty/silo)(서버)와 [pgsty/mc](https://github.com/pgsty/mc)(`mcli`) 바이너리를 버전·sha256 고정해서 쓴다(`RELEASE.2026-11-12T00-00-00Z`, 2026-11-30 확인).
- docker·sudo 없이 pm2로 돈다(collector와 같은 방식, 재부팅 때 crontab의 `pm2 resurrect`가 다시 켠다).
- `MINIO_*` 변수, S3 API, 데이터 형식이 MinIO와 호환된다. MinIO사의 공식 제품은 아니다.

## 설치 (한 번)

```bash
bash collectors/minio/setup.sh         # 저장소 루트에서. 다시 실행해도 안전
```

스크립트가 하는 일:
1. `.env`에 접속 정보가 없으면 만든다. 비밀번호는 임의로 생성하고 `.env`는 커밋하지 않는다.
   - `MINIO_ROOT_USER/PASSWORD`: 관리용
   - `CELL_S3_ENDPOINT/BUCKET/ACCESS_KEY/SECRET_KEY`: 녹화 업로드용
2. `silo`·`mcli`를 GitHub 릴리스에서 받아 sha256을 맞춘다.
   - 받은 파일은 `~/.cn7/minio/<버전>/`에 두고, `~/.cn7/minio/current`가 그 폴더를 가리킨다.
3. pm2 앱 `cn7-minio`로 서버를 띄우고 `pm2 save`한다(`ecosystem.config.js` → `run_minio.sh`).
   - S3 API는 `:9000`, 웹 콘솔은 `:9001`이다.
   - 데이터는 `~/.cn7/minio-data`에 둔다.
4. 버킷 `cn7-cell-bags`를 만들고 보관 기간을 건다.
   - 키 접두어별 기간: `fail/` 180일, `success/` 30일, `manual/` 30일. 처음 값이며 디스크 사용량을 보고 조정한다.
   - 끝나지 않은 업로드 조각은 7일 뒤 지운다.
5. 업로드 계정 `cell_recorder`를 만든다. 이 계정은 이 버킷만 읽고 쓸 수 있고, 지우기는 보관 기간 규칙이 맡는다.

## 키 규칙

```
<reason>/<run_id>/<wheel>/<step>/<attempt>.mcap      예: fail/1b2c…/FL/judge/1.mcap
```
`reason`은 `fail`·`success`·`manual` 중 하나로 `recordings.reason`과 같다. 접두어가 보관 기간을 정하므로 이 순서를 지킨다.

## 확인

```bash
pm2 ls                                                   # cn7-minio online
MC="$HOME/.cn7/minio/current/mcli --config-dir $HOME/.cn7/minio/mcli-config"
$MC ls local/cn7-cell-bags                               # 버킷(처음엔 비어 있음)
$MC ilm rule ls local/cn7-cell-bags
```
웹 콘솔은 `http://10.10.0.4:9001`에서 `.env`의 `MINIO_ROOT_USER`로 로그인한다. Isaac PC(10.10.0.2)에서 업로드하려면 `10.10.0.4:9000`에 닿아야 한다(`curl -I http://10.10.0.4:9000/minio/health/live` → 200).

## 운영

| 할 일 | 명령 |
|---|---|
| 멈춤 / 다시 켬 | `pm2 stop cn7-minio` / `pm2 start cn7-minio` |
| 로그 | `pm2 logs cn7-minio --lines 50` |
| 버전 올림 | `setup.sh`의 `VER`·파일 이름·sha256을 새 릴리스로 바꾸고 다시 실행(데이터 유지) |
| 디스크 | `du -sh ~/.cn7/minio-data` |
