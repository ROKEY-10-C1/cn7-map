#!/usr/bin/env bash
# MinIO(S3) 원본 저장소 설치·설정 — 관제 PC(10.10.0.4)에서 실행. 다시 실행해도 안전하다. sudo·docker 없이 pm2로 돈다.
#   bash collectors/minio/setup.sh
#
# MinIO 커뮤니티판은 공식 바이너리·이미지 배포를 멈췄다(2025-10, 저장소 2026-02 보관).
# 그래서 MinIO를 그대로 잇는 커뮤니티 포크 pgsty/silo(서버)와 pgsty/mc(mcli 클라이언트) 바이너리를 쓴다.
# MINIO_* 변수·S3 API·데이터 형식이 호환된다. 버전과 sha256은 고정한다(GitHub 릴리스 digest, 2026-11-30 확인).
set -euo pipefail

VER=RELEASE.2026-11-12T00-00-00Z
SILO_TGZ=silo_20261112000000.0.0_linux_amd64.tar.gz
SILO_SHA=378adce81515d31d48d8ac9b79effc62980e964c470fb06cc3ee8984786c2f4d
MCLI_TGZ=mcli_20261112000000.0.0_linux_amd64.tar.gz
MCLI_SHA=68875c7fdd06a76af12b74753506df65226d1bec65a405d2617d76448c229ba2

BIN_DIR="$HOME/.cn7/minio/$VER"
DATA_DIR="${CN7_MINIO_DATA:-$HOME/.cn7/minio-data}"
ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
ENV_FILE="$ROOT_DIR/.env"
PM2="$HOME/.cn7/node/bin/pm2"

# 1) 접속 정보: .env에 없으면 임의 비밀번호로 만든다(.env는 커밋하지 않음)
touch "$ENV_FILE"; chmod 600 "$ENV_FILE"
add_env() { grep -q "^$1=" "$ENV_FILE" || echo "$1=$2" >> "$ENV_FILE"; }
rand() { head -c 24 /dev/urandom | base64 | tr -dc 'A-Za-z0-9' | head -c 24; }
add_env MINIO_ROOT_USER cn7admin
add_env MINIO_ROOT_PASSWORD "$(rand)"
add_env CELL_S3_ENDPOINT http://10.10.0.4:9000
add_env CELL_S3_BUCKET cn7-cell-bags
add_env CELL_S3_ACCESS_KEY cell_recorder
add_env CELL_S3_SECRET_KEY "$(rand)"
set -a; . "$ENV_FILE"; set +a
BUCKET="$CELL_S3_BUCKET"

# 2) 바이너리: 버전별 폴더에 받고 sha256을 맞춘 뒤 current 링크를 바꾼다
fetch() {  # $1 저장소, $2 파일, $3 sha256, $4 실행 파일 이름
  [ -x "$BIN_DIR/$4" ] && return
  local tmp; tmp="$(mktemp -d)"
  curl -fsSL -o "$tmp/$2" "https://github.com/pgsty/$1/releases/download/$VER/$2"
  echo "$3  $tmp/$2" | sha256sum -c --quiet -
  mkdir -p "$tmp/x" "$BIN_DIR"
  tar -xzf "$tmp/$2" -C "$tmp/x"
  install -m 755 "$(find "$tmp/x" -type f -name "$4" | head -1)" "$BIN_DIR/$4"
  rm -rf "$tmp"
}
fetch silo "$SILO_TGZ" "$SILO_SHA" silo
fetch mc "$MCLI_TGZ" "$MCLI_SHA" mcli
ln -sfn "$BIN_DIR" "$HOME/.cn7/minio/current"
mkdir -p "$DATA_DIR"

# 3) 서버: pm2(collector와 같음, 재부팅 때 crontab의 pm2 resurrect가 다시 켠다). S3 API 9000, 웹 콘솔 9001
if "$PM2" describe cn7-minio >/dev/null 2>&1; then
  "$PM2" restart cn7-minio --update-env >/dev/null
else
  "$PM2" start "$ROOT_DIR/collectors/minio/ecosystem.config.js" >/dev/null
fi
"$PM2" save >/dev/null

MC_CONFIG="$HOME/.cn7/minio/mcli-config"
mc() { "$HOME/.cn7/minio/current/mcli" --config-dir "$MC_CONFIG" "$@"; }
ok=
for _ in $(seq 30); do
  mc alias set local http://127.0.0.1:9000 "$MINIO_ROOT_USER" "$MINIO_ROOT_PASSWORD" >/dev/null 2>&1 && { ok=1; break; }
  sleep 1
done
[ -n "$ok" ] || { echo "서버가 30 s 안에 안 뜸: pm2 logs cn7-minio --lines 50" >&2; exit 1; }

# 4) 버킷과 보관 기간. 키 규칙: <reason>/<run_id>/<wheel>/<step>/<attempt>.mcap
#    fail 180일, success·manual 30일 (처음 값, 디스크 사용량을 보고 조정). import는 규칙 전체를 덮어쓴다
mc mb --ignore-existing "local/$BUCKET"
mc ilm import "local/$BUCKET" >/dev/null <<'EOF'
{"Rules":[
 {"ID":"fail-180d","Status":"Enabled","Filter":{"Prefix":"fail/"},"Expiration":{"Days":180}},
 {"ID":"success-30d","Status":"Enabled","Filter":{"Prefix":"success/"},"Expiration":{"Days":30}},
 {"ID":"manual-30d","Status":"Enabled","Filter":{"Prefix":"manual/"},"Expiration":{"Days":30}},
 {"ID":"abort-mpu-7d","Status":"Enabled","Filter":{"Prefix":""},"AbortIncompleteMultipartUpload":{"DaysAfterInitiation":7}}]}
EOF

# 5) 녹화 업로드용 계정: 이 버킷만 읽고 쓴다(루트 계정은 코드에 쓰지 않음)
mc admin policy create local cell-recorder /dev/stdin >/dev/null <<EOF
{"Version":"2012-10-17","Statement":[
 {"Effect":"Allow","Action":["s3:GetBucketLocation","s3:ListBucket"],"Resource":["arn:aws:s3:::$BUCKET"]},
 {"Effect":"Allow","Action":["s3:GetObject","s3:PutObject","s3:AbortMultipartUpload"],"Resource":["arn:aws:s3:::$BUCKET/*"]}]}
EOF
mc admin user add local "$CELL_S3_ACCESS_KEY" "$CELL_S3_SECRET_KEY" >/dev/null
mc admin policy attach local cell-recorder --user "$CELL_S3_ACCESS_KEY" >/dev/null 2>&1 || true   # 이미 붙어 있으면 오류라 무시

echo "OK  S3 API $CELL_S3_ENDPOINT  콘솔 http://10.10.0.4:9001  버킷 $BUCKET  데이터 $DATA_DIR"
mc ilm rule ls "local/$BUCKET"
