#!/usr/bin/env bash
# pm2가 띄우는 MinIO(silo) 서버. 접속 정보는 저장소 루트 .env (collectors/minio/setup.sh가 만듦)
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
set -a; . "$ROOT_DIR/.env"; set +a
exec "$HOME/.cn7/minio/current/silo" server "${CN7_MINIO_DATA:-$HOME/.cn7/minio-data}" \
  --address ":9000" --console-address ":9001"
