// pm2 설정: MCAP 원본 저장소(MinIO 호환 silo) 상시 실행 (관제 PC 10.10.0.4)
//   bash collectors/minio/setup.sh   (처음 설치·설정, 이 파일로 pm2 start 후 pm2 save)
module.exports = {
  apps: [{
    name: "cn7-minio",
    script: "collectors/minio/run_minio.sh",
    interpreter: "bash",
    cwd: require("path").resolve(__dirname, "../.."),
    autorestart: true,
    exp_backoff_restart_delay: 1000,
    max_restarts: 100000,
    min_uptime: "10s",
    kill_timeout: 10000,               // SIGINT 뒤 쓰던 객체를 마무리할 시간
    time: true,
  }],
};
