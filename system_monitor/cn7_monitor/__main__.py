import argparse
import os
from pathlib import Path
from .model import defaults, load_config, save_config

def main():
    parser = argparse.ArgumentParser(description='CN7 ROS2 수신 모니터')
    config_root=Path(os.getenv('APPDATA',str(Path.home()/'AppData/Roaming'))) if os.name=='nt' else Path(os.getenv('XDG_CONFIG_HOME',str(Path.home()/'.config')))
    parser.add_argument('--config', type=Path, default=config_root/'cn7_system_monitor'/'bindings.json')
    parser.add_argument('--no-connect', action='store_true')
    parser.add_argument('--check-config', action='store_true')
    parser.add_argument('--domain-id', type=int, default=int(os.getenv('CN7_ROS_DOMAIN', os.getenv('ROS_DOMAIN_ID','177'))))
    args = parser.parse_args()
    if not 0 <= args.domain_id <= 232:parser.error('domain-id는 0~232 범위여야 합니다.')
    os.environ['ROS_DOMAIN_ID']=str(args.domain_id)
    if not args.config.exists():
        save_config(args.config, defaults())
    bindings = load_config(args.config)
    if args.check_config:
        print(f'설정 정상: {len(bindings)}개 신호, {sum(b.configured for b in bindings)}개 연결 설정')
        return
    try:
        from PySide6.QtWidgets import QApplication
        from .ui import MainWindow, configure_fonts
    except ModuleNotFoundError as exc:
        parser.exit(1, f'필수 패키지 없음: {exc}. requirements.txt를 설치하세요.\n')
    app = QApplication([])
    configure_fonts(app)
    window = MainWindow(args.config, auto_connect=not args.no_connect)
    window.show()
    raise SystemExit(app.exec())

if __name__ == '__main__':
    main()
