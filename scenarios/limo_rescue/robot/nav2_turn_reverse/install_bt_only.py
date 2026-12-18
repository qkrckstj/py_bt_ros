"""Run on LIMO to replace the three managed default-Nav2 startup entry points."""
import os
from pathlib import Path
import shutil
import tempfile

from bt_support import BASE, stop_default_navigation


def main():
    backup = BASE / 'legacy_nav2_backup'
    backup.mkdir(parents=True, exist_ok=True)
    for name, localizer in (('door_boot.sh', 'start_map_tf.py'),
                            ('start.sh', 'tf.py'), ('pull_boot.sh', 'pull_tf.py')):
        target = BASE / name
        saved = backup / name
        if target.exists() and not saved.exists():
            shutil.copy2(target, saved)
        source = ('#!/usr/bin/env bash\nset -e\n'
                  '# BT-only startup. Original preserved in legacy_nav2_backup/.\n'
                  'exec bash "$HOME/nav2_turn_reverse/boot_support.sh" '
                  f'--localizer {localizer} "$@"\n')
        with tempfile.NamedTemporaryFile(mode='w', dir=BASE, delete=False) as temp:
            temp.write(source)
            temp_path = Path(temp.name)
        temp_path.chmod(0o755)
        os.replace(temp_path, target)
        print(f'기본 Nav2 자동 기동 제거: {target}', flush=True)
    stop_default_navigation()
    print(f'기존 진입점 백업: {backup}', flush=True)


if __name__ == '__main__':
    main()
