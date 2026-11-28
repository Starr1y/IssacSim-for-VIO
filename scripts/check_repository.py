"""Validate tracked Python/JSON and shared scene paths without Isaac or ROS."""

import json
import subprocess
from pathlib import Path

root = Path(__file__).resolve().parents[1]
files = subprocess.check_output(
    ['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard'],
    cwd=root,
).decode('utf-8').split('\0')
for name in sorted(set(files)):
    path = root / name
    if any(part in ('archive', 'backups', 'Outputs', 'outputs') for part in Path(name).parts):
        continue
    if not path.is_file():
        continue
    if path.suffix == '.py':
        compile(path.read_bytes(), name, 'exec')
    elif path.suffix == '.json':
        json.loads(path.read_text(encoding='utf-8-sig'))

def check_paths(config_file, keys):
    config = json.loads(config_file.read_text(encoding='utf-8-sig'))
    for key in keys:
        path = Path(config[key])
        if path.is_absolute() or not (config_file.parent / path).is_file():
            raise ValueError(f'{config_file.name}: {key} must reference a file relative to the config')


check_paths(root / 'capture_config.json', ('scene_file',))
check_paths(root / 'live_vio/network_config.json', ('scene_file', 'estimator_config'))
check_paths(root / 'scene/rviz_scene.json', ('source_scene',))
for config_file in (root / 'meeting_scenarios').glob('capture_*.json'):
    check_paths(config_file, ('scene_file',))
print('Python, JSON and portable scene references passed.')
