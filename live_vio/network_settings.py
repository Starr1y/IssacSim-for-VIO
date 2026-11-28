"""Read the tracked network profile and optional per-developer overrides."""

import json
from pathlib import Path


def load_network_config(folder=None):
    folder = folder or Path(__file__).resolve().parent
    config = json.loads((folder / 'network_config.json').read_text(encoding='utf-8-sig'))
    local = folder / 'network_config.local.json'
    if local.is_file():
        config.update(json.loads(local.read_text(encoding='utf-8-sig')))
    return config


def receiver_python(config):
    if config.get('python_executable'):
        return Path(config['python_executable']).expanduser()
    legacy = Path('/opt/isaac-vio-runtime/bin/python')
    return legacy if legacy.is_file() else Path.home() / '.venvs/isaac-vio/bin/python'
