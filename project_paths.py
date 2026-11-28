"""Shared checkout and runtime paths for the Windows launchers."""

import json
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CAPTURE_CONFIG = ROOT / 'capture_config.json'


def isaac_root():
    return Path(os.environ.get('ISAAC_SIM_ROOT') or os.environ.get('ISAAC_PATH')
                or 'D:/isaac-sim-standalone-6.2.0')


def isaac_environment(root):
    env = os.environ.copy()
    env.update(PYTHONPATH=str(root / 'site'), CARB_APP_PATH=str(root / 'kit'),
               ISAAC_PATH=str(root), EXP_PATH=str(root / 'apps'))
    return env


def load_capture_config(path=CAPTURE_CONFIG):
    path = Path(path).resolve()
    config = json.loads(path.read_text(encoding='utf-8-sig'))
    override = os.environ.get('ISAAC_OUTPUT_ROOT')
    base = ROOT if override else path.parent
    config['output_root'] = str((base / (override or config['output_root'])).resolve())
    return config


def wsl_command(*args):
    return ['wsl.exe', '-d', os.environ.get('ISAAC_WSL_DISTRO', 'Ubuntu-22.04'), '--exec', *args]


def wsl_path(path):
    result = subprocess.run(
        wsl_command('wslpath', '-u', Path(path).resolve().as_posix()),
        capture_output=True, check=True,
    )
    return result.stdout.decode('utf-8').strip()
