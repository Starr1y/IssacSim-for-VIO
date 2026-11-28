"""Launch the built ROS-free dataset adapter from WSL."""

import os
import sys
from pathlib import Path

from network_settings import load_network_config

if __name__ == '__main__':
    mono = sys.argv[1:2] == ['--mono']
    args = sys.argv[2:] if mono else sys.argv[1:]
    config = load_network_config()
    online = Path(config['estimator_executable'])
    override = config.get('offline_estimator_executable')
    executable = Path(override or online.with_name('openvins_dataset')).expanduser()
    legacy = Path.home() / 'isaac_openvins/live_stereo_build/openvins_dataset'
    if not override and (mono or not executable.is_file()) and legacy.is_file():
        executable = legacy
    if not executable.is_file():
        raise SystemExit(f'OpenVINS dataset adapter missing at {executable}. Run live_vio/build_receiver.sh.')
    library = config.get('estimator_library_dir')
    if library and (not mono or executable != legacy):
        paths = [str(Path(library).expanduser()), os.environ.get('LD_LIBRARY_PATH', '')]
        os.environ['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, paths))
    os.execv(str(executable), [str(executable), *args])
