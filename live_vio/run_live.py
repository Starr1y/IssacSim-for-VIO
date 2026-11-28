"""Launch one or more complete live sessions behind one ground station."""

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ENV = HERE.parent
sys.path.insert(0, str(ENV / 'ground_station'))
from ipc import atomic_json, read_json

ISAAC = Path('D:/isaac-sim-standalone-6.2.0')
PY = ISAAC / 'kit/python/python.exe'
OUTPUT = Path('D:/IssacProjects/Outputs/live_sessions')


def wslpath(path):
    path = str(path.resolve())
    return '/mnt/' + path[0].lower() + path[2:].replace('\\', '/')


def new_run():
    run = OUTPUT / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    (run / 'station/commands').mkdir(parents=True)
    launcher_message(run, '正在启动定位与仿真，请稍候')
    return run


def launcher_message(run, message):
    atomic_json(run / 'station/launcher.json', dict(message=message))


def wait_for(process, ready, timeout, error):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if ready():
            return
        if process.poll() is not None:
            break
        time.sleep(.1)
    raise RuntimeError(error)


def run_session(run, options, kit_args, config):
    restart = run / 'restart.request'
    command = ['wsl.exe', '-d', 'Ubuntu-22.04', '--', 'bash',
               wslpath(HERE / 'start_receiver.sh'), '--run', wslpath(run)]
    if options.no_viewer:
        command.append('--no-viewer')
    with (run / 'stack.log').open('wb') as log:
        backend = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            local = config['mode'] == 'local'
            marker = 'RECEIVER_READY' if local else 'UPLINK_READY'
            ready_file = run / ('receiver.log' if local else 'uplink.log')
            print('Starting online OpenVINS and receiver...', flush=True)
            wait_for(backend, lambda: ready_file.exists() and marker in ready_file.read_text(errors='replace'),
                     40., 'Receiver not ready. See ' + str(run))
            time.sleep(1)
            env = os.environ.copy()
            env.update(PYTHONPATH=str(ISAAC / 'site'), CARB_APP_PATH=str(ISAAC / 'kit'),
                       ISAAC_PATH=str(ISAAC), EXP_PATH=str(ISAAC / 'apps'))
            source = [str(PY), '-u', str(HERE / 'live_control.py'), '--port', str(config['local_port']),
                      '--session-report', str(run / 'capture.json'),
                      '--receiver-report', str(run / 'receiver_report.json'), *kit_args]
            if not options.no_station:
                source.extend(('--station-session', str(run)))
            if options.control_test:
                source.append('--control-test')
            if options.demo_test:
                source.append('--demo-test')
            subprocess.run(source, env=env)

            report = read_json(run / 'capture.json', {'status':'failed','error':'No completed capture was saved'})
            if report['status'] == 'not_started' and restart.exists():
                return True
            if report['status'] != 'complete':
                raise RuntimeError(str(report))
            if not restart.exists():
                time.sleep(3)
            check = subprocess.run([str(PY), str(ENV / 'validate_euroc.py'), report['sequence']], env=env)
            if check.returncode:
                raise RuntimeError('Live capture validation failed: ' + report['sequence'])
            atomic_json(HERE / 'last_live_session.json', {'run':str(run),'capture':report})
            print('LIVE_SESSION_COMPLETE', run, flush=True)
            if restart.exists():
                return True

            health = read_json(run / 'receiver_report.json', {})
            if health.get('error') or not health.get('first_estimate_before_stream_end') or not health.get('counts', {}).get('estimates'):
                launcher_message(run, '采集已保存，OpenVINS 未输出完整结果')
            else:
                launcher_message(run, '采集已完成并保存')
            if not options.no_viewer:
                print('Live session ended. Close RViz to finish; the final paths remain visible.', flush=True)
                while backend.poll() is None and not restart.exists():
                    time.sleep(.2)
            return restart.exists()
        finally:
            (run / 'stop.request').touch()
            try:
                backend.wait(timeout=10)
            except subprocess.TimeoutExpired:
                backend.terminate()
                backend.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--control-test', action='store_true')
    parser.add_argument('--demo-test', action='store_true')
    parser.add_argument('--no-station', action='store_true')
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--no-viewer', action='store_true')
    options, kit_args = parser.parse_known_args()
    config = json.loads((HERE / 'network_config.json').read_text(encoding='utf-8-sig'))
    run = new_run()
    session_file = run / 'station/active_session.json'
    station = station_log = None
    try:
        if not options.no_station:
            atomic_json(session_file, dict(session=run.name))
            station_log = (run / 'station.log').open('wb')
            command = [str(PY), '-X', 'utf8', '-u', str(ENV / 'ground_station/server.py'),
                       '--run', str(run), '--session-file', str(session_file), '--fallback-port']
            if options.no_browser:
                command.append('--no-browser')
            station = subprocess.Popen(command, stdout=station_log, stderr=subprocess.STDOUT)
            port_report = run / 'station/server.json'
            wait_for(station, port_report.exists, 10., 'Ground station startup failed. See ' + str(run / 'station.log'))
            print('上位机地址 ' + read_json(port_report)['url'], flush=True)

        while run_session(run, options, kit_args, config):
            run = new_run()
            atomic_json(session_file, dict(session=run.name))
    except Exception as exc:
        launcher_message(run, '启动或采集失败：' + str(exc))
        raise
    finally:
        if station:
            station.terminate()
            try:
                station.wait(timeout=5)
            except subprocess.TimeoutExpired:
                station.kill()
                station.wait(timeout=5)
        if station_log:
            station_log.close()


if __name__ == '__main__':
    main()
