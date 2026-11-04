"""nilarm stops ksam_nilarm_ready's standby launch before starting another.

Stub env and `ros2`; the "standby" is a detached sleep this test starts.
"""

import os
import pathlib
import shutil
import signal
import stat
import subprocess
import time

ROOT = pathlib.Path(__file__).resolve().parents[3]
NILARM = ROOT / 'src' / 'nilarm_bringup' / 'scripts' / 'nilarm'


def write_exe(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


def fake_standby():
    return int(subprocess.run(
        ['bash', '-c', 'setsid bash -c \'exec -a "ros2 launch competition.launch.py" '
         'sleep 30\' >/dev/null 2>&1 & echo $!'],
        capture_output=True, text=True).stdout)


def gone(pid):
    for _ in range(50):
        if not pathlib.Path(f'/proc/{pid}').exists():
            return True
        time.sleep(0.1)
    return False


def run_nilarm(tmp_path, standby_pid):
    repo = tmp_path / 'repo'
    scripts = repo / 'src' / 'nilarm_bringup' / 'scripts'
    scripts.mkdir(parents=True)
    shutil.copy(NILARM, scripts / 'nilarm')
    (scripts / 'nilarm_env.sh').write_text(
        f'NILARM_REPO="{repo}"\nNILARM_WS="{repo}/.pinky_ws"\n')
    (repo / '.pinky_ws' / 'install').mkdir(parents=True)
    (repo / '.pinky_ws' / 'install' / 'setup.bash').write_text('')
    logs = repo / '.nilarm_logs'
    logs.mkdir()
    if standby_pid is not None:
        (logs / 'standby.pid').write_text(f'{standby_pid}\n')
    log = tmp_path / 'calls.log'
    write_exe(tmp_path / 'bin' / 'ros2', f'#!/usr/bin/env bash\necho "ros2 $*" >> {log}\n')
    env = dict(os.environ, PATH=f'{tmp_path / "bin"}:{os.environ["PATH"]}',
               NILARM_AUTO_START='0')
    result = subprocess.run(['bash', str(scripts / 'nilarm')], env=env,
                            capture_output=True, text=True, timeout=30)
    result.calls = log.read_text().splitlines() if log.exists() else []
    result.pid_file = logs / 'standby.pid'
    return result


def test_standby_is_stopped_before_the_new_launch(tmp_path):
    pid = fake_standby()
    try:
        result = run_nilarm(tmp_path, pid)
        assert result.returncode == 0, result.stderr
        assert '대기 중인 Pinky launch' in result.stdout
        assert gone(pid) and not result.pid_file.exists()
        assert result.calls == ['ros2 launch nilarm_bringup competition.launch.py']
    finally:
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def test_stale_pid_file_is_ignored(tmp_path):
    result = run_nilarm(tmp_path, os.getpid())  # alive, but not a launch
    assert result.returncode == 0 and '대기 중인' not in result.stdout
    assert result.calls == ['ros2 launch nilarm_bringup competition.launch.py']
