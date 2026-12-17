"""ksam_nilarm_7th (Pinky) + laptop runner build/restart/match, fully stubbed.

`ssh`, `nilarm`, `ros2`, `colcon`, `pgrep` and `setsid` are stubs; the only
processes ever signalled are `sleep` dummies this test starts itself. No SSH,
ROS graph, OMX, camera or motor is touched.
"""

import os
import pathlib
import re
import shutil
import signal
import stat
import subprocess
import time

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[3]
KSAM = ROOT / 'scripts' / 'ksam_nilarm_7th'
KSAM_8TH = ROOT / 'scripts' / 'ksam_nilarm_8th'
RUNNER = ROOT / 'scripts' / 'run_harvest_server.sh'
SETUP = ROOT / 'scripts' / 'setup_pinky.sh'
HARVEST = ROOT / 'src' / 'arm_control_pkg' / 'arm_control_pkg' / 'pumpkin_harvest'


def write_exe(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


# --- Pinky side: ksam_nilarm_7th ---------------------------------------------

SSH_STUB = r'''#!/usr/bin/env bash
echo "ssh $*" >> "$STUB_LOG"
case "${@: -1}" in
  *" match") exit "${STUB_MATCH_RC:-0}" ;;
  *" warmup") exit "${STUB_WARMUP_RC:-0}" ;;
esac
exit 99
'''
NILARM_STUB = r'''#!/usr/bin/env bash
echo "nilarm ROS_DOMAIN_ID=$ROS_DOMAIN_ID args=$*" >> "$STUB_LOG"
echo "nilarm-env PRESCAN=${NILARM_PRESCAN-unset} REMOTE=${NILARM_REMOTE_HARVEST-unset}" >> "$STUB_LOG"
# Standby (ksam_nilarm_ready): stay up like the real launch.
[[ "$NILARM_AUTO_START" == 0 ]] && exec -a "ros2 launch competition.launch.py" sleep 30
exit 0
'''
START_STUB = r'''#!/usr/bin/env bash
echo "nilarm-start FAST=${NILARM_FAST-unset} ARM=${NILARM_ARM-unset} REMOTE=${NILARM_REMOTE_HARVEST-unset} LAUNCH=${NILARM_LAUNCH_PID-unset}" >> "$STUB_LOG"
exit "${STUB_START_RC:-0}"
'''


def run_ksam(tmp_path, remote_env='NILARM_LAPTOP_USER=lapuser\nNILARM_LAPTOP_HOST=10.9.8.7\n',
             args=('--x',), script=KSAM.name, **overrides):
    repo = tmp_path / 'repo'
    (repo / 'scripts').mkdir(parents=True)
    shutil.copy(KSAM, repo / 'scripts' / KSAM.name)
    shutil.copy(KSAM_8TH, repo / 'scripts' / KSAM_8TH.name)
    write_exe(repo / 'src' / 'nilarm_bringup' / 'scripts' / 'nilarm', NILARM_STUB)
    write_exe(repo / 'src' / 'nilarm_bringup' / 'scripts' / 'nilarm-start', START_STUB)
    if remote_env is not None:
        (repo / '.nilarm_remote_env').write_text(remote_env)
    write_exe(tmp_path / 'bin' / 'ssh', SSH_STUB)
    # pgrep: "another nilarm already running?" (the real one would also see pytest)
    write_exe(tmp_path / 'bin' / 'pgrep', '#!/usr/bin/env bash\nexit "${STUB_PGREP_RC:-1}"\n')
    log = tmp_path / 'calls.log'
    log.write_text('')
    env = {k: v for k, v in os.environ.items()
           if not k.startswith('NILARM_') and k != 'SSH_CLIENT'}
    env.update(PATH=f'{tmp_path / "bin"}:{os.environ["PATH"]}', STUB_LOG=str(log),
               NILARM_SSH_KEY='/nonexistent', ROS_DOMAIN_ID='7')
    env.update(overrides)
    result = subprocess.run(['bash', str(repo / 'scripts' / script), *args],
                            env=env, capture_output=True, text=True, timeout=30)
    result.calls = log.read_text().splitlines()
    result.nilarm = [c for c in result.calls if c.startswith('nilarm ')]
    result.repo = repo
    return result


def standby_pid(result):
    path = result.repo / '.nilarm_logs' / 'standby.pid'
    return int(path.read_text()) if path.exists() else None


def kill_group(pid):
    try:
        os.killpg(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def fake_standby(tmp_path, seconds=30):
    """A running 'launch' (own process group) recorded as ksam_nilarm_ready's standby."""
    # Detached like the real one (reparented to init, so it is reaped on exit).
    pid = int(subprocess.run(
        ['bash', '-c', f'setsid bash -c \'exec -a "ros2 launch competition.launch.py" '
         f'sleep {seconds}\' >/dev/null 2>&1 & echo $!'],
        capture_output=True, text=True).stdout)
    logs = tmp_path / 'repo' / '.nilarm_logs'
    logs.mkdir(parents=True, exist_ok=True)
    (logs / 'standby.pid').write_text(f'{pid}\n')
    (logs / 'standby.log').write_text('')
    return pid


def test_is_a_pinky_command_that_execs_repo_nilarm():
    text = KSAM.read_text()
    assert text.splitlines()[1].startswith('# PINKY')
    assert 'exec "${repo}/src/nilarm_bringup/scripts/nilarm" "$@"' in text
    assert 'colcon' not in text  # the build runs on the laptop, over SSH


def test_success_is_one_laptop_match_call_then_execs_nilarm(tmp_path):
    result = run_ksam(tmp_path)
    assert result.returncode == 0, result.stderr
    kinds = [c.split()[-1] if c.startswith('ssh') else 'nilarm'
             for c in result.calls if not c.startswith('nilarm-env')]
    assert kinds == ['match', 'nilarm']
    # No laptop pre-scan yet: nilarm-start asks for it once Pinky drives.
    assert 'nilarm-env PRESCAN=unset REMOTE=0' in result.calls
    assert result.nilarm == ['nilarm ROS_DOMAIN_ID=99 args=--x']
    for line in ('노트북 로봇팔 서버 준비', '/harvest 서버 준비 완료',
                 'Pinky competition launch 시작'):
        assert f'[KSAM 7TH] {line}' in result.stdout


def test_reuses_nilarm_remote_env_and_domain_99(tmp_path):
    result = run_ksam(tmp_path)
    ssh = [c for c in result.calls if c.startswith('ssh')]
    assert all('lapuser@10.9.8.7' in c for c in ssh)
    assert all('BatchMode=yes' in c and 'StrictHostKeyChecking=yes' in c for c in ssh)
    assert ('ROS_DOMAIN_ID=99 NILARM_HARVEST_VERSION=5 bash '
            '"$HOME/NILARM/scripts/run_harvest_server.sh" match') in ssh[0]
    assert all('HostKeyAlias=nilarm-laptop' in c for c in ssh)  # any laptop IP
    assert not re.search(r'\d+\.\d+\.\d+\.\d+|@\w', KSAM.read_text())  # nothing hardcoded


@pytest.mark.parametrize('stub,message', [
    ({'STUB_MATCH_RC': '255'}, '노트북 SSH 연결 실패/끊김'),
    ({'STUB_MATCH_RC': '1'}, '수확 서버 준비 실패'),
    ({'STUB_MATCH_RC': '124'}, '수확 서버 준비 실패'),
    ({'STUB_MATCH_RC': '127'}, '노트북 NILARM 작업공간 없음'),
])
def test_any_laptop_failure_never_launches_pinky(tmp_path, stub, message):
    result = run_ksam(tmp_path, **stub)
    assert result.returncode == 1 and result.nilarm == []
    assert message in result.stderr and '주행을 시작하지 않습니다' in result.stderr


def test_ssh_session_address_beats_saved_laptop_address(tmp_path):
    # Logged in from the laptop on another Wi-Fi: reach back that address.
    result = run_ksam(tmp_path, SSH_CLIENT='192.168.4.2 53211 22')
    ssh = [c for c in result.calls if c.startswith('ssh')]
    assert result.returncode == 0 and ssh and all('lapuser@192.168.4.2' in c for c in ssh)


def test_explicit_laptop_host_still_wins(tmp_path):
    result = run_ksam(tmp_path, SSH_CLIENT='192.168.4.2 53211 22',
                      NILARM_LAPTOP_HOST='10.1.1.1', NILARM_LAPTOP_USER='me')
    assert all('me@10.1.1.1' in c for c in result.calls if c.startswith('ssh'))


def test_unconfigured_laptop_never_sshs_or_launches(tmp_path):
    result = run_ksam(tmp_path, remote_env=None)
    assert result.returncode == 1 and result.calls == []
    assert '노트북 접속 설정 없음' in result.stderr


def test_setup_pinky_installs_the_command_link():
    assert ('ln -sfn "${repo}/scripts/ksam_nilarm_7th" "$HOME/.local/bin/ksam_nilarm_7th"'
            in SETUP.read_text())


def test_warmup_starts_disabled_standby_launch_and_only_verifies(tmp_path):
    result = run_ksam(tmp_path, args=('--warmup',))
    pid = standby_pid(result)
    try:
        assert result.returncode == 0, result.stderr
        ssh = [c for c in result.calls if c.startswith('ssh')]
        assert len(ssh) == 1 and ssh[0].endswith('run_harvest_server.sh" warmup')
        log = tmp_path / 'calls.log'
        for _ in range(50):  # the standby stub logs from the background
            if 'nilarm ROS_DOMAIN_ID=99 args=' in log.read_text():
                break
            time.sleep(0.1)
        assert 'nilarm ROS_DOMAIN_ID=99 args=' in log.read_text().splitlines()
        # never arms: only checks, against the standby launch
        assert f'nilarm-start FAST=unset ARM=0 REMOTE=0 LAUNCH={pid}' in result.calls
        assert os.getpgid(pid) == pid  # own group: stop/Ctrl+C reaches every node
        assert '준비 완료' in result.stdout
    finally:
        kill_group(pid)


def test_warmup_check_failure_stops_standby_and_fails(tmp_path):
    result = run_ksam(tmp_path, args=('--warmup',), STUB_START_RC='1')
    assert result.returncode == 1 and 'Pinky 점검 실패' in result.stderr
    assert standby_pid(result) is None
    assert subprocess.run(['pgrep', '-f', str(result.repo)], capture_output=True).stdout == b''


def test_warmup_failure_reports_and_never_launches_pinky(tmp_path):
    result = run_ksam(tmp_path, args=('--warmup',), STUB_WARMUP_RC='255')
    assert result.returncode == 1 and result.nilarm == []
    assert '노트북 SSH 연결 실패/끊김' in result.stderr


def test_warmup_refuses_when_another_nilarm_runs(tmp_path):
    result = run_ksam(tmp_path, args=('--warmup',), STUB_PGREP_RC='0')
    assert result.returncode == 1 and '이미 실행 중' in result.stderr
    assert result.nilarm == [] and standby_pid(result) is None


def test_match_with_standby_skips_ssh_and_launch_and_arms_it(tmp_path):
    pid = fake_standby(tmp_path, seconds=1)
    result = run_ksam(tmp_path, args=())
    assert result.returncode == 0, result.stderr
    assert not any(c.startswith('ssh') for c in result.calls) and result.nilarm == []
    # arms (ARM unset) the standby launch; the pre-scan is nilarm-start's own
    assert result.calls == [f'nilarm-start FAST=1 ARM=unset REMOTE=0 LAUNCH={pid}']
    assert '대기 중인 Pinky launch 사용' in result.stdout
    assert standby_pid(result) is None


def test_go_on_enter_arms_the_standby_with_ksam_go(tmp_path):
    pid = fake_standby(tmp_path, seconds=1)
    (tmp_path / 'repo' / '.nilarm_logs' / 'standby.pid.version').write_text('8\n')
    scripts = tmp_path / 'repo' / 'src' / 'nilarm_bringup' / 'scripts'
    write_exe(scripts / 'nilarm_env.sh', 'export ROS_STUB_ENV=1\n')
    write_exe(scripts / 'ksam_go', '#!/usr/bin/env python3\n'
              'import os\n'
              'open(os.environ["STUB_LOG"], "a").write("ksam_go\\n")\n')
    result = run_ksam(tmp_path, args=(), script=KSAM_8TH.name, NILARM_GO_ON_ENTER='1')
    assert result.returncode == 0, result.stderr
    # no SSH, no nilarm-start: only the Enter helper arms the standby
    assert result.calls == ['ksam_go'] and standby_pid(result) is None


def test_match_with_standby_arm_failure_keeps_it_disabled_and_fails(tmp_path):
    pid = fake_standby(tmp_path)
    try:
        result = run_ksam(tmp_path, args=(), STUB_START_RC='1')
        assert result.returncode == 1 and '출발 점검 실패' in result.stderr
        os.kill(pid, 0)  # still standing by, DISABLED
    finally:
        kill_group(pid)


def test_match_with_launch_args_replaces_standby(tmp_path):
    pid = fake_standby(tmp_path)
    try:
        result = run_ksam(tmp_path)  # args=('--x',)
        assert result.returncode == 0, result.stderr
        assert '대기 중인 Pinky launch 종료' in result.stdout  # standby stopped first
        assert not pathlib.Path(f'/proc/{pid}').exists()
        assert result.nilarm == ['nilarm ROS_DOMAIN_ID=99 args=--x']
    finally:
        kill_group(pid)


# --- ksam_nilarm_8th: the same flow, laptop harvest_version 8 ----------------

def test_8th_sends_harvest_version_8_then_execs_nilarm(tmp_path):
    result = run_ksam(tmp_path, script=KSAM_8TH.name)
    assert result.returncode == 0, result.stderr
    ssh = [c for c in result.calls if c.startswith('ssh')]
    assert len(ssh) == 1 and 'NILARM_HARVEST_VERSION=8 bash' in ssh[0]
    assert ssh[0].endswith('run_harvest_server.sh" match')
    assert result.nilarm == ['nilarm ROS_DOMAIN_ID=99 args=--x']
    assert '[KSAM 8TH]' in result.stdout
    assert ('ln -sfn "${repo}/scripts/ksam_nilarm_8th" "$HOME/.local/bin/ksam_nilarm_8th"'
            in SETUP.read_text())


def test_8th_never_reuses_a_7th_standby(tmp_path):
    pid = fake_standby(tmp_path)  # ready for the 7th (no version file = 5)
    try:
        result = run_ksam(tmp_path, args=(), script=KSAM_8TH.name)
        assert result.returncode == 0, result.stderr
        assert '대기 중인 Pinky launch 종료' in result.stdout
        assert any('NILARM_HARVEST_VERSION=8' in c for c in result.calls if c.startswith('ssh'))
        assert result.nilarm == ['nilarm ROS_DOMAIN_ID=99 args=']
    finally:
        kill_group(pid)


def test_ksam_nilarm_ready_is_the_warmup_command():
    ready = ROOT / 'scripts' / 'ksam_nilarm_ready'
    assert os.access(ready, os.X_OK) and '--warmup' in ready.read_text()
    assert 'ksam_nilarm_8th" --warmup' in ready.read_text()  # 8th KSAM now
    assert ('ln -sfn "${repo}/scripts/ksam_nilarm_ready" "$HOME/.local/bin/ksam_nilarm_ready"'
            in SETUP.read_text())


@pytest.mark.parametrize('script', [KSAM, KSAM_8TH, RUNNER, SETUP])
def test_shell_syntax(script):
    assert subprocess.run(['bash', '-n', str(script)]).returncode == 0


# --- Laptop side: run_harvest_server.sh build / restart ----------------------

@pytest.fixture
def laptop(tmp_path):
    """Temp repo copy of the runner; stub activate/ros2/colcon/pgrep/setsid."""
    repo = tmp_path / 'repo'
    (repo / 'scripts').mkdir(parents=True)
    shutil.copy(RUNNER, repo / 'scripts' / RUNNER.name)
    (repo / 'scripts' / 'activate_pumpkin_harvest.sh').write_text(
        'echo "activate ROS_DOMAIN_ID=$ROS_DOMAIN_ID" >> "$STUB_LOG"\n')
    (repo / 'install').mkdir()
    (repo / 'install' / 'setup.bash').write_text('')
    home = tmp_path / 'home'
    (home / 'venv' / 'omx' / 'bin').mkdir(parents=True)
    (home / 'venv' / 'omx' / 'bin' / 'activate').write_text('')
    bin_dir = tmp_path / 'bin'
    # pgrep: the "server" is whatever pids in $STUB_SERVERS are still alive.
    write_exe(bin_dir / 'pgrep', '#!/usr/bin/env bash\nfound=1\n'
              'for p in $STUB_SERVERS; do kill -0 $p 2>/dev/null && echo $p && found=0; done\n'
              'exit $found\n')
    spawned = tmp_path / 'spawned'
    write_exe(bin_dir / 'setsid', '#!/usr/bin/env bash\necho "setsid $*" >> "$STUB_LOG"\n'
              f'echo $$ >> {spawned}\n'
              '[ -n "$STUB_NO_READY" ] || echo "[INFO] Harvest Action Server READY"\n'
              'exec sleep 30\n')
    write_exe(bin_dir / 'colcon', '#!/usr/bin/env bash\necho "colcon $* '
              'ROS_DOMAIN_ID=$ROS_DOMAIN_ID" >> "$STUB_LOG"\nexit ${STUB_COLCON_RC:-0}\n')
    prescans = tmp_path / 'prescans'
    write_exe(bin_dir / 'ros2', '#!/usr/bin/env bash\necho "ros2 $*" >> "$STUB_LOG"\n'
              'if [ "$1" = service ]; then\n'
              f'  echo x >> {prescans}; n=$(wc -l < {prescans})\n'
              '  [ "$n" -gt "${STUB_PRESCAN_FAILS:-0}" ] && ok=True || ok=False\n'
              '  echo "response: success=$ok, message=\'pre-scan started\'"; exit 0\n'
              'fi\n'
              'echo "Action servers: ${STUB_HARVEST:-1}"\n')
    write_exe(bin_dir / 'pkill', '#!/usr/bin/env bash\necho "pkill $*" >> "$STUB_LOG"\n')
    log = tmp_path / 'calls.log'
    log.write_text('')
    dummies = []

    def dummy(ignore_term=False):
        # Detached like the real server (reparented to init, so it is reaped).
        body = "trap '' TERM; while :; do sleep 0.1; done" if ignore_term else 'exec sleep 300'
        pid = int(subprocess.run(['bash', '-c', f'bash -c "{body}" >/dev/null 2>&1 & echo $!'],
                                 capture_output=True, text=True).stdout)
        dummies.append(pid)
        return pid

    def run(command, servers=(), pid_file=None, **overrides):
        logs = repo / '.nilarm_logs'
        logs.mkdir(exist_ok=True)
        log.write_text('')
        prescans.write_text('')
        if pid_file is not None:
            (logs / 'harvest_server.pid').write_text(f'{pid_file}\n')
        env = dict(os.environ, PATH=f'{bin_dir}:{os.environ["PATH"]}', HOME=str(home),
                   STUB_LOG=str(log), STUB_SERVERS=' '.join(map(str, servers)),
                   DISPLAY=':99', ROS_DOMAIN_ID='99', NILARM_HARVEST_SETTLE_SEC='0.3',
                   NILARM_HARVEST_STOP_SEC='2', NILARM_HARVEST_READY_SEC='0')
        env.update(overrides)
        result = subprocess.run(['bash', str(repo / 'scripts' / RUNNER.name), command],
                                env=env, capture_output=True, text=True, timeout=60)
        result.calls = log.read_text().splitlines()
        for pid in (spawned.read_text().split() if spawned.exists() else []):
            try:
                os.kill(int(pid), signal.SIGKILL)  # the stub "server" sleep
            except ProcessLookupError:
                pass
        return result

    run.dummy = dummy
    run.home = home
    run.repo = repo
    yield run
    for pid in dummies:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return subprocess.run(['ps', '-o', 'stat=', '-p', str(pid)], capture_output=True,
                          text=True).stdout.strip()[:1] not in ('Z', '')


def test_build_runs_colcon_up_to_arm_control_pkg_in_omx_env(laptop):
    result = laptop('build')
    assert result.returncode == 0 and 'OK: arm_control_pkg built' in result.stdout
    colcon = [c for c in result.calls if c.startswith('colcon')]
    assert colcon == ['colcon build --packages-up-to arm_control_pkg --symlink-install '
                      'ROS_DOMAIN_ID=99']
    assert result.calls[0].startswith('activate') and result.calls[1] == colcon[0]


def test_build_failure_and_missing_venv_fail(laptop):
    assert laptop('build', STUB_COLCON_RC='2').returncode == 1
    (laptop.home / 'venv' / 'omx' / 'bin' / 'activate').unlink()
    result = laptop('build')
    assert result.returncode == 1 and 'OMX venv missing' in result.stdout
    assert not any(c.startswith('colcon') for c in result.calls)


def test_restart_terms_exactly_the_pid_file_server_then_starts_new(laptop):
    old = laptop.dummy()
    other = laptop.dummy()  # an unrelated process: must survive
    result = laptop('restart', servers=[old], pid_file=old)
    assert result.returncode == 0, result.stdout
    assert f'stopping harvest server pid {old} (PID file verified)' in result.stdout
    assert not alive(old) and alive(other)
    assert sum(c.startswith('setsid') for c in result.calls) == 1
    assert '-m arm_control_pkg.pumpkin_harvest.harvest_action_server' in '\n'.join(result.calls)
    assert any(c == 'ros2 action info /harvest' for c in result.calls)
    assert 'OK: /harvest ready' in result.stdout and '.nilarm_logs/harvest_server.log' in result.stdout
    assert not any(c.startswith('pkill') for c in result.calls)


def test_restart_without_pid_file_uses_exact_matched_pid(laptop):
    old = laptop.dummy()
    result = laptop('restart', servers=[old], pid_file=123456789)
    assert result.returncode == 0 and not alive(old)
    assert 'exact cmdline match' in result.stdout


def test_restart_with_no_server_just_starts_one(laptop):
    result = laptop('restart')
    assert result.returncode == 0
    assert sum(c.startswith('setsid') for c in result.calls) == 1


def test_restart_refuses_duplicate_servers(laptop):
    a, b = laptop.dummy(), laptop.dummy()
    result = laptop('restart', servers=[a, b], pid_file=a)
    assert result.returncode == 1 and '2 harvest servers running' in result.stdout
    assert alive(a) and alive(b)
    assert not any(c.startswith('setsid') for c in result.calls)


def test_restart_stop_failure_never_starts_second_server(laptop):
    stubborn = laptop.dummy(ignore_term=True)
    result = laptop('restart', servers=[stubborn], pid_file=stubborn)
    assert result.returncode == 1 and 'did not exit after SIGTERM' in result.stdout
    assert not any(c.startswith('setsid') for c in result.calls)


@pytest.mark.parametrize('servers', ['0', '2'])
def test_restart_fails_unless_exactly_one_harvest_server(laptop, servers):
    result = laptop('restart', STUB_HARVEST=servers)
    assert result.returncode == 1 and '/harvest not ready' in result.stdout


# --- the restarted server runs the current v5 -> v4 -> v2 arm code ------------

def test_server_entry_runs_v5_v4_v2_chain():
    server = (HARVEST / 'harvest_action_server.py').read_text()
    v5 = (HARVEST / 'pumpkin_full_auto_orange_harvest_to_bin_v5.py').read_text()
    runner = RUNNER.read_text()
    assert 'python3 -m arm_control_pkg.pumpkin_harvest.harvest_action_server' in runner
    assert "5: 'pumpkin_full_auto_orange_harvest_to_bin_v5'," in server
    assert "8: 'harvest_8th'," in server
    assert "self.declare_parameter('harvest_version', 5)" in server
    assert 'v4.configure_selective_speed()' in v5
    assert 'return v2.harvest_one_direct(' in v5 and 'scan.harvest_one = harvest_one' in v5
    assert 'v2.deposit_and_prepare_next = v4.deposit_open_then_rise' in v5


def test_current_speed_direct_and_release_settings():
    v2 = (HARVEST / 'pumpkin_full_auto_orange_harvest_to_bin_v2.py').read_text()
    v4 = (HARVEST / 'pumpkin_full_auto_orange_harvest_to_bin_v4.py').read_text()
    assert 'FINAL_APPROACH_DURATIONS_SEC = (2.5, 2.0, 2.0)' in v2  # ⑬
    assert 'LIFT_EARLY_MIN_DURATION_SEC = 0.50' in v2  # ⑮
    assert 'DIRECT_NEXT_TARGET_FROM_BIN_HOVER = True' in v4
    assert 'DIRECT_HOVER_BYPASS_APPROACH_DELTA_GUARD = True' in v4
    assert 'PARK_MIN_DURATION_SEC = 1.5' in v4  # ㉒


# --- Laptop side: run_harvest_server.sh match (ksam_nilarm_7th's one call) ---

def src_file(laptop, age_sec):
    path = laptop.repo / 'src' / 'arm_control_pkg' / 'a.py'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('')
    t = path.stat().st_mtime - age_sec
    os.utime(path, (t, t))
    return path


def fresh_stamp(laptop):
    (laptop.repo / '.nilarm_logs').mkdir(exist_ok=True)
    (laptop.repo / '.nilarm_logs' / 'build.stamp').write_text('')


def kinds(result):
    return [c.split()[0] if not c.startswith('ros2') else ' '.join(c.split()[:3])
            for c in result.calls if c.startswith(('colcon', 'setsid', 'ros2'))]


def test_match_unchanged_reuses_running_server_no_build_no_restart(laptop):
    src_file(laptop, age_sec=100)
    fresh_stamp(laptop)
    server = laptop.dummy()
    result = laptop('match', servers=[server], pid_file=server)
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['ros2 action info']
    assert 'build: skipped' in result.stdout and f'reusing harvest server pid {server}' in result.stdout
    assert alive(server)


def test_match_source_changed_builds_and_restarts(laptop):
    fresh_stamp(laptop)
    server = laptop.dummy()
    stamp = laptop.repo / '.nilarm_logs' / 'build.stamp'
    t = stamp.stat().st_mtime - 100
    os.utime(stamp, (t, t))
    src_file(laptop, age_sec=-10)  # edited after the build and the server start
    result = laptop('match', servers=[server], pid_file=server)
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['colcon', 'setsid']
    assert not alive(server) and 'OK: /harvest server READY' in result.stdout
    assert 'build: src/arm_control_pkg/a.py changed' in result.stdout
    assert not (laptop.repo / '.nilarm_logs' / 'build.stamp.new').exists()


def test_match_restarts_a_server_of_the_other_harvest_version(laptop):
    src_file(laptop, age_sec=100)
    fresh_stamp(laptop)
    server = laptop.dummy()  # started by the 7th: no version file = 5
    result = laptop('match', servers=[server], pid_file=server,
                    NILARM_HARVEST_VERSION='8')
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['setsid'] and not alive(server)
    calls = '\n'.join(result.calls)
    assert 'harvest_version:="$3"' in calls and calls.endswith(' 99 8')
    assert (laptop.repo / '.nilarm_logs' / 'harvest_server.version').read_text() == '8\n'


def test_match_first_run_builds_and_starts(laptop):
    result = laptop('match')
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['colcon', 'setsid']


def test_match_reused_server_off_the_graph_is_restarted(laptop):
    fresh_stamp(laptop)
    server = laptop.dummy()
    result = laptop('match', servers=[server], pid_file=server, STUB_HARVEST='0',
                    NILARM_REUSE_READY_SEC='0')
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['ros2 action info', 'setsid']
    assert 'restarting it' in result.stdout and not alive(server)


def test_match_server_without_matching_pid_file_is_restarted(laptop):
    fresh_stamp(laptop)
    server = laptop.dummy()
    result = laptop('match', servers=[server], pid_file=123456789)
    assert result.returncode == 0 and kinds(result) == ['setsid']


def test_match_build_failure_never_touches_server(laptop):
    server = laptop.dummy()
    result = laptop('match', servers=[server], pid_file=server, STUB_COLCON_RC='2')
    assert result.returncode == 1 and alive(server)
    assert not any(c.startswith(('setsid', 'ros2')) for c in result.calls)
    assert not (laptop.repo / '.nilarm_logs' / 'build.stamp').exists()


def test_match_new_server_never_ready_fails(laptop):
    result = laptop('match', STUB_NO_READY='1')
    assert result.returncode == 1 and '/harvest not READY' in result.stdout
    assert not any(c.startswith('ros2') for c in result.calls)


def test_match_never_prescans_so_the_arm_waits_for_pinky(laptop):
    result = laptop('match')
    assert result.returncode == 0, result.stdout
    assert not any(c.startswith('ros2 service call') for c in result.calls)


def test_match_env_script_changed_restarts_reused_server(laptop):
    # e.g. YOLO_OFFLINE added to activate_pumpkin_harvest.sh: a running server
    # keeps its old environment, so it must be restarted.
    fresh_stamp(laptop)
    server = laptop.dummy()
    activate = laptop.repo / 'scripts' / 'activate_pumpkin_harvest.sh'
    t = activate.stat().st_mtime + 10
    os.utime(activate, (t, t))
    result = laptop('match', servers=[server], pid_file=server)
    assert result.returncode == 0, result.stdout
    assert 'build: scripts/activate_pumpkin_harvest.sh changed' in result.stdout
    assert kinds(result) == ['colcon', 'setsid']


def test_warmup_restarts_running_server_without_prescan(laptop):
    # The reused server may sit on the previous Wi-Fi: always start fresh,
    # and never ask for the pre-scan (the arm must stay still).
    src_file(laptop, age_sec=100)
    fresh_stamp(laptop)
    server = laptop.dummy()
    result = laptop('warmup', servers=[server], pid_file=server)
    assert result.returncode == 0, result.stdout
    assert kinds(result) == ['setsid'] and not alive(server)
    assert 'build: skipped' in result.stdout and 'OK: /harvest server READY' in result.stdout


def test_warmup_first_run_builds_and_starts(laptop):
    result = laptop('warmup')
    assert result.returncode == 0 and kinds(result) == ['colcon', 'setsid']


def test_activate_script_keeps_yolo_offline():
    text = (ROOT / 'scripts' / 'activate_pumpkin_harvest.sh').read_text()
    assert 'export YOLO_OFFLINE=1' in text  # Pinky Wi-Fi has no internet
