"""ksam_check (Pinky pre-match check), fully stubbed: no SSH, ROS, camera."""

import os
import pathlib
import shutil
import stat
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[3]
CHECK = ROOT / 'scripts' / 'ksam_check'

LAPTOP_OK = (
    'OK\t팔 서보\t6개 응답\n'
    'OK\t수확 서버\t실행 중 (pid 1, 최신 코드)\n'
    'OK\t코드 동기화\t같음\n'
)


def write_exe(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


def run_check(tmp_path, laptop=LAPTOP_OK, ssh_rc=0, harvest_servers=1,
              camera=True, volts='7.50 88', ping_rc=0):
    repo = tmp_path / 'repo'
    (repo / 'scripts').mkdir(parents=True)
    shutil.copy(CHECK, repo / 'scripts' / CHECK.name)
    env_script = repo / 'src' / 'nilarm_bringup' / 'scripts' / 'nilarm_env.sh'
    env_script.parent.mkdir(parents=True)
    env_script.write_text(f'NILARM_WS={repo}/.pinky_ws\n')
    (repo / '.pinky_ws' / 'install' / 'pinky_camera_drive').mkdir(parents=True)
    (repo / '.nilarm_remote_env').write_text(
        'NILARM_LAPTOP_USER=lap\nNILARM_LAPTOP_HOST=10.0.0.2\n')
    bin_dir = tmp_path / 'bin'
    (tmp_path / 'laptop.txt').write_text(laptop)
    write_exe(bin_dir / 'ssh', f'#!/usr/bin/env bash\ncat >/dev/null\n'
              f'cat "{tmp_path}/laptop.txt"\nexit {ssh_rc}\n')
    write_exe(bin_dir / 'rpicam-hello',
              '#!/usr/bin/env bash\n' + ('echo "0 : ov5647 [x]"\n' if camera else ''))
    write_exe(bin_dir / 'python3', f'#!/usr/bin/env bash\necho "{volts}"\n')
    write_exe(bin_dir / 'ping', f'#!/usr/bin/env bash\nexit {ping_rc}\n')
    write_exe(bin_dir / 'iwgetid', '#!/usr/bin/env bash\necho match-wifi\n')
    write_exe(bin_dir / 'pgrep', '#!/usr/bin/env bash\nexit 1\n')
    write_exe(bin_dir / 'ros2', '#!/usr/bin/env bash\n'
              f'echo "Action servers: {harvest_servers}"\n')
    env = {k: v for k, v in os.environ.items()
           if not k.startswith('NILARM_') and k != 'SSH_CLIENT'}
    env.update(PATH=f'{bin_dir}:{os.environ["PATH"]}', NILARM_SSH_KEY='/nonexistent')
    return subprocess.run(['bash', str(repo / 'scripts' / CHECK.name)],
                          env=env, capture_output=True, text=True, timeout=60)


def test_all_ok_says_run_and_lists_laptop_items(tmp_path):
    result = run_check(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    assert '[ OK ] 팔 서보: 6개 응답' in result.stdout
    assert '[ OK ] ROS 통신' in result.stdout
    assert '모두 정상. 실행해도 됩니다' in result.stdout


def test_laptop_fail_item_blocks_with_its_fix(tmp_path):
    laptop = 'FAIL\t팔 서보\t응답 없는 서보 ID [16] -> 팔 전원 확인\n' + LAPTOP_OK
    result = run_check(tmp_path, laptop=laptop)
    assert result.returncode == 1
    assert '[실패] 팔 서보: 응답 없는 서보 ID [16] -> 팔 전원 확인' in result.stdout
    assert '실행하면 안 됩니다' in result.stdout


def test_server_up_but_invisible_on_pinky_is_a_ros_fail(tmp_path):
    result = run_check(tmp_path, harvest_servers=0)
    assert result.returncode == 1
    assert '[실패] ROS 통신' in result.stdout


def test_unreachable_laptop_skips_ssh_and_fails(tmp_path):
    result = run_check(tmp_path, ping_rc=1)
    assert result.returncode == 1
    assert '[실패] 노트북 연결: 10.0.0.2 응답 없음 (Pinky Wi-Fi: match-wifi)' in result.stdout


def test_low_battery_and_no_camera_fail(tmp_path):
    result = run_check(tmp_path, camera=False, volts='6.90 12')
    assert result.returncode == 1
    assert '[실패] Pinky 카메라' in result.stdout
    assert '[실패] Pinky 배터리: 6.90 V (12%)' in result.stdout


def test_warn_only_still_allows_run(tmp_path):
    laptop = LAPTOP_OK.replace('OK\t수확 서버\t실행 중 (pid 1, 최신 코드)',
                               'WARN\t수확 서버\t꺼져 있음')
    result = run_check(tmp_path, laptop=laptop)
    assert result.returncode == 0
    assert '[주의] ROS 통신' in result.stdout
    assert '실행해도 됩니다 (ksam_nilarm_7th). 단, [주의]' in result.stdout


def test_is_linked_by_setup_pinky():
    setup = (ROOT / 'scripts' / 'setup_pinky.sh').read_text()
    assert '"${repo}/scripts/ksam_check" "$HOME/.local/bin/ksam_check"' in setup
