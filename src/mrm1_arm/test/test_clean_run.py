import subprocess
import sys

import pytest

from mrm1_arm.clean_run import run_clean


def test_returns_output_and_code():
    r = run_clean([sys.executable, '-c', 'print("hai")'], timeout=10, capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.strip() == 'hai'


def test_check_raises_on_failure():
    with pytest.raises(subprocess.CalledProcessError):
        run_clean([sys.executable, '-c', 'import sys; sys.exit(3)'], timeout=10, check=True)


def test_timeout_interrupts_with_sigint_not_kill(tmp_path):
    marker = tmp_path / 'int'
    code = ("import signal,sys,time,pathlib\n"
            f"signal.signal(signal.SIGINT, lambda *a: (pathlib.Path(r'{marker}').write_text('x'), sys.exit(0)))\n"
            "time.sleep(30)\n")
    with pytest.raises(subprocess.TimeoutExpired):
        run_clean([sys.executable, '-c', code], timeout=1.0)
    assert marker.read_text() == 'x'
