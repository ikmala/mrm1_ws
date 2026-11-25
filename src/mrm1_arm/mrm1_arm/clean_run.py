"""subprocess.run dengan penghentian BERSIH saat timeout (SIGINT -> SIGTERM -> SIGKILL pada grup proses).

``subprocess.run(timeout=...)`` mengirim SIGKILL; untuk CLI/node ROS itu meninggalkan segmen SHM Fast DDS yang menumpuk
dan membuat Nav2 kehilangan TF (lihat mrm1_dashboard/core/ros_proc.py).  Tanpa dependensi ROS.
"""
import os
import signal
import subprocess


def run_clean(args, timeout, capture_output=False, text=False, check=False, env=None):
    proc = subprocess.Popen(args, stdout=subprocess.PIPE if capture_output else None, stderr=subprocess.PIPE if capture_output else None,
                            text=text, env=env, start_new_session=True)
    try:
        out, err = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        for sig, grace in ((signal.SIGINT, 6.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(proc.pid, sig)
            except (ProcessLookupError, PermissionError):
                break
            try:
                proc.communicate(timeout=grace)
                break
            except subprocess.TimeoutExpired:
                continue
        raise subprocess.TimeoutExpired(args, timeout)
    result = subprocess.CompletedProcess(args, proc.returncode, out, err)
    if check and result.returncode:
        raise subprocess.CalledProcessError(result.returncode, args, out, err)
    return result
