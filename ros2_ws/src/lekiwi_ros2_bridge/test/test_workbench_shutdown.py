"""Exercise workbench cleanup against a child that outlives its launcher."""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time


WORKBENCH = Path(__file__).resolve().parents[3] / "scripts/teleop_workbench.sh"


def test_cleanup_terminates_an_orphaned_host(tmp_path):
    runtime = tmp_path / "runtime"
    runtime.mkdir()
    ready, stopped = tmp_path / "ready", tmp_path / "stopped"
    host = runtime / "start_host.py"
    host.write_text(
        "import os,signal,sys,time\n"
        "from pathlib import Path\n"
        "def stop(*args):\n"
        "    Path(sys.argv[2]).touch()\n"
        "    raise SystemExit\n"
        "signal.signal(signal.SIGTERM, stop)\n"
        "Path(sys.argv[1]).write_text(str(os.getpid()))\n"
        "while True: time.sleep(0.1)\n"
    )
    launcher = subprocess.Popen(
        [sys.executable, "-c", "import subprocess,sys; subprocess.Popen(sys.argv[1:])",
         sys.executable, str(host), str(ready), str(stopped)],
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    assert launcher.wait(timeout=3) == 0
    deadline = time.monotonic() + 3
    while not ready.exists() and time.monotonic() < deadline:
        time.sleep(0.01)
    child_pid = int(ready.read_text())
    script = WORKBENCH.read_text()
    cleanup = script[script.index("workbench_session_pids() {"):script.index("\ntrap cleanup INT TERM EXIT")]
    try:
        result = subprocess.run(
            ["bash", "-c", 'timeout() { return 0; }; WS="$1"; HOST_PID="$2"; VIEWER_PID=""; HOST_LOG=mock;\n'
             + cleanup + "\ncleanup", "cleanup-test", str(tmp_path), str(launcher.pid)],
            capture_output=True, text=True, check=True, timeout=5,
        )
        assert stopped.exists(), result.stdout
        assert "已退出" in result.stdout
    finally:
        if not stopped.exists():
            try:
                os.kill(child_pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
