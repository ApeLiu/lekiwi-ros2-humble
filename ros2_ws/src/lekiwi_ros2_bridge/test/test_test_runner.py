"""ROS and LeRobot tests must run in their respective Python environments."""

import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys


def test_runner_separates_ros_and_task_python(tmp_path):
    root = tmp_path / "project with spaces"
    scripts = root / "ros2_ws/scripts"
    scripts.mkdir(parents=True)
    script = Path(__file__).parents[3] / "scripts/test.sh"
    shutil.copy2(script, scripts / "test.sh")
    binaries = tmp_path / "bin"
    binaries.mkdir()
    log = tmp_path / "calls.jsonl"
    stub = (f"#!{sys.executable}\nimport json,os,sys\nfrom pathlib import Path\n"
            "with open(os.environ['TEST_RUN_LOG'],'a') as stream:\n"
            " stream.write(json.dumps(dict(kind=Path(sys.argv[0]).name,args=sys.argv[1:],"
            "pythonpath=os.environ.get('PYTHONPATH',''))) + '\\n')\n")
    for name in ("python", "task-python"):
        executable = binaries / name
        executable.write_text(stub)
        executable.chmod(0o755)
    (scripts / "local-env.sh").write_text(
        "workspace_dir=" + shlex.quote(str(root / "ros2_ws")) + "\n"
        "export PATH=" + shlex.quote(str(binaries)) + ':"$PATH"\n'
    )
    config = root / "ros2_ws/config/runtime.json"
    config.parent.mkdir()
    config.write_text(json.dumps(dict(task_python=str(binaries / "task-python"))))
    environment = os.environ | {"TEST_RUN_LOG": str(log), "TASK_PYTHON": "", "RUNTIME_CONFIG": str(config)}
    subprocess.run(["bash", str(scripts / "test.sh"), "--maxfail=1"], env=environment,
                   check=True, capture_output=True, text=True)
    calls = [json.loads(line) for line in log.read_text().splitlines()]
    assert [call["kind"] for call in calls] == ["python", "task-python"]
    assert any("test_ros_integration.py" in arg for arg in calls[0]["args"])
    assert any(arg.startswith("--ignore=") and "test_ros_integration.py" in arg for arg in calls[1]["args"])
    assert str(root / "lerobot-lekiwi-act/src") not in calls[0]["pythonpath"]
    assert str(root / "lerobot-lekiwi-act/src") in calls[1]["pythonpath"]
    assert all("--maxfail=1" in call["args"] for call in calls)
