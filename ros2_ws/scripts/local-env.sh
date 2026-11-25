workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ros_venv="$workspace_dir/../.venvs/ros2"

if [[ ! -f "$ros_venv/bin/activate" ]]; then
  echo "ROS 2 Python environment is missing: $ros_venv" >&2
  return 1
fi

unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
source "$ros_venv/bin/activate"
