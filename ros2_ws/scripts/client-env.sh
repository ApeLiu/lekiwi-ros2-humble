# Source this in a client terminal to talk to a running start.sh launch:
#   source ros2_ws/scripts/client-env.sh mock   # matches the isolated mock domain
#   source ros2_ws/scripts/client-env.sh real   # leaves the domain as the launching shell had it
# ROS tools (ros2 topic/pub/service) run in the system/venv Python, not in a conda environment.
source "$(dirname -- "${BASH_SOURCE[0]}")/local-env.sh" || return
source "$workspace_dir/install/setup.bash"
case "${1:-mock}" in
  mock)
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-92}"
    # Set unconditionally: Humble's setup resets this to 0 when it was unset.
    export ROS_LOCALHOST_ONLY=1
    ;;
  real) ;;
  *)
    echo "Usage: source scripts/client-env.sh [mock|real]" >&2
    return 2
    ;;
esac
