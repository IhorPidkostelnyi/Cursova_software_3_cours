#!/usr/bin/env bash
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

coursework_environment() {
    export ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
    if [[ ! -f /opt/ros/humble/setup.bash || ! -f "$ARDU_WS/install/setup.bash" ]]; then
        echo 'Set ARDU_WS to the built ArduPilot workspace and install ROS 2 Humble.' >&2
        return 2
    fi
    source /opt/ros/humble/setup.bash || return
    source "$ARDU_WS/install/setup.bash" || return
    export PATH="$HOME/.local/bin:$PATH"
    export GZ_VERSION=harmonic
}

coursework_install() {
    if [[ ! -f "$PROJECT_ROOT/install/setup.bash" ]]; then
        echo 'Build first: colcon build --symlink-install --packages-select coursework_v15' >&2
        return 2
    fi
    source "$PROJECT_ROOT/install/setup.bash"
}

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    coursework_environment
    return
fi

set -eo pipefail
case "${1:-}" in
    --stop|--help|-h)
        export PYTHONPATH="$PROJECT_ROOT/src/coursework_v15${PYTHONPATH:+:$PYTHONPATH}"
        ;;
    *)
        coursework_environment
        coursework_install
        ;;
esac
exec python3 -m coursework_v15.simulation.launcher --project-root "$PROJECT_ROOT" "$@"
